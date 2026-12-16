"""Read and download recorded PX4 .ulg flight logs over USB-C MAVLink."""

from __future__ import annotations

from datetime import datetime, timezone
from pathlib import Path
import time
from typing import Any, Callable

from .port_discovery import list_serial_ports

LOG_CHUNK_BYTES = 90  # MAVLink LOG_DATA payload capacity


def default_pixhawk_usb_device(ports: list[dict[str, Any]] | None = None) -> str:
    """Return the auto-detected Pixhawk USB-C CDC port, or empty string if not found."""
    items = list_serial_ports() if ports is None else ports
    for p in items:
        if p.get("role") == "pixhawk_usb" and p.get("device"):
            return str(p["device"])
    return ""


def _format_size(size_bytes: int) -> str:
    if size_bytes >= 1024 * 1024:
        return f"{size_bytes / (1024.0 * 1024.0):.2f} MB"
    if size_bytes >= 1024:
        return f"{size_bytes / 1024.0:.1f} KB"
    return f"{size_bytes} B"


def _format_utc(time_utc: int) -> str:
    if not time_utc or time_utc < 946684800:  # before 2000-01-01
        return "No RTC"
    return datetime.fromtimestamp(int(time_utc), tz=timezone.utc).strftime("%Y-%m-%d %H:%M:%S UTC")


def _open_mav_usb(port: str, baud: int = 115200, *, mav_factory: Callable[..., Any] | None = None) -> Any:
    if mav_factory is not None:
        return mav_factory(port, baud)
    from pymavlink import mavutil

    try:
        return mavutil.mavlink_connection(port, baud=baud, autoreconnect=False)
    except OSError as exc:
        msg = str(exc)
        if "busy" in msg.lower() or getattr(exc, "errno", None) == 16:
            raise ValueError(
                f"Pixhawk USB-C port {port} is busy (close QGroundControl or any NSH/serial monitor using it first)."
            ) from exc
        raise ValueError(f"Could not open Pixhawk USB-C port {port}: {exc}") from exc


def _wait_autopilot_heartbeat(mav: Any, timeout_s: float = 4.0) -> tuple[int, int]:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        msg = mav.recv_match(type="HEARTBEAT", blocking=True, timeout=0.25)
        if msg is None:
            continue
        mav_type = int(getattr(msg, "type", 0))
        if mav_type == 6:  # MAV_TYPE_GCS
            continue
        sysid = int(msg.get_srcSystem()) if hasattr(msg, "get_srcSystem") else int(getattr(mav, "target_system", 1) or 1)
        compid = int(msg.get_srcComponent()) if hasattr(msg, "get_srcComponent") else int(getattr(mav, "target_component", 1) or 1)
        return sysid or 1, compid or 1
    raise TimeoutError("Timed out waiting for Pixhawk MAVLink HEARTBEAT over USB-C (close QGC if it holds the USB port)")


def list_px4_logs(
    port: str = "",
    *,
    baud: int = 115200,
    timeout_s: float = 5.0,
    mav_factory: Callable[..., Any] | None = None,
) -> dict[str, Any]:
    """Query recorded flight logs on PX4 SD card via MAVLink LOG_REQUEST_LIST."""
    resolved_port = str(port or default_pixhawk_usb_device())
    if not resolved_port:
        raise ValueError("No Pixhawk USB-C port detected or selected. Connect PX4 via USB-C and click Refresh.")

    mav = _open_mav_usb(resolved_port, baud=baud, mav_factory=mav_factory)
    try:
        sysid, compid = _wait_autopilot_heartbeat(mav, timeout_s=min(4.0, timeout_s))
        mav.mav.log_request_list_send(sysid, compid, 0, 0xFFFF)

        entries: dict[int, dict[str, Any]] = {}
        expected_total: int | None = None
        last_rx = time.monotonic()
        last_retry = last_rx
        deadline = last_rx + timeout_s
        retries = 0

        while time.monotonic() < deadline:
            msg = mav.recv_match(type="LOG_ENTRY", blocking=True, timeout=0.2)
            now = time.monotonic()
            if msg is not None:
                last_rx = now
                log_id = int(getattr(msg, "id", 0))
                num_logs = int(getattr(msg, "num_logs", 0))
                size_bytes = int(getattr(msg, "size", 0))
                time_utc = int(getattr(msg, "time_utc", 0))
                expected_total = num_logs
                if num_logs == 0:
                    break
                entries[log_id] = {
                    "id": log_id,
                    "num_logs": num_logs,
                    "last_log_num": int(getattr(msg, "last_log_num", log_id)),
                    "size_bytes": size_bytes,
                    "size_label": _format_size(size_bytes),
                    "time_utc": time_utc,
                    "time_label": _format_utc(time_utc),
                    "label": f"#{log_id} · {_format_utc(time_utc)} · {_format_size(size_bytes)}",
                }
                if len(entries) >= num_logs:
                    break
            elif expected_total is not None and len(entries) < expected_total and (now - last_rx) >= 0.35 and (now - last_retry) >= 0.4:
                last_retry = now
                retries += 1
                mav.mav.log_request_list_send(sysid, compid, 0, 0xFFFF)
            elif expected_total is None and (now - last_rx) >= 1.2:
                last_retry = now
                retries += 1
                mav.mav.log_request_list_send(sysid, compid, 0, 0xFFFF)

        logs = sorted(entries.values(), key=lambda row: row["id"], reverse=True)
        return {
            "ok": True,
            "port": resolved_port,
            "count": len(logs),
            "retries": retries,
            "logs": logs,
        }
    finally:
        try:
            mav.close()
        except Exception:
            pass


def _missing_ranges(received_chunks: set[int], total_chunks: int, total_bytes: int) -> list[tuple[int, int]]:
    """Return contiguous (byte_offset, byte_count) gaps across expected 90-byte chunks."""
    ranges: list[tuple[int, int]] = []
    start_idx: int | None = None
    for idx in range(total_chunks):
        if idx not in received_chunks:
            if start_idx is None:
                start_idx = idx
        elif start_idx is not None:
            ofs = start_idx * LOG_CHUNK_BYTES
            end_ofs = min(total_bytes, idx * LOG_CHUNK_BYTES)
            ranges.append((ofs, end_ofs - ofs))
            start_idx = None
    if start_idx is not None:
        ofs = start_idx * LOG_CHUNK_BYTES
        ranges.append((ofs, total_bytes - ofs))
    return ranges


def download_px4_log(
    port: str,
    log_id: int,
    expected_size: int,
    dest_dir: Path,
    *,
    baud: int = 115200,
    timeout_s: float = 30.0,
    progress_cb: Callable[[int, int, int], None] | None = None,
    mav_factory: Callable[..., Any] | None = None,
) -> dict[str, Any]:
    """Download a recorded .ulg flight log from PX4 over USB-C MAVLink."""
    resolved_port = str(port or default_pixhawk_usb_device())
    if not resolved_port:
        raise ValueError("No Pixhawk USB-C port detected or selected.")
    if int(expected_size) <= 0:
        raise ValueError(f"Log #{log_id} has invalid size ({expected_size} bytes)")

    total_bytes = int(expected_size)
    total_chunks = (total_bytes + LOG_CHUNK_BYTES - 1) // LOG_CHUNK_BYTES
    buf = bytearray(total_bytes)
    received_chunks: set[int] = set()
    received_bytes = 0
    retries = 0
    packets_rx = 0

    mav = _open_mav_usb(resolved_port, baud=baud, mav_factory=mav_factory)
    t_start = time.monotonic()
    try:
        sysid, compid = _wait_autopilot_heartbeat(mav, timeout_s=4.0)
        mav.mav.log_request_data_send(sysid, compid, int(log_id), 0, total_bytes)

        last_rx = time.monotonic()
        deadline = last_rx + max(10.0, float(timeout_s))

        while len(received_chunks) < total_chunks and time.monotonic() < deadline:
            msg = mav.recv_match(type="LOG_DATA", blocking=True, timeout=0.15)
            now = time.monotonic()
            if msg is not None:
                if int(getattr(msg, "id", -1)) != int(log_id):
                    continue
                ofs = int(getattr(msg, "ofs", 0))
                cnt = int(getattr(msg, "count", 0))
                raw_data = bytes(getattr(msg, "data", b""))[:cnt]
                if cnt <= 0 or ofs >= total_bytes or ofs % LOG_CHUNK_BYTES != 0:
                    continue
                end_ofs = min(total_bytes, ofs + len(raw_data))
                chunk_idx = ofs // LOG_CHUNK_BYTES
                if chunk_idx not in received_chunks:
                    buf[ofs:end_ofs] = raw_data[: end_ofs - ofs]
                    received_chunks.add(chunk_idx)
                    received_bytes += end_ofs - ofs
                packets_rx += 1
                last_rx = now
                if progress_cb is not None and (packets_rx % 32 == 0 or len(received_chunks) == total_chunks):
                    progress_cb(received_bytes, total_bytes, retries)
            elif (now - last_rx) >= 0.35:
                gaps = _missing_ranges(received_chunks, total_chunks, total_bytes)
                if not gaps:
                    break
                retries += 1
                if retries > 40:
                    raise TimeoutError(
                        f"Incomplete USB-C log download ({received_bytes}/{total_bytes} B after {retries} retries)"
                    )
                for gap_ofs, gap_len in gaps[:8]:
                    mav.mav.log_request_data_send(sysid, compid, int(log_id), int(gap_ofs), int(gap_len))
                last_rx = now

        try:
            mav.mav.log_request_end_send(sysid, compid)
        except Exception:
            pass
    finally:
        try:
            mav.close()
        except Exception:
            pass

    if len(received_chunks) < total_chunks:
        raise TimeoutError(f"Timed out downloading log #{log_id} ({received_bytes}/{total_bytes} B)")

    dest_dir.mkdir(parents=True, exist_ok=True)
    out_path = dest_dir / f"px4_log_{int(log_id):04d}.ulg"
    out_path.write_bytes(bytes(buf))
    elapsed_s = max(time.monotonic() - t_start, 1e-4)
    total_attempts = max(total_chunks + retries, 1)
    loss_pct = 100.0 * float(retries) / float(total_attempts)
    return {
        "ok": True,
        "port": resolved_port,
        "log_id": int(log_id),
        "path": str(out_path),
        "size_bytes": total_bytes,
        "transfer_s": round(elapsed_s, 3),
        "throughput_kbps": round((total_bytes / 1024.0) / elapsed_s, 1),
        "retries": int(retries),
        "packet_loss_pct": round(loss_pct, 2),
    }
