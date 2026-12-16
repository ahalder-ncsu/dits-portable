"""Offline PX4 ULog parser and topic normalization for the Desktop Workbench."""

from __future__ import annotations

from pathlib import Path
import re
from typing import Any

import numpy as np


_GROUP_RULES = (
    ("Positions", ("vehicle_local_position", "vehicle_global_position", "position")),
    ("Velocities", ("vehicle_local_position", "velocity")),
    ("Attitude & Rates", ("vehicle_attitude", "vehicle_angular_velocity", "vehicle_rates", "attitude")),
    ("Pilot & Actuator", ("manual_control", "rc_", "actuator_", "servo")),
    ("Battery", ("battery", "dits_battery")),
    ("DITS Control", ("dits_control_log", "digital_twin")),
)


def topic_group(name: str) -> str:
    low = name.lower()
    for group, needles in _GROUP_RULES:
        if any(needle in low for needle in needles):
            return group
    return "Other"


def _unit(field: str) -> str:
    low = field.lower()
    if low.endswith("_time") or low in ("timestamp", "time_boot_ms"):
        return "s" if "time" in low and not low.endswith("_ms") else "ms"
    if any(token in low for token in ("lat", "lon")):
        return "deg"
    if any(token in low for token in ("velocity", "_vx", "_vy", "_vz", "_speed", "_v")):
        return "m/s" if "vx" in low or "vy" in low or "vz" in low or "velocity" in low else "V"
    if any(token in low for token in ("position", "_x", "_y", "_z", "distance")):
        return "m"
    if any(token in low for token in ("roll", "pitch", "yaw", "attitude")):
        return "rad"
    if any(token in low for token in ("angular_velocity", "_p", "_q", "_r", "rates")):
        return "rad/s"
    if "throttle" in low or "remaining" in low:
        return "%"
    if "_a" in low or low.endswith("_current") or "current_" in low:
        return "A"
    if "voltage" in low or low.startswith("v"):
        return "V"
    if "temperature" in low or "_temp" in low:
        return "deg C"
    if "thrust" in low or "_thrust" in low:
        return "N"
    if "mass" in low:
        return "kg"
    if "rpm" in low:
        return "rpm"
    return ""


def parse_ulog(path: str | Path, *, max_points: int = 12000) -> dict[str, Any]:
    source = Path(path).expanduser()
    if not source.is_file():
        raise ValueError(f"PX4 ULog file not found: {source}")
    if source.suffix.lower() != ".ulg":
        raise ValueError("Expected a PX4 .ulg file")

    try:
        from pyulog import ULog
    except ImportError as exc:
        raise RuntimeError("pyulog is not installed") from exc

    log = ULog(str(source))
    topics: list[dict[str, Any]] = []
    for data in log.data_list:
        name = str(getattr(data, "name", ""))
        values = getattr(data, "data", {})
        if not name or not isinstance(values, dict):
            continue

        timestamps = None
        raw_ts = values.get("timestamp")
        if raw_ts is not None:
            ts_arr = np.asarray(raw_ts)
            if ts_arr.ndim == 1 and ts_arr.size > 0 and np.issubdtype(ts_arr.dtype, np.number):
                timestamps = ts_arr.astype(float)

        fields: list[dict[str, Any]] = []
        for field_name, raw in values.items():
            if not isinstance(field_name, str):
                continue
            arr = np.asarray(raw)
            if arr.ndim != 1 or arr.size == 0 or not np.issubdtype(arr.dtype, np.number):
                continue
            finite = np.isfinite(arr)
            if not np.any(finite):
                continue
            if field_name in ("timestamp", "timestamp_sample"):
                continue

            count = arr.size
            step = max(1, int(np.ceil(count / max_points)))
            field_arr = arr[::step].astype(float)
            if timestamps is not None:
                time_arr = np.asarray(timestamps)[::step].astype(float)
                if field_name.endswith("_ms") or "ms" in field_name:
                    time_arr = time_arr
                else:
                    time_arr = time_arr
            else:
                time_arr = np.arange(field_arr.size, dtype=float)
            finite_mask = np.isfinite(field_arr) & np.isfinite(time_arr[: field_arr.size])
            fields.append({
                "name": field_name,
                "unit": _unit(field_name),
                "time_s": (time_arr[finite_mask] * 1e-6).tolist() if timestamps is not None else time_arr[finite_mask].tolist(),
                "values": field_arr[finite_mask].tolist(),
            })

        if fields:
            topics.append({
                "name": name,
                "group": topic_group(name),
                "multi_id": int(getattr(data, "multi_id", 0)),
                "fields": fields,
            })

    topics.sort(key=lambda topic: (topic["group"], topic["name"]))
    grouped: dict[str, list[dict[str, Any]]] = {}
    for topic in topics:
        grouped.setdefault(topic["group"], []).append(topic)
    result = {
        "ok": True,
        "path": str(source),
        "size_bytes": source.stat().st_size,
        "topics": topics,
        "groups": [{"name": name, "topics": items} for name, items in grouped.items()],
    }
    result["plots_4b"] = extract_4b_plots_from_ulog(result)
    return result


def _field_map(topic: dict[str, Any]) -> dict[str, dict[str, Any]]:
    return {f["name"]: f for f in topic.get("fields", [])}


def _interp_to(t_target: np.ndarray, field: dict[str, Any] | None, *, default: float | None = None) -> list[float | None]:
    if not field or not field.get("time_s") or not field.get("values"):
        return [default] * len(t_target)
    t_src = np.asarray(field["time_s"], dtype=float)
    v_src = np.asarray(field["values"], dtype=float)
    if t_src.size == 0:
        return [default] * len(t_target)
    if t_src.size == 1:
        val = float(v_src[0])
        return [val if np.isfinite(val) else default] * len(t_target)
    vals = np.interp(t_target, t_src, v_src)
    return [float(v) if np.isfinite(v) else default for v in vals]


def _scale_list(vals: list[float | None], scale: float) -> list[float | None]:
    return [None if v is None else float(v * scale) for v in vals]


def extract_4b_plots_from_ulog(parsed_ulog: dict[str, Any]) -> dict[str, Any] | None:
    """Build Screen 4B's 6-plot payload from dits_control_log (or standard PX4 topics)."""
    topics = parsed_ulog.get("topics") or []
    by_name: dict[str, dict[str, Any]] = {}
    for topic in topics:
        by_name.setdefault(topic["name"], topic)

    rad2deg = 180.0 / np.pi
    dits = by_name.get("dits_control_log")
    dbatt = by_name.get("dits_battery")
    batt = by_name.get("battery_status") or dbatt
    mot = by_name.get("actuator_motors")
    if dits is not None:
        fm = _field_map(dits)
        t_raw = np.asarray((fm.get("pos_ned[0]") or fm.get("v_batt_used") or next(iter(fm.values()), {})).get("time_s", []), dtype=float)
        if t_raw.size == 0:
            return None
        t0 = float(t_raw[0])
        t = (t_raw - t0).tolist()
        v_batt_real = None
        i_batt = None
        for b_topic in (dbatt, batt):
            if b_topic is None:
                continue
            bf = _field_map(b_topic)
            if v_batt_real is None:
                vf = bf.get("voltage_v")
                if vf and vf.get("values"):
                    t_v = np.asarray(vf["time_s"], dtype=float)
                    vals_v = np.interp(t_raw, t_v, np.asarray(vf["values"], dtype=float))
                    if np.any(np.isfinite(vals_v) & (vals_v > 5.0)):
                        v_batt_real = [float(v) if np.isfinite(v) else None for v in vals_v]
            if i_batt is None:
                cur_f = bf.get("current_a")
                if cur_f and cur_f.get("values"):
                    t_b = np.asarray(cur_f["time_s"], dtype=float)
                    vals = np.interp(t_raw, t_b, np.asarray(cur_f["values"], dtype=float))
                    if np.any(np.isfinite(vals)):
                        i_batt = [float(v) if np.isfinite(v) else None for v in vals]

        mfm = _field_map(mot) if mot else {}
        armed_vals = _interp_to(t_raw, fm.get("armed"), default=0.0)
        rotors_out: list[list[float | None]] = []
        for i in range(8):
            ctrl_throttles = _interp_to(t_raw, fm.get(f"throttles[{i}]"), default=0.0)
            act_field = mfm.get(f"control[{i}]")
            if act_field and act_field.get("values") and act_field.get("time_s"):
                t_m = np.asarray(act_field["time_s"], dtype=float)
                v_m = np.asarray(act_field["values"], dtype=float)
                idx = np.searchsorted(t_m, t_raw, side="right") - 1
                merged = []
                for k_i, j_i in enumerate(idx):
                    is_armed = armed_vals[k_i] is not None and armed_vals[k_i] > 0.5
                    if is_armed and 0 <= j_i < v_m.size and abs(t_raw[k_i] - t_m[j_i]) <= 0.25 and np.isfinite(v_m[j_i]):
                        merged.append(float(v_m[j_i]))
                    else:
                        merged.append(ctrl_throttles[k_i])
                rotors_out.append(merged)
            else:
                rotors_out.append(ctrl_throttles)

        return {
            "source": "ulog:dits_control_log",
            "t": t,
            "pos": {
                "x": _interp_to(t_raw, fm.get("pos_ned[0]")),
                "rx": _interp_to(t_raw, fm.get("cmd[0]")),
                "y": _interp_to(t_raw, fm.get("pos_ned[1]")),
                "ry": _interp_to(t_raw, fm.get("cmd[1]")),
                "z": _scale_list(_interp_to(t_raw, fm.get("pos_ned[2]")), -1.0),
                "rz": _scale_list(_interp_to(t_raw, fm.get("cmd[2]")), -1.0),
            },
            "vel": {
                "vx": _interp_to(t_raw, fm.get("vel_ned[0]")),
                "rvx": _interp_to(t_raw, fm.get("cmd[3]")),
                "vy": _interp_to(t_raw, fm.get("vel_ned[1]")),
                "rvy": _interp_to(t_raw, fm.get("cmd[4]")),
                "vz": _interp_to(t_raw, fm.get("vel_ned[2]")),
            },
            "att": {
                "r": _scale_list(_interp_to(t_raw, fm.get("att_rad[0]")), rad2deg),
                "p": _scale_list(_interp_to(t_raw, fm.get("att_rad[1]")), rad2deg),
                "y": _scale_list(_interp_to(t_raw, fm.get("att_rad[2]")), rad2deg),
                "cy": _scale_list(_interp_to(t_raw, fm.get("cmd[5]")), rad2deg),
            },
            "rates": {
                "p": _scale_list(_interp_to(t_raw, fm.get("rates_rad_s[0]")), rad2deg),
                "q": _scale_list(_interp_to(t_raw, fm.get("rates_rad_s[1]")), rad2deg),
                "r": _scale_list(_interp_to(t_raw, fm.get("rates_rad_s[2]")), rad2deg),
            },
            "throttles": {
                "rotors": rotors_out,
            },
            "power": {
                "v_batt": v_batt_real if v_batt_real is not None else _interp_to(t_raw, fm.get("v_batt_used")),
                "i_batt": i_batt,
            },
        }

    # Standard PX4 ULog fallback (vehicle_local_position, vehicle_attitude, vehicle_angular_velocity, actuator_motors, battery_status)
    lpos = by_name.get("vehicle_local_position")
    att = by_name.get("vehicle_attitude")
    ang = by_name.get("vehicle_angular_velocity")
    mot = by_name.get("actuator_motors")
    anchor = lpos or att or ang or mot or batt
    if anchor is None:
        return None
    first_field = next(iter(_field_map(anchor).values()), None)
    if not first_field or not first_field.get("time_s"):
        return None
    t_raw = np.asarray(first_field["time_s"], dtype=float)
    t = (t_raw - float(t_raw[0])).tolist()

    lfm = _field_map(lpos) if lpos else {}
    afm = _field_map(att) if att else {}
    gfm = _field_map(ang) if ang else {}
    mfm = _field_map(mot) if mot else {}
    bfm = _field_map(batt) if batt else {}

    q0 = np.asarray(_interp_to(t_raw, afm.get("q[0]"), default=1.0), dtype=float)
    q1 = np.asarray(_interp_to(t_raw, afm.get("q[1]"), default=0.0), dtype=float)
    q2 = np.asarray(_interp_to(t_raw, afm.get("q[2]"), default=0.0), dtype=float)
    q3 = np.asarray(_interp_to(t_raw, afm.get("q[3]"), default=0.0), dtype=float)
    roll = np.arctan2(2.0 * (q0 * q1 + q2 * q3), 1.0 - 2.0 * (q1 * q1 + q2 * q2)) * rad2deg
    sinp = np.clip(2.0 * (q0 * q2 - q3 * q1), -1.0, 1.0)
    pitch = np.arcsin(sinp) * rad2deg
    yaw = np.arctan2(2.0 * (q0 * q3 + q1 * q2), 1.0 - 2.0 * (q2 * q2 + q3 * q3)) * rad2deg

    none_arr = [None] * len(t)
    i_batt = None
    if bfm.get("current_a") and bfm["current_a"].get("values"):
        cand_i = _interp_to(t_raw, bfm.get("current_a"))
        if any(v is not None for v in cand_i):
            i_batt = cand_i

    return {
        "source": "ulog:px4_topics",
        "t": t,
        "pos": {
            "x": _interp_to(t_raw, lfm.get("x")),
            "rx": none_arr,
            "y": _interp_to(t_raw, lfm.get("y")),
            "ry": none_arr,
            "z": _scale_list(_interp_to(t_raw, lfm.get("z")), -1.0),
            "rz": none_arr,
        },
        "vel": {
            "vx": _interp_to(t_raw, lfm.get("vx")),
            "rvx": none_arr,
            "vy": _interp_to(t_raw, lfm.get("vy")),
            "rvy": none_arr,
            "vz": _interp_to(t_raw, lfm.get("vz")),
        },
        "att": {
            "r": roll.tolist() if att else none_arr,
            "p": pitch.tolist() if att else none_arr,
            "y": yaw.tolist() if att else none_arr,
            "cy": none_arr,
        },
        "rates": {
            "p": _scale_list(_interp_to(t_raw, gfm.get("xyz[0]")), rad2deg),
            "q": _scale_list(_interp_to(t_raw, gfm.get("xyz[1]")), rad2deg),
            "r": _scale_list(_interp_to(t_raw, gfm.get("xyz[2]")), rad2deg),
        },
        "throttles": {
            "rotors": [_interp_to(t_raw, mfm.get(f"control[{i}]")) for i in range(8)],
        },
        "power": {
            "v_batt": _interp_to(t_raw, bfm.get("voltage_v")),
            "i_batt": i_batt,
        },
    }
