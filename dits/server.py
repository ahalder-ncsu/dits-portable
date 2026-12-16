"""Asyncio HTTP/REST + WebSocket server connecting pywebview UI to the 100 Hz engine."""

import asyncio
import base64
import binascii
from dataclasses import asdict
from http import HTTPStatus
import json
import os
from pathlib import Path
import re
import shutil
import tempfile
import threading
import time
from typing import Any
import uuid
from urllib.parse import parse_qs, urlparse

from websockets.asyncio.server import Response, serve
from websockets.datastructures import Headers
from websockets.exceptions import ConnectionClosed

from ae352.configuration import load_configuration
from ae352.interfaces import PythonReferenceController
from ae352.optimization import optimize
from ae352.vehicle_spec import DEFAULT_MODEL, EnvironmentConfig, VehicleSpec, build_aircraft_model
from .engine.notebook_inspector import analyze_ground_tests, fit_ground_tests_and_backcalculate, inspect_module_block
from .engine.optimizer_workbench import analyze_current_margins, optimize_workbench
from .engine.pil_diagnostics import default_telem2_device, generate_pil_mission_replay, run_pil_protocol_and_parity_gate, summarize_pil_timing
from .engine.realtime_loop import RealtimeEngine
from .engine.sitl_gate import generate_sitl_replay, run_host_cpp_parity_gate
from .engine.tandem_session import TandemSession
from .engine.ulog_parser import parse_ulog
from .engine.workbench_missions import WORKBENCH_MISSIONS, evaluate_offline_mission, run_offline_benchmark_gate
from .hardware.motor_output_map import plan_motor_outputs
from .hardware.mavlink_bridge import MavlinkBridge, PyMavlinkTransport
from .hardware.port_discovery import list_serial_ports
from .hardware.px4_ulog_usb import default_pixhawk_usb_device, download_px4_log, list_px4_logs
from .hardware.px4_builder import (
    FMU_PILMOTORS_TARGET,
    FMU_PIL_TARGET,
    FMU_TARGET,
    SITL_TARGET,
    build_px4_target,
    check_build_environment,
    ensure_px4_autopilot_with_status,
    find_px4_autopilot,
    is_windows_drvfs_path,
)
from .hardware.runtime_profile import encode_runtime_profile
from .hardware.safety_supervisor import SafetyError, SafetySupervisor
from .workspace.project_store import ProjectStore

UI_DIR = Path(__file__).with_name("ui")
MIME = {
    ".html": "text/html; charset=utf-8",
    ".js": "application/javascript; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".json": "application/json; charset=utf-8",
}


def _read_identity_hash(identity_path: Path) -> str:
    if not identity_path.is_file():
        return ""
    m = re.search(r'#define\s+AE352_BUILD_HASH\s+"([0-9a-fA-F]{64})"', identity_path.read_text())
    return m.group(1) if m else ""


FIRMWARE_VARIANTS = {
    "pil": "px4_fmu-v6x_pil",
    "pilmotors": "px4_fmu-v6x_pilmotors",
    "default": "px4_fmu-v6x_default",
}


def _sidecar_hash(px4_file: Path) -> str:
    for sidecar in (
        px4_file.with_suffix(px4_file.suffix + ".sha256"),
        px4_file.parent / "firmware.sha256",
    ):
        if sidecar.is_file():
            m = re.search(r"build_sha=([0-9a-fA-F]{64})", sidecar.read_text(encoding="utf-8", errors="ignore"))
            if m:
                return m.group(1)
    return ""


def _resolve_image_build_sha(image: Path) -> str:
    if not image.is_file():
        return ""
    return (
        _sidecar_hash(image)
        or _read_identity_hash(image.parent / "src" / "modules" / "dits" / "identity.hpp")
        or _read_identity_hash(image.parent / "external_modules" / "modules" / "dits" / "identity.hpp")
        or _read_identity_hash(image.parent / "src" / "modules" / "digital_twin_ctrl" / "identity.hpp")
        or _read_identity_hash(image.parent / "external_modules" / "modules" / "digital_twin_ctrl" / "identity.hpp")
    )


def _is_writable_space_free_dir(path: Path) -> bool:
    if any(ch.isspace() for ch in str(path)):
        return False
    try:
        path.mkdir(parents=True, exist_ok=True)
        probe = path / ".dits_write_probe"
        probe.write_text("ok", encoding="utf-8")
        probe.unlink(missing_ok=True)
        return True
    except OSError:
        return False


def _resolve_px4_build_root(digital_twin_root: Path, store_root: Path | None) -> Path:
    """Choose a writable, space-free, POSIX-native PX4 build root."""
    candidates: list[Path] = []
    if store_root is not None:
        candidates.append(store_root / "px4_build")
    candidates.append(digital_twin_root / "px4_build")
    for cand in candidates:
        if not is_windows_drvfs_path(cand) and _is_writable_space_free_dir(cand):
            return cand
    fallback = Path.home() / ".cache" / "dits" / "px4_build"
    fallback.mkdir(parents=True, exist_ok=True)
    return fallback


def _firmware_variant(
    ws: Path,
    digital_twin_root: Path,
    label: str,
    extra_build_roots: list[Path] | None = None,
) -> tuple[Path | None, str]:
    """Find a built firmware image: DITS px4_build / resources/firmware first, then PX4-Autopilot, then PX4-AE352."""
    candidates: list[Path] = []
    for root in extra_build_roots or ():
        candidates.append(root / label / f"{label}.px4")
    candidates.extend([
        Path(digital_twin_root) / "px4_build" / label / f"{label}.px4",
        Path(digital_twin_root) / "firmware" / f"{label}.px4",
        ws / "PX4-Autopilot" / "build" / label / f"{label}.px4",
        ws / "PX4-AE352" / "build" / label / f"{label}.px4",
    ])
    for image in candidates:
        if image.is_file():
            return image, _resolve_image_build_sha(image)
    return None, ""


def _safe_is_dir(path: Path) -> bool:
    try:
        return path.is_dir()
    except OSError:
        return False


def discover_px4_artifacts(digital_twin_root: Path, store_root: Path | None = None) -> dict[str, str]:
    """Locate SITL and PIL firmware build artifacts and their embedded build hashes."""
    dt_root = Path(digital_twin_root).resolve()
    ws = next((p for p in dt_root.parents if _safe_is_dir(p / "PX4-Autopilot") or _safe_is_dir(p / "PX4-AE352")), dt_root.parent)
    px4_autopilot = find_px4_autopilot(search_roots=[ws, *dt_root.parents])
    px4_repo = px4_autopilot or (ws / "PX4-AE352")
    extra_roots = [store_root / "px4_build"] if store_root is not None else []
    extra_roots.append(Path.home() / ".cache" / "dits" / "px4_build")
    out: dict[str, str] = {}
    for key, label in FIRMWARE_VARIANTS.items():
        image, sha = _firmware_variant(ws, dt_root, label, extra_roots)
        out[f"{key}_px4_path"] = str(image) if image else ""
        out[f"{key}_build_sha"] = sha
    sitl_candidates = [
        *( [store_root / "px4_build" / SITL_TARGET] if store_root is not None else [] ),
        dt_root / "px4_build" / SITL_TARGET,
        Path.home() / ".cache" / "dits" / "px4_build" / SITL_TARGET,
        px4_repo / "build" / SITL_TARGET,
    ]
    sitl_bin = next((c / "bin" / "px4" for c in sitl_candidates if (c / "bin" / "px4").is_file()), px4_repo / "build" / SITL_TARGET / "bin" / "px4")
    sitl_hash = (
        _sidecar_hash(sitl_bin)
        or _read_identity_hash(sitl_bin.parent.parent / "src" / "modules" / "dits" / "identity.hpp")
        or _read_identity_hash(sitl_bin.parent.parent / "external_modules" / "modules" / "dits" / "identity.hpp")
        or _read_identity_hash(sitl_bin.parent.parent / "src" / "modules" / "digital_twin_ctrl" / "identity.hpp")
        or _read_identity_hash(sitl_bin.parent.parent / "external_modules" / "modules" / "digital_twin_ctrl" / "identity.hpp")
    )
    cpp_dir = dt_root / "runs" / "cpp-controller" / "build"
    cpp_lib = next((p for ext in ("*.so", "*.dylib", "*.dll") for p in cpp_dir.glob(ext)), None)
    out.update({
        "sitl_bin_path": str(sitl_bin) if sitl_bin.is_file() else "",
        "sitl_build_sha": sitl_hash,
        "cpp_lib_path": str(cpp_lib) if cpp_lib else "",
    })
    return out


class DesktopBackendHub:
    """Owns shared SafetySupervisor, ProjectStore, RealtimeEngine, and hardware adapters."""

    def __init__(self, digital_twin_root: Path, project_dir: Path | None = None):
        self.digital_twin_root = Path(digital_twin_root).resolve()
        self.config_path = self.digital_twin_root / "ae352_config.v1.json"
        self.missions_path = self.digital_twin_root / "missions" / "ae352-v1.json"
        self.safety = SafetySupervisor()
        self.store = ProjectStore.load(project_dir) if project_dir else ProjectStore()
        artifacts = discover_px4_artifacts(self.digital_twin_root, self.store.root)
        first_px4 = artifacts["pil_px4_path"] or artifacts["pilmotors_px4_path"] or artifacts["default_px4_path"]
        first_sha = artifacts["pil_build_sha"] or artifacts["pilmotors_build_sha"] or artifacts["default_build_sha"]
        if not self.store.state.firmware_px4_path and first_px4:
            self.store.state.firmware_px4_path = first_px4
        if not self.store.state.firmware_build_sha and first_sha:
            self.store.state.firmware_build_sha = first_sha
        settings = load_configuration(self.config_path)
        self.engine = RealtimeEngine(settings, self.missions_path, self.safety)
        self.pil_backend: Any = None
        self.mavlink_bridge: MavlinkBridge | None = None
        self.suite_progress: dict[str, Any] = {
            "stage": "",
            "completed": 0,
            "total": 0,
            "current": "",
            "status": "idle",
            "percent": 0.0,
        }
        self.ulog_uploads: dict[str, dict[str, Any]] = {}
        self.ulog_upload_lock = threading.Lock()
        self.usb_log_progress: dict[str, Any] = {
            "status": "idle",
            "log_id": None,
            "received_bytes": 0,
            "total_bytes": 0,
            "percent": 0.0,
            "retries": 0,
        }

    def presets(self) -> dict[str, dict[str, Any]]:
        return {
            "calibrated_45v": VehicleSpec.default_calibrated().to_dict(),
            "original_nominal": VehicleSpec.default_original().to_dict(),
            "quad_x4": VehicleSpec.preset_quad().to_dict(),
            "hex_6": VehicleSpec.preset_hex().to_dict(),
        }

    def _open_pil_backend(self, body: dict[str, Any], *, paced: bool, reuse_active: bool = False) -> tuple[str, Any]:
        """Resolve TELEM2 port and Build SHA-256 and return (port, PixhawkPILController)."""
        from ae352.interfaces.pil import PixhawkPILController

        artifacts = discover_px4_artifacts(self.digital_twin_root, self.store.root)
        port = str(body.get("port") or default_telem2_device(list_serial_ports()))
        default_sha = (
            self.store.state.firmware_build_sha
            or artifacts["pil_build_sha"]
            or artifacts["pilmotors_build_sha"]
            or artifacts["default_build_sha"]
        )
        build_sha = str(body.get("build_sha") or default_sha)
        factory = body.get("_backend_factory")
        if callable(factory):
            return port, factory()
        if reuse_active and self.pil_backend is not None:
            return port, self.pil_backend
        if not port:
            raise ValueError(
                "No TELEM2 serial port selected or auto-detected. Connect the 3.3 V FTDI adapter and click Refresh Ports."
            )
        if not build_sha:
            raise ValueError(
                "Missing 64-hex Build SHA-256. Click Make FMU Firmware in Step 1 first "
                "(or paste the hash from 'dits status' in QGC)."
            )
        return port, PixhawkPILController(port, build_sha, paced=paced, record_samples=True)

    def handle_rest(self, method: str, path: str, body: dict[str, Any]) -> tuple[int, dict[str, Any]]:
        try:
            if method == "GET" and path == "/api/state":
                ports = list_serial_ports()
                return 200, {
                    "project": asdict(self.store.state),
                    "presets": self.presets(),
                    "ports": ports,
                    "default_telem2": default_telem2_device(ports),
                    "default_pixhawk_usb": default_pixhawk_usb_device(ports),
                    "px4_artifacts": discover_px4_artifacts(self.digital_twin_root, self.store.root),
                    "workbench_missions": [{"id": m["id"], "name": m["name"], "ticks": m["ticks"]} for m in WORKBENCH_MISSIONS],
                    "missions": list(self.engine.cases.keys()),
                    "snapshot": self.engine.snapshot(),
                }
            if method == "POST" and path == "/api/project/save":
                target = body.get("path") or self.store.root
                saved = self.store.save(target)
                return 200, {"ok": True, "path": str(saved)}
            if method == "POST" and path == "/api/project/load":
                loaded = ProjectStore.load(body["path"])
                self.store = loaded
                spec = loaded.vehicle_spec()
                env = loaded.environment_config()
                cfg_p = Path(loaded.state.controller_config_path) if loaded.state.controller_config_path else self.config_path
                settings = load_configuration(cfg_p) if cfg_p == self.config_path else self.engine.base_settings
                self.engine.apply_vehicle_and_settings(spec, settings, env)
                valid_tuning = {
                    k: v for k, v in loaded.state.tuning.items()
                    if k in ("alphas", "xy_max", "climb_max", "yaw_max_deg", "tilt_max_deg", "autoland_v")
                }
                self.engine.apply_runtime_tuning(**valid_tuning)
                return 200, {"ok": True, "project": asdict(self.store.state), "snapshot": self.engine.snapshot()}
            if method == "POST" and path == "/api/step1/vehicle":
                spec = VehicleSpec.from_dict(body["vehicle"])
                spec.validate()
                env = EnvironmentConfig.from_dict(body.get("environment", self.store.state.environment))
                self.store.state.vehicle = spec.to_dict()
                self.store.state.environment = env.to_dict()
                self.engine.apply_vehicle_and_settings(spec, self.engine.base_settings, env)
                return 200, {"ok": True, "vehicle": self.store.state.vehicle, "snapshot": self.engine.snapshot()}
            if method == "POST" and path == "/api/step1/optimize":
                spec_dict = dict(body.get("vehicle") or self.store.state.vehicle)
                for key in ("disk_margin_min", "drp_max_db", "damping_min", "damping_max", "ctrl_delay_s", "vib_freq_hz"):
                    if key in body:
                        spec_dict[key] = float(body[key])
                spec = VehicleSpec.from_dict(spec_dict)
                spec.validate()
                self.store.state.vehicle = spec.to_dict()
                env = self.store.environment_config()
                opt_method = str(body.get("method", "deterministic"))
                settings, margins = optimize_workbench(
                    spec,
                    method=opt_method,
                    bw_targets=body.get("bw_targets"),
                )
                self.engine.apply_vehicle_and_settings(spec, settings, env)
                cfg_out = None
                if self.store.root is not None and opt_method == "deterministic" and not body.get("bw_targets"):
                    _, inner, outer = optimize(spec=spec)
                    cfg_out = str(self.store.save_optimized_config(settings, inner, outer))
                return 200, {
                    "ok": True,
                    "vehicle": self.store.state.vehicle,
                    "settings": asdict(settings),
                    "config_path": cfg_out,
                    "outer_zeta_pos": margins["outer"]["zeta_pos"],
                    "margins": margins,
                    "snapshot": self.engine.snapshot(),
                }
            if method == "POST" and path == "/api/step1/inspect":
                spec = self.store.vehicle_spec()
                res = inspect_module_block(spec, body["block"], **body.get("kwargs", {}))
                return 200, {"ok": True, "block": body["block"], "data": res}
            if method == "POST" and path == "/api/step1/ground_tests":
                spec = VehicleSpec.from_dict(body["vehicle"]) if "vehicle" in body else self.store.vehicle_spec()
                return 200, {
                    "ok": True,
                    "vehicle": spec.to_dict(),
                    "ground_tests": analyze_ground_tests(spec),
                    "margins": analyze_current_margins(
                        spec, self.engine.settings, bw_targets=body.get("bw_targets")
                    ),
                }
            if method == "POST" and path == "/api/step1/backcalculate":
                preview_only = bool(body.get("preview_only", False))
                base_spec = VehicleSpec.from_dict(body["vehicle"]) if "vehicle" in body else self.store.vehicle_spec()
                res = fit_ground_tests_and_backcalculate(
                    base_spec,
                    thr_rpm_pts=body.get("thr_rpm_pts"),
                    rpm_thrust_pts=body.get("rpm_thrust_pts"),
                    rpm_torque_pts=body.get("rpm_torque_pts"),
                    ocv_cap_pts=body.get("ocv_cap_pts"),
                    hover_pwr_pts=body.get("hover_pwr_pts"),
                )
                if not preview_only:
                    new_spec = VehicleSpec.from_dict(res["vehicle"])
                    self.store.state.vehicle = res["vehicle"]
                    self.engine.apply_vehicle_and_settings(new_spec, self.engine.base_settings, self.store.environment_config())
                return 200, {"ok": True, **res, "preview_only": preview_only, "snapshot": self.engine.snapshot()}
            if method == "POST" and path == "/api/step2/evaluate_offline":
                tuning = body.get("tuning") or self.engine.tuning
                if body.get("tuning"):
                    valid_t = {k: v for k, v in tuning.items() if k in ("alphas", "xy_max", "climb_max", "yaw_max_deg", "tilt_max_deg", "autoland_v")}
                    self.engine.apply_runtime_tuning(**valid_t)
                    self.store.state.tuning.update(valid_t)
                res = evaluate_offline_mission(
                    self.engine.base_settings,
                    self.engine.model,
                    self.engine.env,
                    str(body.get("mission", self.engine.case_key)),
                    self.engine.tuning,
                )
                return 200, {"ok": True, "result": res}
            if method == "POST" and path == "/api/step2/run_gate":
                tuning = body.get("tuning") or self.engine.tuning
                if body.get("tuning"):
                    valid_t = {k: v for k, v in tuning.items() if k in ("alphas", "xy_max", "climb_max", "yaw_max_deg", "tilt_max_deg", "autoland_v")}
                    self.engine.apply_runtime_tuning(**valid_t)
                    self.store.state.tuning.update(valid_t)
                self.suite_progress = {
                    "stage": "2A", "completed": 0, "total": 12, "current": "Starting",
                    "status": "running", "percent": 0.0,
                }

                def progress(completed: int, total: int, current: str, status: str) -> None:
                    self.suite_progress = {
                        "stage": "2A",
                        "completed": completed,
                        "total": total,
                        "current": current,
                        "status": status,
                        "percent": 100.0 * completed / max(total, 1),
                    }

                res = run_offline_benchmark_gate(
                    self.engine.base_settings,
                    self.engine.model,
                    self.engine.env,
                    self.engine.tuning,
                    progress_cb=progress,
                )
                self.suite_progress["status"] = "passed" if res["passed"] else "failed"
                self.store.mark_step(2, passed=res["passed"], summary=f"Offline benchmarks {res['cases_passed']}/{res['cases_total']}")
                return 200, {"ok": True, "report": res}
            if method == "POST" and path == "/api/step1/export_profile":
                spec = self.store.vehicle_spec()
                model = build_aircraft_model(spec)
                blob = encode_runtime_profile(self.engine.settings, model, config_version=self.store.state.controller_config_version)
                out_path = Path(body["output_path"])
                out_path.parent.mkdir(parents=True, exist_ok=True)
                out_path.write_bytes(blob)
                return 200, {"ok": True, "bytes": len(blob), "path": str(out_path)}
            if method == "POST" and path == "/api/step3/sitl_gate":
                self.suite_progress = {
                    "stage": "3", "completed": 0, "total": 12, "current": "Starting",
                    "status": "running", "percent": 0.0,
                }

                def progress(completed: int, total: int, current: str, status: str) -> None:
                    self.suite_progress = {
                        "stage": "3", "completed": completed, "total": total, "current": current,
                        "status": status, "percent": 100.0 * completed / max(total, 1),
                    }

                report = run_host_cpp_parity_gate(
                    self.missions_path,
                    self.config_path,
                    settings=self.engine.base_settings,
                    model=self.engine.model,
                    progress_cb=progress,
                )
                self.suite_progress["status"] = "passed" if report["passed"] else "failed"
                artifacts = discover_px4_artifacts(self.digital_twin_root, self.store.root)
                self.store.mark_step(3, passed=report["passed"], summary=f"C++ parity {report['cases_passed']}/{report['cases_total']}")
                if artifacts["pil_px4_path"] and not self.store.state.firmware_px4_path:
                    self.store.state.firmware_px4_path = artifacts["pil_px4_path"]
                if artifacts["pil_build_sha"] and not self.store.state.firmware_build_sha:
                    self.store.state.firmware_build_sha = artifacts["pil_build_sha"]
                return 200, {"ok": True, "report": report, "px4_artifacts": artifacts}
            if method in ("GET", "POST") and path == "/api/ports":
                ports = list_serial_ports()
                return 200, {
                    "ok": True,
                    "ports": ports,
                    "default_telem2": default_telem2_device(ports),
                    "default_pixhawk_usb": default_pixhawk_usb_device(ports),
                }
            if method in ("GET", "POST") and path == "/api/px4/check":
                target = str(body.get("target", SITL_TARGET))
                px4_dir = find_px4_autopilot(
                    explicit_path=body.get("px4_dir"),
                    search_roots=list(self.digital_twin_root.parents),
                )
                return 200, check_build_environment(px4_dir, target=target)
            if method == "POST" and path == "/api/px4/inspect":
                px4_path = Path(str(body.get("path", "")).strip()).expanduser()
                sha = _resolve_image_build_sha(px4_path) if px4_path.is_file() else ""
                return 200, {"ok": px4_path.is_file(), "path": str(px4_path) if px4_path.is_file() else "", "build_sha": sha}
            if method == "POST" and path == "/api/px4/build":
                target = str(body.get("target", SITL_TARGET))
                dry_run = bool(body.get("dry_run", False))
                px4_dir = find_px4_autopilot(
                    explicit_path=body.get("px4_dir"),
                    search_roots=list(self.digital_twin_root.parents),
                )
                if px4_dir is None and not dry_run and not body.get("px4_dir"):
                    env_pre = check_build_environment(None, target=target)
                    if env_pre.get("missing") == ["PX4-Autopilot"]:
                        px4_dir, clone_err = ensure_px4_autopilot_with_status(search_roots=list(self.digital_twin_root.parents))
                        if px4_dir is None and clone_err:
                            return 400, {
                                "ok": False,
                                "target": target,
                                "artifact_path": "",
                                "build_sha": "",
                                "build_stage": "PX4-Autopilot clone",
                                "error": clone_err,
                                "error_report": f"DITS PX4 firmware build failed\nTarget: {target}\nStage: PX4-Autopilot clone\n{clone_err}",
                                "env": env_pre,
                                "px4_artifacts": discover_px4_artifacts(self.digital_twin_root, self.store.root),
                            }
                build_root = _resolve_px4_build_root(self.digital_twin_root, self.store.root)
                result = build_px4_target(
                    px4_dir,
                    build_root,
                    self.engine.base_settings,
                    self.engine.model,
                    target=target,
                    dry_run=dry_run,
                )
                if result.get("ok") and result.get("artifact_path") and target != SITL_TARGET:
                    self.store.state.firmware_px4_path = result["artifact_path"]
                    self.store.state.firmware_build_sha = result.get("build_sha", "")
                result["px4_artifacts"] = discover_px4_artifacts(self.digital_twin_root, self.store.root)
                return (200 if result.get("ok") else 400), result
            if method == "POST" and path == "/api/firmware/export":
                target = str(body.get("target", "pil")).lower()
                artifacts = discover_px4_artifacts(self.digital_twin_root, self.store.root)
                if target == "sitl":
                    src_str = body.get("source_path") or artifacts["sitl_bin_path"] or artifacts["cpp_lib_path"]
                    build_sha = artifacts["sitl_build_sha"]
                else:
                    variant = str(body.get("variant", "pil"))
                    if variant not in FIRMWARE_VARIANTS:
                        raise ValueError(f"Unknown firmware variant '{variant}'")
                    src_str = artifacts[f"{variant}_px4_path"]
                    build_sha = artifacts[f"{variant}_build_sha"]
                    if not src_str:
                        cand_src = str(body.get("source_path") or "")
                        if cand_src and FIRMWARE_VARIANTS[variant] in Path(cand_src).name:
                            src_str = cand_src
                            build_sha = body.get("build_sha") or build_sha or self.store.state.firmware_build_sha
                        elif variant == "pil":
                            src_str = cand_src or self.store.state.firmware_px4_path
                            build_sha = body.get("build_sha") or build_sha or self.store.state.firmware_build_sha
                if not src_str or not Path(src_str).is_file():
                    if target == "sitl":
                        raise ValueError(f"Built SITL firmware binary not found on disk: {src_str or '(none)'}. Click Make SITL Firmware in Stage 3 first.")
                    vname = FIRMWARE_VARIANTS[str(body.get("variant", "pil"))]
                    raise ValueError(f"Built {vname}.px4 not found on disk. Select {vname} in FMU Build Variant and click Make FMU Firmware first.")
                src = Path(src_str)
                dest = Path(body["output_path"])
                if dest.is_dir() or str(body["output_path"]).endswith(("/", "\\")):
                    dest = dest / src.name
                dest.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(src, dest)
                if build_sha:
                    dest.with_suffix(dest.suffix + ".sha256").write_text(f"build_sha={build_sha}\nsource={src}\n")
                if target == "pil" and self.store.root is not None:
                    self.store.cache_firmware_artifact(dest, build_sha)
                return 200, {"ok": True, "target": target, "path": str(dest), "build_sha": build_sha, "bytes": dest.stat().st_size}
            if method == "POST" and path == "/api/step3/replay":
                rep = generate_sitl_replay(
                    str(body.get("case", "M1")),
                    self.missions_path,
                    self.config_path,
                    settings=self.engine.base_settings,
                    model=self.engine.model,
                )
                self.engine.attach_sitl_replay(rep["frames"], rep["label"])
                return 200, {
                    "ok": True,
                    "case": rep["case"],
                    "label": rep["label"],
                    "ticks": rep["ticks"],
                    "max_pos_sep": rep["max_pos_sep"],
                    "max_vel_sep": rep["max_vel_sep"],
                    "max_att_sep_deg": rep.get("max_att_sep_deg", 0.0),
                    "max_rate_sep_dps": rep.get("max_rate_sep_dps", 0.0),
                    "max_thr_delta": rep["max_thr_delta"],
                    "passed": rep["passed"],
                    "snapshot": self.engine.snapshot(),
                }
            if method == "POST" and path == "/api/step4/pil_gate":
                _, backend = self._open_pil_backend(body, paced=bool(body.get("paced", True)))
                try:
                    self.suite_progress = {
                        "stage": "4", "completed": 0, "total": 12, "current": "Protocol checks",
                        "status": "running", "percent": 0.0,
                    }

                    def progress(completed: int, total: int, current: str, status: str) -> None:
                        self.suite_progress = {
                            "stage": "4",
                            "completed": completed,
                            "total": total,
                            "current": current,
                            "status": status,
                            "percent": 100.0 * completed / max(total, 1),
                        }

                    report = run_pil_protocol_and_parity_gate(
                        backend,
                        self.missions_path,
                        self.config_path,
                        settings=self.engine.base_settings,
                        model=self.engine.model,
                        progress_cb=progress,
                    )
                    self.suite_progress["status"] = "passed" if report["passed"] else "failed"
                finally:
                    if self.pil_backend is None:
                        backend.close()
                self.store.mark_step(4, passed=report["passed"], summary=f"PIL parity {report['cases_passed']}/{report['cases_total']}, RTT p95={report['timing']['rtt_p95_us']:.0f}us")
                return 200, {"ok": True, "report": report}
            if method == "POST" and path == "/api/step4/replay":
                _, backend = self._open_pil_backend(body, paced=True, reuse_active=True)
                try:
                    rep = generate_pil_mission_replay(
                        str(body.get("case", "M1")),
                        backend,
                        self.missions_path,
                        self.config_path,
                        settings=self.engine.base_settings,
                        model=self.engine.model,
                    )
                finally:
                    if backend is not self.pil_backend:
                        backend.close()
                self.engine.attach_sitl_replay(rep["frames"], rep["label"], step_mode=4)
                return 200, {
                    "ok": True,
                    "case": rep["case"],
                    "label": rep["label"],
                    "ticks": rep["ticks"],
                    "max_pos_sep": rep["max_pos_sep"],
                    "max_vel_sep": rep["max_vel_sep"],
                    "max_att_sep_deg": rep.get("max_att_sep_deg", 0.0),
                    "max_rate_sep_dps": rep.get("max_rate_sep_dps", 0.0),
                    "max_thr_delta": rep["max_thr_delta"],
                    "passed": rep["passed"],
                    "timing": rep["timing"],
                    "snapshot": self.engine.snapshot(),
                }
            if method == "POST" and path == "/api/step4/start_live":
                if self.pil_backend is not None:
                    self.pil_backend.close()
                    self.pil_backend = None
                port, self.pil_backend = self._open_pil_backend(body, paced=bool(body.get("paced", False)))
                mode = str(body.get("mode", "KEYBOARD")).upper()
                mission = str(body.get("mission", "M1"))
                with self.engine._lock:
                    self.engine.sitl_replay_frames = []
                    self.engine.sitl_replay_label = ""
                    self.engine.rtt_samples.clear()
                    self.engine.compute_samples_us.clear()
                    self.engine.deadline_misses = 0
                    self.engine.primary_backend = self.pil_backend
                    self.engine.step_mode = 4
                    self.engine.input_mode = mode if mode in ("KEYBOARD", "JOYSTICK", "RC", "MISSION") else "KEYBOARD"
                    if mission in self.engine.workbench_cases or mission in self.engine.cases:
                        self.engine.case_key = mission
                    self.engine._init_sim_state()
                return 200, {"ok": True, "port": port, "mode": self.engine.input_mode, "snapshot": self.engine.snapshot()}
            if method == "POST" and path == "/api/step4/disconnect_pil":
                if self.pil_backend is not None:
                    self.pil_backend.close()
                    self.pil_backend = None
                with self.engine._lock:
                    self.engine.sitl_replay_frames = []
                    self.engine.sitl_replay_label = ""
                    self.engine.primary_backend = PythonReferenceController(self.engine.settings, model=self.engine.model)
                    self.engine._init_sim_state(preserve_uorb=True)
                return 200, {"ok": True}
            if method == "POST" and path == "/api/step4/apply_delay_proxy":
                delay_s = float(body["ctrl_delay_s"])
                spec_dict = dict(self.store.state.vehicle)
                spec_dict["ctrl_delay_s"] = delay_s
                spec = VehicleSpec.from_dict(spec_dict)
                self.store.state.vehicle = spec.to_dict()
                self.engine.apply_vehicle_and_settings(spec, self.engine.base_settings, self.store.environment_config())
                return 200, {"ok": True, "ctrl_delay_s": delay_s}
            if method == "POST" and path == "/api/step4/ulog/load":
                parsed = parse_ulog(str(body["path"]))
                return 200, {"ok": True, **parsed}
            if method == "POST" and path == "/api/step4/ulog/upload/start":
                filename = Path(str(body.get("filename", "")).replace("\\", "/")).name
                size = int(body.get("size", 0))
                if not filename.lower().endswith(".ulg"):
                    raise ValueError("Expected a PX4 .ulg file")
                if size <= 0 or size > 256 * 1024 * 1024:
                    raise ValueError("ULog uploads must be between 1 byte and 256 MiB")
                fd, temp_path = tempfile.mkstemp(prefix="dits-ulog-", suffix=".ulg")
                os.close(fd)
                upload_id = uuid.uuid4().hex
                with self.ulog_upload_lock:
                    self.ulog_uploads[upload_id] = {
                        "path": temp_path,
                        "filename": filename,
                        "size": size,
                        "received": 0,
                    }
                return 200, {"ok": True, "upload_id": upload_id}
            if method == "POST" and path == "/api/step4/ulog/upload/chunk":
                upload_id = str(body["upload_id"])
                offset = int(body["offset"])
                chunk = base64.b64decode(str(body["data"]), validate=True)
                with self.ulog_upload_lock:
                    upload = self.ulog_uploads.get(upload_id)
                    if upload is None:
                        raise ValueError("ULog upload session not found")
                    if offset != upload["received"]:
                        raise ValueError("ULog upload chunk is out of sequence")
                    if not chunk or len(chunk) > 256 * 1024 or offset + len(chunk) > upload["size"]:
                        raise ValueError("Invalid ULog upload chunk size")
                    with open(upload["path"], "ab") as stream:
                        stream.write(chunk)
                    upload["received"] += len(chunk)
                    received = upload["received"]
                return 200, {"ok": True, "received": received}
            if method == "POST" and path == "/api/step4/ulog/upload/finish":
                upload_id = str(body["upload_id"])
                with self.ulog_upload_lock:
                    upload = self.ulog_uploads.pop(upload_id, None)
                if upload is None:
                    raise ValueError("ULog upload session not found")
                try:
                    if upload["received"] != upload["size"]:
                        raise ValueError("ULog upload is incomplete")
                    parsed = parse_ulog(upload["path"])
                    parsed["path"] = upload["filename"]
                    return 200, {"ok": True, **parsed}
                finally:
                    Path(upload["path"]).unlink(missing_ok=True)
            if method == "POST" and path == "/api/step4/ulog/upload/abort":
                upload_id = str(body["upload_id"])
                with self.ulog_upload_lock:
                    upload = self.ulog_uploads.pop(upload_id, None)
                if upload is not None:
                    Path(upload["path"]).unlink(missing_ok=True)
                return 200, {"ok": True}
            if method == "POST" and path == "/api/step4/ulog/list":
                roots = {
                    self.digital_twin_root,
                    self.digital_twin_root / "runs",
                    Path.home() / "Downloads",
                }
                files: list[str] = []
                for root in roots:
                    if root.is_dir():
                        files.extend(str(p) for p in root.rglob("*.ulg") if p.is_file())
                files = sorted(set(files))[-100:]
                return 200, {"ok": True, "files": files}
            if method in ("GET", "POST") and path == "/api/step4b/live":
                if "enable_live" in body:
                    with self.engine._lock:
                        self.engine.live_uorb_enabled = bool(body["enable_live"])
                traces = self.engine.px4_uorb_traces()
                return 200, {
                    "ok": True,
                    "active": traces is not None,
                    "live_enabled": bool(self.engine.live_uorb_enabled),
                    "source": traces["source"] if traces is not None else "none",
                    "traces": traces,
                }
            if method == "POST" and path == "/api/step4b/clear":
                with self.engine._lock:
                    self.engine.px4_uorb_history.clear()
                    self.engine._px4_uorb_wall_times.clear()
                    self.engine._px4_uorb_t0_us = None
                return 200, {"ok": True}
            if method == "POST" and path == "/api/step4b/usb/logs":
                res = list_px4_logs(port=str(body.get("port") or ""))
                return 200, res
            if method == "POST" and path == "/api/step4b/usb/download":
                port = str(body.get("port") or "")
                log_id = int(body["log_id"])
                size = int(body["size"])
                dest_dir = (
                    (self.store.root / "px4_logs")
                    if self.store.root is not None
                    else (self.digital_twin_root / "runs" / "px4_logs")
                )
                if not _is_writable_space_free_dir(dest_dir):
                    dest_dir = Path.home() / ".cache" / "dits" / "px4_logs"
                self.usb_log_progress = {
                    "status": "downloading",
                    "log_id": log_id,
                    "received_bytes": 0,
                    "total_bytes": size,
                    "percent": 0.0,
                    "retries": 0,
                }

                def on_progress(rx_b: int, tot_b: int, retries: int) -> None:
                    self.usb_log_progress = {
                        "status": "downloading",
                        "log_id": log_id,
                        "received_bytes": rx_b,
                        "total_bytes": tot_b,
                        "percent": round(100.0 * rx_b / max(tot_b, 1), 1),
                        "retries": retries,
                    }

                try:
                    dl = download_px4_log(port, log_id, size, dest_dir, progress_cb=on_progress)
                    self.usb_log_progress = {
                        "status": "parsing",
                        "log_id": log_id,
                        "received_bytes": dl["size_bytes"],
                        "total_bytes": dl["size_bytes"],
                        "percent": 100.0,
                        "retries": dl["retries"],
                    }
                    t_parse0 = time.monotonic()
                    parsed = parse_ulog(dl["path"])
                    parse_s = round(time.monotonic() - t_parse0, 3)
                    self.usb_log_progress["status"] = "done"
                    return 200, {"ok": True, **parsed, "transfer": {**dl, "parse_s": parse_s}}
                except Exception:
                    self.usb_log_progress["status"] = "error"
                    raise
            if method in ("GET", "POST") and path == "/api/step4b/usb/progress":
                return 200, {"ok": True, **self.usb_log_progress}
            if method == "POST" and path == "/api/step4/replay_pil":
                with self.engine._lock:
                    summary = summarize_pil_timing(
                        list(self.engine.rtt_samples),
                        list(self.engine.compute_samples_us),
                        self.engine.deadline_misses,
                        packets_sent=int(getattr(self.engine.primary_backend, "packets_sent", len(self.engine.rtt_samples))),
                        packet_timeouts=int(getattr(self.engine.primary_backend, "timeouts", 0)),
                        packets_failed=int(getattr(self.engine.primary_backend, "packets_failed", 0)),
                        sim_hz=self.engine.phys_hz,
                        rtf=self.engine.rtf,
                        rss_mb=self.engine._process_rss_mb(),
                    )
                self.store.mark_step(
                    4,
                    passed=bool(summary["within_100hz_budget"]),
                    summary=f"PIL RTT p95={summary['rtt_p95_us']:.1f}us, misses={summary['deadline_misses']}",
                )
                return 200, {"ok": True, "timing": summary}
            if method == "POST" and path == "/api/step4/motor_output_plan":
                plan = plan_motor_outputs(self.engine.model.N_ROTORS)
                for row, scale in zip(plan, self.engine.model.ESC_THROTTLE_SCALE):
                    row["esc_param"] = f"DITS_ESC_SCL{row['rotor']}"
                    row["esc_scale"] = round(float(scale), 4)
                return 200, {"ok": True, "plan": plan}
            if method == "POST" and path == "/api/step7/connect_qgc":
                conn = body.get("connection", "udpin:0.0.0.0:14551")
                if self.mavlink_bridge is not None:
                    self.mavlink_bridge.close()
                self.mavlink_bridge = MavlinkBridge(PyMavlinkTransport(conn), self.safety, n_rotors=self.engine.model.N_ROTORS)
                tandem = TandemSession(self.engine.settings, self.mavlink_bridge, model=self.engine.model, env=self.engine.env)
                self.engine.attach_tandem(tandem)
                return 200, {"ok": True, "connection": conn}
            if method == "POST" and path == "/api/step7/zero_origin":
                if self.engine.tandem_session is not None:
                    self.engine.tandem_session.zero_origin_to_real()
                return 200, {"ok": True}
            if method == "POST" and path == "/api/estop":
                self.safety.trigger_estop(str(body.get("reason", "Operator E-Stop")))
                return 200, {"ok": True, "safety": self.safety.status_dict()}
            if method == "POST" and path == "/api/estop/clear":
                self.safety.clear_estop()
                return 200, {"ok": True, "safety": self.safety.status_dict()}
            return 404, {"ok": False, "error": f"Unknown route {method} {path}"}
        except (ValueError, KeyError, SafetyError, OSError, RuntimeError, binascii.Error) as exc:
            return 400, {"ok": False, "error": str(exc)}


def apply_ws_command(hub: DesktopBackendHub, msg: dict[str, Any]) -> None:
    action = msg.get("action")
    if "axes" in msg:
        axes = msg["axes"]
        if len(axes) == 4:
            hub.engine.set_axes(tuple(float(x) for x in axes))
    elif action == "step_tab":
        next_step = int(msg["step"])
        hub.store.state.current_step = next_step
        if next_step == 2:
            hub.engine.enter_step2(msg.get("mode"), msg.get("mission"))
        else:
            with hub.engine._lock:
                hub.engine.step_mode = next_step
                if next_step == 4:
                    m_mode = msg.get("mode")
                    m_case = msg.get("mission")
                    if m_mode in ("KEYBOARD", "JOYSTICK", "RC", "MISSION"):
                        hub.engine.input_mode = str(m_mode)
                    if m_case in hub.engine.workbench_cases or m_case in hub.engine.cases:
                        hub.engine.case_key = str(m_case)
                    if type(hub.engine.primary_backend) is PythonReferenceController and not hub.engine.sitl_replay_frames:
                        hub.engine.paused = True
    elif action == "mode":
        with hub.engine._lock:
            hub.engine.axes = (0.0, 0.0, 0.0, 0.0)
            hub.engine.sitl_replay_frames = []
            hub.engine.sitl_replay_label = ""
            hub.engine.input_mode = str(msg["mode"])
            m = msg.get("mission")
            if m in hub.engine.workbench_cases or m in hub.engine.cases:
                hub.engine.case_key = str(m)
            hub.engine._init_sim_state()
            hub.engine.armed = (hub.engine.input_mode != "RC")
            hub.engine.paused = (hub.engine.step_mode == 4 and type(hub.engine.primary_backend) is PythonReferenceController)
    elif action == "arm":
        if msg.get("clear_estop"):
            hub.safety.clear_estop()
        if hub.safety.estop_latched:
            raise SafetyError(f"Clear E-Stop before arming ({hub.safety.estop_reason})")
        hub.engine.toggle_arm()
    elif action == "pause":
        with hub.engine._lock:
            hub.engine.paused = not hub.engine.paused
    elif action == "step":
        hub.engine.step_once()
    elif action == "seek":
        hub.engine.seek_replay(float(msg.get("progress", 0.0)))
    elif action == "reset":
        with hub.engine._lock:
            hub.engine._init_sim_state()
    elif action == "tuning":
        hub.engine.apply_runtime_tuning(**{k: v for k, v in msg.items() if k != "action"})
    elif action == "estop":
        hub.safety.trigger_estop("UI Emergency Stop")


async def serve_app(hub: DesktopBackendHub, port: int = 8770, ready_event=None, stop_event=None) -> None:
    hub.engine.start()
    active_ws: set[Any] = set()

    def process_request(connection, request):
        if any(name.lower() == "upgrade" and value.lower() == "websocket" for name, value in request.headers.raw_items()):
            return None
        parsed = urlparse(request.path)
        req_path = parsed.path
        if req_path.startswith("/api/"):
            query = {k: v[-1] for k, v in parse_qs(parsed.query).items() if v}
            status_code, data = hub.handle_rest("GET", req_path, query)
            payload = json.dumps(data, allow_nan=False).encode("utf-8")
            return Response(status_code, "OK" if status_code == 200 else "Bad Request", Headers([("Content-Type", "application/json; charset=utf-8")]), payload)

        rel = "index.html" if req_path in ("/", "/index.html") else req_path.lstrip("/")
        target = (UI_DIR / rel).resolve()
        if not target.is_relative_to(UI_DIR.resolve()) or not target.is_file():
            return Response(HTTPStatus.NOT_FOUND, "Not Found", Headers(), b"Not Found")
        mime = MIME.get(target.suffix, "application/octet-stream")
        return Response(HTTPStatus.OK, "OK", Headers([("Content-Type", mime)]), target.read_bytes())

    async def ws_handler(ws):
        active_ws.add(ws)
        send_lock = asyncio.Lock()

        async def send_json(obj: dict[str, Any]) -> None:
            raw = json.dumps(obj, allow_nan=False)
            async with send_lock:
                await ws.send(raw)

        async def handle_rpc(rpc_id: Any, route: str, body: dict[str, Any]) -> None:
            method = "GET" if route in ("/api/state", "/api/px4/check", "/api/ports") else "POST"
            status_code, data = await asyncio.to_thread(hub.handle_rest, method, route, body)
            await send_json({"rpc_id": rpc_id, "status": status_code, "data": data})

        async def reader():
            async for raw in ws:
                try:
                    msg = json.loads(raw)
                    if "rpc_id" in msg and "route" in msg:
                        asyncio.create_task(handle_rpc(msg["rpc_id"], str(msg["route"]), msg.get("body") or {}))
                    else:
                        apply_ws_command(hub, msg)
                except (ValueError, KeyError, SafetyError) as exc:
                    await send_json({"message": str(exc)})

        task = asyncio.create_task(reader())
        try:
            while not task.done():
                snapshot = hub.engine.snapshot()
                snapshot["suite_progress"] = dict(hub.suite_progress)
                snapshot["usb_log_progress"] = dict(hub.usb_log_progress)
                await send_json(snapshot)
                await asyncio.sleep(1.0 / 60.0)
        except ConnectionClosed:
            pass
        finally:
            active_ws.discard(ws)
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)

    try:
        async with serve(ws_handler, "127.0.0.1", port, process_request=process_request) as srv:
            actual_port = srv.sockets[0].getsockname()[1]
            hub.bound_port = actual_port  # type: ignore[attr-defined]
            if ready_event is not None:
                ready_event.set()
            if stop_event is not None:
                while not stop_event.is_set():
                    await asyncio.sleep(0.05)
                shutdown_msg = json.dumps({"action": "server_shutdown", "message": "Backend server stopped (Ctrl+C)."})
                for ws in list(active_ws):
                    try:
                        await ws.send(shutdown_msg)
                        await ws.close(code=1001, reason="Server stopped")
                    except Exception:
                        pass
            else:
                await asyncio.Future()
    finally:
        hub.engine.stop()
