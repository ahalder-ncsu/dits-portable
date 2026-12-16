"""Screen 3 fast C++ / PX4 SITL parity verification gate."""

from pathlib import Path
from typing import Any

import numpy as np

from ae352.configuration import ControllerSettings, load_configuration
from ae352.interfaces import ControllerInput, PythonReferenceController
from ae352.interfaces.native import NativeController, NativeControllerLibrary, default_library
from ae352.mission_suite import CONFIG_VERSION, initial_conditions, mission_cases, mission_commands
from ae352.simulation import controller_input, step_plant
from ae352.vehicle_spec import DEFAULT_MODEL
from .workbench_missions import (
    BENCH_TOLERANCES,
    WORKBENCH_MISSIONS,
    apply_workbench_tick_effects,
    run_workbench_case,
    workbench_initial_propulsion,
    workbench_mission_commands,
)


def _auto_build_native_library(root: Path) -> Path | None:
    """Build libae352_native from bundled cpp_native sources if not yet compiled."""
    import os
    import shutil
    import subprocess
    import sys

    src_dir = root / "cpp_native"
    ctrl_dir = root / "dits"
    if not (src_dir / "native.cpp").is_file() or not (ctrl_dir / "controller.hpp").is_file():
        return None

    target_dir = root / "runs" / "cpp-controller" / "build"
    try:
        target_dir.mkdir(parents=True, exist_ok=True)
        probe = target_dir / ".write_test"
        probe.write_text("ok", encoding="utf-8")
        probe.unlink(missing_ok=True)
    except OSError:
        target_dir = Path.home() / ".cache" / "dits" / "cpp-controller" / "build"
        target_dir.mkdir(parents=True, exist_ok=True)

    lib_file = default_library(target_dir)
    if lib_file.is_file():
        return lib_file

    cmake = shutil.which("cmake")
    if cmake and (src_dir / "CMakeLists.txt").is_file():
        cfg = subprocess.run(
            [cmake, "-S", str(src_dir), "-B", str(target_dir), "-DCMAKE_BUILD_TYPE=Release", f"-DDITS_CTRL_DIR={ctrl_dir}"],
            capture_output=True, text=True, check=False,
        )
        if cfg.returncode == 0:
            bld = subprocess.run([cmake, "--build", str(target_dir), "--config", "Release"], capture_output=True, text=True, check=False)
            if bld.returncode == 0:
                if lib_file.is_file():
                    return lib_file
                if sys.platform == "win32":
                    for alt in (target_dir / "ae352_native.dll", target_dir / "libae352_native.dll"):
                        if alt.is_file():
                            lib_file.parent.mkdir(parents=True, exist_ok=True)
                            shutil.copy2(alt, lib_file)
                            return lib_file

    if sys.platform != "win32":
        cxx = next((shutil.which(c) for c in ("g++", "clang++", "c++") if shutil.which(c)), None)
        if cxx:
            res = subprocess.run(
                [
                    cxx, "-shared", "-fPIC", "-std=c++17", "-O2", "-fno-fast-math", "-ffp-contract=off",
                    f"-I{ctrl_dir}", str(src_dir / "native.cpp"), "-o", str(lib_file),
                ],
                capture_output=True, text=True, check=False,
            )
            if res.returncode == 0 and lib_file.is_file():
                return lib_file
    return None


def _resolve_cpp_library(config_path: Path, library_dir: Path | None, config_version: str) -> tuple[NativeControllerLibrary, Path]:
    root = config_path.resolve().parent
    if library_dir is not None:
        lib_file = default_library(library_dir) if library_dir.is_dir() else library_dir
        return NativeControllerLibrary(lib_file, config_version, "double"), lib_file

    candidates = [
        root / "runs/cpp-controller/build",
        root / "cpp/build",
        root / "cpp_native/build",
        Path.home() / ".cache/dits/cpp-controller/build",
    ]
    for cand in candidates:
        lib_file = default_library(cand)
        if lib_file.is_file():
            return NativeControllerLibrary(lib_file, config_version, "double"), lib_file

    built = _auto_build_native_library(root)
    if built is not None and built.is_file():
        return NativeControllerLibrary(built, config_version, "double"), built

    fallback = default_library(root / "runs/cpp-controller/build")
    return NativeControllerLibrary(fallback, config_version, "double"), fallback


def generate_sitl_replay(
    case_key: str,
    missions_path: Path,
    config_path: Path,
    library_dir: Path | None = None,
    *,
    settings: ControllerSettings | None = None,
    model: Any | None = None,
    config_version: str = CONFIG_VERSION,
) -> dict[str, Any]:
    """Execute a pinned or workbench mission in dual-plant Python (Ghost) vs C++ (Solid) for 3D replay."""
    active_settings = load_configuration(config_path) if settings is None else settings
    active_model = DEFAULT_MODEL if model is None else model
    library, _ = _resolve_cpp_library(config_path, library_dir, config_version)

    wb = next((m for m in WORKBENCH_MISSIONS if m["id"] == case_key), None)
    if wb is not None:
        load_model_profile(library, active_settings, active_model, config_version)
        defn = wb
        py_ctrl = PythonReferenceController(active_settings, autoland_v=0.0, model=active_model)
        cpp_ctrl = NativeController(library, n_rotors=active_model.N_ROTORS)
        py_ctrl.reset()
        cpp_ctrl.reset()
        cmds = workbench_mission_commands(defn, active_model)
        first_cmd, _ = cmds(0.0)
        s_py = active_model.STATE0.copy()
        s_py[:3] = first_cmd[:3]
        s_py[2] = -float(defn.get("initial_altitude_m", abs(first_cmd[2])))
        s_py[5] = first_cmd[5]
        s_cpp = s_py.copy()
        p_py = workbench_initial_propulsion(defn, active_model)
        p_cpp = p_py.copy()
        rng = np.random.default_rng(int(defn.get("noise_seed", 35211)))
        bias = 0.0
        label = f"{wb['id']} · {wb['name']}"
        plant_model = active_model
    else:
        clear_prof = getattr(library.library, "ae352_clear_runtime_profile", None)
        if clear_prof is not None:
            clear_prof.argtypes, clear_prof.restype = [], None
            clear_prof()
        py_ctrl = PythonReferenceController(active_settings)
        cpp_ctrl = NativeController(library)
        py_ctrl.reset()
        cpp_ctrl.reset()
        found = next((x for x in mission_cases(missions_path) if f"{x[0]['id']}/{x[1]['id']}" == case_key), None)
        if found is None:
            found = next(iter(mission_cases(missions_path)))
        defn, var, z0 = found
        s_py, p_py, bias = initial_conditions(defn, var, z0)
        s_cpp, p_cpp = s_py.copy(), p_py.copy()
        rng = None
        cmds = mission_commands(defn)
        label = f"{defn['id']}/{var['id']} · {defn['name']}"
        plant_model = None

    frames: list[dict[str, Any]] = []
    max_pos_sep = 0.0
    max_vel_sep = 0.0
    max_thr_d = 0.0
    max_att_sep = 0.0
    max_rate_sep = 0.0
    for tick in range(int(defn["ticks"])):
        cmd, armed_cmd = cmds(tick * 0.01)
        s_py_in, _ = apply_workbench_tick_effects(defn, tick, s_py, (), rng)
        s_cpp_in = (s_cpp + (s_py_in - s_py)) if s_py_in is not s_py else s_cpp
        n_rot = plant_model.N_ROTORS if plant_model is not None else 8
        inp_py = controller_input(s_py_in, p_py, cmd, armed_cmd, tick, bias, n_rotors=n_rot)
        inp_cpp = controller_input(s_cpp_in, p_cpp, cmd, armed_cmd, tick, bias, n_rotors=n_rot)
        out_py = py_ctrl.step(inp_py)
        out_cpp = cpp_ctrl.step(inp_cpp)

        pos_sep = float(np.linalg.norm(s_cpp[:3] - s_py[:3]))
        vel_sep = float(np.linalg.norm(s_cpp[6:9] - s_py[6:9]))
        att_sep = float(np.max(np.abs(np.degrees(s_cpp[3:6] - s_py[3:6]))))
        rate_sep = float(np.max(np.abs(np.degrees(s_cpp[9:12] - s_py[9:12]))))
        thr_d = float(np.max(np.abs(np.subtract(out_py.throttles, out_cpp.throttles))))
        max_pos_sep = max(max_pos_sep, pos_sep)
        max_vel_sep = max(max_vel_sep, vel_sep)
        max_att_sep = max(max_att_sep, att_sep)
        max_rate_sep = max(max_rate_sep, rate_sep)
        max_thr_d = max(max_thr_d, thr_d)

        _, thr_py = apply_workbench_tick_effects(defn, tick, s_py, out_py.throttles, None)
        _, thr_cpp = apply_workbench_tick_effects(defn, tick, s_cpp, out_cpp.throttles, None)
        if plant_model is not None:
            pl_py = step_plant(s_py, p_py, thr_py, inp_py.armed, model=plant_model)
            pl_cpp = step_plant(s_cpp, p_cpp, thr_cpp, inp_cpp.armed, model=plant_model)
        else:
            pl_py = step_plant(s_py, p_py, thr_py, inp_py.armed)
            pl_cpp = step_plant(s_cpp, p_cpp, thr_cpp, inp_cpp.armed)
        s_py, p_py = pl_py.state, pl_py.propulsion
        s_cpp, p_cpp = pl_cpp.state, pl_cpp.propulsion

        if tick % 2 == 0:
            frames.append({
                "tick": tick,
                "t": round(tick * 0.01, 3),
                "armed": bool(inp_cpp.armed),
                "solid_state": s_cpp.tolist(),
                "ghost_state": s_py.tolist(),
                "solid_rpm": pl_cpp.rpm.tolist(),
                "ghost_rpm": pl_py.rpm.tolist(),
                "solid_thr": list(out_cpp.throttles),
                "ghost_thr": list(out_py.throttles),
                "cmd": list(cmd),
                "v_batt": float(p_cpp[-2]),
                "i_batt": float(pl_cpp.current_a),
                "dod": float(p_cpp[-3]),
                "pos_sep": pos_sep,
                "vel_sep": vel_sep,
                "att_sep_deg": att_sep,
                "rate_sep_dps": rate_sep,
                "thr_delta": thr_d,
            })

    return {
        "case": case_key,
        "label": label,
        "ticks": int(defn["ticks"]),
        "max_pos_sep": max_pos_sep,
        "max_vel_sep": max_vel_sep,
        "max_att_sep_deg": max_att_sep,
        "max_rate_sep_dps": max_rate_sep,
        "max_thr_delta": max_thr_d,
        "passed": max_thr_d <= 1e-10 and max_pos_sep <= 1e-10,
        "frames": frames,
    }


def load_model_profile(library: NativeControllerLibrary, settings: ControllerSettings, model: Any, config_version: str) -> bool:
    """Load the active model's mixer constants into the native controller (Option-B runtime profile)."""
    import ctypes

    from ..hardware.runtime_profile import encode_runtime_profile

    loader = getattr(library.library, "ae352_load_runtime_profile", None)
    if loader is None:
        return False
    loader.argtypes, loader.restype = [ctypes.c_char_p, ctypes.c_size_t], ctypes.c_int
    blob = encode_runtime_profile(settings, model, config_version=config_version)
    return loader(blob, len(blob)) == 1


def run_host_cpp_parity_gate(
    missions_path: Path,
    config_path: Path,
    library_dir: Path | None = None,
    *,
    settings: ControllerSettings | None = None,
    model: Any | None = None,
    config_version: str = CONFIG_VERSION,
    progress_cb: Any | None = None,
) -> dict[str, Any]:
    """Run headless Python-vs-C++ parity and command-following across workbench missions."""
    active_settings = load_configuration(config_path) if settings is None else settings
    active_model = DEFAULT_MODEL if model is None else model
    library, lib_file = _resolve_cpp_library(config_path, library_dir, config_version)

    # Host NativeController wraps stateless controller.hpp (autoland FSM lives in PX4 / Stage 4 session).
    py_ctrl = PythonReferenceController(active_settings, autoland_v=0.0, model=active_model)
    # The compiled constants describe the pinned baseline plant; the active model needs its own profile.
    load_model_profile(library, active_settings, active_model, config_version)
    cpp_ctrl = NativeController(library, n_rotors=active_model.N_ROTORS)
    rows: list[dict[str, Any]] = []
    all_ok = True

    for index, defn in enumerate(WORKBENCH_MISSIONS):
        if progress_cb is not None:
            progress_cb(index + 1, len(WORKBENCH_MISSIONS), defn["id"], "running")
        res = run_workbench_case(
            defn,
            cpp_ctrl,
            active_model,
            ref_ctrl=py_ctrl,
            autoland_v=float(defn.get("autoland_v", 36.0)),
        )
        all_ok = all_ok and bool(res["passed"])
        rows.append(res)
        if progress_cb is not None:
            progress_cb(index + 1, len(WORKBENCH_MISSIONS), defn["id"], "passed" if res["passed"] else "failed")

    return {
        "passed": all_ok,
        "cases_total": len(rows),
        "cases_passed": sum(1 for r in rows if r["passed"]),
        "tolerances": dict(BENCH_TOLERANCES),
        "max_pos_err_m": float(max((r["max_pos_err_m"] for r in rows), default=0.0)),
        "max_vel_err_mps": float(max((r["max_vel_err_mps"] for r in rows), default=0.0)),
        "max_att_err_deg": float(max((r["max_att_err_deg"] for r in rows), default=0.0)),
        "max_rate_err_dps": float(max((r["max_rate_err_dps"] for r in rows), default=0.0)),
        "library": str(lib_file),
        "rows": rows,
    }
