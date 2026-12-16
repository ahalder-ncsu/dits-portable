"""Custom workbench flight suite and fast offline evaluator."""

from dataclasses import replace
from typing import Any

import numpy as np

from ae352.battery import battery_ocv_polynomial
from ae352.configuration import ControllerSettings
from ae352.interfaces import PythonReferenceController
from ae352.mission_suite import mission_commands
from ae352.simulation import controller_input, step_plant
from ae352.tuning import resolve_runtime_tuning
from ae352.vehicle_spec import AircraftModel, DEFAULT_MODEL, DEFAULT_SPEC, EnvironmentConfig


BENCH_TOLERANCES: dict[str, float] = {
    "pos_m": 0.5,
    "vel_mps": 0.05,
    "att_deg": 1.0,
    "rate_dps": 0.1,
}


WORKBENCH_MISSIONS: list[dict[str, Any]] = [
    {
        "id": "M1",
        "name": "Heave Up 1m -> Down 2m -> Baseline",
        "ticks": 3100,
        "settle_ticks": 50,
        "excursion": ("z", -10.8, -9.2),
        "segments": [
            [0, [0.0, 0.0, -10.0, 0.0, 0.0, 0.0], True],
            [100, [0.0, 0.0, -11.0, 0.0, 0.0, 0.0], True],
            [700, [0.0, 0.0, -9.0, 0.0, 0.0, 0.0], True],
            [1400, [0.0, 0.0, -10.0, 0.0, 0.0, 0.0], True],
        ],
    },
    {
        "id": "M2",
        "name": "Yaw Left 90 deg -> Right 90 deg -> Baseline",
        "ticks": 3400,
        "settle_ticks": 50,
        "excursion": ("yaw_deg", -75.0, 75.0),
        "segments": [
            [0, [0.0, 0.0, -10.0, 0.0, 0.0, 0.0], True],
            [100, [0.0, 0.0, -10.0, 0.0, 0.0, -np.pi / 2.0], True],
            [800, [0.0, 0.0, -10.0, 0.0, 0.0, 0.0], True],
            [1200, [0.0, 0.0, -10.0, 0.0, 0.0, np.pi / 2.0], True],
            [2000, [0.0, 0.0, -10.0, 0.0, 0.0, 0.0], True],
        ],
    },
    {
        "id": "M3",
        "name": "Coupled Heave Up + Yaw Left -> Heave Down + Yaw Right -> Baseline",
        "ticks": 3600,
        "settle_ticks": 50,
        "excursion": ("yaw_deg", -75.0, 75.0),
        "segments": [
            [0, [0.0, 0.0, -10.0, 0.0, 0.0, 0.0], True],
            [100, [0.0, 0.0, -11.0, 0.0, 0.0, -np.pi / 2.0], True],
            [800, [0.0, 0.0, -10.0, 0.0, 0.0, 0.0], True],
            [1200, [0.0, 0.0, -9.0, 0.0, 0.0, np.pi / 2.0], True],
            [2000, [0.0, 0.0, -10.0, 0.0, 0.0, 0.0], True],
        ],
    },
    {
        "id": "M4",
        "name": "Coupled Heave Up + Yaw Right -> Heave Down + Yaw Left -> Baseline",
        "ticks": 3600,
        "settle_ticks": 50,
        "excursion": ("yaw_deg", -75.0, 75.0),
        "segments": [
            [0, [0.0, 0.0, -10.0, 0.0, 0.0, 0.0], True],
            [100, [0.0, 0.0, -11.0, 0.0, 0.0, np.pi / 2.0], True],
            [800, [0.0, 0.0, -10.0, 0.0, 0.0, 0.0], True],
            [1200, [0.0, 0.0, -9.0, 0.0, 0.0, -np.pi / 2.0], True],
            [2000, [0.0, 0.0, -10.0, 0.0, 0.0, 0.0], True],
        ],
    },
    {
        "id": "M5",
        "name": "Forward 10m -> Back 10m -> Baseline",
        "ticks": 5600,
        "settle_ticks": 50,
        "excursion": ("x", 8.0, -8.0),
        "segments": [
            [0, [0.0, 0.0, -10.0, 0.0, 0.0, 0.0], True],
            [100, [10.0, 0.0, -10.0, 0.0, 0.0, 0.0], True],
            [1400, [-10.0, 0.0, -10.0, 0.0, 0.0, 0.0], True],
            [3100, [0.0, 0.0, -10.0, 0.0, 0.0, 0.0], True],
        ],
    },
    {
        "id": "M6",
        "name": "Side Right 10m -> Left 10m -> Baseline",
        "ticks": 5600,
        "settle_ticks": 50,
        "excursion": ("y", -8.0, 8.0),
        "segments": [
            [0, [0.0, 0.0, -10.0, 0.0, 0.0, 0.0], True],
            [100, [0.0, 10.0, -10.0, 0.0, 0.0, 0.0], True],
            [1400, [0.0, -10.0, -10.0, 0.0, 0.0, 0.0], True],
            [3100, [0.0, 0.0, -10.0, 0.0, 0.0, 0.0], True],
        ],
    },
    {
        "id": "M7",
        "name": "Diagonal Fwd+Left -> Back+Right -> Baseline",
        "ticks": 5600,
        "settle_ticks": 50,
        "excursion": ("x", -5.5, 5.5),
        "segments": [
            [0, [0.0, 0.0, -10.0, 0.0, 0.0, 0.0], True],
            [100, [7.0, -7.0, -10.0, 0.0, 0.0, 0.0], True],
            [1400, [-7.0, 7.0, -10.0, 0.0, 0.0, 0.0], True],
            [3100, [0.0, 0.0, -10.0, 0.0, 0.0, 0.0], True],
        ],
    },
    {
        "id": "M8",
        "name": "Diagonal Fwd+Right -> Back+Left -> Baseline",
        "ticks": 5600,
        "settle_ticks": 50,
        "excursion": ("x", -5.5, 5.5),
        "segments": [
            [0, [0.0, 0.0, -10.0, 0.0, 0.0, 0.0], True],
            [100, [7.0, 7.0, -10.0, 0.0, 0.0, 0.0], True],
            [1400, [-7.0, -7.0, -10.0, 0.0, 0.0, 0.0], True],
            [3100, [0.0, 0.0, -10.0, 0.0, 0.0, 0.0], True],
        ],
    },
    {
        "id": "M9",
        "name": "Low-Voltage Autoland Engagement (V > Autoland -> Hover -> Trigger)",
        "ticks": 2200,
        "kind": "autoland_trigger",
        "initial_dod": 0.68,  # was 0.67 before the ESC-scale plant; lower hover load needs a slightly lower start voltage
        "autoland_v": 36.0,
        "segments": [
            [0, [0.0, 0.0, -10.0, 0.0, 0.0, 0.0], True],
        ],
    },
    {
        "id": "M10",
        "name": "Rotor-1 Outage Hover at Maximum Pack Voltage",
        "ticks": 500,
        "kind": "rotor_outage",
        "outage_rotor": 0,
        "outage_tick": 100,
        "initial_pack_voltage": "vmax",
        "autoland_v": 36.0,
        "settle_ticks": 100,
        "segments": [
            [0, [0.0, 0.0, -10.0, 0.0, 0.0, 0.0], True],
        ],
    },
    {
        "id": "M11",
        "name": "White-Noise State Perturbations (5% -> 10% -> 15% Hover Recovery)",
        "ticks": 2800,
        "kind": "noise_perturbation",
        "noise_seed": 35211,
        "settle_ticks": 50,
        "segments": [
            [0, [0.0, 0.0, -10.0, 0.0, 0.0, 0.0], True],
        ],
    },
    {
        "id": "M12",
        "name": "Hover -> Disarm -> Coast -> Rearm -> Hover Stable (+2s)",
        "ticks": 650,
        "kind": "disarm_rearm",
        "settle_ticks": 50,
        "segments": [
            [0, [0.0, 0.0, -10.0, 0.0, 0.0, 0.0], True],
            [100, [0.0, 0.0, -10.0, 0.0, 0.0, 0.0], False],
            [115, [0.0, 0.0, -10.0, 0.0, 0.0, 0.0], True],
        ],
    },
    {
        "id": "M13",
        "name": "Seven-Minute Hover Endurance without Autoland",
        "ticks": 42000,
        "kind": "endurance",
        "initial_altitude_m": 10.0,
        "settle_ticks": 100,
        "autoland_v": 36.0,
        "segments": [
            [0, [0.0, 0.0, -10.0, 0.0, 0.0, 0.0], True],
        ],
    },
    {
        "id": "M14",
        "name": "10 ft Climb, 100 ft Forward and Back, Vertical Descent",
        "ticks": 7000,
        "kind": "mission_completion",
        "initial_altitude_m": 0.0,
        "settle_ticks": 100,
        "max_stick": 1.0,
        "altitude_m": 3.048,
        "distance_m": 30.48,
        "climb_rate_mps": 0.5,
        "descent_rate_mps": 0.75,
        "mission_phases": [
            {"start_tick": 0, "end_tick": 800, "name": "climb"},
            {"start_tick": 800, "end_tick": 3000, "name": "forward"},
            {"start_tick": 3000, "end_tick": 4800, "name": "return"},
            {"start_tick": 4800, "end_tick": 6000, "name": "settle"},
            {"start_tick": 6000, "end_tick": 7000, "name": "descent"},
        ],
    },
]


def _check_command_followed(defn: dict[str, Any], states: np.ndarray) -> bool:
    exc = defn.get("excursion")
    if not exc:
        return True
    axis, low_req, high_req = exc
    if axis == "z":
        vals = states[:, 2]
        return bool(np.min(vals) <= low_req and np.max(vals) >= high_req)
    if axis == "yaw_deg":
        vals = np.degrees(states[:, 5])
        return bool(np.min(vals) <= low_req and np.max(vals) >= high_req)
    idx = {"x": 0, "y": 1}[axis]
    vals = states[:, idx]
    return bool(np.min(vals) <= low_req and np.max(vals) >= high_req)


def workbench_mission_commands(defn: dict[str, Any], model: AircraftModel = DEFAULT_MODEL):
    """Return canonical mission commands, resolving M14 full-stick speed from the model."""
    if defn.get("kind") != "mission_completion":
        return mission_commands(defn)

    max_speed = float(model.PILOT_XY_SPEED) * float(defn.get("max_stick", 1.0))
    altitude = float(defn["altitude_m"])
    distance = float(defn["distance_m"])
    phases = defn["mission_phases"]

    def command(t: float) -> tuple[list[float], bool]:
        tick = int(round(t / model.DT))
        phase = next(
            (item for item in phases if int(item["start_tick"]) <= tick < int(item["end_tick"])),
            None,
        )
        if phase is None:
            return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], True

        elapsed = (tick - int(phase["start_tick"])) * model.DT
        name = phase["name"]
        if name == "climb":
            z = -min(altitude, elapsed * float(defn["climb_rate_mps"]))
            return [0.0, 0.0, z, 0.0, 0.0, 0.0], True
        if name == "forward":
            x = min(distance, elapsed * max_speed)
            vx = max_speed if x < distance else 0.0
            return [x, 0.0, -altitude, vx, 0.0, 0.0], True
        if name == "return":
            x = max(0.0, distance - elapsed * max_speed)
            vx = -max_speed if x > 0.0 else 0.0
            return [x, 0.0, -altitude, vx, 0.0, 0.0], True
        if name == "settle":
            return [0.0, 0.0, -altitude, 0.0, 0.0, 0.0], True
        if name == "descent":
            rate = float(defn["descent_rate_mps"])
            z = -max(0.0, altitude - elapsed * rate)
            return [0.0, 0.0, z, 0.0, 0.0, 0.0], True
        raise ValueError(f"Unknown M14 mission phase: {name}")

    return command


_NOISE_BASE = np.array([1.0, 1.0, 1.0, 0.25, 0.25, 0.3, 1.0, 1.0, 0.5, 0.3, 0.3, 0.3])


def workbench_initial_propulsion(defn: dict[str, Any], model: AircraftModel) -> np.ndarray:
    """Return initial propulsion state with any benchmark battery override applied."""
    p = model.PROP_STATE0.copy()
    if "initial_dod" in defn:
        dod = float(defn["initial_dod"])
        p[-3] = dod
        p[-2] = battery_ocv_polynomial(dod, model=model)
    elif defn.get("initial_pack_voltage") == "vmax":
        dod = _dod_for_pack_voltage(model, float(model.V_PACK_MAX))
        p[-3] = dod
        p[-2] = battery_ocv_polynomial(dod, model=model)
        if abs(p[-2] - model.V_PACK_MAX) > 0.01:
            raise ValueError("Battery OCV curve cannot represent the configured maximum pack voltage")
    elif "initial_pack_voltage_v" in defn:
        dod = _dod_for_pack_voltage(model, float(defn["initial_pack_voltage_v"]))
        p[-3] = dod
        p[-2] = battery_ocv_polynomial(dod, model=model)
    return p


def _dod_for_pack_voltage(model: AircraftModel, pack_voltage: float) -> float:
    grid = np.linspace(0.0, 1.0, 10001)
    voltages = model.BATT_NS * np.polyval(model.OCV_POLY, 1.0 - grid)
    idx = int(np.argmin(np.abs(voltages - float(pack_voltage))))
    lo = max(0, idx - 1)
    hi = min(len(grid) - 1, idx + 1)
    a, b = float(grid[lo]), float(grid[hi])
    fa = battery_ocv_polynomial(a, model=model) - float(pack_voltage)
    fb = battery_ocv_polynomial(b, model=model) - float(pack_voltage)
    if fa * fb <= 0.0:
        # Linear interpolation is deterministic and sufficient for benchmark initial conditions.
        return float(np.clip(a - fa * (b - a) / (fb - fa), 0.0, 1.0))
    return float(grid[idx])


def apply_workbench_tick_effects(
    defn: dict[str, Any],
    tick: int,
    state: np.ndarray,
    throttles: list[float] | np.ndarray,
    rng: np.random.Generator | None = None,
) -> tuple[np.ndarray, list[float]]:
    """Apply M10 rotor outage or M11 white-noise state perturbation when active for this benchmark."""
    kind = defn.get("kind", "step_return")
    s_in = state
    if kind == "noise_perturbation" and rng is not None and 300 <= tick < 1200:
        frac = 0.05 if tick < 600 else (0.10 if tick < 900 else 0.15)
        s_in = state + rng.normal(0.0, frac * _NOISE_BASE)
    thr_out = list(throttles)
    if kind == "rotor_outage" and thr_out and tick >= int(defn.get("outage_tick", 100)):
        thr_out[int(defn.get("outage_rotor", 0))] = 0.0
    return s_in, thr_out


def run_workbench_case(
    defn: dict[str, Any],
    ctrl: Any,
    model: AircraftModel,
    env: EnvironmentConfig | None = None,
    *,
    ref_ctrl: Any | None = None,
    autoland_v: float = 36.0,
    record_traces: bool = False,
) -> dict[str, Any]:
    """Execute one workbench mission and compute tracking, parity, and pass/fail metrics."""
    ctrl.reset()
    if ref_ctrl is not None:
        ref_ctrl.reset()

    cmds = workbench_mission_commands(defn, model)
    s = model.STATE0.copy()
    s[2] = -float(defn.get("initial_altitude_m", 10.0))
    p = workbench_initial_propulsion(defn, model)
    initial_dod = float(p[-3])
    initial_v_batt = float(p[-2])

    ticks = int(defn["ticks"])
    dt = model.DT
    kind = defn.get("kind", "step_return")
    rng = np.random.default_rng(int(defn.get("noise_seed", 35211)))

    states = np.zeros((ticks, 12))
    refs = np.zeros((ticks, 6))
    throttles_arr = np.zeros((ticks, model.N_ROTORS))
    v_batt_arr = np.zeros(ticks)
    autoland_triggered = False
    autoland_engaged = False
    max_thr_delta = 0.0
    max_lag_delta = 0.0

    # For Stage 2A plotting traces
    t_arr: list[float] = []
    pos_x: list[float] = []; pos_y: list[float] = []; pos_z: list[float] = []
    ref_x: list[float] = []; ref_y: list[float] = []; ref_z: list[float] = []
    vx_arr: list[float] = []; vy_arr: list[float] = []; vz_arr: list[float] = []
    rvx_arr: list[float] = []; rvy_arr: list[float] = []
    roll_deg: list[float] = []; pitch_deg: list[float] = []; yaw_deg: list[float] = []
    cmd_roll_deg: list[float] = []; cmd_pitch_deg: list[float] = []; cmd_yaw_deg: list[float] = []
    p_dps: list[float] = []; q_dps: list[float] = []; r_dps: list[float] = []
    thr_mean: list[float] = []; thr_max: list[float] = []; thr_min: list[float] = []
    thr_rotors: list[list[float]] = [[] for _ in range(model.N_ROTORS)]
    rpm_rotors: list[list[float]] = [[] for _ in range(model.N_ROTORS)]
    pos_err_axes: list[list[float]] = [[], [], []]
    pos_err_list: list[float] = []; v_batt_list: list[float] = []; i_batt_list: list[float] = []
    state_pos_sep = 0.0
    state_vel_sep = 0.0
    state_att_sep = 0.0
    state_rate_sep = 0.0

    s_ref = s.copy()
    p_ref = p.copy()

    for k in range(ticks):
        cmd, armed = cmds(k * dt)
        s_in, _ = apply_workbench_tick_effects(defn, k, s, (), rng)
        inp = controller_input(s_in, p, cmd, armed, k, n_rotors=model.N_ROTORS)
        out = ctrl.step(inp)
        if hasattr(out, "a_hat") and ref_ctrl is not None:
            s_ref_in = s_ref + (s_in - s)
            inp_ref = controller_input(s_ref_in, p_ref, cmd, armed, k, n_rotors=model.N_ROTORS)
            out_ref = ref_ctrl.step(inp_ref)
            max_thr_delta = max(max_thr_delta, float(np.max(np.abs(np.subtract(out.throttles, out_ref.throttles)))))
            max_lag_delta = max(max_lag_delta, float(np.max(np.abs(np.subtract(out.a_hat, out_ref.a_hat)))))
            _, thr_ref = apply_workbench_tick_effects(defn, k, s_ref, out_ref.throttles, None)
            pl_ref = step_plant(s_ref, p_ref, thr_ref, inp_ref.armed, dt=dt, model=model, env=env, t=k * dt)
            state_pos_sep = max(state_pos_sep, float(np.linalg.norm(s[:3] - s_ref[:3])))
            state_vel_sep = max(state_vel_sep, float(np.linalg.norm(s[6:9] - s_ref[6:9])))
            state_att_sep = max(state_att_sep, float(np.max(np.abs(np.degrees(s[3:6] - s_ref[3:6])))))
            state_rate_sep = max(state_rate_sep, float(np.max(np.abs(np.degrees(s[9:12] - s_ref[9:12])))))
            s_ref, p_ref = pl_ref.state, pl_ref.propulsion

        _, thr_applied = apply_workbench_tick_effects(defn, k, s, out.throttles, None)

        pl = step_plant(s, p, thr_applied, armed, dt=dt, model=model, env=env, t=k * dt)
        if p[-2] <= float(defn.get("autoland_v", autoland_v)) and inp.armed:
            autoland_triggered = True
        if getattr(ctrl, "_autoland_active", False) or getattr(ref_ctrl, "_autoland_active", False):
            autoland_triggered = True
            autoland_engaged = True

        states[k] = s
        refs[k] = cmd
        throttles_arr[k] = thr_applied
        v_batt_arr[k] = float(pl.propulsion[-2])

        if record_traces and k % 2 == 0:
            t_arr.append(round(k * dt, 3))
            pos_x.append(float(s[0])); pos_y.append(float(s[1])); pos_z.append(float(-s[2]))
            ref_x.append(float(cmd[0])); ref_y.append(float(cmd[1])); ref_z.append(float(-cmd[2]))
            vx_arr.append(float(s[6])); vy_arr.append(float(s[7])); vz_arr.append(float(s[8]))
            rvx_arr.append(float(cmd[3])); rvy_arr.append(float(cmd[4]))
            roll_deg.append(float(np.degrees(s[3])))
            pitch_deg.append(float(np.degrees(s[4])))
            yaw_deg.append(float(np.degrees(s[5])))
            cmd_roll_deg.append(float(np.degrees(out.roll_cmd_rad)))
            cmd_pitch_deg.append(float(np.degrees(out.pitch_cmd_rad)))
            cmd_yaw_deg.append(float(np.degrees(cmd[5])))
            p_dps.append(float(np.degrees(s[9])))
            q_dps.append(float(np.degrees(s[10])))
            r_dps.append(float(np.degrees(s[11])))
            th = np.asarray(thr_applied, dtype=float)
            thr_mean.append(float(np.mean(th)))
            thr_max.append(float(np.max(th)))
            thr_min.append(float(np.min(th)))
            for rotor in range(model.N_ROTORS):
                thr_rotors[rotor].append(float(th[rotor]))
                rpm_rotors[rotor].append(float(pl.rpm[rotor]))
            pos_err = s[:3] - np.asarray(cmd[:3], dtype=float)
            for axis in range(3):
                pos_err_axes[axis].append(float(pos_err[axis]))
            pos_err_list.append(float(np.linalg.norm(pos_err)))
            v_batt_list.append(float(pl.propulsion[-2]))
            i_batt_list.append(float(pl.current_a))

        s, p = pl.state, pl.propulsion

    sl = slice(-int(defn.get("settle_ticks", 50)), None)
    pe = float(np.max(np.abs(states[sl, :3] - refs[sl, :3])))
    vel_ref = np.column_stack([refs[sl, 3], refs[sl, 4], np.zeros(len(states[sl]))])
    ve = float(np.max(np.abs(states[sl, 6:9] - vel_ref)))
    ye = np.degrees((states[sl, 5] - refs[sl, 5] + np.pi) % (2.0 * np.pi) - np.pi)
    ae = float(max(np.max(np.abs(np.degrees(states[sl, 3:5]))), np.max(np.abs(ye))))
    re = float(np.max(np.abs(np.degrees(states[sl, 9:12]))))

    all_finite = bool(np.all(np.isfinite(states)) and np.all(np.isfinite(throttles_arr)))
    within_tol = (
        pe <= BENCH_TOLERANCES["pos_m"]
        and ve <= BENCH_TOLERANCES["vel_mps"]
        and ae <= BENCH_TOLERANCES["att_deg"]
        and re <= BENCH_TOLERANCES["rate_dps"]
    )
    followed = _check_command_followed(defn, states)
    if kind == "mission_completion":
        followed = bool(
            np.max(-states[:, 2]) >= 2.75
            and np.max(states[:, 0]) >= 30.48 * 0.85
            and abs(float(states[-1, 0])) <= 0.5
            and abs(float(states[-1, 2])) <= 0.5
            and np.max(np.abs(np.degrees(states[:, 5]))) <= 1.0
        )
    parity_ok = True if ref_ctrl is None else (max_thr_delta <= 1e-10 and max_lag_delta <= 1e-10)
    failure_reasons: list[str] = []
    healthy_max_thr = float(np.max(throttles_arr))

    if kind == "autoland_trigger":
        passed = bool(all_finite and v_batt_arr[0] > float(defn.get("autoland_v", autoland_v)) and autoland_triggered and parity_ok)
        if not all_finite:
            failure_reasons.append("non-finite states or throttles")
        if v_batt_arr[0] <= float(defn.get("autoland_v", autoland_v)):
            failure_reasons.append("initial battery voltage is not above autoland threshold")
        if not autoland_triggered:
            failure_reasons.append("autoland cutoff was not triggered")
        if not parity_ok:
            failure_reasons.append("controller state/throttle parity exceeded tolerance")
    elif kind == "rotor_outage":
        outage_r = int(defn.get("outage_rotor", 0))
        healthy_max_thr = float(np.max(np.delete(throttles_arr, outage_r, axis=1)))
        passed = bool(all_finite and healthy_max_thr < 1.0 and within_tol and parity_ok)
        if not all_finite:
            failure_reasons.append("non-finite states or throttles")
        if healthy_max_thr >= 1.0:
            failure_reasons.append(f"healthy rotor throttle saturated (max={healthy_max_thr:.3f})")
        if not within_tol:
            failure_reasons.append("settling position/velocity/attitude/rate tolerance exceeded")
        if not parity_ok:
            failure_reasons.append("controller state/throttle parity exceeded tolerance")
    elif kind == "endurance":
        duration_s = ticks * dt
        passed = bool(all_finite and duration_s >= 420.0 and not autoland_engaged and within_tol and parity_ok)
        if not all_finite:
            failure_reasons.append("non-finite states or throttles")
        if duration_s < 420.0:
            failure_reasons.append("hover duration was shorter than 420 seconds")
        if autoland_engaged:
            failure_reasons.append("autoland engaged during endurance run")
        if not within_tol:
            failure_reasons.append("hover stability tolerance exceeded")
        if not parity_ok:
            failure_reasons.append("controller state/throttle parity exceeded tolerance")
    elif kind == "mission_completion":
        passed = bool(all_finite and followed and not autoland_engaged and within_tol and parity_ok)
        if not all_finite:
            failure_reasons.append("non-finite states or throttles")
        if not followed:
            failure_reasons.append("climb/forward/return/descent mission sequence was not completed")
        if autoland_engaged:
            failure_reasons.append("autoland engaged during mission")
        if not within_tol:
            failure_reasons.append("final position/velocity/attitude/rate tolerance exceeded")
        if not parity_ok:
            failure_reasons.append("controller state/throttle parity exceeded tolerance")
    else:
        passed = bool(all_finite and followed and within_tol and parity_ok)
        if not all_finite:
            failure_reasons.append("non-finite states or throttles")
        if not followed:
            failure_reasons.append("command excursion/sequence was not followed")
        if not within_tol:
            failure_reasons.append("settling position/velocity/attitude/rate tolerance exceeded")
        if not parity_ok:
            failure_reasons.append("controller state/throttle parity exceeded tolerance")

    out_doc: dict[str, Any] = {
        "case": defn["id"],
        "name": defn["name"],
        "ticks": ticks,
        "duration_s": float(ticks * dt),
        "initial_dod": initial_dod,
        "initial_v_batt_v": initial_v_batt,
        "final_dod": float(p[-3]),
        "capacity_spent_ah": float(max(0.0, float(p[-3]) - initial_dod) * model.BATT_CAP),
        "capacity_spent_pct": float(max(0.0, float(p[-3]) - initial_dod) * 100.0),
        "max_pos_err_m": pe,
        "max_vel_err_mps": ve,
        "max_att_err_deg": ae,
        "max_rate_err_dps": re,
        "max_throttle_delta": max_thr_delta,
        "max_lag_delta": max_lag_delta,
        "max_state_pos_delta_m": state_pos_sep,
        "max_state_vel_delta_mps": state_vel_sep,
        "max_state_att_delta_deg": state_att_sep,
        "max_state_rate_delta_dps": state_rate_sep,
        "max_thr": float(np.max(throttles_arr)),
        "healthy_max_thr": float(healthy_max_thr),
        "min_v_batt": float(np.min(v_batt_arr)),
        "v_batt_start": float(v_batt_arr[0]),
        "autoland_triggered": autoland_triggered,
        "autoland_engaged": autoland_engaged,
        "command_followed": followed,
        "within_tolerances": within_tol,
        "failure_reasons": failure_reasons,
        "passed": passed,
    }
    if record_traces:
        out_doc["traces"] = {
            "t": t_arr,
            "pos": {"x": pos_x, "y": pos_y, "z": pos_z, "rx": ref_x, "ry": ref_y, "rz": ref_z},
            "vel": {"vx": vx_arr, "vy": vy_arr, "vz": vz_arr, "rvx": rvx_arr, "rvy": rvy_arr},
            "att": {"r": roll_deg, "p": pitch_deg, "y": yaw_deg, "cr": cmd_roll_deg, "cp": cmd_pitch_deg, "cy": cmd_yaw_deg},
            "rates": {"p": p_dps, "q": q_dps, "r": r_dps},
            "throttles": {"mean": thr_mean, "max": thr_max, "min": thr_min, "rotors": thr_rotors},
            "rpm": {"rotors": rpm_rotors},
            "power_err": {
                "pos_err": pos_err_list, "pos_err_x": pos_err_axes[0],
                "pos_err_y": pos_err_axes[1], "pos_err_z": pos_err_axes[2],
                "v_batt": v_batt_list, "i_batt": i_batt_list,
            },
            "metrics": {
                "max_pos_err_m": float(max(pos_err_list)) if pos_err_list else 0.0,
                "final_pos_err_m": float(pos_err_list[-1]) if pos_err_list else 0.0,
                "settle_pos_err_m": pe,
                "settle_vel_err_mps": ve,
                "settle_att_err_deg": ae,
                "settle_rate_err_dps": re,
                "max_tilt_deg": float(max(max(abs(v) for v in roll_deg), max(abs(v) for v in pitch_deg))) if roll_deg else 0.0,
                "max_thr": float(max(thr_max)) if thr_max else 0.0,
                "min_v_batt": float(min(v_batt_list)) if v_batt_list else 0.0,
                "capacity_spent_ah": out_doc["capacity_spent_ah"],
                "capacity_spent_pct": out_doc["capacity_spent_pct"],
                "autoland_triggered": autoland_triggered,
                "passed": passed,
            },
            "tolerances": dict(BENCH_TOLERANCES),
        }
    return out_doc


def workbench_mission_cases() -> dict[str, dict[str, Any]]:
    """Return keyed dictionary of workbench flight and fault-tolerance benchmarks."""
    return {m["id"]: m for m in WORKBENCH_MISSIONS}


def apply_model_tuning(
    base_settings: ControllerSettings,
    model: AircraftModel,
    *,
    alphas: list[float] | tuple[float, ...] = (0.5, 0.5, 0.5, 0.5),
    xy_max: float = 3.0,
    climb_max: float = 1.409521484375,
    yaw_max_deg: float = 31.8017578125,
    tilt_max_deg: float = 25.0,
    autoland_v: float = 36.0,
) -> tuple[ControllerSettings, float, float, dict[str, Any]]:
    """Apply 8 tuning knobs cleanly to both default 8-rotor and custom multirotor models."""
    if model.N_ROTORS == 8 and model.spec == DEFAULT_SPEC:
        return resolve_runtime_tuning(
            base_settings,
            alphas=list(alphas),
            xy_max=float(xy_max),
            climb_max=float(climb_max),
            yaw_max_rad=float(np.radians(yaw_max_deg)),
            tilt_max_rad=float(np.radians(tilt_max_deg)),
            autoland_v=float(autoland_v),
        )
    # General airframes scale gains smoothly around optimized baseline K_* via alpha in [0, 1].
    a = [float(np.clip(v, 0.0, 1.0)) for v in alphas]
    scale = [0.55 + 0.90 * v for v in a]  # alpha=0 -> 0.55x, alpha=0.5 -> 1.00x, alpha=1.0 -> 1.45x
    def scaled(k, s):
        return (k[0] * s, k[1] * float(np.sqrt(s)), k[2])
    tuned = replace(
        base_settings,
        YAW_RATE_MAX=float(np.radians(np.clip(yaw_max_deg, 5.0, 60.0))),
        PILOT_CLIMB_SPEED=float(np.clip(climb_max, 0.1, 4.0)),
        K_ROLL=scaled(base_settings.K_ROLL, scale[0]),
        K_PITCH=scaled(base_settings.K_PITCH, scale[1]),
        K_YAW=scaled(base_settings.K_YAW, scale[2]),
        K_ALT=scaled(base_settings.K_ALT, scale[3]),
    )
    tilt_rad = float(np.radians(np.clip(tilt_max_deg, 5.0, 35.0)))
    return tuned, float(xy_max), tilt_rad, {
        "alphas": a,
        "xy_max": float(xy_max),
        "climb_max": tuned.PILOT_CLIMB_SPEED,
        "yaw_max_deg": float(np.degrees(tuned.YAW_RATE_MAX)),
        "tilt_max_deg": float(np.degrees(tilt_rad)),
    }


def evaluate_offline_mission(
    base_settings: ControllerSettings,
    model: AircraftModel,
    env: EnvironmentConfig | None,
    mission_id: str,
    tuning: dict[str, Any],
) -> dict[str, Any]:
    """Run deterministic closed-loop mission and return 6 time-series groups for Screen 2A."""
    missions = workbench_mission_cases()
    defn = missions.get(mission_id) or WORKBENCH_MISSIONS[0]
    tuned, _, tilt_rad, summary = apply_model_tuning(
        base_settings,
        model,
        alphas=tuning.get("alphas", [0.5, 0.5, 0.5, 0.5]),
        xy_max=float(tuning.get("xy_max", 3.0)),
        climb_max=float(tuning.get("climb_max", base_settings.PILOT_CLIMB_SPEED)),
        yaw_max_deg=float(tuning.get("yaw_max_deg", np.degrees(base_settings.YAW_RATE_MAX))),
        tilt_max_deg=float(tuning.get("tilt_max_deg", 25.0)),
        autoland_v=float(tuning.get("autoland_v", 36.0)),
    )
    # Build tuned AircraftModel clone carrying custom TILT_MAX so PythonReferenceController honors tilt slider!
    ctrl_model = model
    if abs(tilt_rad - model.TILT_MAX) > 1e-6:
        from dataclasses import replace
        ctrl_model = replace(model, TILT_MAX=tilt_rad)

    ctrl = PythonReferenceController(tuned, autoland_v=float(tuning.get("autoland_v", 36.0)), model=ctrl_model)
    out = run_workbench_case(defn, ctrl, ctrl_model, env, autoland_v=float(tuning.get("autoland_v", 36.0)), record_traces=True)
    return {
        "mission_id": defn["id"],
        "mission_name": defn["name"],
        "tuning_summary": summary,
        **out["traces"],
    }


def run_offline_benchmark_gate(
    base_settings: ControllerSettings,
    model: AircraftModel,
    env: EnvironmentConfig | None,
    tuning: dict[str, Any],
    *,
    progress_cb: Any | None = None,
) -> dict[str, Any]:
    """Run all workbench missions with the maximum-voltage M10 result and voltage diagnostics."""
    tuned, _, tilt_rad, summary = apply_model_tuning(
        base_settings,
        model,
        alphas=tuning.get("alphas", [0.5, 0.5, 0.5, 0.5]),
        xy_max=float(tuning.get("xy_max", 3.0)),
        climb_max=float(tuning.get("climb_max", base_settings.PILOT_CLIMB_SPEED)),
        yaw_max_deg=float(tuning.get("yaw_max_deg", np.degrees(base_settings.YAW_RATE_MAX))),
        tilt_max_deg=float(tuning.get("tilt_max_deg", 25.0)),
        autoland_v=float(tuning.get("autoland_v", 36.0)),
    )
    ctrl_model = model
    if abs(tilt_rad - model.TILT_MAX) > 1e-6:
        from dataclasses import replace
        ctrl_model = replace(model, TILT_MAX=tilt_rad)

    ctrl = PythonReferenceController(tuned, autoland_v=float(tuning.get("autoland_v", 36.0)), model=ctrl_model)
    rows: list[dict[str, Any]] = []
    m10_variants: list[dict[str, Any]] = []

    for index, base_defn in enumerate(WORKBENCH_MISSIONS):
        defn = dict(base_defn)
        if progress_cb is not None:
            progress_cb(index + 1, len(WORKBENCH_MISSIONS), defn["id"], "running")

        if defn["id"] == "M10":
            nominal_voltage = float(model.BATT_NS * 3.6)
            max_voltage = float(model.V_PACK_MAX)
            variants = (
                ("vmax", "Maximum pack voltage", max_voltage),
                ("nominal", "Nominal 3.6 V/cell", nominal_voltage),
                ("current", "Existing 38.4 V case", 38.4),
            )
            vmax_row: dict[str, Any] | None = None
            for variant_id, variant_name, pack_voltage in variants:
                variant_defn = dict(defn)
                variant_defn["initial_dod"] = _dod_for_pack_voltage(model, pack_voltage)
                variant_defn["variant_id"] = variant_id
                result = run_workbench_case(
                    variant_defn,
                    ctrl,
                    ctrl_model,
                    env,
                    autoland_v=float(defn.get("autoland_v", tuning.get("autoland_v", 36.0))),
                    record_traces=False,
                )
                variant_doc = {
                    "variant": variant_id,
                    "name": variant_name,
                    "pack_voltage_v": pack_voltage,
                    "initial_dod": variant_defn["initial_dod"],
                    "initial_v_batt_v": result["initial_v_batt_v"],
                    "passed": bool(result["passed"]),
                    "max_thr": result["max_thr"],
                    "healthy_max_thr": result["healthy_max_thr"],
                    "max_pos_err_m": result["max_pos_err_m"],
                    "max_vel_err_mps": result["max_vel_err_mps"],
                    "max_att_err_deg": result["max_att_err_deg"],
                    "max_rate_err_dps": result["max_rate_err_dps"],
                    "failure_reasons": result["failure_reasons"],
                    "capacity_spent_ah": result["capacity_spent_ah"],
                    "capacity_spent_pct": result["capacity_spent_pct"],
                }
                m10_variants.append(variant_doc)
                if variant_id == "vmax":
                    vmax_row = result
                    vmax_row["case"] = "M10"
                    vmax_row["name"] = defn["name"]
            if vmax_row is not None:
                vmax_row["m10_variants"] = m10_variants
                rows.append(vmax_row)
        else:
            result = run_workbench_case(
                defn,
                ctrl,
                ctrl_model,
                env,
                autoland_v=float(defn.get("autoland_v", tuning.get("autoland_v", 36.0))),
            )
            rows.append(result)

        if progress_cb is not None:
            progress_cb(index + 1, len(WORKBENCH_MISSIONS), defn["id"], "passed" if rows[-1]["passed"] else "failed")

    cases_passed = sum(bool(row["passed"]) for row in rows)
    return {
        "passed": bool(cases_passed == len(rows)),
        "cases_total": len(rows),
        "cases_passed": cases_passed,
        "tolerances": dict(BENCH_TOLERANCES),
        "rows": rows,
        "m10_variants": m10_variants,
        "tuning_summary": summary,
    }
