"""Modular single-block inspection helpers mirroring original Jupyter notebook stages."""

from dataclasses import replace
from typing import Any

import numpy as np

from ae352.allocation import _allocate
from ae352.battery import battery_ocv_polynomial
from ae352.motor_esc import motor_esc_model
from ae352.rotor import bemt_coefficients, propeller_loads
from ae352.vehicle_spec import AircraftModel, VehicleSpec, build_aircraft_model


def analyze_bemt_polars(spec: VehicleSpec) -> dict[str, Any]:
    """Compute hover & advance-ratio rotor Ct/Cp curves for inspection."""
    model = build_aircraft_model(spec)
    mu_grid = np.linspace(0.0, model.MU_MAX, 40)
    ct_curve, cp_curve = bemt_coefficients(mu_grid**2, np.zeros_like(mu_grid), model=model)
    return {
        "mu": mu_grid.tolist(),
        "ct": ct_curve.tolist(),
        "cp": cp_curve.tolist(),
        "ct_hover": [float(v) for v in np.atleast_1d(model.CT_HOVER)],
        "cp_hover": [float(v) for v in np.atleast_1d(model.CP_HOVER)],
    }


def analyze_motor_esc_sweep(spec: VehicleSpec) -> dict[str, Any]:
    """Evaluate steady-state motor RPM, thrust, torque, and pack current across throttle [0..1]."""
    model = build_aircraft_model(spec)
    thr_grid = np.linspace(0.0, 1.0, 41)
    rpm_rows, thrust_rows, torque_rows, current_rows = [], [], [], []
    ct0, cp0 = bemt_coefficients(np.zeros(model.N_ROTORS), np.zeros(model.N_ROTORS), model=model)
    for thr in thr_grid:
        w = np.broadcast_to(model.OMEGA_HOVER, model.N_ROTORS).copy()
        duties = np.full(model.N_ROTORS, float(thr))
        for _ in range(80):
            _, q_load = propeller_loads(ct0, cp0, w, model=model)
            w, i_batt, _ = motor_esc_model(duties, model.V_PACK_NOM, w, q_load, thr >= model.ESC_THROTTLE_CUTOFF, model=model)
        f_rot, q_rot = propeller_loads(ct0, cp0, w, model=model)
        rpm_rows.append((w * 60.0 / (2.0 * np.pi)).tolist())
        thrust_rows.append(f_rot.tolist())
        torque_rows.append(q_rot.tolist())
        current_rows.append(float(np.sum(i_batt)))
    return {
        "throttle": thr_grid.tolist(),
        "rpm_by_rotor": np.asarray(rpm_rows).T.tolist(),
        "thrust_by_rotor_n": np.asarray(thrust_rows).T.tolist(),
        "torque_by_rotor_nm": np.asarray(torque_rows).T.tolist(),
        "pack_current_a": current_rows,
        "rpm_hover": float(model.RPM_HOVER),
        "throttle_hover": float(model.THROTTLE_HOVER),
        "rpm_max_static": float(model.RPM_MAX_STATIC),
        "limit_reason": model.MAX_LIMIT_NAME,
    }


def analyze_battery_curve(spec: VehicleSpec) -> dict[str, Any]:
    """Compute OCV curve and loaded pack voltage curve at nominal hover current."""
    model = build_aircraft_model(spec)
    dod = np.linspace(0.0, 1.0, 51)
    ocv = [battery_ocv_polynomial(float(d), model=model) for d in dod]
    # Estimate hover current from static hover trim.
    q_h = model.KQ_HOVER * model.OMEGA_HOVER**2
    v_m = model.KE * model.OMEGA_HOVER + model.RM * (q_h / model.KT + model.MOTOR_I_IDLE)
    i_hover = float(np.sum((v_m / max(model.V_PACK_NOM, 1e-6)) * (q_h / model.KT + model.MOTOR_I_IDLE) / model.ESC_EFF))
    loaded = [max(0.0, v - i_hover * model.BATT_IR) for v in ocv]
    return {
        "dod": dod.tolist(),
        "ocv_v": ocv,
        "loaded_hover_v": loaded,
        "i_hover_est_a": i_hover,
        "v_pack_max": float(model.V_PACK_MAX),
        "v_pack_min": float(model.V_PACK_MIN),
        "batt_cap_ah": float(model.BATT_CAP),
        "batt_ir_ohm": float(model.BATT_IR),
    }


def analyze_allocator_sample(spec: VehicleSpec, thrust_n: float | None = None, roll_nm: float = 0.0, pitch_nm: float = 0.0, yaw_nm: float = 0.0, v_batt: float | None = None) -> dict[str, Any]:
    """Inspect collective/roll/pitch/yaw mixer priority outputs at a requested wrench."""
    model = build_aircraft_model(spec)
    t_req = model.MASS * model.G if thrust_n is None else float(thrust_n)
    v_use = model.V_PACK_NOM if v_batt is None else float(v_batt)
    flags: set[str] = set()
    trace: dict[str, Any] = {}
    thr = _allocate(np.array([t_req, roll_nm, pitch_nm, yaw_nm], dtype=float), v_use, flags, trace=trace, model=model)
    return {
        "throttles": thr.tolist(),
        "tmin_n": trace["tmin"].tolist(),
        "tmax_n": trace["tmax"].tolist(),
        "rotor_thrust_n": trace["rotor_thrust"].tolist(),
        "omega_rad_s": trace["omega"].tolist(),
        "saturation_flags": sorted(flags),
        "hover_twr": float(np.sum(trace["tmax"]) / max(model.MASS * model.G, 1e-6)),
    }


def _sample_motor_prop_at_rpm(model: AircraftModel, rpm_grid: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    ct0, cp0 = bemt_coefficients(np.zeros(model.N_ROTORS), np.zeros(model.N_ROTORS), model=model)
    w_grid = rpm_grid * (2.0 * np.pi / 60.0)
    thrust_mean = np.zeros_like(w_grid)
    torque_mean = np.zeros_like(w_grid)
    for idx, w in enumerate(w_grid):
        f_rot, q_rot = propeller_loads(ct0, cp0, np.full(model.N_ROTORS, w), model=model)
        thrust_mean[idx] = float(np.mean(f_rot))
        torque_mean[idx] = float(np.mean(q_rot))
    return thrust_mean, torque_mean


def analyze_ground_tests(spec: VehicleSpec) -> dict[str, Any]:
    """Return Motor/Prop (3-pt quadratic) and Battery (10-pt 9th-order OCV & hover power) ground tests."""
    model = build_aircraft_model(spec)
    # Simulate Throttle vs RPM across constant hover-power terminal voltage droop [V_max -> V_min]
    v_sweep = np.linspace(model.V_PACK_MAX, model.V_PACK_MIN, 25)
    w_hov_mean = float(np.mean(model.OMEGA_HOVER))
    q_hov_mean = float(np.mean(model.KQ_HOVER)) * w_hov_mean**2
    vm_req = model.KE * w_hov_mean + model.RM * (q_hov_mean / model.KT + model.MOTOR_I_IDLE)
    thr_const_pwr = np.clip(vm_req / np.maximum(v_sweep, 1e-6), model.ESC_THROTTLE_CUTOFF, 1.0)
    # Full active motor sweep + constant-power hover reference nodes
    mot = analyze_motor_esc_sweep(spec)
    thr = np.asarray(mot["throttle"], dtype=float)
    rpm_mean = np.mean(np.asarray(mot["rpm_by_rotor"], dtype=float), axis=0)
    mask = thr >= model.ESC_THROTTLE_CUTOFF
    thr_act = thr[mask]
    rpm_act = rpm_mean[mask]
    thr_nodes_x = np.array([
        float(thr_const_pwr[0]),
        float(thr_const_pwr[len(thr_const_pwr) // 2]),
        float(min(0.95, max(thr_const_pwr[-1], float(thr_const_pwr[0]) + 0.12))),
    ], dtype=float)
    thr_nodes_y = np.interp(thr_nodes_x, thr_act, rpm_act)

    rpm_min = float(max(spec.low_rpm, 1000.0))
    rpm_max = float(max(model.RPM_MAX_STATIC, rpm_min + 1000.0))
    rpm_grid = np.linspace(rpm_min, rpm_max, 45)
    t_curve, q_curve = _sample_motor_prop_at_rpm(model, rpm_grid)
    rpm_nodes_x = np.linspace(rpm_min + 0.1 * (rpm_max - rpm_min), rpm_max * 0.95, 3)
    t_nodes_y, q_nodes_y = _sample_motor_prop_at_rpm(model, rpm_nodes_x)

    # Battery Discharge: Cap [Ah] vs Pack Voltage [V]
    cap_ah_max = float(model.BATT_CAP)
    n_grid = 51
    dod_grid = np.linspace(model.DOD_START, model.DOD_END, n_grid)
    cap_grid = (dod_grid - model.DOD_START) * cap_ah_max
    ocv_pack = np.array([battery_ocv_polynomial(float(d), model=model) for d in dod_grid], dtype=float)

    # Hover electric power P_hover = N * V_m * I_m / ESC_EFF (starts and ends at 0 A to show pre/post OCV)
    q_h = model.KQ_HOVER * model.OMEGA_HOVER**2
    i_m_h = q_h / model.KT + model.MOTOR_I_IDLE
    v_m_h = model.KE * model.OMEGA_HOVER + model.RM * i_m_h
    p_hover_w = float(np.sum(v_m_h * i_m_h / model.ESC_EFF))
    hover_pack = np.zeros_like(ocv_pack)
    for idx, voc in enumerate(ocv_pack):
        disc = voc * voc - 4.0 * model.BATT_IR * p_hover_w
        hover_pack[idx] = 0.5 * (voc + np.sqrt(max(0.0, disc))) if disc > 0.0 else 0.0
    hover_pack[0] = ocv_pack[0]
    hover_pack[-1] = ocv_pack[-1]

    # 10 movable points across [0 .. usable Ah] for 9th-order polynomial OCV fit
    cap_nodes_x = np.linspace(0.0, max(cap_grid[-1], 0.1), 10)
    ocv_nodes_y = np.interp(cap_nodes_x, cap_grid, ocv_pack)
    hover_nodes_y = np.interp(cap_nodes_x, cap_grid, hover_pack)

    f_hover = float(np.sum(model.KF_HOVER * model.OMEGA_HOVER**2))
    _, f_max_curve = _sample_motor_prop_at_rpm(model, np.array([rpm_max]))
    twr = float((f_max_curve[0] * model.N_ROTORS) / max(model.MASS * model.G, 1e-6))

    return {
        "thr_vs_rpm": {
            "x": thr_act.tolist(),
            "y": rpm_act.tolist(),
            "pts": [[float(x), float(y)] for x, y in zip(thr_nodes_x, thr_nodes_y)],
            "x_label": "Throttle (0-1)",
            "y_label": "Speed (RPM)",
            "order": 2,
        },
        "rpm_vs_thrust": {
            "x": rpm_grid.tolist(),
            "y": t_curve.tolist(),
            "pts": [[float(x), float(y)] for x, y in zip(rpm_nodes_x, t_nodes_y)],
            "x_label": "Rotor Speed (RPM)",
            "y_label": "Thrust / Rotor (N)",
            "order": 2,
        },
        "rpm_vs_torque": {
            "x": rpm_grid.tolist(),
            "y": q_curve.tolist(),
            "pts": [[float(x), float(y)] for x, y in zip(rpm_nodes_x, q_nodes_y)],
            "x_label": "Rotor Speed (RPM)",
            "y_label": "Torque / Rotor (Nm)",
            "order": 2,
        },
        "battery_discharge": {
            "cap_ah": cap_grid.tolist(),
            "ocv_pack_v": ocv_pack.tolist(),
            "hover_power_v": hover_pack.tolist(),
            "ocv_pts": [[float(x), float(y)] for x, y in zip(cap_nodes_x, ocv_nodes_y)],
            "hover_pts": [[float(x), float(y)] for x, y in zip(cap_nodes_x, hover_nodes_y)],
            "x_label": "Discharged Capacity (Ah)",
            "y_label": "Pack Voltage (V)",
            "order": 9,
            "p_hover_w": p_hover_w,
        },
        "reported": {
            "v_pack_nom": float(model.V_PACK_NOM),
            "v_pack_max": float(model.V_PACK_MAX),
            "v_pack_min": float(model.V_PACK_MIN),
            "batt_cap_ah": cap_ah_max,
            "batt_ir_mohm": float(model.BATT_IR * 1000.0),
            "rpm_hover": float(model.RPM_HOVER),
            "throttle_hover": float(model.THROTTLE_HOVER),
            "rpm_max_static": float(model.RPM_MAX_STATIC),
            "limit_reason": str(model.MAX_LIMIT_NAME),
            "p_hover_w": p_hover_w,
            "i_hover_a": float(np.sum(i_m_h * v_m_h / (max(model.V_PACK_NOM, 1e-6) * model.ESC_EFF))),
            "hover_twr": twr,
            "hover_thrust_n": f_hover,
        },
    }


def _fit_monotone_ocv_poly(soc_pts: np.ndarray, v_cell_pts: np.ndarray, deg: int = 9) -> tuple[np.ndarray, float, float]:
    """Fit a deg-th order SoC -> V_cell polynomial while enforcing monotone increasing OCV(SoC)."""
    order = np.argsort(soc_pts)
    sx = np.clip(soc_pts[order], 0.0, 1.0)
    vy = np.clip(v_cell_pts[order], 1.5, 5.0)
    # Enforce monotone non-decreasing voltage with increasing SoC, then add tiny positive slope for invertibility.
    vy_iso = np.maximum.accumulate(vy)
    for k in range(len(vy_iso)):
        vy_iso[k] = vy_iso[k] + 1e-4 * k
    # Extend endpoints smoothly to cover full [0, 1] SoC domain.
    sx_ext = np.concatenate([[0.0], sx[sx > 0.02], [1.0]]) if sx[0] > 0.02 else sx
    if sx[0] > 0.02:
        v0 = max(1.8, float(vy_iso[0] - 0.15 * sx[0]))
        v1 = min(4.5, float(vy_iso[-1] + 0.05 * (1.0 - sx[-1])))
        vy_ext = np.concatenate([[v0], vy_iso[sx > 0.02], [v1]]) if sx[-1] < 0.98 else np.concatenate([[v0], vy_iso[sx > 0.02]])
        if sx[-1] >= 0.98:
            sx_ext = np.concatenate([[0.0], sx[sx > 0.02]])
    else:
        vy_ext = vy_iso
    # Resample with monotone PCHIP onto 41 points, then least-squares fit degree 9 cleanly.
    from scipy.interpolate import PchipInterpolator
    ux, uidx = np.unique(sx_ext, return_index=True)
    uy = vy_ext[uidx]
    uy = np.maximum.accumulate(uy) + np.linspace(0.0, 0.01, len(uy))
    pchip = PchipInterpolator(ux, uy)
    grid = np.linspace(0.0, 1.0, 61)
    coeffs = np.polyfit(grid, pchip(grid), deg=deg)
    soc_dense = np.linspace(0.0, 1.0, 10001)
    ocv_dense = np.polyval(coeffs, soc_dense)
    if np.any(np.diff(ocv_dense) <= 0):
        # Clean blend toward monotonic linear ramp guarantees strict invertibility in build_aircraft_model.
        linear = np.polyfit([0.0, 1.0], [float(uy[0]), float(uy[-1])], deg=1)
        lin_full = np.zeros(deg + 1)
        lin_full[-2:] = linear
        for lam in np.linspace(0.05, 1.0, 20):
            blend = (1.0 - lam) * coeffs + lam * lin_full
            if np.all(np.diff(np.polyval(blend, soc_dense)) > 0):
                coeffs = blend
                break
    ocv_dense = np.polyval(coeffs, soc_dense)
    return coeffs, float(ocv_dense[0]), float(ocv_dense[-1])


def fit_ground_tests_and_backcalculate(
    spec: VehicleSpec,
    *,
    thr_rpm_pts: list[list[float]] | None = None,
    rpm_thrust_pts: list[list[float]] | None = None,
    rpm_torque_pts: list[list[float]] | None = None,
    ocv_cap_pts: list[list[float]] | None = None,
    hover_pwr_pts: list[list[float]] | None = None,
) -> dict[str, Any]:
    """Fit least-squares curves from 3-pt motor/prop & 10-pt 9th-order battery points and back-calculate VehicleSpec."""
    model0 = build_aircraft_model(spec)
    updates: dict[str, Any] = {}

    if rpm_thrust_pts and len(rpm_thrust_pts) >= 3:
        pts = np.asarray(rpm_thrust_pts, dtype=float)
        rpm_x, t_y = pts[:, 0], np.maximum(0.1, pts[:, 1])
        base_t, _ = _sample_motor_prop_at_rpm(model0, rpm_x)
        scale_t = float(np.dot(rpm_x**2, t_y) / max(np.dot(rpm_x**2, base_t), 1e-6))
        scale_t = float(np.clip(scale_t, 0.3, 3.0))
        updates["bemt_thrust_calibration"] = round(spec.bemt_thrust_calibration * scale_t, 6)

    if rpm_torque_pts and len(rpm_torque_pts) >= 3:
        pts = np.asarray(rpm_torque_pts, dtype=float)
        rpm_x, q_y = pts[:, 0], np.maximum(0.01, pts[:, 1])
        _, base_q = _sample_motor_prop_at_rpm(model0, rpm_x)
        scale_q = float(np.dot(rpm_x**2, q_y) / max(np.dot(rpm_x**2, base_q), 1e-6))
        scale_q = float(np.clip(scale_q, 0.3, 3.0))
        updates["bemt_torque_calibration"] = round(spec.bemt_torque_calibration * scale_q, 6)

    if thr_rpm_pts and len(thr_rpm_pts) >= 3:
        pts = np.asarray(thr_rpm_pts, dtype=float)
        thr_x, rpm_y = np.clip(pts[:, 0], 0.15, 1.0), np.maximum(200.0, pts[:, 1])
        mot0 = analyze_motor_esc_sweep(spec)
        rpm_base = np.interp(thr_x, mot0["throttle"], np.mean(mot0["rpm_by_rotor"], axis=0))
        kv_ratio = float(np.dot(thr_x, rpm_y) / max(np.dot(thr_x, rpm_base), 1e-6))
        updates["motor_kv"] = float(np.clip(spec.motor_kv * kv_ratio, 60.0, 2500.0))

    if ocv_cap_pts and len(ocv_cap_pts) >= 4:
        pts = np.asarray(ocv_cap_pts, dtype=float)
        cap_x = np.maximum(0.0, pts[:, 0])
        v_pack_y = np.maximum(spec.batt_ns * 2.0, pts[:, 1])
        cap_max = max(float(np.max(cap_x)), 0.5)
        soc_pts = 1.0 - (cap_x / cap_max) * 0.90 - 0.04
        v_cell_pts = v_pack_y / float(spec.batt_ns)
        coeffs, v_lo, v_hi = _fit_monotone_ocv_poly(soc_pts, v_cell_pts, deg=9)
        updates["cell_ocv_vs_soc_poly"] = [float(c) for c in coeffs]
        c_max = float(np.clip(np.max(v_cell_pts), v_lo + 0.05, v_hi))
        c_min = float(np.clip(np.min(v_cell_pts), v_lo, c_max - 0.1))
        updates["cell_v_max"] = round(c_max, 4)
        updates["cell_v_min"] = round(c_min, 4)

    if hover_pwr_pts and len(hover_pwr_pts) >= 3:
        pts_all = np.asarray(hover_pwr_pts, dtype=float)
        # First & last points represent 0 A pre/post rest OCV; estimate loaded R_int from interior loaded samples.
        pts = pts_all[1:-1] if len(pts_all) >= 4 else pts_all
        cur_spec = VehicleSpec.from_dict({**spec.to_dict(), **updates})
        m_mid = build_aircraft_model(cur_spec)
        q_h = m_mid.KQ_HOVER * m_mid.OMEGA_HOVER**2
        i_m_h = q_h / m_mid.KT + m_mid.MOTOR_I_IDLE
        v_m_h = m_mid.KE * m_mid.OMEGA_HOVER + m_mid.RM * i_m_h
        p_hover = float(np.sum(v_m_h * i_m_h / m_mid.ESC_EFF))
        dod_q = np.clip(m_mid.DOD_START + pts[:, 0] / max(m_mid.BATT_CAP, 1e-6), 0.0, 1.0)
        voc_q = np.array([battery_ocv_polynomial(float(d), model=m_mid) for d in dod_q])
        vl_q = np.clip(pts[:, 1], 0.5 * voc_q, voc_q - 0.05)
        ir_samples = ((voc_q - vl_q) * vl_q) / max(p_hover, 1.0)
        updates["cell_ir"] = float(np.clip(np.median(ir_samples) / cur_spec.batt_ns, 0.0005, 0.05))

    new_spec = VehicleSpec.from_dict({**spec.to_dict(), **updates})
    new_spec.validate()
    tests = analyze_ground_tests(new_spec)
    return {"vehicle": new_spec.to_dict(), "ground_tests": tests}


def inspect_module_block(spec: VehicleSpec, block_name: str, **kwargs: Any) -> dict[str, Any]:
    """Dispatch single-block notebook inspector analyses cleanly without side effects."""
    dispatch = {
        "bemt": lambda: analyze_bemt_polars(spec),
        "motor_esc": lambda: analyze_motor_esc_sweep(spec),
        "battery": lambda: analyze_battery_curve(spec),
        "allocator": lambda: analyze_allocator_sample(spec, **kwargs),
        "ground_tests": lambda: analyze_ground_tests(spec),
    }
    if block_name not in dispatch:
        raise ValueError(f"Unknown inspection block '{block_name}'; expected one of {tuple(dispatch)}")
    return dispatch[block_name]()
