"""Multi-solver inner/outer optimizer wrapper + frequency/pole margin diagnostics for Screen 1B."""

from dataclasses import asdict
import time
from typing import Any

import numpy as np
from scipy.optimize import minimize

from ae352.configuration import ControllerSettings
from ae352.inner_optimizer import (
    conduit_optimize_anchor,
    evaluate_lq_axis,
    interpolate_alpha_gains,
    linearize_hover_plant,
    solve_lqr_from_logq,
)
from ae352.outer_optimizer import optimize_envelope_and_outer_loop
from ae352.vehicle_spec import AircraftModel, VehicleSpec, build_aircraft_model


def _build_axis_tiers(model: AircraftModel, bw_targets: dict[str, float] | None = None) -> dict[str, dict[str, Any]]:
    bw_targets = bw_targets or {}
    bw_rp = float(bw_targets.get("bw_roll_pitch", 4.5))
    bw_y = float(bw_targets.get("bw_yaw", 1.8))
    bw_a = float(bw_targets.get("bw_alt", 2.8))
    base_hard = {
        "dm_min": model.DISK_MARGIN_MIN,
        "drp_max": model.DRP_MAX_DB,
        "zeta_min": model.DAMPING_MIN,
        "zeta_max": model.DAMPING_MAX,
    }
    return {
        "roll": {
            "alpha": model.ALPHA_ROLL,
            "soft":    {**base_hard, "drb_min": max(0.8, 0.55 * bw_rp), "bw_min": max(1.0, 0.67 * bw_rp), "tau_p_max": 0.12, "T_vib_max": -15.0, "vib_thr_max": 0.025, "wc_ref": max(1.5, 1.0 * bw_rp)},
            "nominal": {**base_hard, "drb_min": max(1.2, 0.80 * bw_rp), "bw_min": bw_rp, "tau_p_max": 0.10, "T_vib_max": -15.0, "vib_thr_max": 0.025, "wc_ref": max(2.0, 1.44 * bw_rp)},
            "crisp":   {**base_hard, "drb_min": max(1.6, 1.06 * bw_rp), "bw_min": max(2.0, 1.33 * bw_rp), "tau_p_max": 0.09, "T_vib_max": -15.0, "vib_thr_max": 0.025, "wc_ref": max(2.5, 2.0 * bw_rp)},
        },
        "pitch": {
            "alpha": model.ALPHA_PITCH,
            "soft":    {**base_hard, "drb_min": max(0.8, 0.55 * bw_rp), "bw_min": max(1.0, 0.67 * bw_rp), "tau_p_max": 0.12, "T_vib_max": -15.0, "vib_thr_max": 0.025, "wc_ref": max(1.5, 1.0 * bw_rp)},
            "nominal": {**base_hard, "drb_min": max(1.2, 0.80 * bw_rp), "bw_min": bw_rp, "tau_p_max": 0.10, "T_vib_max": -15.0, "vib_thr_max": 0.025, "wc_ref": max(2.0, 1.44 * bw_rp)},
            "crisp":   {**base_hard, "drb_min": max(1.6, 1.06 * bw_rp), "bw_min": max(2.0, 1.33 * bw_rp), "tau_p_max": 0.09, "T_vib_max": -15.0, "vib_thr_max": 0.025, "wc_ref": max(2.5, 2.0 * bw_rp)},
        },
        "yaw": {
            "alpha": model.ALPHA_YAW,
            "soft":    {**base_hard, "drb_min": max(0.5, 0.50 * bw_y), "bw_min": max(0.6, 0.67 * bw_y), "tau_p_max": 0.16, "T_vib_max": -18.0, "vib_thr_max": 0.12, "wc_ref": max(0.8, 1.0 * bw_y)},
            "nominal": {**base_hard, "drb_min": max(0.8, 0.78 * bw_y), "bw_min": bw_y, "tau_p_max": 0.14, "T_vib_max": -18.0, "vib_thr_max": 0.12, "wc_ref": max(1.2, 1.44 * bw_y)},
            "crisp":   {**base_hard, "drb_min": max(1.0, 1.10 * bw_y), "bw_min": max(1.2, 1.39 * bw_y), "tau_p_max": 0.12, "T_vib_max": -18.0, "vib_thr_max": 0.12, "wc_ref": max(1.6, 1.94 * bw_y)},
        },
        "alt": {
            "alpha": model.ALPHA_ALT,
            "soft":    {**base_hard, "drb_min": max(0.7, 0.50 * bw_a), "bw_min": max(0.9, 0.64 * bw_a), "tau_p_max": 0.14, "T_vib_max": -18.0, "vib_thr_max": 0.025, "wc_ref": max(1.2, 0.9 * bw_a)},
            "nominal": {**base_hard, "drb_min": max(1.1, 0.79 * bw_a), "bw_min": bw_a, "tau_p_max": 0.12, "T_vib_max": -18.0, "vib_thr_max": 0.025, "wc_ref": max(1.8, 1.43 * bw_a)},
            "crisp":   {**base_hard, "drb_min": max(1.5, 1.14 * bw_a), "bw_min": max(1.8, 1.43 * bw_a), "tau_p_max": 0.10, "T_vib_max": -18.0, "vib_thr_max": 0.025, "wc_ref": max(2.4, 2.07 * bw_a)},
        },
    }


def _axis_objective(log_q, axis_phys, tau_m, specs, w_grid, model):
    try:
        K = solve_lqr_from_logq(log_q, tau_m, axis_phys["d"])
        m = evaluate_lq_axis(
            K, tau_m, axis_phys["d"], axis_phys["g_thr"],
            model.CTRL_DELAY_S, model.VIB_FREQ_HZ, w_grid, vib_amp=model.VIB_GYRO_AMP,
        )
    except Exception:
        return 1e4, 1e4, 1e4, 1e6, None
    H = np.array([
        max(0.0, (m["max_real"] + 0.05) * 5.0),
        max(0.0, (specs["dm_min"] - m["alpha_dm"]) / max(specs["dm_min"], 1e-6)),
        max(0.0, (m["drp_db"] - specs["drp_max"]) / max(specs["drp_max"], 1e-6)),
        max(0.0, (specs["zeta_min"] - m["zeta_min"]) / max(specs["zeta_min"], 1e-6)),
        max(0.0, (m["zeta_eff"] - specs["zeta_max"]) / max(specs["zeta_max"], 1e-6)),
        max(0.0, (m["T_vib_db"] - specs["T_vib_max"]) / max(abs(specs["T_vib_max"]), 1e-6)),
        max(0.0, (m["G_vib_thr"] - specs["vib_thr_max"]) / max(specs["vib_thr_max"], 1e-6)),
    ])
    S_viol = np.array([
        max(0.0, (specs["drb_min"] - m["drb"]) / max(specs["drb_min"], 1e-6)),
        max(0.0, (specs["bw_min"] - m["w_bw"]) / max(specs["bw_min"], 1e-6)),
        max(0.0, (m["tau_p"] - specs["tau_p_max"]) / max(specs["tau_p_max"], 1e-6)),
    ])
    hv, sv = float(np.max(H)), float(np.max(S_viol))
    J = float(0.50 * (m["wc"] / specs["wc_ref"]) + 0.35 * (m["G_vib_thr"] / specs["vib_thr_max"]) + 0.15 * (m["K"][2] / 1.5))
    total = float(J + 2000.0 * hv * hv + 100.0 * hv + 500.0 * sv * sv + 40.0 * sv)
    return hv, sv, J, total, m


def _axis_local_sensitivity(K: np.ndarray, axis_phys, tau_m, specs, w_grid, model) -> dict[str, Any]:
    """Estimate signed, normalized metric sensitivities to 1% changes in active gains."""
    gains = np.asarray(K, dtype=float)
    if gains.shape != (3,) or not np.all(np.isfinite(gains)) or np.any(gains <= 0.0):
        raise ValueError("Local sensitivity requires three positive, finite LQR gains")

    def metric_values(candidate: np.ndarray) -> np.ndarray:
        metrics = evaluate_lq_axis(
            candidate,
            tau_m,
            axis_phys["d"],
            axis_phys["g_thr"],
            model.CTRL_DELAY_S,
            model.VIB_FREQ_HZ,
            w_grid,
            vib_amp=model.VIB_GYRO_AMP,
        )
        return np.asarray([
            (-0.05 - metrics["max_real"]) * 5.0,
            (metrics["alpha_dm"] - specs["dm_min"]) / max(specs["dm_min"], 1e-6),
            (specs["drp_max"] - metrics["drp_db"]) / max(specs["drp_max"], 1e-6),
            (metrics["zeta_min"] - specs["zeta_min"]) / max(specs["zeta_min"], 1e-6),
            (specs["zeta_max"] - metrics["zeta_eff"]) / max(specs["zeta_max"], 1e-6),
            (specs["T_vib_max"] - metrics["T_vib_db"]) / max(abs(specs["T_vib_max"]), 1e-6),
            (specs["vib_thr_max"] - metrics["G_vib_thr"]) / max(specs["vib_thr_max"], 1e-6),
            (metrics["drb"] - specs["drb_min"]) / max(specs["drb_min"], 1e-6),
            (metrics["w_bw"] - specs["bw_min"]) / max(specs["bw_min"], 1e-6),
            (specs["tau_p_max"] - metrics["tau_p"]) / max(specs["tau_p_max"], 1e-6),
            -0.50 * metrics["wc"] / max(specs["wc_ref"], 1e-6),
            -0.35 * metrics["G_vib_thr"] / max(specs["vib_thr_max"], 1e-6),
            -0.15 * candidate[2] / 1.5,
        ], dtype=float)

    step = 0.01
    raw = np.empty((13, 3), dtype=float)
    for column in range(3):
        plus = gains.copy()
        minus = gains.copy()
        plus[column] *= np.exp(step)
        minus[column] *= np.exp(-step)
        raw[:, column] = (metric_values(plus) - metric_values(minus)) / (2.0 * step)

    scale = float(np.max(np.abs(raw)))
    normalized = raw / scale if scale > 0.0 else np.zeros_like(raw)
    return {
        "columns": ["K1", "K2", "Ka"],
        "rows": [
            "Stability margin",
            "Disk margin",
            "DRP limit",
            "Minimum damping",
            "Maximum damping",
            "Vibration |T|",
            "Vibration thrust",
            "DRB target",
            "Bandwidth target",
            "Phase-delay target",
            "J: crossover",
            "J: vibration",
            "J: actuator lag",
        ],
        "values": normalized.tolist(),
        "scale": scale,
        "perturbation_pct": 1.0,
    }


def _solve_axis_pso(axis_phys, tau_m, specs, w_grid, model, rng):
    n_p, n_iter = 16, 18
    lo = np.array([-0.5, -1.5, -3.0])
    hi = np.array([4.0, 2.0, 1.0])
    pos = rng.uniform(lo, hi, size=(n_p, 3))
    pos[0] = np.array([2.0, 0.0, -1.5])
    vel = rng.normal(0.0, 0.3, size=(n_p, 3))
    pbest = pos.copy()
    pbest_v = np.full(n_p, np.inf)
    gbest = pos[0].copy()
    gbest_v = np.inf
    evals = 0
    for _ in range(n_iter):
        for i in range(n_p):
            _, _, _, val, _ = _axis_objective(pos[i], axis_phys, tau_m, specs, w_grid, model)
            evals += 1
            if val < pbest_v[i]:
                pbest_v[i] = val
                pbest[i] = pos[i].copy()
            if val < gbest_v:
                gbest_v = val
                gbest = pos[i].copy()
        r1 = rng.uniform(size=(n_p, 3))
        r2 = rng.uniform(size=(n_p, 3))
        vel = 0.55 * vel + 1.4 * r1 * (pbest - pos) + 1.4 * r2 * (gbest - pos)
        pos = np.clip(pos + vel, lo, hi)
    # Local Nelder-Mead polish
    res = minimize(lambda x: _axis_objective(x, axis_phys, tau_m, specs, w_grid, model)[3], gbest, method="Nelder-Mead", options={"maxiter": 60})
    evals += int(getattr(res, "nfev", 60))
    return res.x, evals


def _solve_axis_ga(axis_phys, tau_m, specs, w_grid, model, rng):
    n_pop, n_gen = 18, 16
    lo = np.array([-0.5, -1.5, -3.0])
    hi = np.array([4.0, 2.0, 1.0])
    pop = rng.uniform(lo, hi, size=(n_pop, 3))
    pop[0] = np.array([2.0, 0.0, -1.5])
    evals = 0
    for _ in range(n_gen):
        scores = np.array([_axis_objective(ind, axis_phys, tau_m, specs, w_grid, model)[3] for ind in pop])
        evals += n_pop
        order = np.argsort(scores)
        elite = pop[order[:4]].copy()
        children = [elite[0], elite[1]]
        while len(children) < n_pop:
            a, b = rng.choice(n_pop // 2, size=2, replace=False)
            p1, p2 = pop[order[a]], pop[order[b]]
            lam = rng.uniform(-0.2, 1.2, size=3)
            c = np.clip(lam * p1 + (1.0 - lam) * p2 + rng.normal(0.0, 0.15, size=3), lo, hi)
            children.append(c)
        pop = np.asarray(children)
    scores = np.array([_axis_objective(ind, axis_phys, tau_m, specs, w_grid, model)[3] for ind in pop])
    evals += n_pop
    best = pop[int(np.argmin(scores))]
    res = minimize(lambda x: _axis_objective(x, axis_phys, tau_m, specs, w_grid, model)[3], best, method="Nelder-Mead", options={"maxiter": 60})
    evals += int(getattr(res, "nfev", 60))
    return res.x, evals


def _first_order_optimality(fn, x0: np.ndarray, eps: float = 1e-4) -> float:
    f0 = fn(x0)
    grad = np.zeros_like(x0)
    for i in range(len(x0)):
        xp = x0.copy(); xp[i] += eps
        xm = x0.copy(); xm[i] -= eps
        grad[i] = (fn(xp) - fn(xm)) / (2.0 * eps)
    return float(np.max(np.abs(grad)))


def _frequency_and_pole_diagnostics(K: np.ndarray, tau_m: float, axis_phys: dict[str, float], model: AircraftModel, w_grid: np.ndarray) -> dict[str, Any]:
    K1, K2, Ka = float(K[0]), float(K[1]), float(K[2])
    delay_s = model.CTRL_DELAY_S
    d_aero = axis_phys["d"]
    s = 1j * w_grid
    C_lead = (tau_m * s + 1.0) / (tau_m * s + 1.0 + Ka)
    G_plant = np.exp(-delay_s * s) / ((tau_m * s + 1.0) * s * (s + d_aero))
    L = C_lead * (K1 + K2 * s) * G_plant
    S = 1.0 / (1.0 + L)
    T = L * S
    # Exact closed-loop polynomial poles
    if delay_s > 1e-6:
        Nd = np.array([delay_s**2 / 12.0, -delay_s / 2.0, 1.0])
        Dd = np.array([delay_s**2 / 12.0, delay_s / 2.0, 1.0])
    else:
        Nd, Dd = np.array([1.0]), np.array([1.0])
    p_den = np.polymul(np.polymul([tau_m, 1.0 + Ka], [1.0, d_aero, 0.0]), Dd)
    p_num = np.polymul([K2, K1], Nd)
    p_cl = p_den.copy()
    p_cl[-len(p_num):] += p_num
    poles = np.roots(p_cl)
    return {
        "L_db": (20.0 * np.log10(np.maximum(np.abs(L), 1e-12))).tolist(),
        "L_deg": np.degrees(np.unwrap(np.angle(L))).tolist(),
        "S_db": (20.0 * np.log10(np.maximum(np.abs(S), 1e-12))).tolist(),
        "T_db": (20.0 * np.log10(np.maximum(np.abs(T), 1e-12))).tolist(),
        "disk_margin_local": (1.0 / np.maximum(np.abs(S - 0.5), 1e-12)).tolist(),
        # Bare airframe (no controller): rate integrator, aerodynamic damping, and actuator lag.
        "plant_poles_re": [0.0, -float(d_aero), -1.0 / float(tau_m)],
        "plant_poles_im": [0.0, 0.0, 0.0],
        "poles_re": poles.real.tolist(),
        "poles_im": poles.imag.tolist(),
    }


def analyze_current_margins(
    spec: VehicleSpec,
    settings: ControllerSettings,
    *,
    bw_targets: dict[str, float] | None = None,
) -> dict[str, Any]:
    """Compute live stability margins, Bode/Sensitivity, and closed-loop poles for current gains."""
    model = build_aircraft_model(spec)
    plant = linearize_hover_plant(model=model)
    tau_m = plant["tau_m"]
    w_grid = np.logspace(-1.0, 2.75, 160)
    axes_out: dict[str, Any] = {}
    summary: list[dict[str, Any]] = []
    tiers = _build_axis_tiers(model, bw_targets)
    sensitivities: dict[str, Any] = {}
    for ax, attr in (("roll", "K_ROLL"), ("pitch", "K_PITCH"), ("yaw", "K_YAW"), ("alt", "K_ALT")):
        K = np.asarray(getattr(settings, attr), dtype=float)
        m_act = evaluate_lq_axis(
            K, tau_m, plant[ax]["d"], plant[ax]["g_thr"],
            model.CTRL_DELAY_S, model.VIB_FREQ_HZ, w_grid, vib_amp=model.VIB_GYRO_AMP,
        )
        freq = _frequency_and_pole_diagnostics(K, tau_m, plant[ax], model, w_grid)
        info = {
            "axis": ax,
            "K": K.tolist(),
            "wc_rps": float(m_act["wc"]),
            "bw_rps": float(m_act["w_bw"]),
            "drb_rps": float(m_act["drb"]),
            "alpha_dm": float(m_act["alpha_dm"]),
            "drp_db": float(m_act["drp_db"]),
            "dgm_db": float(m_act["dgm_db"]),
            "dpm_deg": float(m_act["dpm_deg"]),
            "zeta_min": float(m_act["zeta_min"]),
            "zeta_eff": float(m_act["zeta_eff"]),
            "max_real": float(m_act["max_real"]),
            "T_vib_db": float(m_act["T_vib_db"]),
            "G_vib_thr": float(m_act["G_vib_thr"]),
            **freq,
        }
        axes_out[ax] = info
        sensitivities[ax] = _axis_local_sensitivity(
            K, plant[ax], tau_m, tiers[ax]["nominal"], w_grid, model
        )
        summary.append({
            k: v for k, v in info.items()
            if k not in ("L_db", "L_deg", "S_db", "T_db", "disk_margin_local", "poles_re", "poles_im", "plant_poles_re", "plant_poles_im")
        })
    return {
        "method": "active",
        "wall_s": 0.0,
        "w_rad_s": w_grid.tolist(),
        "vib_freq_rps": float(2.0 * np.pi * model.VIB_FREQ_HZ),
        "disk_margin_min": float(model.DISK_MARGIN_MIN),
        "drp_max_db": float(model.DRP_MAX_DB),
        "damping_min": float(model.DAMPING_MIN),
        "damping_max": float(model.DAMPING_MAX),
        "axes": axes_out,
        "convergence": summary,
        "sensitivity": sensitivities,
        "outer": {
            "zeta_pos": 0.0,
            "KP_POS": float(settings.KP_POS),
            "KD_POS": float(settings.KD_POS),
            "PILOT_CLIMB_SPEED": float(settings.PILOT_CLIMB_SPEED),
            "YAW_RATE_MAX_DEG": float(np.degrees(settings.YAW_RATE_MAX)),
        },
        "settings": asdict(settings),
    }


def optimize_workbench(
    spec: VehicleSpec,
    *,
    method: str = "deterministic",
    bw_targets: dict[str, float] | None = None,
) -> tuple[ControllerSettings, dict[str, Any]]:
    """Run deterministic, PSO, or GA synthesis and compute stability margins, Bode, Sensitivity, and poles."""
    t_start = time.perf_counter()
    model = build_aircraft_model(spec)
    plant = linearize_hover_plant(model=model)
    tau_m = plant["tau_m"]
    w_grid = np.logspace(-1.0, 2.75, 160)
    tiers = _build_axis_tiers(model, bw_targets)
    rng = np.random.default_rng(42)

    inner_axes: dict[str, Any] = {}
    conv_rows: list[dict[str, Any]] = []
    sensitivities: dict[str, Any] = {}
    method_clean = method.lower().strip()

    for ax in ("roll", "pitch", "yaw", "alt"):
        anchors: dict[str, Any] = {}
        evals_ax = 0
        for tier_name in ("soft", "nominal", "crisp"):
            sp = tiers[ax][tier_name]
            if method_clean == "pso":
                best_x, ev = _solve_axis_pso(plant[ax], tau_m, sp, w_grid, model, rng)
                evals_ax += ev
                hv, sv, J, _, m = _axis_objective(best_x, plant[ax], tau_m, sp, w_grid, model)
                m["log_q"] = best_x; m["hard_viol"] = hv; m["soft_viol"] = sv; m["J"] = J
            elif method_clean == "ga":
                best_x, ev = _solve_axis_ga(plant[ax], tau_m, sp, w_grid, model, rng)
                evals_ax += ev
                hv, sv, J, _, m = _axis_objective(best_x, plant[ax], tau_m, sp, w_grid, model)
                m["log_q"] = best_x; m["hard_viol"] = hv; m["soft_viol"] = sv; m["J"] = J
            else:
                m = conduit_optimize_anchor(
                    plant[ax], tau_m, sp, w_grid, record_trace=(tier_name == "nominal"),
                    delay_s=model.CTRL_DELAY_S, vib_hz=model.VIB_FREQ_HZ, vib_amp=model.VIB_GYRO_AMP,
                )
                evals_ax += len(m["trace"]["eval"]) + 100
            anchors[tier_name] = m

        K_act = interpolate_alpha_gains(anchors, tiers[ax]["alpha"])
        m_act = evaluate_lq_axis(
            K_act, tau_m, plant[ax]["d"], plant[ax]["g_thr"],
            model.CTRL_DELAY_S, model.VIB_FREQ_HZ, w_grid, vib_amp=model.VIB_GYRO_AMP,
        )
        nom = anchors["nominal"]
        opt_1st = _first_order_optimality(lambda x: _axis_objective(x, plant[ax], tau_m, tiers[ax]["nominal"], w_grid, model)[3], nom["log_q"])
        freq_diag = _frequency_and_pole_diagnostics(K_act, tau_m, plant[ax], model, w_grid)

        inner_axes[ax] = {
            "alpha": tiers[ax]["alpha"],
            "anchors": anchors,
            "active": m_act,
            "freq": freq_diag,
        }
        sensitivities[ax] = _axis_local_sensitivity(
            K_act, plant[ax], tau_m, tiers[ax]["nominal"], w_grid, model
        )
        conv_rows.append({
            "axis": ax,
            "J": float(nom["J"]),
            "first_order_opt": opt_1st,
            "hard_viol": float(nom["hard_viol"]),
            "soft_viol": float(nom["soft_viol"]),
            "evals": evals_ax,
            "wc_rps": float(m_act["wc"]),
            "bw_rps": float(m_act["w_bw"]),
            "drb_rps": float(m_act["drb"]),
            "drp_db": float(m_act["drp_db"]),
            "dgm_db": float(m_act["dgm_db"]),
            "dpm_deg": float(m_act["dpm_deg"]),
            "zeta_min": float(m_act["zeta_min"]),
            "K": [float(v) for v in K_act],
        })

    inner_dict = {"plant": plant, "w_grid": w_grid, "axes": inner_axes}
    base_settings = ControllerSettings(
        K_ROLL=tuple(inner_axes["roll"]["active"]["K"]),
        K_PITCH=tuple(inner_axes["pitch"]["active"]["K"]),
        K_YAW=tuple(inner_axes["yaw"]["active"]["K"]),
        K_ALT=tuple(inner_axes["alt"]["active"]["K"]),
        TAU_ACT=float(tau_m),
        KP_POS=0.6, KD_POS=1.2, PILOT_CLIMB_SPEED=1.0, YAW_RATE_MAX=np.radians(20.0),
    )
    outer = optimize_envelope_and_outer_loop(base_settings, inner_dict, model=model)
    final_settings = ControllerSettings(
        K_ROLL=base_settings.K_ROLL,
        K_PITCH=base_settings.K_PITCH,
        K_YAW=base_settings.K_YAW,
        K_ALT=base_settings.K_ALT,
        TAU_ACT=base_settings.TAU_ACT,
        KP_POS=float(outer["KP_POS"]),
        KD_POS=float(outer["KD_POS"]),
        PILOT_CLIMB_SPEED=float(outer["PILOT_CLIMB_SPEED"]),
        YAW_RATE_MAX=float(outer["YAW_RATE_MAX"]),
    )
    wall_s = time.perf_counter() - t_start
    margins_payload = {
        "method": method_clean,
        "wall_s": round(wall_s, 3),
        "w_rad_s": w_grid.tolist(),
        "vib_freq_rps": float(2.0 * np.pi * model.VIB_FREQ_HZ),
        "disk_margin_min": float(model.DISK_MARGIN_MIN),
        "drp_max_db": float(model.DRP_MAX_DB),
        "damping_min": float(model.DAMPING_MIN),
        "damping_max": float(model.DAMPING_MAX),
        "axes": {ax: {**inner_axes[ax]["freq"], **{k: v for k, v in next(r for r in conv_rows if r["axis"] == ax).items()}} for ax in ("roll", "pitch", "yaw", "alt")},
        "convergence": conv_rows,
        "sensitivity": sensitivities,
        "outer": {
            "zeta_pos": float(outer["zeta_pos"]),
            "KP_POS": float(outer["KP_POS"]),
            "KD_POS": float(outer["KD_POS"]),
            "PILOT_CLIMB_SPEED": float(outer["PILOT_CLIMB_SPEED"]),
            "YAW_RATE_MAX_DEG": float(np.degrees(outer["YAW_RATE_MAX"])),
        },
        "settings": asdict(final_settings),
    }
    return final_settings, margins_payload
