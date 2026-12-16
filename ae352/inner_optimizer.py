"""CONDUIT-style synthesis of the actuator-augmented inner loop."""

from scipy.linalg import solve_continuous_are
from scipy.optimize import minimize
import numpy as np
from .aircraft import (
    IXX,
    IYY,
    IZZ,
    KQ_HOVER,
    MASS,
    OMEGA_HOVER,
)
from .aircraft_inputs import (
    ALPHA_ALT,
    ALPHA_PITCH,
    ALPHA_ROLL,
    ALPHA_YAW,
    CTRL_DELAY_S,
    DAMPING_MAX,
    DAMPING_MIN,
    DISK_MARGIN_MIN,
    DRP_MAX_DB,
    G,
    I_ROTOR,
    KE,
    KT,
    N_ROTORS,
    RM,
    VIB_FREQ_HZ,
    VIB_GYRO_AMP,
    V_PACK_NOM,
)
from .allocation import (
    allocation_matrix,
)
from .dynamics import (
    dynamics_6dof,
    state_parser,
)
from .rotor import (
    bemt_coefficients,
    propeller_coefficients,
    propeller_loads,
)


def linearize_hover_plant(*, model=None):
    kt = KT if model is None else model.KT
    ke = KE if model is None else model.KE
    rm = RM if model is None else model.RM
    kq_h = KQ_HOVER if model is None else model.KQ_HOVER
    w_hover = OMEGA_HOVER if model is None else model.OMEGA_HOVER
    i_rot = I_ROTOR if model is None else model.I_ROTOR
    n_rot = N_ROTORS if model is None else model.N_ROTORS
    mass = MASS if model is None else model.MASS
    ixx = IXX if model is None else model.IXX
    iyy = IYY if model is None else model.IYY
    izz = IZZ if model is None else model.IZZ
    g_acc = G if model is None else model.G
    v_nom = V_PACK_NOM if model is None else model.V_PACK_NOM
    c_rot = float(np.mean((kt * ke) / rm + 2.0 * kq_h * w_hover))
    tau_m = float(i_rot / max(c_rot, 1e-9))
    eps = 1e-4
    w_h = np.broadcast_to(w_hover, n_rot).astype(float).copy()
    def hover_state_dot(idx_state, val):
        st = np.zeros(12)
        st[2] = -2.0
        st[idx_state] = val
        _, _, vel, pqr = state_parser(st)
        mu_sq, lc = propeller_coefficients(vel, pqr, w_h, model=model)
        ct, cp = bemt_coefficients(mu_sq, lc, model=model)
        F, Q = propeller_loads(ct, cp, w_h, model=model)
        return dynamics_6dof(st, F, Q, model=model)
    d_alt   = max(0.0, -(hover_state_dot(8, eps)[8]  - hover_state_dot(8, -eps)[8])  / (2 * eps))
    d_roll  = max(0.0, -(hover_state_dot(9, eps)[9]  - hover_state_dot(9, -eps)[9])  / (2 * eps))
    d_pitch = max(0.0, -(hover_state_dot(10, eps)[10] - hover_state_dot(10, -eps)[10]) / (2 * eps))
    d_yaw   = max(0.0, -(hover_state_dot(11, eps)[11] - hover_state_dot(11, -eps)[11]) / (2 * eps))
    T0 = np.array([mass * g_acc, 0.0, 0.0, 0.0])
    def thr_sens(axis_idx, scale):
        du = 1e-3
        Tp, Tm = T0.copy(), T0.copy()
        Tp[axis_idx] += scale * du
        Tm[axis_idx] -= scale * du
        return float(np.max(np.abs(allocation_matrix(Tp, v_nom, model=model) - allocation_matrix(Tm, v_nom, model=model))) / (2 * du))
    return {
            "tau_m": tau_m,
            "roll":  {"d": d_roll,  "g_thr": thr_sens(1, ixx),  "inertia": ixx},
            "pitch": {"d": d_pitch, "g_thr": thr_sens(2, iyy),  "inertia": iyy},
            "yaw":   {"d": d_yaw,   "g_thr": thr_sens(3, izz),  "inertia": izz},
            "alt":   {"d": d_alt,   "g_thr": thr_sens(0, mass), "inertia": mass},
    }


def _interp_crossing(w, y, target, direction="up"):
    if direction == "up":
        idx = np.where((y[:-1] < target) & (y[1:] >= target))[0]
        if len(idx) == 0:
            return float(w[0] if y[0] >= target else w[-1])
    else:
        idx = np.where((y[:-1] > target) & (y[1:] <= target))[0]
        if len(idx) == 0:
            return float(w[-1] if y[-1] > target else w[0])
    i = int(idx[0])
    frac = (target - y[i]) / max(abs(y[i + 1] - y[i]), 1e-12) * np.sign(y[i + 1] - y[i])
    frac = float(np.clip(frac, 0.0, 1.0))
    return float(np.exp(np.log(w[i]) + frac * (np.log(w[i + 1]) - np.log(w[i]))))


def evaluate_lq_axis(K, tau_m, d_aero, g_thr, delay_s, vib_hz, w_grid, *, vib_amp=VIB_GYRO_AMP):
    K1, K2, Ka = float(K[0]), float(K[1]), float(K[2])
    if delay_s > 1e-6:
        Nd = np.array([delay_s**2 / 12.0, -delay_s / 2.0, 1.0])
        Dd = np.array([delay_s**2 / 12.0,  delay_s / 2.0, 1.0])
    else:
        Nd, Dd = np.array([1.0]), np.array([1.0])
    p_den = np.polymul(np.polymul([tau_m, 1.0 + Ka], [1.0, d_aero, 0.0]), Dd)
    p_num = np.polymul([K2, K1], Nd)
    p_cl = p_den.copy()
    p_cl[-len(p_num):] += p_num
    poles = np.roots(p_cl)
    max_real = float(np.max(poles.real))
    stable = max_real < -0.02
    osc_poles = poles[np.abs(poles.imag) > 1e-5]
    zeta_min = float(np.min(-osc_poles.real / np.abs(osc_poles))) if len(osc_poles) > 0 else 1.0
    zeta_eff = float(K2 / (2.0 * np.sqrt(max(K1, 1e-9))))
    s = 1j * w_grid
    C_lead = (tau_m * s + 1.0) / (tau_m * s + 1.0 + Ka)
    G_plant = np.exp(-delay_s * s) / ((tau_m * s + 1.0) * s * (s + d_aero))
    L = C_lead * (K1 + K2 * s) * G_plant
    S = 1.0 / (1.0 + L)
    T = L * S
    T_cmd = (K1 * C_lead * G_plant) / (1.0 + L)
    alpha_dm = 0.0 if not stable else float(1.0 / max(np.max(np.abs(S - 0.5)), 1e-9))
    dgm_db = float(20.0 * np.log10((1.0 + 0.5 * alpha_dm) / max(1.0 - 0.5 * alpha_dm, 1e-6))) if alpha_dm < 1.999 else 40.0
    dpm_deg = float(np.degrees(2.0 * np.arctan(0.5 * alpha_dm)))
    abs_S = np.abs(S)
    drb = _interp_crossing(w_grid, abs_S, 1.0 / np.sqrt(2.0), "up")
    drp_db = float(20.0 * np.log10(max(np.max(abs_S), 1e-9)))
    wc = _interp_crossing(w_grid, np.abs(L), 1.0, "down")
    phase_cmd = np.degrees(np.unwrap(np.angle(T_cmd)))
    mag_cmd_db = 20.0 * np.log10(np.maximum(np.abs(T_cmd), 1e-12))
    w_bw_phase = _interp_crossing(w_grid, phase_cmd, -135.0, "down")
    w_180 = _interp_crossing(w_grid, phase_cmd, -180.0, "down")
    mag_180_db = float(np.interp(np.log(w_180), np.log(w_grid), mag_cmd_db))
    w_bw_gain = _interp_crossing(w_grid, mag_cmd_db, mag_180_db + 6.0, "down")
    w_bw_mag = _interp_crossing(w_grid, mag_cmd_db, -3.0, "down")
    w_bw = float(min(w_bw_phase, w_bw_gain, w_bw_mag))
    w_2x = min(2.0 * w_180, w_grid[-1])
    ph_2x = float(np.interp(np.log(w_2x), np.log(w_grid), phase_cmd))
    tau_p = float(max(0.0, -(ph_2x + 180.0) * (np.pi / 180.0) / max(2.0 * w_180, 1e-6)))
    w_vib = 2.0 * np.pi * vib_hz
    mask_vib = w_grid >= w_vib
    T_vib_db = float(20.0 * np.log10(max(np.max(np.abs(T[mask_vib])), 1e-12)))
    G_vib_thr = float(np.max(np.abs(g_thr * K2 * C_lead[mask_vib] * S[mask_vib])) * vib_amp)
    return {
            "K": np.array([K1, K2, Ka]), "stable": stable, "max_real": max_real,
            "zeta_min": zeta_min, "zeta_eff": zeta_eff, "alpha_dm": alpha_dm,
            "dgm_db": dgm_db, "dpm_deg": dpm_deg, "drb": drb, "drp_db": drp_db,
            "wc": wc, "w_bw": w_bw, "tau_p": tau_p, "T_vib_db": T_vib_db, "G_vib_thr": G_vib_thr,
            "S_db": 20.0 * np.log10(np.maximum(abs_S, 1e-12)),
            "T_db": 20.0 * np.log10(np.maximum(np.abs(T), 1e-12)),
    }


def solve_lqr_from_logq(log_q, tau_m, d_aero):
    q = np.power(10.0, np.clip(log_q, -4.0, 6.0))
    A = np.array([[0.0, 1.0, 0.0], [0.0, -d_aero, 1.0], [0.0, 0.0, -1.0 / tau_m]])
    B = np.array([[0.0], [0.0], [1.0 / tau_m]])
    P = solve_continuous_are(A, B, np.diag(q), np.array([[1.0]]))
    return (B.T @ P).ravel()


def conduit_optimize_anchor(axis_phys, tau_m, specs, w_grid, record_trace=False, *, delay_s=CTRL_DELAY_S, vib_hz=VIB_FREQ_HZ, vib_amp=VIB_GYRO_AMP):
    d_aero, g_thr = axis_phys["d"], axis_phys["g_thr"]
    trace = {"eval": [], "phase": [], "hard": [], "soft": [], "J": []}
    eval_count = [0]
    def score(log_q, phase_tag=0):
        try:
            K = solve_lqr_from_logq(log_q, tau_m, d_aero)
            m = evaluate_lq_axis(K, tau_m, d_aero, g_thr, delay_s, vib_hz, w_grid, vib_amp=vib_amp)
        except Exception:
            return 1e4, 1e4, 1e4, None
        H = np.array([
                max(0.0, (m["max_real"] + 0.05) * 5.0),
                max(0.0, (specs["dm_min"] - m["alpha_dm"]) / specs["dm_min"]),
                max(0.0, (m["drp_db"] - specs["drp_max"]) / specs["drp_max"]),
                max(0.0, (specs["zeta_min"] - m["zeta_min"]) / specs["zeta_min"]),
                max(0.0, (m["zeta_eff"] - specs["zeta_max"]) / specs["zeta_max"]),
                max(0.0, (m["T_vib_db"] - specs["T_vib_max"]) / abs(specs["T_vib_max"])),
                max(0.0, (m["G_vib_thr"] - specs["vib_thr_max"]) / specs["vib_thr_max"]),
        ])
        S_viol = np.array([
                max(0.0, (specs["drb_min"] - m["drb"]) / specs["drb_min"]),
                max(0.0, (specs["bw_min"] - m["w_bw"]) / specs["bw_min"]),
                max(0.0, (m["tau_p"] - specs["tau_p_max"]) / specs["tau_p_max"]),
        ])
        hard_v, soft_v = float(np.max(H)), float(np.max(S_viol))
        J = (0.50 * (m["wc"] / specs["wc_ref"])
         + 0.35 * (m["G_vib_thr"] / specs["vib_thr_max"])
         + 0.15 * (m["K"][2] / 1.5))
        if record_trace and phase_tag > 0:
            eval_count[0] += 1
            trace["eval"].append(eval_count[0])
            trace["phase"].append(phase_tag)
            trace["hard"].append(hard_v)
            trace["soft"].append(soft_v)
            trace["J"].append(J)
        return hard_v, soft_v, J, m
    best_x, best_val = np.array([2.0, 0.0, -1.5]), 1e9
    for lq1 in np.linspace(0.0, 4.0, 5):
        for lq2 in np.linspace(-1.5, 2.0, 5):
            for lq3 in np.linspace(-2.5, 0.5, 4):
                x = np.array([lq1, lq2, lq3])
                hv, sv, J, _ = score(x, phase_tag=0)
                val = 1e3 * hv + 50.0 * sv + J
                if val < best_val:
                    best_val, best_x = val, x
    def obj_p1(x):
        hv, sv, J, _ = score(x, phase_tag=1)
        return hv * hv + 1e-3 * sv + 1e-5 * J
    if score(best_x, phase_tag=1)[0] > 1e-6:
        best_x = minimize(obj_p1, best_x, method="Nelder-Mead", options={"maxiter": 60, "xatol": 1e-2, "fatol": 1e-5}).x
    def obj_p2(x):
        hv, sv, J, _ = score(x, phase_tag=2)
        return sv + 500.0 * hv * hv + 50.0 * hv + 1e-3 * J
    best_x = minimize(obj_p2, best_x, method="Nelder-Mead", options={"maxiter": 100, "xatol": 1e-2, "fatol": 1e-4}).x
    def obj_p3(x):
        hv, sv, J, _ = score(x, phase_tag=3)
        return J + 2000.0 * hv * hv + 100.0 * hv + 500.0 * sv * sv + 40.0 * sv
    best_x = minimize(obj_p3, best_x, method="Nelder-Mead", options={"maxiter": 140, "xatol": 5e-3, "fatol": 1e-4}).x
    hv, sv, J, metrics = score(best_x, phase_tag=0)
    metrics.update({"log_q": best_x, "hard_viol": hv, "soft_viol": sv, "J": J, "trace": trace})
    return metrics


def interpolate_alpha_gains(anchors, alpha):
    a = float(np.clip(alpha, 0.0, 1.0))
    if a <= 0.5:
        t = 2.0 * a
        return (1.0 - t) * anchors["soft"]["K"] + t * anchors["nominal"]["K"]
    t = 2.0 * (a - 0.5)
    return (1.0 - t) * anchors["nominal"]["K"] + t * anchors["crisp"]["K"]


def run_conduit_optimizer(*, model=None):
    plant = linearize_hover_plant(model=model)
    tau_m = plant["tau_m"]
    w_grid = np.logspace(-1.0, 2.75, 420)
    dm_min = DISK_MARGIN_MIN if model is None else model.DISK_MARGIN_MIN
    drp_max = DRP_MAX_DB if model is None else model.DRP_MAX_DB
    z_min = DAMPING_MIN if model is None else model.DAMPING_MIN
    z_max = DAMPING_MAX if model is None else model.DAMPING_MAX
    a_roll = ALPHA_ROLL if model is None else model.ALPHA_ROLL
    a_pitch = ALPHA_PITCH if model is None else model.ALPHA_PITCH
    a_yaw = ALPHA_YAW if model is None else model.ALPHA_YAW
    a_alt = ALPHA_ALT if model is None else model.ALPHA_ALT
    delay_s = CTRL_DELAY_S if model is None else model.CTRL_DELAY_S
    vib_hz = VIB_FREQ_HZ if model is None else model.VIB_FREQ_HZ
    vib_amp = VIB_GYRO_AMP if model is None else model.VIB_GYRO_AMP
    base_hard = {"dm_min": dm_min, "drp_max": drp_max,
               "zeta_min": z_min, "zeta_max": z_max}
    axis_tiers = {
            "roll": {
                    "alpha": a_roll,
                    "soft":    {**base_hard, "drb_min": 2.4, "bw_min": 3.0, "tau_p_max": 0.12, "T_vib_max": -15.0, "vib_thr_max": 0.025, "wc_ref": 4.5},
                    "nominal": {**base_hard, "drb_min": 3.6, "bw_min": 4.5, "tau_p_max": 0.10, "T_vib_max": -15.0, "vib_thr_max": 0.025, "wc_ref": 6.5},
                    "crisp":   {**base_hard, "drb_min": 4.8, "bw_min": 6.0, "tau_p_max": 0.09, "T_vib_max": -15.0, "vib_thr_max": 0.025, "wc_ref": 9.0},
            },
            "pitch": {
                    "alpha": a_pitch,
                    "soft":    {**base_hard, "drb_min": 2.4, "bw_min": 3.0, "tau_p_max": 0.12, "T_vib_max": -15.0, "vib_thr_max": 0.025, "wc_ref": 4.5},
                    "nominal": {**base_hard, "drb_min": 3.6, "bw_min": 4.5, "tau_p_max": 0.10, "T_vib_max": -15.0, "vib_thr_max": 0.025, "wc_ref": 6.5},
                    "crisp":   {**base_hard, "drb_min": 4.8, "bw_min": 6.0, "tau_p_max": 0.09, "T_vib_max": -15.0, "vib_thr_max": 0.025, "wc_ref": 9.0},
            },
            "yaw": {
                    "alpha": a_yaw,
                    "soft":    {**base_hard, "drb_min": 0.9, "bw_min": 1.2, "tau_p_max": 0.16, "T_vib_max": -18.0, "vib_thr_max": 0.12,  "wc_ref": 1.8},
                    "nominal": {**base_hard, "drb_min": 1.4, "bw_min": 1.8, "tau_p_max": 0.14, "T_vib_max": -18.0, "vib_thr_max": 0.12,  "wc_ref": 2.6},
                    "crisp":   {**base_hard, "drb_min": 2.0, "bw_min": 2.5, "tau_p_max": 0.12, "T_vib_max": -18.0, "vib_thr_max": 0.12,  "wc_ref": 3.5},
            },
            "alt": {
                    "alpha": a_alt,
                    "soft":    {**base_hard, "drb_min": 1.4, "bw_min": 1.8, "tau_p_max": 0.14, "T_vib_max": -18.0, "vib_thr_max": 0.025, "wc_ref": 2.5},
                    "nominal": {**base_hard, "drb_min": 2.2, "bw_min": 2.8, "tau_p_max": 0.12, "T_vib_max": -18.0, "vib_thr_max": 0.025, "wc_ref": 4.0},
                    "crisp":   {**base_hard, "drb_min": 3.2, "bw_min": 4.0, "tau_p_max": 0.10, "T_vib_max": -18.0, "vib_thr_max": 0.025, "wc_ref": 5.8},
            },
    }
    results = {"plant": plant, "w_grid": w_grid, "axes": {}}
    for ax in ("roll", "pitch", "yaw", "alt"):
        anchors = {tier: conduit_optimize_anchor(plant[ax], tau_m, axis_tiers[ax][tier], w_grid, record_trace=(tier == "nominal"), delay_s=delay_s, vib_hz=vib_hz, vib_amp=vib_amp)
               for tier in ("soft", "nominal", "crisp")}
        K_active = interpolate_alpha_gains(anchors, axis_tiers[ax]["alpha"])
        active_m = evaluate_lq_axis(K_active, tau_m, plant[ax]["d"], plant[ax]["g_thr"], delay_s, vib_hz, w_grid, vib_amp=vib_amp)
        alpha_sweep = np.linspace(0.0, 1.0, 21)
        pareto_drb, pareto_dm = [], []
        for a_val in alpha_sweep:
            msw = evaluate_lq_axis(interpolate_alpha_gains(anchors, a_val), tau_m, plant[ax]["d"], plant[ax]["g_thr"], delay_s, vib_hz, w_grid, vib_amp=vib_amp)
            pareto_drb.append(msw["drb"])
            pareto_dm.append(msw["alpha_dm"])
        results["axes"][ax] = {
                "alpha": axis_tiers[ax]["alpha"], "anchors": anchors, "active": active_m,
                "pareto": {"alpha": alpha_sweep, "drb": np.array(pareto_drb), "dm": np.array(pareto_dm)},
        }
    return results
