"""Axis-wise nonlinear envelope tests and outer-loop synthesis."""

from dataclasses import replace
import numpy as np
from .aircraft import (
    KQ_HOVER,
    OMEGA_HOVER,
    VZ_MAX,
)
from .aircraft_inputs import (
    BATT_IR,
    BATT_I_ENV_FRAC,
    BATT_I_MAX,
    DOD_NOM,
    DT,
    ESC_EFF,
    ESC_THROTTLE_CUTOFF,
    G,
    KE,
    KT,
    MOTOR_I_IDLE,
    N_ROTORS,
    PILOT_XY_SPEED,
    POS_STEP_REF_M,
    RM,
    THR_ENV_MAX,
    THR_ENV_MIN,
    TILT_ENV_FRAC,
    TILT_MAX,
    V_PACK_MIN,
    ZETA_POS_MIN,
)
from .battery import (
    battery_ocv_polynomial,
)
from .controllers import (
    flight_controller,
    waypoint_controller,
)
from .simulation import (
    quadcopter_model_block,
)


def _init_airborne_nom_hover(z_init=-10.0, *, model=None):
    kq_h = KQ_HOVER if model is None else model.KQ_HOVER
    w_h = OMEGA_HOVER if model is None else model.OMEGA_HOVER
    ke = KE if model is None else model.KE
    rm = RM if model is None else model.RM
    kt = KT if model is None else model.KT
    i_idle = MOTOR_I_IDLE if model is None else model.MOTOR_I_IDLE
    dod_n = DOD_NOM if model is None else model.DOD_NOM
    esc_eff = ESC_EFF if model is None else model.ESC_EFF
    v_min = V_PACK_MIN if model is None else model.V_PACK_MIN
    b_ir = BATT_IR if model is None else model.BATT_IR
    n_rot = N_ROTORS if model is None else model.N_ROTORS
    state = np.zeros(12)
    state[2] = z_init
    Q_h = kq_h * w_h**2
    V_m = ke * w_h + rm * (Q_h / kt + i_idle)
    v_ocv = battery_ocv_polynomial(dod_n, model=model)
    d_est = np.minimum(0.95, V_m / max(v_ocv, 1e-6))
    i_est = float(np.sum(d_est * (Q_h / kt + i_idle) / esc_eff))
    v_term = max(v_min + 1.0, v_ocv - i_est * b_ir)
    prop = np.concatenate([np.broadcast_to(w_h, n_rot), [dod_n, v_term, 0.0]])
    return state, prop, np.zeros(4)


def _check_prop_margins(thr_cmd, thr_eff, i_batt, *, model=None):
    """Enforces upper/lower throttle margins (safely above T-Motor 20% cutoff),
    pack current headroom, and zero ESC clipping or cutoff.
    """
    thr_max = THR_ENV_MAX if model is None else model.THR_ENV_MAX
    thr_min = THR_ENV_MIN if model is None else model.THR_ENV_MIN
    esc_cut = ESC_THROTTLE_CUTOFF if model is None else model.ESC_THROTTLE_CUTOFF
    b_env = BATT_I_ENV_FRAC if model is None else model.BATT_I_ENV_FRAC
    b_imax = BATT_I_MAX if model is None else model.BATT_I_MAX
    return (
            (float(np.max(thr_cmd)) <= thr_max)
            and (float(np.min(thr_cmd)) >= thr_min)
            and (float(np.min(thr_eff)) >= esc_cut)
            and (float(np.max(np.abs(thr_cmd - thr_eff))) <= 1e-3)
            and (i_batt <= b_env * b_imax)
    )


def _bisect_max(predicate, lo, hi, n_iter=10):
    ok_lo, log_lo = predicate(lo)
    if not ok_lo:
        return lo, log_lo
    best_v, best_log = lo, log_lo
    ok_hi, log_hi = predicate(hi)
    if ok_hi:
        return hi, log_hi
    for _ in range(n_iter):
        mid = 0.5 * (lo + hi)
        ok, log = predicate(mid)
        if ok:
            lo, best_v, best_log = mid, mid, log
        else:
            hi = mid
    return best_v, best_log


def optimize_envelope_and_outer_loop(settings, opt_results, *, model=None):
    dt = DT if model is None else model.DT
    n_rot = N_ROTORS if model is None else model.N_ROTORS
    p_xy = PILOT_XY_SPEED if model is None else model.PILOT_XY_SPEED
    t_env = TILT_ENV_FRAC if model is None else model.TILT_ENV_FRAC
    t_max = TILT_MAX if model is None else model.TILT_MAX
    g_acc = G if model is None else model.G
    pos_step = POS_STEP_REF_M if model is None else model.POS_STEP_REF_M
    z_min = ZETA_POS_MIN if model is None else model.ZETA_POS_MIN
    vz_max = VZ_MAX if model is None else model.VZ_MAX

    settings = replace(settings)
    saved = (settings.KP_POS, settings.KD_POS, settings.PILOT_CLIMB_SPEED, settings.YAW_RATE_MAX)
    w_bw_att = min(opt_results["axes"]["roll"]["active"]["w_bw"],
                 opt_results["axes"]["pitch"]["active"]["w_bw"])
    try:
        # ---- Sub-Step 1: Derive settings.KD_POS (Horizontal Accel 0 -> V_xy and Stop V_xy -> 0) ----
        def sim_kd(kd_cand):
            settings.KP_POS, settings.KD_POS = 0.0, float(kd_cand)
            state, prop, a_hat = _init_airborne_nom_hover(model=model)
            ok = True
            t_arr, vx_arr, tilt_cmd_arr, tilt_act_arr, thr_hi, thr_lo, ib_arr = [], [], [], [], [], [], []
            for k in range(int(round(6.0 / dt))):
                t = k * dt
                vx_ref = p_xy if (0.3 <= t < 3.3) else 0.0
                cmd = np.array([state[0], state[1], -10.0, vx_ref, 0.0, 0.0])
                rc, pc = waypoint_controller(settings, cmd, state, model=model)
                t_cmd = float(np.hypot(rc, pc))
                thr_cmd, a_hat = flight_controller(settings, -10.0, rc, pc, 0.0, state, float(prop[n_rot + 1]), a_hat, dt=dt, model=model)
                state, prop, _, thr_eff, i_batt = quadcopter_model_block(state, prop, thr_cmd, True, dt=dt, model=model)
                t_act = float(np.hypot(state[3], state[4]))
                if (t_cmd > t_env * t_max) or (t_act > 0.96 * t_max) or (not _check_prop_margins(thr_cmd, thr_eff, i_batt, model=model)):
                    ok = False
                t_arr.append(t)
                vx_arr.append(state[6])
                tilt_cmd_arr.append(np.degrees(t_cmd))
                tilt_act_arr.append(np.degrees(t_act))
                thr_hi.append(float(np.max(thr_eff)))
                thr_lo.append(float(np.min(thr_eff)))
                ib_arr.append(i_batt)
            vx_arr = np.array(vx_arr)
            if np.max(vx_arr) > 1.12 * p_xy or np.min(vx_arr) < -0.15 * p_xy:
                ok = False
            return ok, {"t": np.array(t_arr), "vx": vx_arr, "tilt_cmd": np.array(tilt_cmd_arr),
                  "tilt_act": np.array(tilt_act_arr), "thr_hi": np.array(thr_hi),
                  "thr_lo": np.array(thr_lo), "i_batt": np.array(ib_arr)}
        kd_hi = min(4.0, (g_acc * t_max / max(p_xy, 0.5)) * 1.15)
        kd_opt, log_kd = _bisect_max(sim_kd, 0.25, kd_hi, n_iter=10)
        # ---- Sub-Step 2: Derive settings.KP_POS (Reference Waypoint Step using derived settings.KD_POS) ----
        def sim_kp(kp_cand):
            settings.KP_POS, settings.KD_POS = float(kp_cand), float(kd_opt)
            state, prop, a_hat = _init_airborne_nom_hover(model=model)
            ok = True
            t_arr, x_arr, tilt_act_arr, thr_hi, thr_lo, ib_arr = [], [], [], [], [], []
            for k in range(int(round(6.5 / dt))):
                t = k * dt
                x_ref = pos_step if t >= 0.3 else 0.0
                cmd = np.array([x_ref, 0.0, -10.0, 0.0, 0.0, 0.0])
                rc, pc = waypoint_controller(settings, cmd, state, model=model)
                t_cmd = float(np.hypot(rc, pc))
                thr_cmd, a_hat = flight_controller(settings, -10.0, rc, pc, 0.0, state, float(prop[n_rot + 1]), a_hat, dt=dt, model=model)
                state, prop, _, thr_eff, i_batt = quadcopter_model_block(state, prop, thr_cmd, True, dt=dt, model=model)
                t_act = float(np.hypot(state[3], state[4]))
                if (t_cmd > t_env * t_max) or (t_act > 0.96 * t_max) or (not _check_prop_margins(thr_cmd, thr_eff, i_batt, model=model)):
                    ok = False
                t_arr.append(t)
                x_arr.append(state[0])
                tilt_act_arr.append(np.degrees(t_act))
                thr_hi.append(float(np.max(thr_eff)))
                thr_lo.append(float(np.min(thr_eff)))
                ib_arr.append(i_batt)
            x_arr = np.array(x_arr)
            if np.max(x_arr) > 1.08 * pos_step:
                ok = False
            return ok, {"t": np.array(t_arr), "x": x_arr, "tilt_act": np.array(tilt_act_arr),
                  "thr_hi": np.array(thr_hi), "thr_lo": np.array(thr_lo), "i_batt": np.array(ib_arr)}
        kp_hi = min(kd_opt**2 / (4.0 * z_min**2), (w_bw_att / 3.5)**2)
        kp_lo = min(0.10, 0.5 * kp_hi)
        kp_opt, log_kp = _bisect_max(sim_kp, kp_lo, max(kp_lo + 0.02, kp_hi), n_iter=10)
        # ---- Sub-Step 3: Derive settings.PILOT_CLIMB_SPEED (Climb + Stop WHILE Cruising Forward) ----
        def sim_climb(vc_cand):
            settings.KP_POS, settings.KD_POS = 0.0, float(kd_opt)
            state, prop, a_hat = _init_airborne_nom_hover(model=model)
            ok = True
            z_tgt = -10.0
            t_arr, vc_arr, thr_hi, thr_lo, ib_arr = [], [], [], [], []
            for k in range(int(round(5.0 / dt))):
                t = k * dt
                if 1.5 <= t < 4.0:
                    z_tgt -= vc_cand * dt
                cmd = np.array([state[0], state[1], z_tgt, p_xy, 0.0, 0.0])
                rc, pc = waypoint_controller(settings, cmd, state, model=model)
                thr_cmd, a_hat = flight_controller(settings, z_tgt, rc, pc, 0.0, state, float(prop[n_rot + 1]), a_hat, dt=dt, model=model)
                state, prop, _, thr_eff, i_batt = quadcopter_model_block(state, prop, thr_cmd, True, dt=dt, model=model)
                if t >= 1.5 and (not _check_prop_margins(thr_cmd, thr_eff, i_batt, model=model)):
                    ok = False
                t_arr.append(t)
                vc_arr.append(-state[8])
                thr_hi.append(float(np.max(thr_eff)))
                thr_lo.append(float(np.min(thr_eff)))
                ib_arr.append(i_batt)
            vc_arr = np.array(vc_arr)
            if np.max(vc_arr[int(round(2.0 / dt)):int(round(4.0 / dt))]) < 0.85 * vc_cand:
                ok = False
            return ok, {"t": np.array(t_arr), "v_climb": vc_arr, "thr_hi": np.array(thr_hi),
                  "thr_lo": np.array(thr_lo), "i_batt": np.array(ib_arr)}
        vc_hi = max(0.5, min(float(vz_max), 4.0))
        vc_opt, log_vc = _bisect_max(sim_climb, 0.15, vc_hi, n_iter=10)
        # ---- Sub-Step 4: Derive settings.YAW_RATE_MAX (Piloted Full-Stick Yaw Ramp + Stop) ----
        yaw_kp_eff = max(float(settings.K_YAW[0]) / max(float(settings.K_YAW[1]), 1e-6), 1e-3)
        def sim_yaw(r_cand):
            settings.YAW_RATE_MAX = float(r_cand)
            state, prop, a_hat = _init_airborne_nom_hover(model=model)
            ok = True
            yaw_tgt = 0.0
            t_arr, r_arr, thr_hi, thr_lo, ib_arr = [], [], [], [], []
            for k in range(int(round(3.8 / dt))):
                t = k * dt
                if 0.3 <= t < 2.3:
                    yaw_tgt += r_cand * dt
                    err = (yaw_tgt - state[5] + np.pi) % (2.0 * np.pi) - np.pi
                    yaw_tgt = state[5] + float(np.clip(err, -r_cand / yaw_kp_eff, r_cand / yaw_kp_eff))
                thr_cmd, a_hat = flight_controller(settings, -10.0, 0.0, 0.0, yaw_tgt, state, float(prop[n_rot + 1]), a_hat, dt=dt, model=model)
                state, prop, _, thr_eff, i_batt = quadcopter_model_block(state, prop, thr_cmd, True, dt=dt, model=model)
                if not _check_prop_margins(thr_cmd, thr_eff, i_batt, model=model):
                    ok = False
                t_arr.append(t)
                r_arr.append(np.degrees(state[11]))
                thr_hi.append(float(np.max(thr_eff)))
                thr_lo.append(float(np.min(thr_eff)))
                ib_arr.append(i_batt)
            r_arr = np.array(r_arr)
            if np.max(r_arr[int(round(0.6 / dt)):int(round(2.3 / dt))]) < 0.85 * np.degrees(r_cand):
                ok = False
            return ok, {"t": np.array(t_arr), "r_deg": r_arr, "thr_hi": np.array(thr_hi),
                  "thr_lo": np.array(thr_lo), "i_batt": np.array(ib_arr)}
        rmax_opt, log_yaw = _bisect_max(sim_yaw, np.radians(3.0), np.radians(90.0), n_iter=10)
    finally:
        settings.KP_POS, settings.KD_POS, settings.PILOT_CLIMB_SPEED, settings.YAW_RATE_MAX = saved
    return {
            "KD_POS": float(kd_opt), "KP_POS": float(kp_opt),
            "PILOT_CLIMB_SPEED": float(vc_opt), "YAW_RATE_MAX": float(rmax_opt),
            "zeta_pos": float(kd_opt / (2.0 * np.sqrt(max(kp_opt, 1e-9)))),
            "logs": {"kd": log_kd, "kp": log_kp, "climb": log_vc, "yaw": log_yaw},
    }
