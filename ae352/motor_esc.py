"""Frozen-load motor and ESC integration with electrical limits."""

import numpy as np
from .aircraft_inputs import (
    BATT_I_MAX,
    DT,
    ESC_EFF,
    ESC_THROTTLE_CUTOFF,
    I_MAX_ESC_INPUT,
    I_MAX_MOTOR,
    I_ROTOR,
    KE,
    KT,
    MOTOR_I_IDLE,
    OMEGA_TIP_LIMIT,
    RM,
)


def motor_esc_model(throttle_cmd, v_batt, omega_m, Q_aero, armed, *, dt=DT, model=None):
    """Frozen-load motor integration, non-regenerative ESC, independent current limits,
    and hard lower throttle cutoff (motors below ESC_THROTTLE_CUTOFF cut drive and coast).
    """
    kt = KT if model is None else model.KT
    ke = KE if model is None else model.KE
    rm = RM if model is None else model.RM
    i_idle = MOTOR_I_IDLE if model is None else model.MOTOR_I_IDLE
    i_rotor = I_ROTOR if model is None else model.I_ROTOR
    i_max_motor = I_MAX_MOTOR if model is None else model.I_MAX_MOTOR
    i_max_esc = I_MAX_ESC_INPUT if model is None else model.I_MAX_ESC_INPUT
    esc_eff = ESC_EFF if model is None else model.ESC_EFF
    w_tip = OMEGA_TIP_LIMIT if model is None else model.OMEGA_TIP_LIMIT
    thr_cut = ESC_THROTTLE_CUTOFF if model is None else model.ESC_THROTTLE_CUTOFF
    batt_i_max = BATT_I_MAX if model is None else model.BATT_I_MAX

    w = np.maximum(0.0, np.asarray(omega_m, dtype=float))
    load = np.maximum(0.0, Q_aero) + kt * i_idle * np.tanh(w / 5.0)
    a = load / i_rotor
    if not armed:
        return np.maximum(0.0, w - a * dt), np.zeros_like(w), np.zeros_like(w)
    v = max(1e-6, float(v_batt))
    w_floor = np.maximum(0.0, w - a * dt)
    emf = ke * w_floor
    d_motor = (emf + rm * i_max_motor) / v
    d_esc = (emf + np.sqrt(emf**2 + 4 * v * rm * esc_eff * i_max_esc)) / (2 * v)
    d_tip = (ke * w_tip + rm * load / kt) / v
    d = np.clip(np.minimum.reduce([throttle_cmd, d_motor, d_esc, d_tip]), 0., 1.)
    # T-Motor lower cutoff: ESC shuts off phase drive below ESC_THROTTLE_CUTOFF
    d = np.where(d < thr_cut, 0.0, d)
    def pack_bound(scale):
        duty = d * scale
        return np.sum(duty * np.maximum(0., (duty * v - emf) / rm) / esc_eff)
    if pack_bound(1.) > batt_i_max:
        lo, hi = 0., 1.
        for _ in range(16):
            mid = (lo + hi) / 2
            if pack_bound(mid) <= batt_i_max: lo = mid
            else: hi = mid
        d *= lo
        d = np.where(d < thr_cut, 0.0, d)
    vm = d * v
    w_on = vm / ke
    t_coast = np.divide(np.maximum(0., w - w_on), a,
                      out=np.full_like(w, np.inf), where=a > 0.)
    t_coast = np.where(w <= w_on, 0., np.minimum(dt, t_coast))
    t_coast = np.minimum(dt, t_coast)
    w_start = np.maximum(0., w - a * t_coast)
    t_power = dt - t_coast
    tau = i_rotor * rm / (kt * ke)
    w_ss = (vm - rm * load / kt) / ke
    ratio = np.divide(-w_ss, w_start - w_ss, out=np.ones_like(w),
                    where=(w_ss < 0.) & (w_start > w_ss))
    t_stop = -tau * np.log(np.clip(ratio, 1e-300, 1.))
    t_move = np.where(w_ss < 0., np.minimum(t_power, t_stop), t_power)
    decay = -np.expm1(-t_move / tau)
    w_end = np.maximum(0., w_start + (w_ss - w_start) * decay)
    w_end = np.where(t_move < t_power, 0., w_end)
    integral_w = w_ss * t_move + (w_start - w_ss) * tau * decay
    i_mean = np.maximum(0., (vm * t_power - ke * integral_w) / (rm * dt))
    i_batt = d * i_mean / esc_eff
    return w_end, i_batt, d
