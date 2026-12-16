"""Collective, roll/pitch, and yaw allocation in priority order."""

import numpy as np
from .aircraft import (
    KF_HOVER,
    KQ_HOVER,
    MIXER_PINV,
    OMEGA_MAX_STATIC,
)
from .aircraft_inputs import (
    BATT_I_MAX,
    ESC_EFF,
    I_MAX_ESC_INPUT,
    I_MAX_MOTOR,
    KE,
    KT,
    MIXER_THROTTLE_MIN,
    N_ROTORS,
    OMEGA_TIP_LIMIT,
    RM,
)


def allocation_matrix(T_cmd, v_batt, *, model=None):
    """Static inverse mixer with collective -> roll/pitch -> yaw priority and
    lower idle floor (MIXER_THROTTLE_MIN) to prevent mid-air T-Motor ESC cutoff.
    """
    return _allocate(T_cmd, v_batt, model=model)


def _allocate(T_cmd, v_batt, flags=None, *, trace=None, model=None):
    v = max(float(v_batt), 1e-6)
    wlim = min(OMEGA_TIP_LIMIT, OMEGA_MAX_STATIC) if model is None else min(model.OMEGA_TIP_LIMIT, model.OMEGA_MAX_STATIC)
    kf = np.asarray(KF_HOVER if model is None else model.KF_HOVER, dtype=float)
    kq = np.asarray(KQ_HOVER if model is None else model.KQ_HOVER, dtype=float)
    n_rot = N_ROTORS if model is None else model.N_ROTORS
    kt = KT if model is None else model.KT
    ke = KE if model is None else model.KE
    rm = RM if model is None else model.RM
    esc_eff = ESC_EFF if model is None else model.ESC_EFF
    i_max_m = I_MAX_MOTOR if model is None else model.I_MAX_MOTOR
    i_max_e = I_MAX_ESC_INPUT if model is None else model.I_MAX_ESC_INPUT
    batt_i_max = BATT_I_MAX if model is None else model.BATT_I_MAX
    thr_min = MIXER_THROTTLE_MIN if model is None else model.MIXER_THROTTLE_MIN
    pinv = MIXER_PINV if model is None else model.MIXER_PINV

    lo = np.zeros(n_rot, dtype=float)
    hi = np.full(n_rot, wlim, dtype=float)
    i_lim = min(i_max_e, batt_i_max / n_rot)
    for _ in range(12):
        w = 0.5 * (lo + hi)
        i = kq * w * w / kt
        vm = ke * w + rm * i
        ib = vm * i / (v * esc_eff)
        ok = (vm <= v) & (i <= i_max_m) & (ib <= i_lim)
        lo = np.where(ok, w, lo)
        hi = np.where(ok, hi, w)
    tmax = kf * lo * lo
    # Closed-form minimum spinning thrust corresponding to MIXER_THROTTLE_MIN at v_batt
    if thr_min > 0.0:
        a_q = rm * kq / kt
        idle_voltage = thr_min * v
        w_min = np.where(
            a_q > 1e-15,
            2.0 * idle_voltage / (ke + np.sqrt(ke**2 + 4.0 * a_q * idle_voltage)),
            idle_voltage / ke,
        )
        w_min = np.clip(w_min, 0.0, lo)
        tmin = kf * w_min * w_min
    else:
        tmin = np.zeros(n_rot, dtype=float)
    collective = float(np.clip(T_cmd[0], float(np.sum(tmin)), float(np.sum(tmax))))
    base = np.clip(pinv[:, 0] * collective, tmin, tmax)
    if flags is not None and collective != T_cmd[0]:
        flags.add("mixer_collective")

    def add_bounded(t, diff, flag):
        scale = 1.
        for ti, di, lo_i, hi_i in zip(t, diff, tmin, tmax):
            if di > 1e-12: scale = min(scale, (float(hi_i) - ti) / di)
            elif di < -1e-12:
                scale = min(scale, (float(lo_i) - ti) / di)
        if flags is not None and scale < 1.:
            flags.add(flag)
        scale = np.clip(scale, 0., 1.)
        if trace is not None:
            trace[flag + "_scale"] = scale
        return t + scale * diff
    thrust = add_bounded(base, pinv[:, 1:3] @ T_cmd[1:3], "mixer_roll_pitch")
    roll_pitch = thrust
    thrust = add_bounded(thrust, pinv[:, 3] * T_cmd[3], "mixer_yaw")
    omega = np.sqrt(np.maximum(0., thrust) / kf)
    Q = kq * omega**2
    throttle = (ke * omega + rm * Q / kt) / v
    clipped = np.clip(throttle, 0., 1.)
    if flags is not None and np.any(throttle != clipped):
        flags.add("mixer_throttle")
    if trace is not None:
        trace.update(omega_limit=lo, tmin=tmin, tmax=tmax, collective=collective,
                     base=base, roll_pitch=roll_pitch, rotor_thrust=thrust, omega=omega,
                     raw_throttle=throttle, throttle=clipped)
    return clipped
