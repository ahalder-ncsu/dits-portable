"""Waypoint tracking and actuator-augmented flight control."""

import numpy as np
from .aircraft import (
    IXX,
    IYY,
    IZZ,
    MASS,
)
from .aircraft_inputs import (
    DT,
    G,
    N_ROTORS,
    TILT_MAX,
)
from .allocation import (
    _allocate,
)
from .dynamics import (
    state_parser,
)


def flight_controller(settings, z_cmd, roll_cmd, pitch_cmd, yaw_cmd, state, v_batt, a_hat=None, *, dt=DT, model=None):
    """Actuator-Augmented LQ inner loop (zero gyro differentiation).
    in:  z_cmd, roll_cmd, pitch_cmd, yaw_cmd, state (12), v_batt (V), a_hat (4)
    out: throttles (N), a_hat_next (4)
    """
    throttles, a_hat_next, _ = _flight_controller(
        settings, z_cmd, roll_cmd, pitch_cmd, yaw_cmd, state, v_batt, a_hat, dt=dt, model=model,
    )
    return throttles, a_hat_next


def _flight_controller(settings, z_cmd, roll_cmd, pitch_cmd, yaw_cmd, state, v_batt, a_hat=None, *, dt=DT, flags=None, trace=None, model=None):
    mass = MASS if model is None else model.MASS
    ixx = IXX if model is None else model.IXX
    iyy = IYY if model is None else model.IYY
    izz = IZZ if model is None else model.IZZ
    g_acc = G if model is None else model.G
    xyz, euler, vel, pqr = state_parser(state)
    roll, pitch, yaw = euler
    p, q, r = pqr
    if a_hat is None:
        a_hat = np.zeros(4)
    u_z = settings.K_ALT[0] * (z_cmd - xyz[2]) - settings.K_ALT[1] * vel[2] - settings.K_ALT[2] * a_hat[0]
    u_p = settings.K_ROLL[0] * (roll_cmd - roll) - settings.K_ROLL[1] * p - settings.K_ROLL[2] * a_hat[1]
    u_q = settings.K_PITCH[0] * (pitch_cmd - pitch) - settings.K_PITCH[1] * q - settings.K_PITCH[2] * a_hat[2]
    yaw_err = (yaw_cmd - yaw + np.pi) % (2.0 * np.pi) - np.pi
    yaw_err_lim = settings.YAW_RATE_MAX * settings.K_YAW[1] / max(settings.K_YAW[0], 1e-6)
    yaw_err_sat = float(np.clip(yaw_err, -yaw_err_lim, yaw_err_lim))
    u_r = settings.K_YAW[0] * yaw_err_sat - settings.K_YAW[1] * r - settings.K_YAW[2] * a_hat[3]
    cos_tilt = float(np.cos(roll) * np.cos(pitch))
    tilt_factor = max(0.5, cos_tilt)
    thrust = mass * (g_acc - u_z) / tilt_factor
    T_z = max(0.0, thrust)
    if flags is not None:
        if yaw_err_sat != yaw_err:
            flags.add("yaw_error")
        if tilt_factor != cos_tilt:
            flags.add("tilt_compensation")
        if T_z != thrust:
            flags.add("thrust_floor")
    u_z_eff = g_acc - (T_z * tilt_factor) / mass
    decay = float(np.exp(-dt / max(settings.TAU_ACT, 1e-4)))
    u_eff = np.array([u_z_eff, u_p, u_q, u_r])
    a_hat_next = decay * a_hat + (1.0 - decay) * u_eff
    T_cmd = np.array([T_z, ixx * u_p, iyy * u_q, izz * u_r])
    if trace is not None:
        trace.update(yaw_error=yaw_err, yaw_limited=yaw_err_sat, cos_tilt=cos_tilt,
                     tilt_factor=tilt_factor, thrust=thrust, decay=decay,
                     control=[u_z, u_p, u_q, u_r], effective=u_eff,
                     estimate=a_hat_next, wrench=T_cmd)
    throttles = _allocate(T_cmd, v_batt, flags, trace=trace, model=model)
    return throttles, a_hat_next, T_cmd


def waypoint_controller(settings, cmd, state, *, tilt_max=None, model=None):
    return _waypoint_controller(settings, cmd, state, tilt_max=tilt_max, model=model)


def _waypoint_controller(settings, cmd, state, flags=None, *, trace=None, tilt_max=None, model=None):
    g_acc = G if model is None else model.G
    t_lim = TILT_MAX if model is None else model.TILT_MAX
    xyz, euler, vel, pqr = state_parser(state)
    ax = settings.KP_POS * (cmd[0] - xyz[0]) + settings.KD_POS * (cmd[3] - vel[0])
    ay = settings.KP_POS * (cmd[1] - xyz[1]) + settings.KD_POS * (cmd[4] - vel[1])
    c_yaw, s_yaw = np.cos(euler[2]), np.sin(euler[2])
    pitch_cmd = -(ax * c_yaw + ay * s_yaw) / g_acc
    roll_cmd = (-ax * s_yaw + ay * c_yaw) / g_acc
    tilt = np.hypot(roll_cmd, pitch_cmd)
    tilt_limit = t_lim if tilt_max is None else float(tilt_max)
    if trace is not None:
        trace.update(ax=ax, ay=ay, raw_roll=roll_cmd, raw_pitch=pitch_cmd, tilt=tilt)
    if tilt > tilt_limit:
        if flags is not None:
            flags.add("waypoint_tilt")
        roll_cmd *= tilt_limit / tilt
        pitch_cmd *= tilt_limit / tilt
    if trace is not None:
        trace.update(roll=roll_cmd, pitch=pitch_cmd)
    return roll_cmd, pitch_cmd


def manual_controller_block(settings, cmd, armed, state, v_batt, a_hat=None, *, dt=DT, trace=None, tilt_max=None, model=None):
    n_rot = N_ROTORS if model is None else model.N_ROTORS
    if not armed:
        return np.zeros(n_rot), np.zeros(4)
    roll_cmd, pitch_cmd = _waypoint_controller(settings, cmd, state, trace=trace, tilt_max=tilt_max, model=model)
    throttle, estimate, _ = _flight_controller(
        settings, cmd[2], roll_cmd, pitch_cmd, cmd[5], state, v_batt, a_hat, dt=dt, trace=trace, model=model,
    )
    return throttle, estimate
