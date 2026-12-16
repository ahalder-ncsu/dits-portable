"""NED/FRD rigid-body kinematics, RK4, and ground contact."""

import numpy as np
from .aircraft import (
    IXX,
    IYY,
    IZZ,
    MASS,
)
from .aircraft_inputs import (
    DRAG_K,
    DT,
    G,
    N_ROTORS,
    POS_X,
    POS_Y,
    ROT_DIR,
    TAU_SLIDE,
)


def state_parser(state):
    return state[0:3], state[3:6], state[6:9], state[9:12]


def prop_parser(prop_state, n_rotors=None):
    n = (len(prop_state) - 3) if n_rotors is None else n_rotors
    return (
            prop_state[0:n],
            float(prop_state[n]),
            float(prop_state[n + 1]),
            float(prop_state[n + 2]),
    )


def dynamics_6dof_wrench(state, total_thrust_n, tau_nm, *, model=None, env=None, t=0.0):
    """Evaluate 6-DOF rigid-body derivative from total upward FRD thrust and body torque vector."""
    xyz, euler, vel, pqr = state_parser(state)
    p, q, r = pqr
    R, W = euler_to_rotmat(euler)
    mass = MASS if model is None else model.MASS
    ixx = IXX if model is None else model.IXX
    iyy = IYY if model is None else model.IYY
    izz = IZZ if model is None else model.IZZ
    drag_k = DRAG_K if model is None else model.DRAG_K
    g_acc = G if model is None else model.G
    vel_air = vel if env is None else (vel - env.wind_at(xyz, t))
    accel = (R @ np.array([0.0, 0.0, -float(total_thrust_n)]) - drag_k * np.linalg.norm(vel_air) * vel_air) / mass + np.array([0.0, 0.0, g_acc])
    euler_dot = W @ pqr
    dp = (float(tau_nm[0]) - (izz - iyy) * q * r) / ixx
    dq = (float(tau_nm[1]) - (ixx - izz) * p * r) / iyy
    dr = (float(tau_nm[2]) - (iyy - ixx) * p * q) / izz
    return np.concatenate([vel, euler_dot, accel, [dp, dq, dr]])


def dynamics_6dof(state, F_rotors, Q_rotors, *, model=None, env=None, t=0.0):
    px = POS_X if model is None else model.POS_X
    py = POS_Y if model is None else model.POS_Y
    rdir = ROT_DIR if model is None else model.ROT_DIR
    F_total = np.sum(F_rotors)
    tau = np.array([
            -np.dot(py, F_rotors),
            np.dot(px, F_rotors),
            np.dot(rdir, Q_rotors),
    ])
    return dynamics_6dof_wrench(state, F_total, tau, model=model, env=env, t=t)


def _integrate_rk4(deriv_fn, state, dt):
    k1 = deriv_fn(state, 0.0)
    k2 = deriv_fn(state + 0.5 * dt * k1, 0.5 * dt)
    k3 = deriv_fn(state + 0.5 * dt * k2, 0.5 * dt)
    k4 = deriv_fn(state + dt * k3, dt)
    return state + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)


def step_6dof_rk4(state, F_rotors, Q_rotors, *, dt=DT, model=None, env=None, t=0.0):
    return _integrate_rk4(
        lambda s, off: dynamics_6dof(s, F_rotors, Q_rotors, model=model, env=env, t=t + off),
        state,
        dt,
    )


def step_6dof_wrenches(state, total_thrust_n, moments_nm, *, dt=DT, model=None, env=None, t=0.0):
    """Integrate 6-DOF dynamics directly from measured thrust (N) and body moments (N*m)."""
    return _integrate_rk4(
        lambda s, off: dynamics_6dof_wrench(s, total_thrust_n, moments_nm, model=model, env=env, t=t + off),
        state,
        dt,
    )


def euler_to_rotmat(euler):
    phi, theta, psi = euler[0], euler[1], euler[2]
    c_ph, s_ph = np.cos(phi), np.sin(phi)
    c_th, s_th = np.cos(theta), np.sin(theta)
    c_ps, s_ps = np.cos(psi), np.sin(psi)
    R321 = np.array([
            [c_ps * c_th, c_ps * s_th * s_ph - s_ps * c_ph, c_ps * s_th * c_ph + s_ps * s_ph],
            [s_ps * c_th, s_ps * s_th * s_ph + c_ps * c_ph, s_ps * s_th * c_ph - c_ps * s_ph],
            [-s_th, c_th * s_ph, c_th * c_ph],
    ])
    c_th_safe = np.copysign(max(abs(c_th), 1e-4), c_th)
    tan_th_safe = s_th / c_th_safe
    W21 = np.array([
            [1.0, s_ph * tan_th_safe, c_ph * tan_th_safe],
            [0.0, c_ph, -s_ph],
            [0.0, s_ph / c_th_safe, c_ph / c_th_safe],
    ])
    return R321, W21


def ground_model(state_raw, armed, *, dt=DT, ground_z=0.0, model=None):
    tau_slide = TAU_SLIDE if model is None else model.TAU_SLIDE
    state_filtered = state_raw.copy()
    if state_filtered[2] >= ground_z:
        state_filtered[2] = min(ground_z, state_filtered[2])
        state_filtered[8] = min(0.0, state_filtered[8])
        state_filtered[3:5] = 0.0
        state_filtered[9:11] = 0.0
        if not armed:
            state_filtered[11] = 0.0
        state_filtered[6:8] *= np.exp(-dt / tau_slide)
    return state_filtered
