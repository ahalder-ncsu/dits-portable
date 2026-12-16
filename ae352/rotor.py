"""Blade element momentum theory and rotor forces and torques."""

import numpy as np
from .aircraft_inputs import (
    BEMT_ITERS,
    DISK_AREA,
    LAMBDA_CLIMB_MAX,
    MU_MAX,
    NB,
    N_ROTORS,
    POS_X,
    POS_Y,
    RHO,
    ROTOR_AR,
    ROTOR_CD0,
    ROTOR_CLA,
    ROTOR_CP_SCALE,
    ROTOR_CT_SCALE,
    ROTOR_D,
    ROTOR_K,
    ROTOR_PITCH,
    ROTOR_R,
)


def propeller_coefficients(vel_body, pqr, omega_m, *, model=None):
    px = POS_X if model is None else model.POS_X
    py = POS_Y if model is None else model.POS_Y
    rr = ROTOR_R if model is None else model.ROTOR_R
    Vx = vel_body[0] - pqr[2] * py
    Vy = vel_body[1] + pqr[2] * px
    Vz = vel_body[2] + pqr[0] * py - pqr[1] * px
    v_tip = np.maximum(omega_m * rr, 0.5)
    mu_sq = (Vx**2 + Vy**2) / v_tip**2
    lambda_c = -Vz / v_tip
    return mu_sq, lambda_c


def bemt_coefficients(mu_sq, lambda_c, iterations=None, *, model=None):
    iters = BEMT_ITERS if iterations is None else iterations
    if model is not None:
        iters = BEMT_ITERS if iterations is None else iterations
    mu_max = MU_MAX if model is None else model.MU_MAX
    nb = NB if model is None else model.NB
    ar = ROTOR_AR if model is None else model.ROTOR_AR
    pitch = ROTOR_PITCH if model is None else model.ROTOR_PITCH
    diam = ROTOR_D if model is None else model.ROTOR_D
    cla = ROTOR_CLA if model is None else model.ROTOR_CLA
    lmax = LAMBDA_CLIMB_MAX if model is None else model.LAMBDA_CLIMB_MAX
    rk = ROTOR_K if model is None else model.ROTOR_K
    cd0 = ROTOR_CD0 if model is None else model.ROTOR_CD0
    n_rot = N_ROTORS if model is None else model.N_ROTORS
    ct_scale = ROTOR_CT_SCALE if model is None else model.ROTOR_CT_SCALE
    cp_scale = ROTOR_CP_SCALE if model is None else model.ROTOR_CP_SCALE

    mu_sq = np.clip(np.asarray(mu_sq, dtype=float), 0., mu_max**2)
    sigma = nb / (np.pi * ar)
    theta_75 = np.arctan(0.42 * pitch / diam)
    a = 0.5 * sigma * cla * theta_75 / 3.0 * (1. + 1.5 * mu_sq)
    b = 0.25 * sigma * cla
    hover_i = 2 * a / (b + np.sqrt(b * b + 8 * a))
    lc = np.clip(lambda_c, -0.5 * hover_i, lmax)
    a_eff = np.maximum(0., a - b * lc)
    lo = np.zeros_like(a_eff)
    hi = a_eff / b
    li = np.minimum(hover_i, hi)
    for _ in range(iters):
        total = lc + li
        speed = np.sqrt(np.maximum(mu_sq + total**2, 1e-16))
        f = 2. * li * speed + b * li - a_eff
        df = 2. * speed + 2. * li * total / speed + b
        lo = np.where(f < 0., li, lo)
        hi = np.where(f > 0., li, hi)
        candidate = li - f / np.maximum(df, 1e-12)
        li = np.where(np.abs(f) < 1e-13, li,
                  np.where((candidate >= lo) & (candidate <= hi), candidate, 0.5 * (lo + hi)))
    ct = np.maximum(0., a_eff - b * li)
    cp = np.maximum(0., rk * li * ct + lc * ct +
                  sigma * cd0 / 8. * (1. + 4.65 * mu_sq))
    if ct.ndim == 1 and ct.shape[0] == n_rot:
        ct = ct * ct_scale
        cp = cp * cp_scale
    return ct, cp


def propeller_loads(ct, cp, omega, *, model=None):
    rho = RHO if model is None else model.RHO
    da = DISK_AREA if model is None else model.DISK_AREA
    rr = ROTOR_R if model is None else model.ROTOR_R
    q = rho * da * (omega * rr) ** 2
    return ct * q, cp * q * rr
