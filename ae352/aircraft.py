"""Static propulsion limits, hover initialization, and mixer geometry."""

import numpy as np
from .aircraft_inputs import (
    BATT_IR,
    BATT_I_MAX,
    DISK_AREA,
    DOD_START,
    DRAG_K,
    ESC_EFF,
    G,
    IXX_INPUT,
    IYY_INPUT,
    IZZ_INPUT,
    I_MAX_ESC_INPUT,
    I_MAX_MOTOR,
    KE,
    KT,
    MASS_INPUT,
    MOTOR_I_IDLE,
    M_TIP_MAX,
    N_ROTORS,
    OMEGA_TIP_LIMIT,
    POS_X,
    POS_Y,
    RHO,
    RM,
    ROTOR_R,
    ROT_DIR,
    TILT_MAX,
    V_PACK_MAX,
    V_PACK_MIN,
)
from .battery import (
    battery_ocv_polynomial,
)
from .rotor import (
    bemt_coefficients,
    propeller_loads,
)


def mass_inertia():
    return float(MASS_INPUT), float(IXX_INPUT), float(IYY_INPUT), float(IZZ_INPUT)


def static_speed_constraints(v_batt, cp, pack_ocv=None):
    kq = max(float(cp) * RHO * DISK_AREA * ROTOR_R**3, 1e-15)
    v = max(float(v_batt), 1e-6)
    def motor_values(w):
        i = MOTOR_I_IDLE * np.tanh(w / 5.) + kq * w * w / KT
        vm = KE * w + RM * i
        return i, vm
    def solve(predicate):
        lo, hi = 0., max(OMEGA_TIP_LIMIT, V_PACK_MAX / KE)
        while predicate(hi) and hi < 1e7:
            hi *= 2.
        for _ in range(40):
            mid = (lo + hi) / 2.
            if predicate(mid): lo = mid
            else: hi = mid
        return lo
    def ib(w):
        i, vm = motor_values(w)
        return vm * i / (ESC_EFF * v)
    def loaded_voltage_ok(w):
        i, vm = motor_values(w)
        if pack_ocv is None:
            return vm <= v
        power = N_ROTORS * vm * i / ESC_EFF
        disc = pack_ocv**2 - 4. * BATT_IR * power
        if disc < 0.:
            return False
        terminal = (pack_ocv + np.sqrt(disc)) / 2.
        return vm <= terminal and terminal >= V_PACK_MIN
    def loaded_ib(w):
        if pack_ocv is None:
            return ib(w)
        i, vm = motor_values(w)
        power = N_ROTORS * vm * i / ESC_EFF
        disc = pack_ocv**2 - 4. * BATT_IR * power
        if disc < 0.:
            return np.inf
        return (power / N_ROTORS) / ((pack_ocv + np.sqrt(disc)) / 2.)
    return [(OMEGA_TIP_LIMIT, f"M_tip={M_TIP_MAX:.1f}"),
                    (solve(lambda w: motor_values(w)[0] <= I_MAX_MOTOR), "Motor/phase current"),
                    (solve(loaded_voltage_ok), "Pack voltage" if pack_ocv is None else "Loaded voltage/cutoff"),
                    (solve(lambda w: loaded_ib(w) <= I_MAX_ESC_INPUT), "ESC input current"),
                    (solve(lambda w: N_ROTORS * loaded_ib(w) <= BATT_I_MAX), "Pack current")]


def static_max_omega():
    ct0, cp0 = bemt_coefficients(np.zeros(N_ROTORS), np.zeros(N_ROTORS))
    limits = [min(static_speed_constraints(V_PACK_MAX, cp0[i], pack_ocv=V_PACK_MAX), key=lambda x: x[0])
              for i in range(N_ROTORS)]
    return min(limits, key=lambda x: x[0])


def max_speeds():
    ct0, cp0 = bemt_coefficients(np.zeros(N_ROTORS), np.zeros(N_ROTORS))
    omega_max, _ = static_max_omega()
    F_max_rotors, Q_max_rotors = propeller_loads(ct0, cp0, np.full(N_ROTORS, omega_max))
    T_max_total = float(np.sum(F_max_rotors))
    F_horiz = min(MASS * G * np.tan(TILT_MAX), np.sqrt(max(0.0, T_max_total**2 - (MASS * G)**2)))
    vx_max = vy_max = float(np.sqrt(F_horiz / DRAG_K))
    vz_max = float(np.sqrt(max(0.0, T_max_total - MASS * G) / DRAG_K))
    yaw_accel_max = float(0.5 * np.sum(Q_max_rotors) / IZZ)
    return vx_max, vy_max, vz_max, yaw_accel_max

MASS, IXX, IYY, IZZ = mass_inertia()

OMEGA_MAX_STATIC, MAX_LIMIT_NAME = static_max_omega()

RPM_MAX_STATIC = OMEGA_MAX_STATIC * 60.0 / (2.0 * np.pi)

VX_MAX, VY_MAX, VZ_MAX, YAW_ACCEL_MAX = max_speeds()


def initialize_hover():
    ct_hover, cp_hover = bemt_coefficients(np.zeros(N_ROTORS), np.zeros(N_ROTORS))
    kf_hover = ct_hover * RHO * DISK_AREA * ROTOR_R**2
    kq_hover = cp_hover * RHO * DISK_AREA * ROTOR_R**3
    mixer_b = np.vstack([np.ones(N_ROTORS), -POS_Y, POS_X, ROT_DIR * kq_hover / kf_hover])
    if np.linalg.matrix_rank(mixer_b) < 4:
        raise ValueError("Rotor layout cannot independently control all four axes")
    mixer_pinv = np.linalg.pinv(mixer_b)
    T_per_rotor = np.maximum(0.0, mixer_pinv[:, 0] * (MASS * G))
    omega_hover_req = np.sqrt(T_per_rotor / kf_hover)
    Q_hover_req = kq_hover * omega_hover_req**2
    V_motor_req = KE * omega_hover_req + (Q_hover_req / KT) * RM
    throttle_hover_req = float(np.mean(V_motor_req / V_PACK_MAX))
    omega_arm = np.minimum(omega_hover_req, OMEGA_MAX_STATIC)
    Q_arm = kq_hover * omega_arm**2
    V_motor_arm = KE * omega_arm + (Q_arm / KT) * RM
    throttle_arm = float(np.mean(np.clip(V_motor_arm / V_PACK_MAX, 0.0, 1.0)))
    state0 = np.zeros(12)
    prop_state0 = np.concatenate([
            omega_arm,
            [DOD_START, battery_ocv_polynomial(DOD_START), 0.0],
    ])
    return (
        state0, prop_state0, ct_hover, cp_hover, kf_hover, kq_hover,
        mixer_b, mixer_pinv, omega_hover_req, throttle_hover_req, omega_arm, throttle_arm,
    )

(STATE0, PROP_STATE0, CT_HOVER, CP_HOVER, KF_HOVER, KQ_HOVER,
 MIXER_B, MIXER_PINV, OMEGA_HOVER, THROTTLE_HOVER, OMEGA_ARM, THROTTLE_ARM) = initialize_hover()

RPM_HOVER = float(np.mean(OMEGA_HOVER) * 60.0 / (2.0 * np.pi))

RPM_ARM = float(np.mean(OMEGA_ARM) * 60.0 / (2.0 * np.pi))
