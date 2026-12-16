"""Reference aircraft inputs and derived physical constants."""

import numpy as np


MASS_INPUT = 24.76  # total drone mass (kg)

IXX_INPUT = 2.7132  # roll inertia Ixx (kg*m^2)

IYY_INPUT = 4.6429  # pitch inertia Iyy (kg*m^2)

IZZ_INPUT = 6.6381  # yaw inertia Izz (kg*m^2)

ROTOR_POS = [
    [ 0.7549,  0.4005],
    [ 0.7549, -0.4005],
    [ 0.2516,  0.4005],
    [ 0.2516, -0.4005],
    [-0.2516,  0.4005],
    [-0.2516, -0.4005],
    [-0.7549,  0.4005],
    [-0.7549, -0.4005],
]

ROTOR_ROT = [-1, 1, 1, -1, -1, 1, 1, -1]

BATT_NS = 12

V_PACK_NOM = BATT_NS * 3.6

CELL_V_MAX = 4.08

CELL_V_MIN = 2.72

BATT_E_DENSITY = 180.0

BATT_MASS = 4.8

BATT_C_RATE = 10.0

BATT_EFF = 1.0

CELL_IR = 4 / 1000.0

BATT_IR = BATT_NS * CELL_IR

ESC_EFF = 0.8

ESC_I_MAX = 100.0

ESC_PHASE_I_MAX = 100.0

ESC_THROTTLE_CUTOFF = 0.20  # T-Motor ESC shuts off motor drive below 20% throttle

MIXER_THROTTLE_MIN  = 0.22  # armed allocator idle floor (keeps motors above cutoff)

MOTOR_KV = 260.0

MOTOR_EFF = 0.94

MOTOR_I_MAX = 52.0

MOTOR_I_IDLE = 1.5

ROTOR_D = 18.0 * 0.0254

ROTOR_PITCH = 5.9 * 0.0254

NB = 2

BLADE_MASS = 32.0 / 2.0 / 1000.0

ROTOR_AR = 7

LIFT_TO_DRAG = 5.0

DRAG_REF_SPEED = 3.0

PILOT_XY_SPEED = 3.0          # target horizontal cruise speed (m/s)

TILT_MAX = np.radians(25.0)   # hard safety tilt limit (rad)

LOW_RPM = 1000.0

ALPHA_ROLL  = 0.5

ALPHA_PITCH = 0.5

ALPHA_YAW   = 0.5

ALPHA_ALT   = 0.5

CTRL_DELAY_S     = 0.015  # unmodeled IMU/EKF2/DShot/ESC digital transport delay (s)

VIB_FREQ_HZ      = 25.0   # motor/arm vibration floor for |T| and |KS| roll-off (Hz)

VIB_GYRO_AMP     = 0.05   # assumed high-freq sensor vibration amplitude (rad/s or m/s)

DISK_MARGIN_MIN  = 0.60   # hard balanced disk margin floor (>=0.60 -> ~5.4 dB & 33.4 deg)

DRP_MAX_DB       = 4.5    # hard disturbance rejection peak ceiling (dB)

DAMPING_MIN      = 0.65   # hard minimum dominant damping ratio

DAMPING_MAX      = 0.90   # hard maximum effective damping ratio (prevents sluggishness)

THR_ENV_MAX      = 0.85   # max allowed single-motor throttle during step tests (15% margin)

THR_ENV_MIN      = max(0.25, MIXER_THROTTLE_MIN + 0.03)  # lower design margin above 20% cutoff

BATT_I_ENV_FRAC  = 0.90   # max fraction of BATT_I_MAX allowed during step tests

TILT_ENV_FRAC    = 0.90   # target max commanded tilt fraction of TILT_MAX for accel/stop

POS_STEP_REF_M   = 3.0    # reference waypoint step size (m) used to verify KP_POS

ZETA_POS_MIN     = 0.80   # minimum outer horizontal position damping ratio

_ROTOR_POS_ARR = np.asarray(ROTOR_POS, dtype=float)

if _ROTOR_POS_ARR.ndim != 2 or _ROTOR_POS_ARR.shape[1] != 2:
  raise ValueError(f"ROTOR_POS must be (N, 2); got {_ROTOR_POS_ARR.shape}.")

if len(_ROTOR_POS_ARR) != len(ROTOR_ROT):
  raise ValueError("Mismatch between ROTOR_POS and ROTOR_ROT lengths.")

if not all(d in (-1, 1) for d in ROTOR_ROT):
  raise ValueError("ROTOR_ROT entries must be +1 (CCW) or -1 (CW).")

N_ROTORS = len(ROTOR_ROT)

ROT_DIR = np.array(ROTOR_ROT, dtype=float)

POS_X = _ROTOR_POS_ARR[:, 0].copy()

POS_Y = _ROTOR_POS_ARR[:, 1].copy()

ARM_LENGTHS = np.hypot(POS_X, POS_Y)

ROTOR_R = ROTOR_D / 2.0

DISK_AREA = np.pi * ROTOR_R**2

V_PACK_MAX = BATT_NS * CELL_V_MAX

V_PACK_MIN = BATT_NS * CELL_V_MIN

BATT_CAP = (BATT_E_DENSITY * BATT_MASS) / V_PACK_NOM

BATT_I_MAX = BATT_C_RATE * BATT_CAP

I_ROTOR = NB / 3.0 * BLADE_MASS * ROTOR_R**2

I_MAX_MOTOR = min(MOTOR_I_MAX, ESC_PHASE_I_MAX)

I_MAX_ESC_INPUT = ESC_I_MAX

OMEGA_LOW = LOW_RPM * 2.0 * np.pi / 60.0

A_SOUND = 343.0

M_TIP_MAX = 0.6

OMEGA_TIP_LIMIT = M_TIP_MAX * A_SOUND / ROTOR_R

RPM_TIP_LIMIT = OMEGA_TIP_LIMIT * 60.0 / (2.0 * np.pi)

DT = 0.01

G = 9.81

RHO = 1.225

if LIFT_TO_DRAG <= 0 or DRAG_REF_SPEED <= 0:
  raise ValueError("LIFT_TO_DRAG and DRAG_REF_SPEED must be positive")

DRAG_K = MASS_INPUT * G / (LIFT_TO_DRAG * DRAG_REF_SPEED**2)

TAU_SLIDE = 0.1

KE = 60.0 / (2.0 * np.pi * MOTOR_KV)

KT = KE

RM = V_PACK_MAX * (1.0 - MOTOR_EFF) / MOTOR_I_MAX

OCV_POLY = [228.09195414, -814.03660523, 1131.07816550, -747.87706074,
            208.74429503, 9.48947224, -20.04740766, 6.19746183, 2.53137897]

_soc_grid = np.linspace(0., 1., 10001)

_ocv_grid = np.polyval(OCV_POLY, _soc_grid)

if np.any(np.diff(_ocv_grid) <= 0) or not (_ocv_grid[0] <= CELL_V_MIN < CELL_V_MAX <= _ocv_grid[-1]):
  raise ValueError("Battery voltage window must lie within the monotonic OCV fit")

DOD_START = float(1.0 - np.interp(CELL_V_MAX, _ocv_grid, _soc_grid))

DOD_END = float(1.0 - np.interp(CELL_V_MIN, _ocv_grid, _soc_grid))

DOD_NOM = float(1.0 - np.interp(np.clip(V_PACK_NOM / BATT_NS, CELL_V_MIN, CELL_V_MAX), _ocv_grid, _soc_grid))

BATT_USABLE_CAP = BATT_CAP * (DOD_END - DOD_START)

ROTOR_CLA = 2 * 3.14

ROTOR_CD0 = 0.01

ROTOR_K = 1.1

# Per-rotor BEMT calibration multipliers from 45 V static bench tests (30%-60% throttle):
# Rotors 1, 3, 5 (indices 0, 2, 4) vs. Rotors 2, 4, 6, 7, 8, with +10% thrust margin
# so arming starts safely below real hover RPM while PD altitude/attitude takes over.
# (Original nominal Stage 1 inputs are preserved in ae352/aircraft_inputs_original.py.)
ROTOR_CT_SCALE = np.array([1.53289, 1.911972, 1.53289, 1.911972, 1.53289, 1.911972, 1.911972, 1.911972])

ROTOR_CP_SCALE = np.array([1.894434, 1.974296, 1.894434, 1.974296, 1.894434, 1.974296, 1.974296, 1.974296])

BEMT_ITERS = 5

MU_MAX = 0.5

LAMBDA_CLIMB_MAX = 0.5
