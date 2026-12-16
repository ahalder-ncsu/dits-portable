"""Runtime QGC-aligned tuning bounds and CONDUIT anchor interpolation."""
from dataclasses import replace
import math

import numpy as np

from .aircraft_inputs import PILOT_XY_SPEED, TILT_MAX

# CONDUIT Stage 1 anchor gains [K1, K2, Ka] for (soft=0.0, nominal=0.5, crisp=1.0).
ANCHORS = {
    "alt": (
        (4.0846801809771325, 2.5592154639969715, 0.28065513951436977),
        (7.774821178388862, 3.5379260046441123, 0.09840698177789987),
        (15.446722934306264, 5.324045148614647, 0.14458608796153738),
    ),
    "roll": (
        (8.88892960214366, 3.5510806981814786, 0.08019541002689905),
        (20.076665637346544, 5.968624322378491, 0.18662818786550242),
        (32.63877579057197, 7.87414468471745, 0.16593774953323662),
    ),
    "pitch": (
        (9.012079365100982, 3.4561187369898194, 0.07723406447284142),
        (20.046716549479335, 5.798556682198129, 0.1741464676239835),
        (32.93381083804109, 7.75402182938071, 0.1669048751920816),
    ),
    "yaw": (
        (1.5239711669007647, 1.8472554170528865, 0.11657489117849171),
        (3.1245207998192592, 2.567008171997148, 0.05436313247958681),
        (6.007940723203323, 3.6156354620970252, 0.0878823714436808),
    ),
}

XY_SPEED_BOUNDS = (0.5, 5.0)
CLIMB_SPEED_BOUNDS = (0.1, 2.0)
YAW_RATE_RAD_BOUNDS = (math.radians(5.0), math.radians(45.0))
TILT_MAX_RAD_BOUNDS = (math.radians(5.0), math.radians(30.0))
DEFAULT_AUTOLAND_V = 36.0
AUTOLAND_V_BOUNDS = (0.0, 48.0)


def _clamp(value, lo, hi, fallback):
    if not math.isfinite(value):
        return fallback
    return min(hi, max(lo, float(value)))


def interpolate_anchor(axis, alpha):
    soft, nominal, crisp = (np.asarray(row, dtype=float) for row in ANCHORS[axis])
    a = _clamp(alpha, 0.0, 1.0, 0.5)
    if a <= 0.5:
        t = 2.0 * a
        return tuple(((1.0 - t) * soft + t * nominal).tolist())
    t = 2.0 * (a - 0.5)
    return tuple(((1.0 - t) * nominal + t * crisp).tolist())


def resolve_runtime_tuning(base_settings, *, alphas=(0.5, 0.5, 0.5, 0.5),
                           xy_max=PILOT_XY_SPEED, climb_max=None,
                           yaw_max_rad=None, tilt_max_rad=TILT_MAX,
                           autoland_v=DEFAULT_AUTOLAND_V):
    a_roll, a_pitch, a_yaw, a_alt = (_clamp(v, 0.0, 1.0, 0.5) for v in alphas)
    xy = _clamp(xy_max, *XY_SPEED_BOUNDS, PILOT_XY_SPEED)
    climb = _clamp(
        base_settings.PILOT_CLIMB_SPEED if climb_max is None else climb_max,
        *CLIMB_SPEED_BOUNDS, base_settings.PILOT_CLIMB_SPEED,
    )
    yaw_max = _clamp(
        base_settings.YAW_RATE_MAX if yaw_max_rad is None else yaw_max_rad,
        *YAW_RATE_RAD_BOUNDS, base_settings.YAW_RATE_MAX,
    )
    tilt_max = _clamp(tilt_max_rad, *TILT_MAX_RAD_BOUNDS, TILT_MAX)
    autoland_volts = _clamp(autoland_v, *AUTOLAND_V_BOUNDS, DEFAULT_AUTOLAND_V)
    nominal = (
        all(abs(a - 0.5) <= 1e-9 for a in (a_roll, a_pitch, a_yaw, a_alt))
        and abs(tilt_max - TILT_MAX) <= 1e-9
        and abs(yaw_max - base_settings.YAW_RATE_MAX) <= 1e-9
    )
    if nominal:
        tuned = replace(base_settings, PILOT_CLIMB_SPEED=climb)
    else:
        tuned = replace(
            base_settings,
            K_ROLL=interpolate_anchor("roll", a_roll),
            K_PITCH=interpolate_anchor("pitch", a_pitch),
            K_YAW=interpolate_anchor("yaw", a_yaw),
            K_ALT=interpolate_anchor("alt", a_alt),
            PILOT_CLIMB_SPEED=climb,
            YAW_RATE_MAX=yaw_max,
        )
    summary = {
        "alphas": [a_roll, a_pitch, a_yaw, a_alt],
        "xy_max": xy,
        "climb_max": climb,
        "yaw_max_deg": math.degrees(yaw_max),
        "tilt_max_deg": math.degrees(tilt_max),
        "autoland_v": autoland_volts,
    }
    return tuned, xy, tilt_max, summary
