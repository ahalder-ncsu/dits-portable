"""Versioned aircraft configuration and explicit controller settings."""
from dataclasses import asdict, dataclass
import hashlib
import json
from pathlib import Path
import platform

import numpy as np

from . import aircraft, aircraft_inputs
from .mission import WAYPOINTS

SCHEMA_VERSION = 1
REFERENCE_SHA256 = "20c6fe238d7fb0cb5aee89062d257cf84c1e141c412ef26fae7b712487f23cb0"
MISSION_VERSION = "ae352-waypoints-v1"
CONVENTIONS = {
    "world_frame": "NED",
    "body_frame": "FRD",
    "units": "SI; Euler angles in rad; RPM fields in rev/min; waypoint yaw in deg",
    "spin_positive": "counterclockwise viewed from above",
    "rotor_ids": list(range(1, aircraft_inputs.N_ROTORS + 1)),
    "rigid_state": "x y z roll pitch yaw vx vy vz p q r".split(),
    "propulsion_state": ["rotor_rad_s", "depth_of_discharge", "terminal_voltage_v", "cutoff_latched"],
    "actuator_lag_state": ["altitude", "roll", "pitch", "yaw"],
    "gain_order": ["position_or_angle", "velocity_or_rate", "actuator_lag"],
}


@dataclass
class ControllerSettings:
    """Gains and actuator lag for a single simulation or optimizer invocation."""

    K_ROLL: tuple[float, float, float]
    K_PITCH: tuple[float, float, float]
    K_YAW: tuple[float, float, float]
    K_ALT: tuple[float, float, float]
    TAU_ACT: float
    KP_POS: float
    KD_POS: float
    PILOT_CLIMB_SPEED: float
    YAW_RATE_MAX: float


def json_ready(value):
    if isinstance(value, dict):
        return {key: json_ready(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [json_ready(item) for item in value]
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    return value


def aircraft_constants():
    return {
        name: json_ready(value)
        for module in (aircraft_inputs, aircraft)
        for name, value in vars(module).items()
        if name.isupper() and not name.startswith("_")
    }


def _version(payload):
    canonical = json.dumps(payload, sort_keys=True, separators=(",", ":"), allow_nan=False)
    return hashlib.sha256(canonical.encode()).hexdigest()


def export_configuration(path, settings, optimizer_diagnostics):
    import scipy

    payload = {
        "schema_version": SCHEMA_VERSION,
        "reference_sha256": REFERENCE_SHA256,
        "aircraft": aircraft_constants(),
        "controller": json_ready(asdict(settings)),
        "mission_version": MISSION_VERSION,
        "waypoints": WAYPOINTS.tolist(),
        "conventions": CONVENTIONS,
    }
    document = {
        **payload,
        "configuration_version": _version(payload),
        "provenance": {"python": platform.python_version(), "numpy": np.__version__, "scipy": scipy.__version__},
        "optimizer_diagnostics": json_ready(optimizer_diagnostics),
    }
    Path(path).write_text(json.dumps(document, indent=2, sort_keys=True, allow_nan=False) + "\n")
    return document["configuration_version"]


def load_configuration(path, *, expected_version=None):
    document = json.loads(Path(path).read_text())
    if not isinstance(document, dict) or document.get("schema_version") != SCHEMA_VERSION:
        raise ValueError("unsupported configuration schema")
    expected = {
        "schema_version": SCHEMA_VERSION,
        "reference_sha256": REFERENCE_SHA256,
        "mission_version": MISSION_VERSION,
        "waypoints": WAYPOINTS.tolist(),
        "conventions": CONVENTIONS,
    }
    if any(document.get(key) != value for key, value in expected.items()):
        raise ValueError("configuration does not match the reference mission or conventions")
    constants = document.get("aircraft")
    reference = aircraft_constants()
    if not isinstance(constants, dict) or constants.keys() != reference.keys():
        raise ValueError("configuration aircraft fields do not match the reference")
    for name, value in reference.items():
        # Derived constants (MIXER_PINV, PROP_STATE0, OMEGA_HOVER, etc.) can vary at ULP level across LAPACK/libm platforms.
        cand = constants[name]
        if isinstance(value, (int, float)) and isinstance(cand, (int, float)) and not isinstance(value, bool):
            matches = bool(np.isclose(cand, value, rtol=1e-12, atol=1e-12))
        elif isinstance(value, list) and isinstance(cand, list):
            try:
                arr_c = np.asarray(cand, dtype=float)
                arr_v = np.asarray(value, dtype=float)
                matches = arr_c.shape == arr_v.shape and bool(np.allclose(arr_c, arr_v, rtol=1e-12, atol=1e-12))
            except (TypeError, ValueError):
                matches = cand == value
        else:
            matches = cand == value
        if not matches:
            raise ValueError(f"configuration aircraft constant differs: {name}")

    gains = document.get("controller")
    if not isinstance(gains, dict) or gains.keys() != ControllerSettings.__dataclass_fields__.keys():
        raise ValueError("configuration controller fields do not match the schema")

    def validate_number(value):
        return type(value) in (int, float) and np.isfinite(value)

    for name, value in gains.items():
        if name.startswith("K_"):
            if not isinstance(value, list) or len(value) != 3 or not all(map(validate_number, value)):
                raise ValueError(f"expected three finite gains for {name}")
        elif not validate_number(value):
            raise ValueError(f"expected a finite number for {name}")

    payload = {**expected, "aircraft": constants, "controller": gains}
    version = _version(payload)
    if version != document.get("configuration_version") or (
        expected_version is not None and version != expected_version
    ):
        raise ValueError("configuration version does not match")
    return ControllerSettings(**{
        name: tuple(value) if name.startswith("K_") else value for name, value in gains.items()
    })
