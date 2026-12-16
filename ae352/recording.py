"""Backend-independent simulation truth and controller telemetry at 100 Hz."""

from dataclasses import dataclass
import json

import numpy as np

from .aircraft_inputs import DT
from .dynamics import prop_parser
from .interfaces import ControllerInput, ControllerOutput


@dataclass(frozen=True)
class PlantStep:
    state: np.ndarray
    propulsion: np.ndarray
    rpm: np.ndarray
    throttle: np.ndarray
    current_a: float
    rotor_thrust_n: np.ndarray
    rotor_torque_nm: np.ndarray


class FlightRecorder:
    """Record input at controller_t and the result of that tick at t."""

    def __init__(self):
        self._rows = {}

    def record(self, inp: ControllerInput, output: ControllerOutput,
               pre_propulsion: np.ndarray, result: PlantStep,
               round_trip_s: float, mission_armed: bool):
        _, dod, voltage, cutoff = prop_parser(result.propulsion)
        altitude = -inp.mission_cmd[2] if output.altitude_cmd_m is None else output.altitude_cmd_m
        yaw = inp.mission_cmd[5] if output.yaw_cmd_rad is None else output.yaw_cmd_rad
        sample = {
            "seq_id": inp.seq_id,
            "controller_t": inp.timestamp_s,
            "t": inp.timestamp_s + DT,
            "pre_state": (*inp.position_ned, *inp.attitude_rad, *inp.velocity_ned, *inp.body_rates_rad_s),
            "state": result.state,
            "pre_propulsion": pre_propulsion,
            "propulsion": result.propulsion,
            "cmd": inp.mission_cmd,
            "mission_armed": mission_armed,
            "armed": inp.armed,
            "battery_cutoff": bool(cutoff > 0.5),
            "controller_v_batt": inp.v_batt,
            "roll_pitch_cmd": (output.roll_cmd_rad, output.pitch_cmd_rad),
            "yaw_cmd_rad": yaw,
            "altitude_cmd_m": altitude,
            "wrench_cmd": (output.thrust_cmd_n, *output.moments_nm),
            "throttle_cmd": output.throttles,
            "a_hat": output.a_hat,
            "exec_time_s": output.exec_time_s,
            "communication_time_s": np.nan if output.communication_time_s is None else output.communication_time_s,
            "round_trip_s": round_trip_s,
            "saturation_flags": ",".join(sorted(output.saturation_flags)),
            "controller_status_flags": json.dumps(sorted(output.status_flags)),
            "rpm": result.rpm,
            "throttle": result.throttle,
            "rotor_thrust_n": result.rotor_thrust_n,
            "rotor_torque_nm": result.rotor_torque_nm,
            "i_batt": result.current_a,
            "v_batt": voltage,
            "soc": 100.0 * (1.0 - dod),
        }
        for key, value in sample.items():
            self._rows.setdefault(key, []).append(np.array(value, copy=True))

    def arrays(self):
        rows = {key: np.stack(values) for key, values in self._rows.items()}
        if rows:
            rows["battery_power_w"] = rows["v_batt"] * rows["i_batt"]
            rows["battery_energy_wh"] = np.cumsum(rows["battery_power_w"] * (DT / 3600))
        return rows
