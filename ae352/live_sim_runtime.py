"""Fixed-tick adapter between the reference mission and the browser renderer."""

import json

import numpy as np
from .aircraft_inputs import DT, N_ROTORS
from .configuration import ControllerSettings
from .dynamics import state_parser
from .interfaces import ControllerInput, PythonReferenceController
from .mission import student_mission_commands
from .simulation import step_plant


class LiveSimulation:
    def __init__(self, configuration):
        # The exporter validates and pins this configuration before embedding it.
        self.controller = PythonReferenceController(ControllerSettings(**configuration["controller"]))
        self.initial_state = np.asarray(configuration["aircraft"]["STATE0"], dtype=float)
        self.initial_propulsion = np.asarray(configuration["aircraft"]["PROP_STATE0"], dtype=float)
        self.reset()

    def reset(self):
        self.controller.reset()
        self.state = self.initial_state.copy()
        self.propulsion = self.initial_propulsion.copy()
        self.tick = 0
        return self.snapshot()

    def advance(self, count):
        for _ in range(count):
            time = self.tick * DT
            command, armed_command = student_mission_commands(time)
            armed = bool(armed_command) and self.propulsion[N_ROTORS + 2] < 0.5
            position, attitude, velocity, body_rates = state_parser(self.state)
            control = self.controller.step(ControllerInput(
                seq_id=self.tick,
                timestamp_s=time,
                position_ned=tuple(position),
                attitude_rad=tuple(attitude),
                velocity_ned=tuple(velocity),
                body_rates_rad_s=tuple(body_rates),
                mission_cmd=tuple(command),
                v_batt=float(self.propulsion[N_ROTORS + 1]),
                armed=armed,
            ))
            result = step_plant(self.state, self.propulsion, control.throttles, armed)
            self.state, self.propulsion = result.state, result.propulsion
            self.tick += 1
        return self.snapshot()

    def snapshot(self):
        return json.dumps({
            "time": self.tick * DT,
            "pose": self.state[:6].tolist(),
            "rotor_rad_s": self.propulsion[:N_ROTORS].tolist(),
            "voltage": float(self.propulsion[N_ROTORS + 1]),
        }, allow_nan=False)
