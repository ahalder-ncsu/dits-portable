"""Live inputs, fixed-tick simulation, and reproducible flight recording."""

import json
from pathlib import Path
from uuid import uuid4

import numpy as np

from .aircraft import RPM_ARM, THROTTLE_ARM
from .aircraft_inputs import DT, N_ROTORS, PILOT_XY_SPEED
from .configuration import REFERENCE_SHA256
from .mission_suite import CONFIG_VERSION, initial_conditions, mission_commands
from .pilot import Pilot
from .recording import FlightRecorder
from .simulation import controller_tick
from .tuning import DEFAULT_AUTOLAND_V


class PilotSession:
    def __init__(self, settings, backend, cases, initial_case=None, *, provenance=None):
        self.backend = backend
        if callable(getattr(backend, "set_tuning", None)):
            backend.set_tuning(settings, autoland_v=DEFAULT_AUTOLAND_V)
        self.provenance = provenance or {}
        self.pilot = Pilot(settings)
        self.cases = cases
        self.case = initial_case or "T06/default"
        self.mode = "MISSION" if initial_case else "KEYBOARD"
        self.axes = (0.0,) * 4
        self.cmd_axes = (0.0,) * 4
        self._mission_prev = None
        self.recorder = None
        self.saved = None
        self.seq = 0
        self.generation = 0
        self.reset()

    def event(self, name, **details):
        if self.recorder is not None:
            self.events.append({"tick": self.seq, "event": name, **details})

    def reset(self):
        self.backend.reset()
        self.generation += 1
        if self.mode == "MISSION":
            definition, variant, z = self.cases[self.case]
            self.state, self.prop, self.voltage_bias = initial_conditions(definition, variant, z)
            self.mission = mission_commands(definition)
            self.duration = definition["ticks"]
        else:
            self.state, self.prop, self.voltage_bias = initial_conditions({"initial": "source"}, {}, 0)
            self.duration = None
        self.tick = self.armed_ticks = 0
        self.arm_enabled = self.armed = True
        self.pilot.target[:] = 0
        if self.mode == "MISSION":
            self.pilot.sync(self.state)
        self.rpm = np.full(N_ROTORS, RPM_ARM)
        self.throttle = np.full(N_ROTORS, THROTTLE_ARM)
        self.cmd_axes = (0.0,) * 4
        self._mission_prev = None
        self.current = 0.0
        self.event("reset", mode=self.mode, mission=self.case if self.mode == "MISSION" else None)

    def toggle_arm(self):
        self.arm_enabled = not self.armed and self.prop[-1] < 0.5
        self.armed = bool(self.arm_enabled)
        self.backend.reset()
        if self.armed:
            # Prime stopped/coasted motors above ESC self-start cutoff (see motor_esc_model).
            spindle = np.maximum(self.prop[:N_ROTORS], 250.0)
            if not np.array_equal(spindle, self.prop[:N_ROTORS]):
                self.prop[:N_ROTORS] = spindle
                self.rpm = spindle * (60.0 / (2.0 * np.pi))
            self.pilot.sync(self.state)
            if self.state[2] >= -0.02:
                self.pilot.target[2] = 0.0
        self.event("arm" if self.armed else "disarm")

    def select_mode(self, mode, case=None):
        if mode == "MISSION":
            self.case = case or self.case
            self.mode = mode
            self.reset()
        else:
            self.mode = mode
            self.duration = None
            self.voltage_bias = 0.0
            self.pilot.sync(self.state)

    @property
    def finished(self):
        return self.duration is not None and self.tick >= self.duration

    def step(self):
        if self.finished:
            return False
        if self.mode == "MISSION":
            command, mission_armed = self.mission(self.tick * DT)
            self.pilot.target[:] = [command[0], command[1], command[2], command[5]]
            yaw = float(self.state[5])
            cosine, sine = np.cos(yaw), np.sin(yaw)
            fwd_norm = float((command[3] * cosine + command[4] * sine) / PILOT_XY_SPEED)
            rgt_norm = float((-command[3] * sine + command[4] * cosine) / PILOT_XY_SPEED)
            if self._mission_prev is None:
                dwn = yaw_rate = 0.0
            else:
                prev_z, prev_yaw = self._mission_prev
                dwn = float((command[2] - prev_z) / DT)
                yaw_err = (command[5] - prev_yaw + np.pi) % (2 * np.pi) - np.pi
                yaw_rate = float(yaw_err / DT)
            self._mission_prev = (float(command[2]), float(command[5]))
            self.cmd_axes = (fwd_norm, rgt_norm, dwn, yaw_rate)
        else:
            command = self.pilot.command(self.state, *self.axes)
            mission_armed = True
            self.cmd_axes = tuple(float(x) for x in self.axes)
        armed = bool(self.arm_enabled and mission_armed)
        result = controller_tick(
            self.backend, self.state, self.prop, command, armed, self.seq,
            self.recorder, self.voltage_bias,
        )
        self.armed_ticks += bool(armed and self.prop[-1] < 0.5)
        self.state, self.prop = result.state, result.propulsion
        self.armed = bool(armed and self.prop[-1] < 0.5)
        self.rpm, self.throttle, self.current = result.rpm, result.throttle, result.current_a
        self.tick += 1
        self.seq += 1
        return True

    def start_recording(self):
        self.saved = None
        self.recorder = FlightRecorder()
        self.events = []
        self.seq = 0
        self.reset()

    def stop_recording(self):
        if self.recorder is not None:
            self.saved = self.recorder.arrays()
            self.recorder = None

    def save_recording(self, directory):
        self.stop_recording()
        if not self.saved:
            raise ValueError("Record at least one simulation tick before saving.")
        directory.mkdir(parents=True, exist_ok=True)
        output = directory / f"{uuid4()}.npz"
        metadata = {
            "schema_version": 1, "dt_s": DT, "configuration_version": CONFIG_VERSION,
            "reference_sha256": REFERENCE_SHA256, "backend": type(self.backend).__name__,
            "events": self.events, "run_id": output.stem, **self.provenance,
        }
        np.savez_compressed(output, **self.saved, flight_metadata=json.dumps(metadata))
        return output

    def telemetry(self):
        return [
            self.tick * DT, self.armed, bool(self.prop[-1] > 0.5),
            *self.state[:3], *self.state[6:9], *self.state[3:6],
            (1 - self.prop[-3]) * 100, self.prop[-2], self.current,
            *self.pilot.target[:3], self.armed_ticks * DT, *self.rpm, *self.throttle,
        ]


def reproduce_recording(path: Path, backend):
    """Run saved controller commands from the initial and explicit reset states."""
    with np.load(path, allow_pickle=False) as source:
        metadata = json.loads(source["flight_metadata"].item())
        if (metadata["schema_version"], metadata["dt_s"], metadata["configuration_version"],
            metadata["reference_sha256"]) != (1, DT, CONFIG_VERSION, REFERENCE_SHA256):
            raise ValueError("flight recording does not match the Stage 1 configuration")
        events = {}
        for entry in metadata["events"]:
            events.setdefault(entry["tick"], set()).add(entry["event"])
        recorder = FlightRecorder()
        for k, command in enumerate(source["cmd"]):
            actions = events.get(k, set())
            if k == 0 or "reset" in actions:
                state, prop = source["pre_state"][k], source["pre_propulsion"][k]
            if k == 0 or actions:
                backend.reset()
            bias = source["controller_v_batt"][k] - source["pre_propulsion"][k, -2]
            result = controller_tick(backend, state, prop, command, source["mission_armed"][k],
                                     k, recorder, bias)
            state, prop = result.state, result.propulsion
        return recorder.arrays()
