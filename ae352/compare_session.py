"""Fixed-tick standalone comparison of two plants and a same-state controller."""
from dataclasses import dataclass, field

import numpy as np

from .aircraft_inputs import DT, N_ROTORS
from .interfaces import ControllerBackend, ControllerInput, ControllerOutput, PythonReferenceController
from .mission_suite import initial_conditions, mission_commands
from .pilot import Pilot
from .simulation import controller_input, step_plant
from .tuning import DEFAULT_AUTOLAND_V, resolve_runtime_tuning

NEUTRAL = (0.0,) * 4
INPUT_TIMEOUT = 0.5
ARM_PRIME_OMEGA = 250.0  # rad/s (~2387 RPM) keeps BLDC ESCs above Stage 1 self-start threshold.
MISSION_START_HINT = "Arm simulation, then choose Run mission or Single step."


@dataclass
class Branch:
    backend: ControllerBackend
    state: np.ndarray
    prop: np.ndarray
    rpm: np.ndarray
    input: ControllerInput | None = None
    output: ControllerOutput | None = None
    plant_throttle: np.ndarray = field(default_factory=lambda: np.zeros(N_ROTORS))

    def telemetry(self):
        return {
            "state": self.state.tolist(), "voltage": float(self.prop[-2]),
            "cutoff": bool(self.prop[-1] >= 0.5), "armed": bool(self.input and self.input.armed),
            "rpm": self.rpm.tolist(),
            "throttle": list(self.output.throttles) if self.output else [0.0] * N_ROTORS,
            "plant_throttle": self.plant_throttle.tolist(),
        }


def calculate(backend, inp):
    out = backend.step(inp)
    if out.seq_id != inp.seq_id:
        raise ValueError(f"controller returned tick {out.seq_id}, expected {inp.seq_id}")
    return out


class CompareSession:
    def __init__(self, settings, primary, cases, initial_case=None, *, ghost=None, shadow=None,
                 initial_source=None):
        self.backends = (
            primary,
            ghost if ghost is not None else PythonReferenceController(settings),
            shadow if shadow is not None else PythonReferenceController(settings),
        )
        self.rc_supported = callable(getattr(primary, "step_rc", None))
        if initial_source == "rc" and not self.rc_supported:
            raise ValueError("Selected backend does not support live Pixhawk FrSky RC mode")
        self.base_settings = settings
        default_autoland = DEFAULT_AUTOLAND_V if callable(getattr(primary, "read_tuning", None)) else 0.0
        self.settings, self.xy_speed, self.tilt_max, self.tuning_summary = resolve_runtime_tuning(
            settings, autoland_v=default_autoland,
        )
        self.autoland_v = self.tuning_summary["autoland_v"]
        for backend in self.backends[1:]:
            setter = getattr(backend, "set_tuning", None)
            if callable(setter):
                setter(self.settings, tilt_max=self.tilt_max, autoland_v=self.autoland_v)
        self.pilot = Pilot(self.settings)
        self.cases = cases
        self.case = initial_case or next(iter(cases))
        self.source = initial_source or ("mission" if initial_case else "keyboard")
        self.generation = 0
        self.fault = None
        self.reset()

    def sync_tuning(self):
        primary_backend = self.backends[0]
        reader = getattr(primary_backend, "read_tuning", None)
        if not callable(reader) or getattr(primary_backend, "session", None) is None:
            return False
        alphas, xy_max, climb_max, yaw_max_rad, tilt_max_rad, autoland_v = reader()
        tuned, xy, tilt_max, summary = resolve_runtime_tuning(
            self.base_settings, alphas=alphas, xy_max=xy_max,
            climb_max=climb_max, yaw_max_rad=yaw_max_rad, tilt_max_rad=tilt_max_rad,
            autoland_v=autoland_v,
        )
        changed = summary != self.tuning_summary
        self.settings, self.xy_speed, self.tilt_max, self.tuning_summary = tuned, xy, tilt_max, summary
        self.autoland_v = summary["autoland_v"]
        self.pilot.apply_tuning(tuned, xy)
        for backend in self.backends[1:]:
            setter = getattr(backend, "set_tuning", None)
            if callable(setter):
                setter(tuned, tilt_max=tilt_max, autoland_v=self.autoland_v)
        return changed

    def reset(self):
        for backend in self.backends:
            backend.reset()
        self.sync_tuning()
        if self.source == "mission":
            definition, variant, altitude = self.cases[self.case]
            state, prop, self.voltage_bias = initial_conditions(definition, variant, altitude)
            self.mission = mission_commands(definition)
            self.duration = definition["ticks"]
            rpm0 = prop[:N_ROTORS] * (60.0 / (2.0 * np.pi))
            start_paused = True
        else:
            state, prop, self.voltage_bias = initial_conditions({"initial": "source"}, {}, 0)
            prop[:N_ROTORS] = 0.0
            rpm0 = np.zeros(N_ROTORS)
            self.duration = None
            start_paused = False
        self.primary, self.ghost = (
            Branch(backend, state.copy(), prop.copy(), rpm0.copy())
            for backend in self.backends[:2]
        )
        self.pilot.sync(state)
        self.axes = NEUTRAL
        self.cmd_axes = NEUTRAL
        self._mission_prev = None
        self._rc_sync = True
        self._prev_rc_arm = None
        self.rc_status = {"valid": False, "arm_switch_mapped": False, "arm_switch_on": False}
        self.paused = start_paused
        self.fault = None
        self.arm_requested = False
        self.tick = 0
        self.generation += 1
        self.shadow_input = self.shadow_output = None
        self.delta = np.zeros(N_ROTORS)
        self.peak = 0.0
        self.peak_delta = np.zeros(N_ROTORS)
        self.peak_separation = 0.0
        self.peak_velocity_separation = 0.0
        self.peak_vin_error = 0.0
        self.peak_vz_error = 0.0

    def select_source(self, source, case):
        if source == "rc" and not self.rc_supported:
            raise ValueError("Live FrSky RC mode requires Pixhawk PIL backend")
        if source == self.source and (source != "mission" or case == self.case):
            return
        reset_plant = "mission" in (source, self.source)
        self.source, self.case = source, case
        if reset_plant:
            self.reset()
        else:
            self.axes = NEUTRAL
            self.cmd_axes = NEUTRAL
            self._mission_prev = None
            self._rc_sync = True

    def toggle_arm(self):
        for backend in self.backends:
            reset_at_tick = getattr(backend, "reset_at_tick", None)
            if reset_at_tick is None:
                backend.reset()
            else:
                reset_at_tick(self.tick)
        self.arm_requested = not self.arm_requested
        if self.arm_requested:
            for branch in (self.primary, self.ghost):
                if branch.prop[N_ROTORS + 2] < 0.5:
                    spindle = np.maximum(branch.prop[:N_ROTORS], ARM_PRIME_OMEGA)
                    if not np.array_equal(spindle, branch.prop[:N_ROTORS]):
                        branch.prop[:N_ROTORS] = spindle
                        branch.rpm = spindle * (60.0 / (2.0 * np.pi))
            self.pilot.sync(self.primary.state)
            self._rc_sync = True
            if self.source != "mission":
                self.paused = False
        elif self.waiting_for_mission_arm:
            self.paused = True

    @property
    def waiting_for_mission_arm(self):
        return self.source == "mission" and self.tick == 0 and not self.arm_requested

    def toggle_pause(self):
        if self.waiting_for_mission_arm:
            raise ValueError(MISSION_START_HINT)
        if not self.finished:
            self.paused = not self.paused

    @property
    def finished(self):
        return self.duration is not None and self.tick >= self.duration

    def step(self, *, single=False):
        if self.finished or self.waiting_for_mission_arm or self.paused != single:
            return False
        primary, ghost = self.primary, self.ghost
        if self.source == "rc":
            if self.tick % 25 == 0:
                self.sync_tuning()
            armed_eff = bool(self.arm_requested and primary.prop[N_ROTORS + 2] < 0.5)
            v_batt = float(primary.prop[N_ROTORS + 1]) + self.voltage_bias
            primary_output, rc_axes, command, self.rc_status = primary.backend.step_rc(
                primary.state, self.xy_speed, self.pilot.climb_speed, v_batt,
                self.tick * DT, self.tick, armed_eff, sync_target=self._rc_sync,
            )
            self._rc_sync = False
            self.axes = rc_axes
            self.pilot.target[:] = [*command[:3], command[5]]
            primary_input = controller_input(primary.state, primary.prop, command, self.arm_requested,
                                             self.tick, self.voltage_bias)
            ghost_input = controller_input(ghost.state, ghost.prop, command, self.arm_requested,
                                           self.tick, self.voltage_bias)
            ghost_output = calculate(ghost.backend, ghost_input)
            self.cmd_axes = tuple(float(x) for x in rc_axes)
        else:
            if self.tick % 25 == 0:
                self.sync_tuning()
            if self.source == "mission":
                command, mission_armed = self.mission(self.tick * DT)
                self.pilot.target[:] = [*command[:3], command[5]]
                yaw = float(primary.state[5])
                cosine, sine = np.cos(yaw), np.sin(yaw)
                fwd_norm = float((command[3] * cosine + command[4] * sine) / self.xy_speed)
                rgt_norm = float((-command[3] * sine + command[4] * cosine) / self.xy_speed)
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
                command = self.pilot.command(primary.state, *self.axes)
                mission_armed = True
                self.cmd_axes = tuple(float(x) for x in self.axes)
            armed = bool(self.arm_requested and mission_armed)
            primary_input = controller_input(primary.state, primary.prop, command, armed,
                                             self.tick, self.voltage_bias)
            primary_output = calculate(primary.backend, primary_input)
            ghost_input = controller_input(ghost.state, ghost.prop, command, armed,
                                           self.tick, self.voltage_bias)
            ghost_output = calculate(ghost.backend, ghost_input)
        shadow_output = calculate(self.backends[2], primary_input)
        primary.input, primary.output = primary_input, primary_output
        ghost.input, ghost.output = ghost_input, ghost_output
        self.shadow_input, self.shadow_output = primary_input, shadow_output
        self.delta = np.subtract(primary.output.throttles, self.shadow_output.throttles)
        abs_delta = np.abs(self.delta)
        self.peak_delta = np.maximum(self.peak_delta, abs_delta)
        self.peak = max(self.peak, float(np.max(abs_delta)))
        for branch in (primary, ghost):
            result = step_plant(branch.state, branch.prop, branch.output.throttles, branch.input.armed)
            branch.state, branch.prop, branch.rpm = result.state, result.propulsion, result.rpm
            branch.plant_throttle = result.throttle
        sep = float(np.linalg.norm(primary.state[:3] - ghost.state[:3]))
        vp, vg = primary.state[6:9], ghost.state[6:9]
        vel_sep = float(np.linalg.norm(vp - vg))
        vin_err = float(abs(np.hypot(vp[0], vp[1]) - np.hypot(vg[0], vg[1])))
        vz_err = float(abs(vp[2] - vg[2]))
        self.peak_separation = max(self.peak_separation, sep)
        self.peak_velocity_separation = max(self.peak_velocity_separation, vel_sep)
        self.peak_vin_error = max(self.peak_vin_error, vin_err)
        self.peak_vz_error = max(self.peak_vz_error, vz_err)
        self.tick += 1
        self._apply_rc_arm_edge()
        return True

    def _apply_rc_arm_edge(self):
        if self.source == "rc" and self.rc_status["arm_switch_mapped"]:
            arm_on = self.rc_status["arm_switch_on"]
            if self._prev_rc_arm is None:
                self._prev_rc_arm = arm_on
            elif arm_on != self._prev_rc_arm:
                self._prev_rc_arm = arm_on
                if arm_on != self.arm_requested:
                    self.toggle_arm()

    def poll_rc(self):
        if (self.source != "rc" or not self.paused or self.finished or self.fault or
                not callable(getattr(self.primary.backend, "poll_rc", None))):
            return False
        self.sync_tuning()
        rc_axes, self.rc_status = self.primary.backend.poll_rc(
            self.pilot.climb_speed, self.pilot.yaw_rate, armed=self.arm_requested,
        )
        self.axes = rc_axes
        self.cmd_axes = tuple(float(x) for x in rc_axes)
        self._apply_rc_arm_edge()
        return True

    def telemetry(self):
        vp = self.primary.state[6:9]
        vg = self.ghost.state[6:9]
        return {
            "tick": self.tick, "generation": self.generation, "paused": self.paused,
            "arm_requested": self.arm_requested, "finished": self.finished,
            "source": self.source, "mission": self.case, "fault": self.fault, "target": self.pilot.target[:3].tolist(),
            "rc_supported": self.rc_supported, "rc_status": self.rc_status, "rc_axes": list(self.axes),
            "cmd_axes": list(self.cmd_axes),
            "primary": self.primary.telemetry(), "ghost": self.ghost.telemetry(),
            "separation": float(np.linalg.norm(self.primary.state[:3] - self.ghost.state[:3])),
            "peak_separation": self.peak_separation,
            "velocity_separation": float(np.linalg.norm(vp - vg)),
            "peak_velocity_separation": self.peak_velocity_separation,
            "vin_error": float(abs(np.hypot(vp[0], vp[1]) - np.hypot(vg[0], vg[1]))),
            "peak_vin_error": self.peak_vin_error,
            "vz_error": float(abs(vp[2] - vg[2])),
            "peak_vz_error": self.peak_vz_error,
            "tuning": self.tuning_summary,
            "delta": self.delta.tolist(),
            "peak_delta": self.peak_delta.tolist(),
            "error": float(np.max(np.abs(self.delta))),
            "peak": self.peak,
        }
