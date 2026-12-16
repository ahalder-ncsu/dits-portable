"""Adapter for the reference Python controller."""

from time import perf_counter
import math

import numpy as np

from .controller import ControllerBackend, ControllerInput, ControllerOutput
from ..aircraft import IXX, IYY, IZZ, MASS
from ..aircraft_inputs import DT, ESC_THROTTLE_CUTOFF, G, N_ROTORS
from ..allocation import _allocate
from ..controllers import _flight_controller, _waypoint_controller

AUTOLAND_SETTLE_S = 1.0
AUTOLAND_GROUND_RAMP_S = 0.8


class PythonReferenceController(ControllerBackend):
    def __init__(self, settings, *, autoland_v=0.0, model=None):
        self.base_settings = settings
        self.settings = settings
        self.tilt_max = None
        self.autoland_v = float(autoland_v)
        self.model = model
        self.reset()

    def set_tuning(self, settings, *, tilt_max=None, autoland_v=None):
        self.settings = settings
        self.tilt_max = tilt_max
        if autoland_v is not None:
            self.autoland_v = float(autoland_v)

    def reset(self) -> None:
        self._a_hat = np.zeros(4)
        self._autoland_active = False
        self._autoland_done = False
        self._autoland_t = 0.0
        self._autoland_z_ref = 0.0
        self._autoland_ground_t = -1.0

    def step(self, inp: ControllerInput) -> ControllerOutput:
        start = perf_counter()
        state_parts = (
            inp.position_ned, inp.attitude_rad, inp.velocity_ned, inp.body_rates_rad_s,
        )
        fields = [np.asarray(values, dtype=float) for values in (*state_parts, inp.mission_cmd)]
        for values, size in zip(fields, (3, 3, 3, 3, 6)):
            if values.shape != (size,) or not np.all(np.isfinite(values)):
                raise ValueError("controller vectors must have the specified shape and finite values")
        if not np.isfinite(inp.timestamp_s) or inp.timestamp_s < 0:
            raise ValueError("timestamp_s must be finite and nonnegative")
        if not np.isfinite(inp.v_batt) or inp.v_batt < 0 or (inp.armed and inp.v_batt == 0):
            raise ValueError("invalid battery voltage")
        if not isinstance(inp.seq_id, (int, np.integer)) or inp.seq_id < 0:
            raise ValueError("seq_id must be a nonnegative integer")
        if not isinstance(inp.armed, (bool, np.bool_)):
            raise ValueError("armed must be a boolean")

        flags = set()
        if inp.armed:
            state = np.concatenate(fields[:4])
            cmd = fields[4]
            if (not self._autoland_active and self.autoland_v > 0.0
                    and inp.v_batt > 0.0 and inp.v_batt <= self.autoland_v):
                self._autoland_active = True
                self._autoland_done = False
                self._autoland_t = 0.0
                self._autoland_z_ref = min(0.0, float(state[2]))
                self._autoland_ground_t = -1.0
            if not self._autoland_active:
                roll, pitch = _waypoint_controller(self.settings, cmd, state, flags, tilt_max=self.tilt_max, model=self.model)
                throttles, self._a_hat, wrench = _flight_controller(
                    self.settings, cmd[2], roll, pitch, cmd[5], state,
                    inp.v_batt, self._a_hat, flags=flags, model=self.model,
                )
            elif self._autoland_done:
                self._a_hat = np.zeros(4)
                roll = pitch = 0.0
                wrench = np.zeros(4)
                n_rot = N_ROTORS if self.model is None else self.model.N_ROTORS
                throttles = np.zeros(n_rot)
            else:
                mass = MASS if self.model is None else self.model.MASS
                ixx = IXX if self.model is None else self.model.IXX
                iyy = IYY if self.model is None else self.model.IYY
                izz = IZZ if self.model is None else self.model.IZZ
                g_acc = G if self.model is None else self.model.G
                n_rot = N_ROTORS if self.model is None else self.model.N_ROTORS
                esc_cut = ESC_THROTTLE_CUTOFF if self.model is None else self.model.ESC_THROTTLE_CUTOFF
                roll = pitch = 0.0
                s = self.settings
                u_p = float(s.K_ROLL[0] * (-state[3]) - s.K_ROLL[1] * state[9] - s.K_ROLL[2] * self._a_hat[1])
                u_q = float(s.K_PITCH[0] * (-state[4]) - s.K_PITCH[1] * state[10] - s.K_PITCH[2] * self._a_hat[2])
                u_r = float(-s.K_YAW[1] * state[11] - s.K_YAW[2] * self._a_hat[3])
                cos_tilt = float(math.cos(state[3]) * math.cos(state[4]))
                tilt_factor = max(0.5, cos_tilt)
                z_eff = min(0.0, float(state[2]))
                if self._autoland_t >= AUTOLAND_SETTLE_S:
                    self._autoland_z_ref = min(0.0, self._autoland_z_ref + max(s.PILOT_CLIMB_SPEED, 0.1) * DT)
                    if self._autoland_ground_t < 0.0:
                        if (z_eff >= -0.15 and state[8] >= -0.1) or (
                                self._autoland_z_ref >= 0.0 and z_eff >= -0.30 and abs(state[8]) < 0.45):
                            self._autoland_ground_t = self._autoland_t
                ramp_frac = (min(1.0, max(0.0, 1.0 - (self._autoland_t - self._autoland_ground_t) / AUTOLAND_GROUND_RAMP_S))
                             if self._autoland_ground_t >= 0.0 else 1.0)
                u_z = float(s.K_ALT[0] * (self._autoland_z_ref - z_eff) - s.K_ALT[1] * state[8] - s.K_ALT[2] * self._a_hat[0])
                if self._autoland_ground_t >= 0.0 or z_eff >= -0.25 or self._autoland_z_ref >= -0.15:
                    u_z = max(0.0, u_z)
                thrust = (mass * (g_acc - u_z) * ramp_frac) / tilt_factor
                vertical = max(0.0, thrust)
                u_z_eff = g_acc - (vertical * tilt_factor) / mass
                decay = float(math.exp(-DT / max(s.TAU_ACT, 1e-4)))
                u_eff = np.array([u_z_eff, u_p, u_q, u_r], dtype=float)
                self._a_hat = decay * self._a_hat + (1.0 - decay) * u_eff
                wrench = np.array([vertical, ixx * u_p, iyy * u_q, izz * u_r], dtype=float)
                trace = {}
                throttles = _allocate(wrench, inp.v_batt, flags, trace=trace, model=self.model)
                floor_total = float(np.sum(trace["tmin"]))
                if vertical < floor_total and floor_total > 0.0:
                    scale_below = min(1.0, max(0.0, vertical / floor_total))
                    throttles = throttles * scale_below
                if self._autoland_ground_t >= 0.0 and (ramp_frac <= 0.0 or float(np.max(throttles)) < esc_cut):
                    self._autoland_done = True
                    self._a_hat = np.zeros(4)
                    wrench = np.zeros(4)
                    throttles = np.zeros(n_rot)
                else:
                    self._autoland_t += DT
        else:
            self.reset()
            roll = pitch = 0.0
            wrench = np.zeros(4)
            n_rot = N_ROTORS if self.model is None else self.model.N_ROTORS
            throttles = np.zeros(n_rot)

        return ControllerOutput(
            seq_id=inp.seq_id,
            roll_cmd_rad=float(roll),
            pitch_cmd_rad=float(pitch),
            thrust_cmd_n=float(wrench[0]),
            moments_nm=tuple(wrench[1:]),
            throttles=tuple(throttles),
            a_hat=tuple(self._a_hat),
            exec_time_s=perf_counter() - start,
            saturation_flags=frozenset(flags),
            yaw_cmd_rad=float(fields[4][5]),
            altitude_cmd_m=-float(fields[4][2]),
            status_flags=frozenset({"sim_armed" if inp.armed else "sim_disarmed"}),
            communication_time_s=0.0,
        )
