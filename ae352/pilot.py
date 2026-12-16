"""The original manual pilot command generator in NED."""

import numpy as np

from .aircraft import DRAG_K, MASS
from .aircraft_inputs import DT, PILOT_XY_SPEED


class Pilot:
    def __init__(self, settings, *, model=None):
        self.model = model
        self.xy_speed = PILOT_XY_SPEED if model is None else model.PILOT_XY_SPEED
        self.climb_speed = settings.PILOT_CLIMB_SPEED
        self.yaw_rate = settings.YAW_RATE_MAX
        self.kp_pos = settings.KP_POS
        self.yaw_kp = max(settings.K_YAW[0] / max(settings.K_YAW[1], 1e-6), 1e-3)
        self.target = np.zeros(4)
        self._holding = True

    def apply_tuning(self, settings, xy_speed):
        self.xy_speed = float(xy_speed)
        self.climb_speed = settings.PILOT_CLIMB_SPEED
        self.yaw_rate = settings.YAW_RATE_MAX
        self.kp_pos = settings.KP_POS
        self.yaw_kp = max(settings.K_YAW[0] / max(settings.K_YAW[1], 1e-6), 1e-3)

    def sync(self, state):
        self.target[:] = state[[0, 1, 2, 5]]
        self._holding = True

    def command(self, state, forward, right, down, yaw_rate):
        drag_k = DRAG_K if self.model is None else self.model.DRAG_K
        mass = MASS if self.model is None else self.model.MASS
        magnitude = np.hypot(forward, right)
        if magnitude > 1.0:
            forward /= magnitude
            right /= magnitude
        self.target[2] = min(0.0, self.target[2] + np.clip(down, -self.climb_speed, self.climb_speed) * DT)
        self.target[3] += np.clip(yaw_rate, -self.yaw_rate, self.yaw_rate) * DT
        yaw = state[5]
        error = (self.target[3] - yaw + np.pi) % (2 * np.pi) - np.pi
        limit = self.yaw_rate / self.yaw_kp
        self.target[3] = yaw + np.clip(error, -limit, limit)
        cosine, sine = np.cos(yaw), np.sin(yaw)
        north = (forward * cosine - right * sine) * self.xy_speed
        east = (forward * sine + right * cosine) * self.xy_speed
        v_mag = float(np.hypot(north, east))
        if v_mag > 1e-6:
            self._holding = False
            inv_kp = 1.0 / max(self.kp_pos, 1e-6)
            v_cmd = np.array([north, east], dtype=float)
            drag_off = (drag_k / mass) * v_mag * v_cmd * inv_kp
            boost_off = (v_cmd - state[6:8]) * 1.2 * inv_kp
            self.target[:2] = state[:2] + drag_off + boost_off
        else:
            if not self._holding and np.hypot(state[6], state[7]) < 0.25:
                self._holding = True
                self.target[:2] = state[:2]
            elif not self._holding:
                self.target[:2] = state[:2]
        return [
            float(self.target[0]), float(self.target[1]), float(self.target[2]),
            float(north), float(east), float(self.target[3]),
        ]
