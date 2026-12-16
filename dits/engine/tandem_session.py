"""Screen 7 Live Tandem session comparing real QGC Pixhawk telemetry against Python simulation."""

from typing import Any

import numpy as np

from ae352.configuration import ControllerSettings
from ae352.interfaces import PythonReferenceController
from ae352.pilot import Pilot
from ae352.simulation import controller_input, step_plant
from ae352.vehicle_spec import AircraftModel, DEFAULT_MODEL, EnvironmentConfig
from ..hardware.mavlink_bridge import MavlinkBridge


class TandemSession:
    """Overlays live QGC telemetry (Solid) against tandem Python plant + controller (Ghost)."""

    def __init__(
        self,
        settings: ControllerSettings,
        bridge: MavlinkBridge,
        *,
        model: AircraftModel | None = None,
        env: EnvironmentConfig | None = None,
    ):
        self.settings = settings
        self.bridge = bridge
        self.model = DEFAULT_MODEL if model is None else model
        self.env = env
        self.ghost_backend = PythonReferenceController(settings, model=self.model)
        self.pilot = Pilot(settings, model=self.model)
        self.origin_offset = np.zeros(3)
        self.reset()

    def reset(self) -> None:
        self.ghost_backend.reset()
        self.ghost_state = self.model.STATE0.copy()
        self.ghost_prop = self.model.PROP_STATE0.copy()
        self.pilot.sync(self.ghost_state)
        self.real_state = np.zeros(12)
        self.tick = 0
        self.logs: list[dict[str, Any]] = []

    def zero_origin_to_real(self) -> None:
        """Align Ghost NED origin with current real Pixhawk EKF2 position."""
        tel = self.bridge.poll_telemetry()
        self.origin_offset[:] = np.asarray(tel.pos_ned, dtype=float)
        self.ghost_state = self.model.STATE0.copy()
        self.ghost_state[3:6] = np.asarray(tel.att_rad, dtype=float)
        self.pilot.sync(self.ghost_state)

    def step(self, setpoint_axes: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)) -> dict[str, Any]:
        tel = self.bridge.poll_telemetry()
        pos_aligned = np.asarray(tel.pos_ned, dtype=float) - self.origin_offset
        self.real_state[0:3] = pos_aligned
        self.real_state[3:6] = np.asarray(tel.att_rad, dtype=float)
        self.real_state[6:9] = np.asarray(tel.vel_ned, dtype=float)
        self.real_state[9:12] = np.asarray(tel.rates_rad_s, dtype=float)

        cmd = self.pilot.command(self.ghost_state, *setpoint_axes)
        inp = controller_input(
            self.ghost_state, self.ghost_prop, cmd, tel.armed, self.tick, n_rotors=self.model.N_ROTORS,
        )
        out = self.ghost_backend.step(inp)
        pl = step_plant(
            self.ghost_state, self.ghost_prop, out.throttles, inp.armed,
            dt=self.model.DT, model=self.model, env=self.env, t=self.tick * self.model.DT,
        )
        self.ghost_state = pl.state
        self.ghost_prop = pl.propulsion
        pos_sep = float(np.linalg.norm(self.real_state[:3] - self.ghost_state[:3]))
        att_sep_deg = float(np.degrees(np.linalg.norm(self.real_state[3:6] - self.ghost_state[3:6])))
        row = {
            "tick": self.tick,
            "t_sim_s": self.tick * self.model.DT,
            "rx_monotonic_s": tel.stamp_rx_s,
            "px4_boot_ms": tel.boot_time_ms,
            "real_pos": pos_aligned.tolist(),
            "ghost_pos": self.ghost_state[:3].tolist(),
            "pos_separation_m": pos_sep,
            "att_separation_deg": att_sep_deg,
            "real_v_batt": tel.battery_v,
            "ghost_v_batt": float(self.ghost_prop[-2]),
            "armed": tel.armed,
        }
        self.logs.append(row)
        self.tick += 1
        return row
