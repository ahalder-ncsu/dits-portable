"""Transport-independent controller contract for the 100 Hz mission loop."""

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Sequence


@dataclass(frozen=True)
class ControllerInput:
    """Start-of-tick state in NED and FRD, with angles in radians.

    Mission command order is x, y, z, vx, vy, yaw. Voltage is in volts.
    Arming applies to simulation.
    """

    seq_id: int
    timestamp_s: float
    position_ned: Sequence[float]
    attitude_rad: Sequence[float]
    velocity_ned: Sequence[float]
    body_rates_rad_s: Sequence[float]
    mission_cmd: Sequence[float]
    v_batt: float
    armed: bool


@dataclass(frozen=True)
class ControllerOutput:
    """Requested wrench before allocation and normalized throttles in rotor ID order.

    Lag state order is altitude, roll, pitch, yaw. Saturation flags name the
    controller or mixer limits that changed a command at this tick.
    Yaw and up-positive altitude default to the mission targets. Supply
    overrides if the backend changes those targets. Communication time
    is adapter-measured transport duration, when available.
    """

    seq_id: int
    roll_cmd_rad: float
    pitch_cmd_rad: float
    thrust_cmd_n: float
    moments_nm: Sequence[float]
    throttles: Sequence[float]
    a_hat: Sequence[float]
    exec_time_s: float
    saturation_flags: frozenset[str]
    yaw_cmd_rad: float | None = None
    altitude_cmd_m: float | None = None
    status_flags: frozenset[str] = frozenset()
    communication_time_s: float | None = None


class ControllerBackend(ABC):
    @abstractmethod
    def reset(self) -> None:
        """Reset controller state for a fresh mission."""

    @abstractmethod
    def step(self, inp: ControllerInput) -> ControllerOutput:
        """Process one 0.01 s tick."""
