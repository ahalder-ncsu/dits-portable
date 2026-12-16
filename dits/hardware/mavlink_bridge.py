"""MAVLink adapter for DITS parameters, force-disarm E-Stop, and Flight (QGC forward) read-only telemetry."""

from dataclasses import dataclass
import math
import time
from typing import Any, Protocol

from .safety_supervisor import SafetySupervisor


class MavlinkEndpoint(Protocol):
    def mav_send_force_disarm(self) -> None: ...
    def mav_param_set(self, name: str, value: float, is_int: bool = False) -> None: ...
    def recv_match(self, timeout: float = 0.0) -> Any: ...
    def close(self) -> None: ...


@dataclass
class TandemTelemetry:
    """Latest real Pixhawk telemetry forwarded by QGC/MAVLink (separately timestamped)."""

    stamp_rx_s: float = 0.0
    boot_time_ms: int = 0
    pos_ned: tuple[float, float, float] = (0.0, 0.0, 0.0)
    vel_ned: tuple[float, float, float] = (0.0, 0.0, 0.0)
    att_rad: tuple[float, float, float] = (0.0, 0.0, 0.0)
    rates_rad_s: tuple[float, float, float] = (0.0, 0.0, 0.0)
    servo_throttles: tuple[float, ...] = (0.0,) * 8
    rc_axes: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    battery_v: float = 0.0
    battery_a: float = 0.0
    armed: bool = False
    pos_valid: bool = False
    att_valid: bool = False


class PyMavlinkTransport:
    """Concrete pymavlink wrapper (`udpin:0.0.0.0:14551` for QGC forwarding or serial port)."""

    def __init__(self, connection_str: str, baud: int = 57600):
        from pymavlink import mavutil

        self.mav = mavutil.mavlink_connection(connection_str, baud=baud)
        self.connection_str = connection_str

    def mav_send_force_disarm(self) -> None:
        from pymavlink import mavutil

        self.mav.mav.command_long_send(
            self.mav.target_system or 1,
            self.mav.target_component or 1,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            0.0,
            21196.0,  # PX4 force disarm magic
            0.0, 0.0, 0.0, 0.0, 0.0,
        )

    def mav_param_set(self, name: str, value: float, is_int: bool = False) -> None:
        from pymavlink import mavutil

        ptype = mavutil.mavlink.MAV_PARAM_TYPE_INT32 if is_int else mavutil.mavlink.MAV_PARAM_TYPE_REAL32
        self.mav.mav.param_set_send(
            self.mav.target_system or 1,
            self.mav.target_component or 1,
            name.encode("ascii"),
            float(value),
            ptype,
        )

    def recv_match(self, timeout: float = 0.0) -> Any:
        return self.mav.recv_match(blocking=timeout > 0.0, timeout=timeout)

    def close(self) -> None:
        self.mav.close()


class MavlinkBridge:
    """Safe MAVLink motor-test, parameter sync, and Screen 7 QGC tandem telemetry receiver."""

    def __init__(self, endpoint: MavlinkEndpoint, safety: SafetySupervisor, *, n_rotors: int = 8):
        self.endpoint = endpoint
        self.safety = safety
        self.n_rotors = int(n_rotors)
        self.latest = TandemTelemetry()
        self.safety.register_estop_callback(self.emergency_stop)

    def emergency_stop(self) -> None:
        """Send an immediate MAVLink force disarm (operator E-Stop)."""
        try:
            self.endpoint.mav_send_force_disarm()
        except Exception:
            pass

    def set_dits_param(self, name: str, value: float, *, is_int: bool = False) -> None:
        if not name.startswith("DITS_"):
            raise ValueError("Refusing non-DITS parameter write")
        self.endpoint.mav_param_set(name, value, is_int=is_int)

    def poll_telemetry(self, max_messages: int = 32) -> TandemTelemetry:
        """Drain available MAVLink messages without blocking and update TandemTelemetry."""
        for _ in range(max_messages):
            msg = self.endpoint.recv_match(0.0)
            if msg is None:
                break
            mtype = msg.get_type() if hasattr(msg, "get_type") else msg.get("msg_type")
            now_s = time.monotonic()
            if mtype == "LOCAL_POSITION_NED":
                self.latest.stamp_rx_s = now_s
                self.latest.boot_time_ms = int(self._field(msg, "time_boot_ms", 0))
                self.latest.pos_ned = (
                    float(self._field(msg, "x", 0.0)),
                    float(self._field(msg, "y", 0.0)),
                    float(self._field(msg, "z", 0.0)),
                )
                self.latest.vel_ned = (
                    float(self._field(msg, "vx", 0.0)),
                    float(self._field(msg, "vy", 0.0)),
                    float(self._field(msg, "vz", 0.0)),
                )
                self.latest.pos_valid = True
            elif mtype == "ATTITUDE":
                self.latest.stamp_rx_s = now_s
                self.latest.att_rad = (
                    float(self._field(msg, "roll", 0.0)),
                    float(self._field(msg, "pitch", 0.0)),
                    float(self._field(msg, "yaw", 0.0)),
                )
                self.latest.rates_rad_s = (
                    float(self._field(msg, "rollspeed", 0.0)),
                    float(self._field(msg, "pitchspeed", 0.0)),
                    float(self._field(msg, "yawspeed", 0.0)),
                )
                self.latest.att_valid = True
            elif mtype == "BATTERY_STATUS":
                volts = self._field(msg, "voltages", [])
                if volts:
                    valid_mv = [v for v in volts if 0 < v < 65535]
                    if valid_mv:
                        self.latest.battery_v = sum(valid_mv) * 1e-3
                cur = float(self._field(msg, "current_battery", -1))
                if cur >= 0:
                    self.latest.battery_a = cur * 0.01
            elif mtype == "SERVO_OUTPUT_RAW":
                pwms = [float(self._field(msg, f"servo{i}_raw", 1000.0)) for i in range(1, self.n_rotors + 1)]
                self.latest.servo_throttles = tuple(min(1.0, max(0.0, (p - 1000.0) / 1000.0)) for p in pwms)
            elif mtype == "HEARTBEAT":
                base_mode = int(self._field(msg, "base_mode", 0))
                self.latest.armed = bool(base_mode & 128)
        return self.latest

    @staticmethod
    def _field(msg: Any, key: str, default: Any) -> Any:
        if isinstance(msg, dict):
            return msg.get(key, default)
        return getattr(msg, key, default)

    def close(self) -> None:
        self.endpoint.close()
