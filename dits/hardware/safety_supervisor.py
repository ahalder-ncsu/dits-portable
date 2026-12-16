"""Safety supervisor enforcing the E-Stop latch and heartbeat watchdog."""

import threading
import time
from typing import Callable


class SafetyError(RuntimeError):
    """Raised when a hardware action violates an active safety interlock."""


class SafetySupervisor:
    """Thread-safe safety gate shared by the hardware-facing steps."""

    def __init__(self, *, watchdog_timeout_s: float = 0.15):
        self._lock = threading.Lock()
        self.watchdog_timeout_s = float(watchdog_timeout_s)
        self.estop_latched = False
        self.estop_reason = ""
        self.last_heartbeat_s = 0.0
        self._estop_callbacks: list[Callable[[], None]] = []

    def register_estop_callback(self, callback: Callable[[], None]) -> None:
        with self._lock:
            self._estop_callbacks.append(callback)

    def heartbeat(self, now_s: float | None = None) -> None:
        with self._lock:
            self.last_heartbeat_s = time.monotonic() if now_s is None else float(now_s)

    def watchdog_expired(self, now_s: float | None = None) -> bool:
        with self._lock:
            if self.last_heartbeat_s <= 0.0:
                return True
            t = time.monotonic() if now_s is None else float(now_s)
            return (t - self.last_heartbeat_s) > self.watchdog_timeout_s

    def trigger_estop(self, reason: str = "Operator Emergency Stop") -> None:
        callbacks: list[Callable[[], None]]
        with self._lock:
            self.estop_latched = True
            self.estop_reason = reason
            callbacks = list(self._estop_callbacks)
        for cb in callbacks:
            try:
                cb()
            except Exception:
                pass

    def clear_estop(self) -> None:
        with self._lock:
            self.estop_latched = False
            self.estop_reason = ""

    def status_dict(self) -> dict[str, object]:
        with self._lock:
            return {
                "estop_latched": self.estop_latched,
                "estop_reason": self.estop_reason,
            }
