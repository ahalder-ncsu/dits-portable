"""Tests for the Flight screen QGC tandem session."""

from pathlib import Path
import time

import numpy as np
import pytest

from ae352.configuration import load_configuration
from ae352.dynamics import step_6dof_wrenches
from ae352.interfaces import PythonReferenceController
from dits.app import resolve_digital_twin_root
from dits.engine.tandem_session import TandemSession
from dits.hardware.mavlink_bridge import MavlinkBridge
from dits.hardware.safety_supervisor import SafetySupervisor
from tests.test_hardware_and_safety import FakeMavEndpoint  # type: ignore

DT_ROOT = resolve_digital_twin_root()
CONFIG_PATH = DT_ROOT / "ae352_config.v1.json"


def test_screen7_tandem_session_qgc_mavlink_alignment():
    settings = load_configuration(CONFIG_PATH)
    safety = SafetySupervisor()
    ep = FakeMavEndpoint()
    bridge = MavlinkBridge(ep, safety, n_rotors=8)
    session = TandemSession(settings, bridge)

    ep.rx_queue.extend([
        {"msg_type": "HEARTBEAT", "base_mode": 128},
        {"msg_type": "LOCAL_POSITION_NED", "time_boot_ms": 5000, "x": 10.0, "y": -4.0, "z": 0.2, "vx": 0.0, "vy": 0.0, "vz": 0.0},
        {"msg_type": "ATTITUDE", "roll": 0.01, "pitch": -0.02, "yaw": 0.5, "rollspeed": 0.0, "pitchspeed": 0.0, "yawspeed": 0.0},
        {"msg_type": "BATTERY_STATUS", "voltages": [45000], "current_battery": 1200},
        {"msg_type": "SERVO_OUTPUT_RAW", **{f"servo{i}_raw": 1400 for i in range(1, 9)}},
    ])
    session.zero_origin_to_real()
    assert np.allclose(session.origin_offset, [10.0, -4.0, 0.2])

    ep.rx_queue.append({"msg_type": "LOCAL_POSITION_NED", "time_boot_ms": 5020, "x": 10.2, "y": -4.0, "z": -0.8, "vx": 0.5, "vy": 0.0, "vz": -0.2})
    row = session.step((0.0, 0.0, 0.0, 0.0))
    assert row["armed"] is True
    assert row["real_v_batt"] == pytest.approx(45.0)
    assert row["real_pos"][0] == pytest.approx(0.2)
    assert row["real_pos"][2] == pytest.approx(-1.0)
