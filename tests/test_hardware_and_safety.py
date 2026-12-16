"""Tests for Option-B runtime profiles, mocked PX4 bootloader flasher, MAVLink safety & E-Stop."""

import base64
import json
from pathlib import Path
import struct
import time
import zlib

import numpy as np
import pytest

from ae352.configuration import load_configuration
from ae352.vehicle_spec import VehicleSpec, build_aircraft_model
from dits.app import resolve_digital_twin_root
from dits.hardware.mavlink_bridge import MavlinkBridge
from dits.hardware.px4_flasher import (
    EOC,
    INFO_BL_REV,
    INFO_BOARD_ID,
    INFO_FLASH_SIZE,
    INSYNC,
    PROG_MULTI_MAX,
    PROTO_CHIP_ERASE,
    PROTO_GET_CRC,
    PROTO_GET_DEVICE,
    PROTO_GET_SYNC,
    PROTO_OK,
    PROTO_PROG_MULTI,
    PROTO_REBOOT,
    _px4_crc32_padded,
    flash_px4_firmware,
)
from dits.hardware.runtime_profile import PROFILE_SIZE, decode_runtime_profile, encode_runtime_profile
from dits.hardware.motor_output_map import plan_motor_outputs
from dits.hardware.safety_supervisor import SafetySupervisor

DT_ROOT = resolve_digital_twin_root()
CONFIG_PATH = DT_ROOT / "ae352_config.v1.json"


class FakeBootloaderStream:
    """In-memory state machine simulating STM32 PX4 USB bootloader responses."""

    def __init__(self, board_id: int = 53, flash_size: int = 16384, corrupt_crc: bool = False):
        self.board_id = board_id
        self.flash_size = flash_size
        self.corrupt_crc = corrupt_crc
        self.mem = bytearray(b"\xff" * flash_size)
        self.cursor = 0
        self.tx = bytearray()
        self.rx = bytearray()
        self.reboots = 0

    def write(self, data: bytes) -> int:
        self.tx.extend(data)
        self._process()
        return len(data)

    def _process(self) -> None:
        while self.tx:
            cmd = self.tx[0]
            if cmd in (PROTO_GET_SYNC, PROTO_CHIP_ERASE, PROTO_GET_CRC, PROTO_REBOOT):
                if len(self.tx) < 2 or self.tx[1] != EOC:
                    return
                del self.tx[:2]
                if cmd == PROTO_CHIP_ERASE:
                    self.mem[:] = b"\xff" * self.flash_size
                    self.cursor = 0
                elif cmd == PROTO_GET_CRC:
                    crc = zlib.crc32(self.mem) & 0xFFFFFFFF
                    if self.corrupt_crc:
                        crc ^= 0xDEADBEEF
                    self.rx.extend(struct.pack("<I", crc))
                elif cmd == PROTO_REBOOT:
                    self.reboots += 1
                self.rx.extend(bytes((INSYNC, PROTO_OK)))
            elif cmd == PROTO_GET_DEVICE:
                if len(self.tx) < 3 or self.tx[2] != EOC:
                    return
                item = self.tx[1]
                del self.tx[:3]
                val = {INFO_BL_REV: 5, INFO_BOARD_ID: self.board_id, INFO_FLASH_SIZE: self.flash_size}[item]
                self.rx.extend(struct.pack("<I", val))
                self.rx.extend(bytes((INSYNC, PROTO_OK)))
            elif cmd == PROTO_PROG_MULTI:
                if len(self.tx) < 2:
                    return
                n = self.tx[1]
                if len(self.tx) < 3 + n or self.tx[2 + n] != EOC:
                    return
                payload = self.tx[2:2 + n]
                del self.tx[:3 + n]
                self.mem[self.cursor:self.cursor + n] = payload
                self.cursor += n
                self.rx.extend(bytes((INSYNC, PROTO_OK)))
            else:
                raise AssertionError(f"Unexpected command {cmd:#x}")

    def read(self, size: int) -> bytes:
        out = bytes(self.rx[:size])
        del self.rx[:size]
        return out

    def close(self) -> None:
        pass


class FakeMavEndpoint:
    def __init__(self):
        self.force_disarms: list[float] = []
        self.params: list[tuple[str, float, bool]] = []
        self.rx_queue: list[dict] = []

    def mav_send_force_disarm(self) -> None:
        self.force_disarms.append(time.monotonic())

    def mav_param_set(self, name: str, value: float, is_int: bool = False) -> None:
        self.params.append((name, value, is_int))

    def recv_match(self, timeout: float = 0.0):
        return self.rx_queue.pop(0) if self.rx_queue else None

    def close(self) -> None:
        pass


def test_runtime_profile_binary_roundtrip_and_crc():
    settings = load_configuration(CONFIG_PATH)
    for spec in (VehicleSpec.default_calibrated(), VehicleSpec.preset_hex(), VehicleSpec.preset_quad()):
        model = build_aircraft_model(spec)
        blob = encode_runtime_profile(settings, model, config_version="ab" * 32)
        assert len(blob) == PROFILE_SIZE
        dec = decode_runtime_profile(blob)
        assert dec["n_rotors"] == model.N_ROTORS
        assert dec["mass"] == pytest.approx(model.MASS)
        assert np.allclose(dec["mixer_pinv"], model.MIXER_PINV)

        bad = bytearray(blob)
        bad[100] ^= 0x01
        with pytest.raises(ValueError, match="CRC32 mismatch"):
            decode_runtime_profile(bytes(bad))


def test_px4_bootloader_flasher_success_and_error_guards(tmp_path: Path):
    raw_img = bytes((i * 17) % 256 for i in range(600))
    px4_file = tmp_path / "test.px4"
    px4_file.write_text(json.dumps({
        "board_id": 53,
        "board_revision": 0,
        "image_size": len(raw_img),
        "image": base64.b64encode(zlib.compress(raw_img)).decode("ascii"),
    }))

    stream = FakeBootloaderStream(board_id=53, flash_size=8192)
    res = flash_px4_firmware(px4_file, stream)
    assert res["board_id"] == 53
    assert res["crc"] == _px4_crc32_padded(raw_img, 8192)
    assert stream.reboots == 1

    with pytest.raises(ValueError, match="Board ID mismatch"):
        flash_px4_firmware(px4_file, FakeBootloaderStream(board_id=99, flash_size=8192))

    with pytest.raises(ValueError, match="CRC mismatch"):
        flash_px4_firmware(px4_file, FakeBootloaderStream(board_id=53, flash_size=8192, corrupt_crc=True))


def test_estop_latches_and_sends_force_disarm_only():
    safety = SafetySupervisor()
    ep = FakeMavEndpoint()
    MavlinkBridge(ep, safety, n_rotors=8)
    t0 = time.monotonic()
    safety.trigger_estop("Test E-Stop")
    assert (time.monotonic() - t0) * 1000.0 < 10.0
    assert len(ep.force_disarms) == 1
    assert safety.status_dict()["estop_latched"] is True
    safety.clear_estop()
    assert safety.status_dict()["estop_latched"] is False


def test_motor_outputs_use_main_then_aux_and_reject_overflow():
    plan = plan_motor_outputs(10)
    assert [p["output"] for p in plan[:8]] == [f"MAIN {i}" for i in range(1, 9)]
    assert [p["output"] for p in plan[8:]] == ["AUX 1", "AUX 2"]
    assert plan[9]["param"] == "PWM_AUX_FUNC2" and plan[9]["value"] == 110
    with pytest.raises(ValueError, match="motor functions"):
        plan_motor_outputs(13)
    with pytest.raises(ValueError, match="exceed"):
        plan_motor_outputs(9, main_outputs=4, aux_outputs=4)
