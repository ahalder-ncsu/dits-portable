"""Pure-Python PX4 bootloader .px4 USB flasher (supports mocked transport in tests)."""

import base64
import json
from pathlib import Path
import struct
import time
from typing import Callable, Protocol
import zlib


class ByteStream(Protocol):
    def write(self, data: bytes) -> int: ...
    def read(self, size: int) -> bytes: ...
    def close(self) -> None: ...


# PX4 STM32/NuttX bootloader protocol constants (subset required for flashing .px4).
INSYNC = 0x12
EOC = 0x20
PROTO_OK = 0x10
PROTO_FAILED = 0x11
PROTO_INVALID = 0x13
PROTO_GET_SYNC = 0x21
PROTO_GET_DEVICE = 0x22
PROTO_CHIP_ERASE = 0x23
PROTO_PROG_MULTI = 0x27
PROTO_GET_CRC = 0x29
PROTO_REBOOT = 0x30
INFO_BL_REV = 1
INFO_BOARD_ID = 2
INFO_FLASH_SIZE = 4
PROG_MULTI_MAX = 252


def parse_px4_firmware(px4_path: Path | str) -> dict[str, object]:
    """Decode a `.px4` JSON firmware bundle into raw binary image + metadata."""
    doc = json.loads(Path(px4_path).read_text())
    compressed = base64.b64decode(doc["image"])
    image = zlib.decompress(compressed)
    # Pad image to 4-byte word boundary with 0xFF like px_uploader.py.
    while len(image) % 4 != 0:
        image += b"\xff"
    return {
        "board_id": int(doc["board_id"]),
        "board_revision": int(doc.get("board_revision", 0)),
        "image_size": int(doc.get("image_size", len(image))),
        "image": image,
        "git_identity": doc.get("git_identity", ""),
    }


def _px4_crc32_padded(image: bytes, flash_size: int) -> int:
    crc = zlib.crc32(image) & 0xFFFFFFFF
    if flash_size > len(image):
        # Compute CRC of trailing erased 0xFF flash efficiently in 4 KB chunks.
        blank = b"\xff" * 4096
        remaining = flash_size - len(image)
        while remaining >= len(blank):
            crc = zlib.crc32(blank, crc) & 0xFFFFFFFF
            remaining -= len(blank)
        if remaining:
            crc = zlib.crc32(b"\xff" * remaining, crc) & 0xFFFFFFFF
    return crc


class PX4BootloaderClient:
    """Minimal PX4 USB bootloader client for one-click firmware upload."""

    def __init__(self, stream: ByteStream):
        self.stream = stream

    def _expect_sync(self) -> None:
        resp = self.stream.read(2)
        if len(resp) != 2 or resp[0] != INSYNC or resp[1] != PROTO_OK:
            raise ValueError(f"Bootloader sync error: {resp!r}")

    def sync(self) -> None:
        self.stream.write(bytes((PROTO_GET_SYNC, EOC)))
        self._expect_sync()

    def get_info(self, item: int) -> int:
        self.stream.write(bytes((PROTO_GET_DEVICE, item, EOC)))
        raw = self.stream.read(4)
        if len(raw) != 4:
            raise ValueError(f"Bootloader get_info({item}) truncated")
        self._expect_sync()
        return struct.unpack("<I", raw)[0]

    def erase(self) -> None:
        self.stream.write(bytes((PROTO_CHIP_ERASE, EOC)))
        self._expect_sync()

    def program_bytes(self, data: bytes) -> None:
        if len(data) > PROG_MULTI_MAX:
            raise ValueError(f"Chunk exceeds {PROG_MULTI_MAX} bytes")
        self.stream.write(bytes((PROTO_PROG_MULTI, len(data))) + data + bytes((EOC,)))
        self._expect_sync()

    def get_crc(self) -> int:
        self.stream.write(bytes((PROTO_GET_CRC, EOC)))
        raw = self.stream.read(4)
        if len(raw) != 4:
            raise ValueError("Bootloader CRC truncated")
        self._expect_sync()
        return struct.unpack("<I", raw)[0]

    def reboot(self) -> None:
        self.stream.write(bytes((PROTO_REBOOT, EOC)))
        self._expect_sync()


def flash_px4_firmware(
    px4_path: Path | str,
    port: str | ByteStream,
    *,
    progress_cb: Callable[[float, str], None] | None = None,
) -> dict[str, object]:
    """Flash a `.px4` firmware file over a serial port name or injected ByteStream."""
    fw = parse_px4_firmware(px4_path)
    close_after = False
    if isinstance(port, str):
        import serial
        stream: ByteStream = serial.Serial(port, baudrate=115200, timeout=3.0, write_timeout=3.0)
        close_after = True
    else:
        stream = port

    try:
        client = PX4BootloaderClient(stream)
        client.sync()
        bl_rev = client.get_info(INFO_BL_REV)
        board_id = client.get_info(INFO_BOARD_ID)
        flash_size = client.get_info(INFO_FLASH_SIZE)
        if board_id != fw["board_id"]:
            raise ValueError(f"Board ID mismatch: target {board_id} != firmware {fw['board_id']}")
        if len(fw["image"]) > flash_size:
            raise ValueError(f"Image size {len(fw['image'])} exceeds flash size {flash_size}")
        if progress_cb:
            progress_cb(0.1, "Erasing Pixhawk flash...")
        client.erase()

        image: bytes = fw["image"]  # type: ignore[assignment]
        total = len(image)
        for offset in range(0, total, PROG_MULTI_MAX):
            client.program_bytes(image[offset:offset + PROG_MULTI_MAX])
            if progress_cb:
                frac = 0.1 + 0.8 * min(1.0, (offset + PROG_MULTI_MAX) / total)
                progress_cb(frac, f"Flashing {offset}/{total} bytes...")

        expected_crc = _px4_crc32_padded(image, flash_size)
        actual_crc = client.get_crc()
        if actual_crc != expected_crc:
            raise ValueError(f"Flash verify CRC mismatch: {actual_crc:#010x} != {expected_crc:#010x}")
        if progress_cb:
            progress_cb(0.98, "Rebooting Pixhawk...")
        client.reboot()
        if progress_cb:
            progress_cb(1.0, "Flash complete and verified")
        return {"board_id": board_id, "bl_rev": bl_rev, "flash_size": flash_size, "crc": actual_crc, "bytes": total}
    finally:
        if close_after:
            stream.close()
