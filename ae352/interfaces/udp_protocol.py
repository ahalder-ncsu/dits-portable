"""AE352 wire framing shared by the lockstep session and future transports."""
from dataclasses import dataclass
from enum import IntEnum
from struct import Struct
from zlib import crc32

VERSION = 1
HEADER = Struct("!4sBBHQQQ")
CHECKSUM = Struct("!I")
STEP_INPUT = Struct("!20dB")
STEP_OUTPUT = Struct("!18dQB")
STEP_RC_INPUT = Struct("!16dBB")
STEP_RC_OUTPUT = Struct("!18dQB10dB")
RC_STATUS_OUTPUT = Struct("!4dB")
TUNING_OUTPUT = Struct("!9d")
UORB_TELEMETRY_OUTPUT = Struct("!QIB37f")
MAX_PACKET = 512


class Message(IntEnum):
    STATUS = 1
    RESET = 2
    STEP = 3
    STEP_RC = 4
    RC_STATUS = 5
    TUNING = 6
    UORB_TELEMETRY = 7
    ERROR = 255


@dataclass(frozen=True)
class Packet:
    kind: int
    session: int
    sequence: int
    tick: int
    payload: bytes = b""

    def encode(self):
        body = HEADER.pack(b"AE35", VERSION, self.kind, len(self.payload),
                           self.session, self.sequence, self.tick) + self.payload
        return body + CHECKSUM.pack(crc32(body))

    @classmethod
    def decode(cls, wire):
        if not HEADER.size + CHECKSUM.size <= len(wire) <= MAX_PACKET:
            raise ValueError("Invalid AE352 packet size")
        body = wire[:-CHECKSUM.size]
        if CHECKSUM.unpack(wire[-CHECKSUM.size:])[0] != crc32(body):
            raise ValueError("Invalid AE352 checksum")
        magic, version, kind, size, session, sequence, tick = HEADER.unpack_from(body)
        if magic != b"AE35" or version != VERSION or size != len(body) - HEADER.size:
            raise ValueError("Invalid AE352 header, version or payload length")
        return cls(kind, session, sequence, tick, body[HEADER.size:])
