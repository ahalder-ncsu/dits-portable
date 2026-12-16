"""Transport and session adapter for the PX4 research controller."""
import hashlib
import math
from pathlib import Path
from secrets import randbits
import socket
from time import monotonic_ns, sleep
from typing import Protocol

import numpy as np

from ..aircraft_inputs import DT
from .controller import ControllerBackend, ControllerOutput
from .udp_protocol import MAX_PACKET, Message, Packet, STEP_INPUT, STEP_OUTPUT, TUNING_OUTPUT, VERSION

CONFIG_SHA256 = "31a65ef47579e2f66bc2b29d9cc336b5fc062e43905309057db6ae151a5e371b"
MISSION_SHA256 = "6f4b1415283070721e5f73efc90acdfb8839aa0a2986620cead363c62b401c7b"
PX4_REVISION = "935addf1d6bec6e955b155494a52e7eb4b750eb3"
PORT = 14592
FLAGS = ("waypoint_tilt", "yaw_error", "tilt_compensation", "thrust_floor",
         "mixer_collective", "mixer_roll_pitch", "mixer_yaw")
ERRORS = {1: "version", 2: "session", 3: "configuration", 4: "tick or sequence",
          5: "step input or result", 6: "message type or length"}


def verify_config_file(path):
    if hashlib.sha256(Path(path).read_bytes()).hexdigest() != CONFIG_SHA256:
        raise ValueError("Configuration file SHA-256 differs from accepted Stage 1")


def verify_mission_file(path):
    if hashlib.sha256(Path(path).read_bytes()).hexdigest() != MISSION_SHA256:
        raise ValueError("Mission definition SHA-256 differs from accepted Stage 1")


class PacketTransport(Protocol):
    """Exchange a single protocol packet with a bounded timeout."""

    def exchange(self, request: bytes) -> bytes: ...
    def close(self) -> None: ...


class LoopbackUDP:
    def __init__(self, timeout=0.25):
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.settimeout(timeout)
        self.socket.connect(("127.0.0.1", PORT))

    def exchange(self, request):
        self.socket.send(request)
        return self.socket.recv(MAX_PACKET + 1)

    def close(self):
        self.socket.close()


class PX4SITLController(ControllerBackend):
    label = "SITL"
    timeout_retries = 0

    def __init__(self, *, transport=None, paced=False, record_samples=True, expected_build=None):
        self.transport = transport if transport is not None else LoopbackUDP()
        self.expected_build = expected_build
        self.paced = paced
        self.record_samples = record_samples
        self.session = None
        self.metadata = {}
        self.samples = []
        self.deadline_misses = 0
        self.timeouts = 0
        self.packets_sent = 0
        self.packets_failed = 0

    def close(self):
        self.transport.close()

    def _exchange(self, request):
        wire = request.encode()
        retries_left = max(0, int(getattr(self, "timeout_retries", 0)))
        while True:
            self.packets_sent += 1
            start = monotonic_ns()
            try:
                reply = Packet.decode(self.transport.exchange(wire))
                end = monotonic_ns()
                if (reply.sequence, reply.tick) != (request.sequence, request.tick):
                    raise ValueError("Mismatched reply sequence or tick")
                if reply.kind == Message.ERROR and len(reply.payload) == 1:
                    raise ValueError(f"PX4 rejected {ERRORS.get(reply.payload[0], 'unknown error')}")
                if reply.kind != request.kind | 0x80 or not reply.session:
                    raise ValueError("Unexpected PX4 message type or session")
                return reply, start, end
            except TimeoutError as exc:
                self.timeouts += 1
                if retries_left > 0:
                    retries_left -= 1
                    continue
                self.packets_failed += 1
                self.session = None
                raise ValueError(f"{self.label} communication fault at tick {request.tick}: {exc}") from exc
            except (ValueError, OSError) as exc:
                self.packets_failed += 1
                self.session = None
                raise ValueError(f"{self.label} communication fault at tick {request.tick}: {exc}") from exc

    def reset(self, *, next_tick=0):
        self.session = None
        if next_tick == 0:
            self.timeouts = 0
            self.packets_sent = 0
            self.packets_failed = 0
        self.samples = []
        self.metadata = {}
        status, _, _ = self._exchange(Packet(Message.STATUS, 0, randbits(64), 0))
        if len(status.payload) != 129 or status.payload[:64] != CONFIG_SHA256.encode() or status.payload[-1] != 64:
            raise ValueError(f"{self.label} configuration identity or controller precision mismatch")
        identity = status.payload[64:128].decode("ascii")
        if any(char not in "0123456789abcdef" for char in identity):
            raise ValueError(f"Invalid {self.label} build identity")
        if self.expected_build is not None and identity != self.expected_build:
            raise ValueError(f"{self.label} firmware build SHA-256 mismatch")
        reply, _, _ = self._exchange(Packet(Message.RESET, status.session, randbits(64),
                                            next_tick, CONFIG_SHA256.encode()))
        if reply.payload or reply.session == status.session:
            raise ValueError(f"{self.label} reset did not establish a fresh session")
        self.session = reply.session
        self.next_tick = next_tick
        self.deadline = None
        self.deadline_misses = 0
        self.metadata = {"protocol_version": VERSION, "controller_build_sha256": identity,
                         "precision": "double", "configuration_sha256": CONFIG_SHA256,
                         "px4_base_revision": PX4_REVISION,
                         "pacing": "100 Hz" if self.paced else "unpaced"}

    def reset_at_tick(self, tick):
        self.reset(next_tick=tick)

    def read_tuning(self):
        if self.session is None:
            raise ValueError(f"{self.label} session requires reset")
        packet = Packet(Message.TUNING, self.session, self.next_tick + 1, self.next_tick)
        reply, _, _ = self._exchange(packet)
        if reply.session != self.session or len(reply.payload) != TUNING_OUTPUT.size:
            self.session = None
            raise ValueError(f"{self.label} tuning reply has unexpected session or length")
        values = TUNING_OUTPUT.unpack(reply.payload)
        if not all(map(math.isfinite, values)):
            self.session = None
            raise ValueError(f"Invalid {self.label} tuning output")
        return values[:4], values[4], values[5], values[6], values[7], values[8]

    def step(self, inp):
        if self.session is None:
            raise ValueError(f"{self.label} session requires reset")
        groups = (inp.position_ned, inp.attitude_rad, inp.velocity_ned, inp.body_rates_rad_s,
                  inp.mission_cmd)
        if tuple(map(len, groups)) != (3, 3, 3, 3, 6):
            raise ValueError(f"Invalid {self.label} state or command length")
        values = (*(value for group in groups for value in group), inp.v_batt, inp.timestamp_s)
        if (type(inp.seq_id) is not int or inp.seq_id != self.next_tick or
                inp.timestamp_s != inp.seq_id * DT or not all(map(math.isfinite, values)) or
                not isinstance(inp.armed, (bool, np.bool_)) or inp.v_batt < 0 or
                (inp.armed and inp.v_batt == 0)):
            raise ValueError(f"Invalid {self.label} tick, state, command, arm or voltage")
        if self.paced:
            now = monotonic_ns()
            if self.deadline is None:
                self.deadline = now
            elif now < self.deadline:
                sleep((self.deadline - now) / 1e9)
            else:
                self.deadline_misses += 1
            self.deadline += 10_000_000

        packet = Packet(Message.STEP, self.session, inp.seq_id + 1, inp.seq_id,
                        STEP_INPUT.pack(*values, int(inp.armed)))
        reply, start, end = self._exchange(packet)
        if reply.session != self.session or len(reply.payload) != STEP_OUTPUT.size:
            self.session = None
            raise ValueError(f"{self.label} step reply has unexpected session or length")
        *result, compute_us, mask = STEP_OUTPUT.unpack(reply.payload)
        throttles = tuple(result[6:14])
        if (not all(map(math.isfinite, result)) or any(not 0 <= x <= 1 for x in throttles) or
                (not inp.armed and any(result)) or mask & ~0x7f):
            self.session = None
            raise ValueError(f"Invalid {self.label} controller output")
        self.next_tick += 1
        if self.record_samples:
            self.samples.append((inp.seq_id, self.session, start, end))
        return ControllerOutput(
            inp.seq_id, *result[:3], tuple(result[3:6]), throttles, tuple(result[14:]),
            compute_us / 1e6, frozenset(name for bit, name in enumerate(FLAGS) if mask & (1 << bit)),
            communication_time_s=(end - start) / 1e9,
        )
