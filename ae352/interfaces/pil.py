"""Pixhawk PIL transport for the unchanged AE352 protocol packet."""
import array
try:
    import fcntl
except ImportError:
    fcntl = None  # type: ignore[assignment]
import math
import os
import re
import select
import shutil
import struct
import subprocess
import sys
try:
    import termios
    import tty
except ImportError:
    termios = None  # type: ignore[assignment]
    tty = None  # type: ignore[assignment]
from time import monotonic

import numpy as np

from . import ControllerOutput
from ..aircraft_inputs import DT
from .sitl import FLAGS, PX4SITLController
from .udp_protocol import MAX_PACKET, Message, Packet, RC_STATUS_OUTPUT, STEP_RC_INPUT, STEP_RC_OUTPUT, UORB_TELEMETRY_OUTPUT

FLAG = 0x7e
ESCAPE = 0x7d
_WIN_COM_RE = re.compile(r"^(?:\\\\\.\\)?(COM\d+)$", re.IGNORECASE)
_WIN_SERIAL_BRIDGE = r"""
import struct, sys, time
try:
    import serial
except Exception as exc:
    sys.stdout.buffer.write(("EWindows pyserial import failed: %s\n" % exc).encode("utf-8", "replace"))
    sys.stdout.buffer.flush()
    raise SystemExit(1)

port = sys.argv[1]
try:
    ser = serial.Serial(
        port=port, baudrate=921600, bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
        timeout=0.005, write_timeout=0.5, rtscts=False, dsrdtr=False,
    )
except Exception as exc:
    sys.stdout.buffer.write(("EOpen %s failed: %s\n" % (port, exc)).encode("utf-8", "replace"))
    sys.stdout.buffer.flush()
    raise SystemExit(1)

stdin, stdout = sys.stdin.buffer, sys.stdout.buffer
stdout.write(b"OK\n")
stdout.flush()

def _read_exact(count):
    buf = bytearray()
    while len(buf) < count:
        chunk = stdin.read(count - len(buf))
        if not chunk:
            return b""
        buf.extend(chunk)
    return bytes(buf)

try:
    while True:
        header = _read_exact(6)
        if not header:
            break
        timeout_ms, size = struct.unpack("!IH", header)
        frame = _read_exact(size)
        if not frame:
            break
        deadline = time.monotonic() + timeout_ms / 1000.0
        try:
            ser.reset_input_buffer()
            ser.write(frame)
            ser.flush()
        except serial.SerialTimeoutException:
            msg = b"Pixhawk serial write deadline"
            stdout.write(struct.pack("!BH", 2, len(msg)) + msg)
            stdout.flush()
            continue
        except Exception as exc:
            msg = str(exc).encode("utf-8", "replace")
            stdout.write(struct.pack("!BH", 3, len(msg)) + msg)
            stdout.flush()
            continue
        raw = bytearray()
        collecting = False
        done = False
        status = 1
        while time.monotonic() < deadline and not done:
            try:
                chunk = ser.read(ser.in_waiting or 1)
            except Exception as exc:
                status = 3
                raw = bytearray(str(exc).encode("utf-8", "replace"))
                done = True
                break
            if not chunk:
                continue
            for b in chunk:
                if b == 0x7E:
                    if collecting and len(raw) > 1:
                        raw.append(b)
                        status = 0
                        done = True
                        break
                    collecting = True
                    raw = bytearray((b,))
                elif collecting:
                    raw.append(b)
                    if len(raw) > 2 * __MAX_PACKET__ + 4:
                        status = 0
                        done = True
                        break
        payload = bytes(raw) if status in (0, 3) else b""
        stdout.write(struct.pack("!BH", status, len(payload)) + payload)
        stdout.flush()
finally:
    ser.close()
""".replace("__MAX_PACKET__", str(MAX_PACKET))


def serial_frame(packet):
    if not 0 < len(packet) <= MAX_PACKET:
        raise ValueError("Invalid AE352 serial transmit size")
    return b"\x7e" + packet.replace(b"\x7d", b"\x7d\x5d").replace(b"\x7e", b"\x7d\x5e") + b"\x7e"


class _HDLCFrameDecoder:
    def __init__(self):
        self.packet = bytearray()
        self.collecting = False
        self.escaped = False

    def feed(self, chunk):
        for byte in chunk:
            if byte == FLAG:
                if self.escaped:
                    raise ValueError("Incomplete AE352 serial escape")
                if self.collecting and self.packet:
                    return bytes(self.packet)
                self.collecting = True
            elif self.collecting:
                if self.escaped:
                    byte ^= 0x20
                    if byte not in (FLAG, ESCAPE):
                        raise ValueError("Invalid AE352 serial escape")
                    self.escaped = False
                elif byte == ESCAPE:
                    self.escaped = True
                    continue
                self.packet.append(byte)
                if len(self.packet) > MAX_PACKET:
                    raise ValueError("Oversized AE352 serial packet")
        return None


def _resolve_windows_python():
    configured = os.environ.get("AE352_WIN_PYTHON")
    if configured:
        return [configured]
    for name in ("python.exe", "python3.exe"):
        resolved = shutil.which(name)
        if resolved:
            return [resolved]
    py_launcher = shutil.which("py.exe")
    if py_launcher:
        return [py_launcher, "-3"]
    raise OSError("Windows python.exe not found in PATH for COM port access; set AE352_WIN_PYTHON")


def _read_exact(stream, count):
    buf = bytearray()
    while len(buf) < count:
        chunk = stream.read(count - len(buf))
        if not chunk:
            return b""
        buf.extend(chunk)
    return bytes(buf)


class WindowsSerialTransport:
    """Bridge AE352 HDLC serial exchanges over WSL2 to a Windows COM port via pyserial."""

    def __init__(self, port, timeout=0.25):
        self.timeout = timeout
        match = _WIN_COM_RE.fullmatch(port.strip())
        if not match:
            raise ValueError(f"Invalid Windows COM port name: {port}")
        self.port = match.group(1).upper()
        cmd = [*_resolve_windows_python(), "-u", "-c", _WIN_SERIAL_BRIDGE, self.port]
        self.proc = subprocess.Popen(
            cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
        )
        try:
            ready_fds, _, _ = select.select([self.proc.stdout], [], [], 5.0)
            if not ready_fds:
                raise OSError(f"Timed out starting Windows Python COM bridge ({cmd[0]}) for {self.port}")
            ready = self.proc.stdout.readline()
            if ready != b"OK\n":
                stderr = self.proc.stderr.read().decode("utf-8", "replace").strip()
                detail = ready.decode("utf-8", "replace").lstrip("E").strip() or stderr or "unknown failure"
                raise OSError(f"Unable to open {self.port} via Windows Python ({cmd[0]}): {detail}")
        except BaseException:
            self.proc.kill()
            self.close()
            raise

    def close(self):
        proc, self.proc = self.proc, None
        if proc is not None:
            for stream in (proc.stdin, proc.stdout, proc.stderr):
                if stream is not None:
                    try:
                        stream.close()
                    except OSError:
                        pass
            try:
                proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()

    def exchange(self, request):
        return self.exchange_frame(serial_frame(request))

    def exchange_frame(self, frame):
        if self.proc is None or self.proc.poll() is not None:
            raise OSError("Pixhawk serial bridge closed")
        timeout_ms = max(1, int(round(self.timeout * 1000)))
        self.proc.stdin.write(struct.pack("!IH", timeout_ms, len(frame)) + frame)
        self.proc.stdin.flush()
        header = _read_exact(self.proc.stdout, 3)
        if not header:
            self.close()
            raise OSError("Pixhawk serial bridge disconnected")
        status, length = struct.unpack("!BH", header)
        payload = _read_exact(self.proc.stdout, length) if length else b""
        if len(payload) < length:
            self.close()
            raise OSError("Pixhawk serial bridge disconnected")
        if status == 1:
            raise TimeoutError("Pixhawk serial response deadline")
        if status == 2:
            raise TimeoutError(payload.decode("utf-8", "replace") or "Pixhawk serial write deadline")
        if status == 3:
            detail = payload.decode("utf-8", "replace")
            self.close()
            raise OSError(f"Pixhawk serial disconnected: {detail}")
        if status != 0:
            raise OSError(f"Unexpected Windows serial bridge status {status}")
        packet = _HDLCFrameDecoder().feed(payload)
        if packet is None:
            raise TimeoutError("Pixhawk serial response deadline")
        return packet


def open_serial_transport(device, timeout=0.25):
    if sys.platform == "win32":
        return PySerialTransport(device, timeout=timeout)
    if _WIN_COM_RE.fullmatch(device.strip()):
        return WindowsSerialTransport(device, timeout=timeout)
    if sys.platform == "darwin" or termios is None or not hasattr(termios, "B921600"):
        return PySerialTransport(device, timeout=timeout)
    return SerialTransport(device, timeout=timeout)


# macOS <IOKit/serial/ioss.h>: _IOW('T', 0, unsigned long); AppleUSBFTDI takes
# milliseconds directly (1 ms instead of the 16 ms FTDI default).
_DARWIN_IOSSDATALAT = 0x80000000 | (struct.calcsize("L") << 16) | (ord("T") << 8)


def _set_darwin_low_latency(ser, latency_ms=1):
    """Set macOS serial receive latency timer (1 ms) when supported by the driver."""
    if sys.platform != "darwin" or fcntl is None:
        return
    fileno_fn = getattr(ser, "fileno", None)
    if not callable(fileno_fn):
        return
    try:
        fd = fileno_fn()
    except (OSError, ValueError):
        return
    if not isinstance(fd, int) or fd < 0:
        return
    buf = array.array("L", [latency_ms])
    try:
        fcntl.ioctl(fd, _DARWIN_IOSSDATALAT, buf, True)
    except OSError:
        pass


class PySerialTransport:
    """POSIX pyserial transport for platforms like macOS where termios lacks B921600."""

    def __init__(self, device, timeout=0.25, *, baudrate=921600):
        try:
            import serial
        except ImportError as exc:
            raise OSError(
                f"macOS/high-baud serial on {device} requires pyserial (pip install pyserial)"
            ) from exc
        self._serial_mod = serial
        self.timeout = timeout
        kwargs = {
            "port": device,
            "baudrate": baudrate,
            "bytesize": serial.EIGHTBITS,
            "parity": serial.PARITY_NONE,
            "stopbits": serial.STOPBITS_ONE,
            "timeout": 0.005,
            "write_timeout": max(0.5, float(timeout)),
            "rtscts": False,
            "dsrdtr": False,
        }
        try:
            self.ser = serial.Serial(exclusive=True, **kwargs)
        except TypeError:
            self.ser = serial.Serial(**kwargs)
        _set_darwin_low_latency(self.ser)

    def close(self):
        ser, self.ser = self.ser, None
        if ser is not None:
            try:
                ser.close()
            except OSError:
                pass

    def exchange(self, request):
        return self.exchange_frame(serial_frame(request))

    def exchange_frame(self, frame):
        if self.ser is None:
            raise OSError("Pixhawk serial port closed")
        deadline = monotonic() + self.timeout
        try:
            self.ser.reset_input_buffer()
            self.ser.write(frame)
            self.ser.flush()
        except self._serial_mod.SerialTimeoutException as exc:
            raise TimeoutError("Pixhawk serial write deadline") from exc
        except OSError:
            raise

        decoder = _HDLCFrameDecoder()
        while monotonic() < deadline:
            chunk = self.ser.read(getattr(self.ser, "in_waiting", 0) or 1)
            if not chunk:
                continue
            decoded = decoder.feed(chunk)
            if decoded is not None:
                return decoded
        raise TimeoutError("Pixhawk serial response deadline")


class SerialTransport:
    def __init__(self, device, timeout=0.25):
        self.timeout = timeout
        self.fd = os.open(device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        self.exclusive = False
        try:
            fcntl.ioctl(self.fd, termios.TIOCEXCL)
            self.exclusive = True
            self.original = termios.tcgetattr(self.fd)
            tty.setraw(self.fd)
            settings = termios.tcgetattr(self.fd)
            settings[2] &= ~(termios.CSTOPB | termios.CRTSCTS)
            settings[2] |= termios.CLOCAL | termios.CREAD
            settings[4] = settings[5] = termios.B921600
            termios.tcsetattr(self.fd, termios.TCSANOW, settings)
            termios.tcflush(self.fd, termios.TCIOFLUSH)
        except termios.error as exc:
            self.close()
            raise OSError(*exc.args) from exc
        except BaseException:
            self.close()
            raise

    def close(self):
        fd, self.fd = self.fd, None
        if fd is not None:
            try:
                if hasattr(self, "original"):
                    termios.tcsetattr(fd, termios.TCSANOW, self.original)
            except termios.error:
                pass
            finally:
                try:
                    if self.exclusive:
                        fcntl.ioctl(fd, termios.TIOCNXCL)
                except OSError:
                    pass
                os.close(fd)

    def exchange(self, request):
        return self.exchange_frame(serial_frame(request))

    def exchange_frame(self, frame):
        deadline = monotonic() + self.timeout
        try:
            termios.tcflush(self.fd, termios.TCIFLUSH)
        except termios.error as exc:
            raise OSError(*exc.args) from exc
        pending = memoryview(frame)
        while pending:
            _, writable, _ = select.select([], [self.fd], [], max(0, deadline - monotonic()))
            if not writable or monotonic() >= deadline:
                raise TimeoutError("Pixhawk serial write deadline")
            try:
                pending = pending[os.write(self.fd, pending):]
            except BlockingIOError:
                continue

        decoder = _HDLCFrameDecoder()
        while monotonic() < deadline:
            readable, _, _ = select.select([self.fd], [], [], max(0, deadline - monotonic()))
            if not readable:
                break
            try:
                chunk = os.read(self.fd, 1024)
            except BlockingIOError:
                continue
            if not chunk:
                raise OSError("Pixhawk serial disconnected")
            decoded = decoder.feed(chunk)
            if decoded is not None:
                return decoded
        raise TimeoutError("Pixhawk serial response deadline")


class PixhawkPILController(PX4SITLController):
    label = "Pixhawk PIL"
    timeout_retries = 2

    def __init__(self, device, build_sha256, *, paced=False, record_samples=True):
        if len(build_sha256) != 64 or any(c not in "0123456789abcdef" for c in build_sha256):
            raise ValueError("Expected Pixhawk build SHA-256 must be 64 lowercase hex characters")
        super().__init__(transport=open_serial_transport(device, timeout=0.08), paced=paced, record_samples=record_samples,
                         expected_build=build_sha256)

    def step_rc(self, state, pilot_xy_speed, pilot_climb_speed, v_batt, timestamp_s, seq_id, armed,
                *, sync_target=False):
        if self.session is None:
            raise ValueError(f"{self.label} session requires reset")
        if len(state) != 12:
            raise ValueError(f"Invalid {self.label} state length")
        values = (*state, pilot_xy_speed, pilot_climb_speed, v_batt, timestamp_s)
        if (type(seq_id) is not int or seq_id != self.next_tick or
                timestamp_s != seq_id * DT or not all(map(math.isfinite, values)) or
                pilot_xy_speed <= 0 or pilot_climb_speed <= 0 or
                not isinstance(armed, (bool, int, np.bool_)) or v_batt < 0 or
                (armed and v_batt == 0)):
            raise ValueError(f"Invalid {self.label} tick, state, arm or voltage")
        packet = Packet(
            Message.STEP_RC, self.session, seq_id + 1, seq_id,
            STEP_RC_INPUT.pack(*values, int(bool(armed)), int(bool(sync_target))),
        )
        reply, start, end = self._exchange(packet)
        if reply.session != self.session or len(reply.payload) != STEP_RC_OUTPUT.size:
            self.session = None
            raise ValueError(f"{self.label} step_rc reply has unexpected session or length")
        unpacked = STEP_RC_OUTPUT.unpack(reply.payload)
        result = unpacked[:18]
        compute_us, mask = unpacked[18], unpacked[19]
        rc_axes = tuple(unpacked[20:24])
        rc_command = tuple(unpacked[24:30])
        rc_flags = unpacked[30]
        throttles = tuple(result[6:14])
        if (not all(map(math.isfinite, (*result, *rc_axes, *rc_command))) or
                any(not 0 <= x <= 1 for x in throttles) or
                (not armed and any(result)) or mask & ~0x7f):
            self.session = None
            raise ValueError(f"Invalid {self.label} RC controller output")
        self.next_tick += 1
        if self.record_samples:
            self.samples.append((seq_id, self.session, start, end))
        output = ControllerOutput(
            seq_id, *result[:3], tuple(result[3:6]), throttles, tuple(result[14:]),
            compute_us / 1e6, frozenset(name for bit, name in enumerate(FLAGS) if mask & (1 << bit)),
            communication_time_s=(end - start) / 1e9,
        )
        rc_status = {
            "valid": bool(rc_flags & 1),
            "arm_switch_mapped": bool(rc_flags & 2),
            "arm_switch_on": bool(rc_flags & 4),
        }
        return output, rc_axes, rc_command, rc_status

    def poll_rc(self, pilot_climb_speed, yaw_rate_max, *, armed=False):
        if self.session is None:
            raise ValueError(f"{self.label} session requires reset")
        if pilot_climb_speed <= 0 or yaw_rate_max <= 0 or not isinstance(armed, (bool, int, np.bool_)):
            raise ValueError(f"Invalid {self.label} RC poll arguments")
        packet = Packet(
            Message.RC_STATUS, self.session, self.next_tick + 1, self.next_tick,
            bytes([int(bool(armed))]),
        )
        reply, _, _ = self._exchange(packet)
        if reply.session != self.session or len(reply.payload) != RC_STATUS_OUTPUT.size:
            self.session = None
            raise ValueError(f"{self.label} rc_status reply has unexpected session or length")
        fwd, rgt, climb, yaw, rc_flags = RC_STATUS_OUTPUT.unpack(reply.payload)
        if not all(map(math.isfinite, (fwd, rgt, climb, yaw))):
            self.session = None
            raise ValueError(f"Invalid {self.label} RC status output")
        rc_axes = (fwd, rgt, -climb * pilot_climb_speed, yaw * yaw_rate_max)
        rc_status = {
            "valid": bool(rc_flags & 1),
            "arm_switch_mapped": bool(rc_flags & 2),
            "arm_switch_on": bool(rc_flags & 4),
        }
        return rc_axes, rc_status

    def read_px4_uorb(self):
        """Read the latest PX4 uORB telemetry snapshot (dits_control_log, actuator_motors, battery_status)."""
        if self.session is None or getattr(self, "_uorb_supported", True) is False:
            return None
        packet = Packet(Message.UORB_TELEMETRY, self.session, self.next_tick + 1, self.next_tick)
        try:
            reply = Packet.decode(self.transport.exchange(packet.encode()))
        except (ValueError, OSError):
            return None
        if (reply.sequence, reply.tick) != (packet.sequence, packet.tick):
            return None
        if reply.kind == Message.ERROR and reply.payload == b"\x06":
            self._uorb_supported = False
            return None
        if reply.kind != (Message.UORB_TELEMETRY | 0x80) or reply.session != self.session:
            return None
        if len(reply.payload) != UORB_TELEMETRY_OUTPUT.size:
            return None
        unpacked = UORB_TELEMETRY_OUTPUT.unpack(reply.payload)
        ts_us, seq_id, flags = unpacked[0], unpacked[1], unpacked[2]
        vals = unpacked[3:]
        pos_ned = list(vals[0:3])
        vel_ned = list(vals[3:6])
        att_rad = list(vals[6:9])
        rates_rad_s = list(vals[9:12])
        cmd = list(vals[12:18])
        throttles = [float(x) if math.isfinite(x) else 0.0 for x in vals[18:26]]
        actuator_motors = [float(x) if math.isfinite(x) else None for x in vals[26:34]]
        v_batt_used = float(vals[34])
        bms_v = float(vals[35])
        bms_a = float(vals[36])
        bms_connected = bool(flags & 32)
        v_batt = bms_v if (bms_connected and math.isfinite(bms_v) and bms_v > 0.0) else v_batt_used
        i_batt = bms_a if (bms_connected and math.isfinite(bms_a)) else None
        return {
            "timestamp_us": int(ts_us),
            "seq_id": int(seq_id),
            "ctrl_log_valid": bool(flags & 1),
            "dits_armed": bool(flags & 2),
            "autoland_active": bool(flags & 4),
            "px4_armed": bool(flags & 8),
            "motors_active": bool(flags & 16),
            "bms_connected": bms_connected,
            "pos_ned": pos_ned,
            "vel_ned": vel_ned,
            "att_rad": att_rad,
            "rates_rad_s": rates_rad_s,
            "cmd": cmd,
            "throttles": throttles,
            "actuator_motors": actuator_motors,
            "v_batt": v_batt if math.isfinite(v_batt) else None,
            "i_batt": i_batt,
        }
