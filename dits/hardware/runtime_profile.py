"""Option B checksummed binary runtime profile encoder/decoder for Pixhawk microSD."""

from dataclasses import asdict
import hashlib
import struct
from zlib import crc32

import numpy as np

from ae352.configuration import ControllerSettings
from ae352.tuning import ANCHORS
from ae352.vehicle_spec import AircraftModel, DEFAULT_MODEL

MAGIC = b"AE352P01"
MAX_ROTORS = 16
# Header: magic(8s), version(H), n_rotors(H), 25 scalars(25d), config_ver(64s), anchors(4*3*3=36d)
# Arrays padded to MAX_ROTORS: kf_hover(16d), kq_hover(16d), mixer_pinv(16*4=64d)
_HEADER_FMT = "<8sHH25d64s36d16d16d64d"
_BODY_SIZE = struct.calcsize(_HEADER_FMT)
PROFILE_SIZE = _BODY_SIZE + 4


def encode_runtime_profile(
    settings: ControllerSettings,
    model: AircraftModel | None = None,
    *,
    config_version: str = "",
) -> bytes:
    """Pack vehicle/allocator/controller constants into deterministic binary AE352P01 format."""
    m = DEFAULT_MODEL if model is None else model
    if not (3 <= m.N_ROTORS <= MAX_ROTORS):
        raise ValueError(f"Runtime profile supports 3..{MAX_ROTORS} rotors, got {m.N_ROTORS}")

    ver_bytes = (config_version or ("0" * 64)).encode("ascii")[:64].ljust(64, b"0")
    scalars = (
        float(m.DT), float(m.G), float(m.DRAG_K),
        float(m.MASS), float(m.IXX), float(m.IYY), float(m.IZZ),
        float(m.TILT_MAX), float(m.OMEGA_MAX_STATIC),
        float(m.BATT_I_MAX), float(m.ESC_EFF), float(m.I_MAX_ESC_INPUT), float(m.I_MAX_MOTOR),
        float(m.KE), float(m.KT), float(m.MIXER_THROTTLE_MIN), float(m.OMEGA_TIP_LIMIT), float(m.RM),
        float(settings.TAU_ACT), float(settings.KP_POS), float(settings.KD_POS),
        float(settings.YAW_RATE_MAX), float(settings.PILOT_CLIMB_SPEED),
        float(m.PILOT_XY_SPEED), float(36.0),
    )

    # Anchors order: alt(3x3), roll(3x3), pitch(3x3), yaw(3x3).
    # For custom models where ANCHORS haven't been scaled, center nominal on settings.K_* cleanly.
    anchor_vals: list[float] = []
    for axis, attr in (("alt", "K_ALT"), ("roll", "K_ROLL"), ("pitch", "K_PITCH"), ("yaw", "K_YAW")):
        nom = np.asarray(getattr(settings, attr), dtype=float)
        if model is None or m is DEFAULT_MODEL:
            soft, _, crisp = (np.asarray(r, dtype=float) for r in ANCHORS[axis])
        else:
            soft = 0.5 * nom
            crisp = 1.6 * nom
        for row in (soft, nom, crisp):
            anchor_vals.extend(float(x) for x in row)

    kf = np.zeros(MAX_ROTORS, dtype=float)
    kq = np.zeros(MAX_ROTORS, dtype=float)
    pinv = np.zeros((MAX_ROTORS, 4), dtype=float)
    kf[: m.N_ROTORS] = np.asarray(m.KF_HOVER, dtype=float)
    kq[: m.N_ROTORS] = np.asarray(m.KQ_HOVER, dtype=float)
    pinv[: m.N_ROTORS, :] = np.asarray(m.MIXER_PINV, dtype=float)

    body = struct.pack(
        _HEADER_FMT,
        MAGIC,
        1,
        int(m.N_ROTORS),
        *scalars,
        ver_bytes,
        *anchor_vals,
        *kf.tolist(),
        *kq.tolist(),
        *pinv.ravel().tolist(),
    )
    return body + struct.pack("<I", crc32(body) & 0xFFFFFFFF)


def decode_runtime_profile(blob: bytes) -> dict[str, object]:
    """Verify CRC32 + magic and unpack an AE352P01 binary runtime profile."""
    if len(blob) != PROFILE_SIZE:
        raise ValueError(f"Expected {PROFILE_SIZE} bytes for AE352P01 profile, got {len(blob)}")
    body, (rx_crc,) = blob[:-4], struct.unpack("<I", blob[-4:])
    calc_crc = crc32(body) & 0xFFFFFFFF
    if calc_crc != rx_crc:
        raise ValueError(f"Profile CRC32 mismatch: expected {calc_crc:#010x}, got {rx_crc:#010x}")
    fields = struct.unpack(_HEADER_FMT, body)
    if fields[0] != MAGIC or fields[1] != 1:
        raise ValueError("Invalid AE352P01 profile magic or version")
    n_rot = int(fields[2])
    scalars = fields[3:28]
    ver = fields[28].decode("ascii", "replace")
    anchors = np.array(fields[29:65], dtype=float).reshape(4, 3, 3)
    kf = np.array(fields[65:81], dtype=float)[:n_rot]
    kq = np.array(fields[81:97], dtype=float)[:n_rot]
    pinv = np.array(fields[97:161], dtype=float).reshape(MAX_ROTORS, 4)[:n_rot]
    return {
        "n_rotors": n_rot,
        "config_version": ver,
        "profile_sha256": hashlib.sha256(blob).hexdigest(),
        "dt": scalars[0],
        "g": scalars[1],
        "drag_k": scalars[2],
        "mass": scalars[3],
        "ixx": scalars[4],
        "iyy": scalars[5],
        "izz": scalars[6],
        "tilt_max": scalars[7],
        "omega_max_static": scalars[8],
        "tau_act": scalars[18],
        "kp_pos": scalars[19],
        "kd_pos": scalars[20],
        "yaw_rate_max": scalars[21],
        "climb_max": scalars[22],
        "anchors": anchors,
        "kf_hover": kf,
        "kq_hover": kq,
        "mixer_pinv": pinv,
    }
