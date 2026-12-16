"""Cross-language verification of Option-B AE352P01 binary profile loading in C++ PX4 core."""

from pathlib import Path
from secrets import randbits
import shutil
import subprocess

import numpy as np
import pytest

from ae352.configuration import load_configuration
from ae352.interfaces import PythonReferenceController
from ae352.interfaces.udp_protocol import Message, Packet, STEP_INPUT, STEP_OUTPUT
from ae352.optimization import optimize
from ae352.simulation import controller_input, step_plant
from ae352.vehicle_spec import VehicleSpec, build_aircraft_model
from dits.app import resolve_digital_twin_root
from dits.hardware.runtime_profile import PROFILE_SIZE, encode_runtime_profile

DT_ROOT = resolve_digital_twin_root()
CONFIG_PATH = DT_ROOT / "ae352_config.v1.json"


def _compile_portable_test_lib(tmp_path: Path):
    if shutil.which("g++") is None:
        pytest.skip("g++ not available for C++ runtime profile test")
    inc = tmp_path / "inc"
    inc.mkdir()
    px4_dir = DT_ROOT / "dits"
    (inc / "controller.hpp").write_text((px4_dir / "controller.hpp").read_text())
    (inc / "controller_constants.hpp").write_text((px4_dir / "controller_constants.hpp").read_text())
    (inc / "identity.hpp").write_text(
        '#pragma once\n'
        '#define AE352_BUILD_HASH "' + ("b" * 64) + '"\n'
        '#define AE352_CONFIG_HASH "31a65ef47579e2f66bc2b29d9cc336b5fc062e43905309057db6ae151a5e371b"\n'
    )
    stub = tmp_path / "stub.cpp"
    stub.write_text('#include <cstdint>\nextern "C" uint64_t hrt_absolute_time() { return 1000ULL; }\n')
    so = tmp_path / "libae352_px4_profile_test.so"
    subprocess.check_call([
        "g++", "-shared", "-fPIC", "-std=c++17", "-O2", "-fno-fast-math", "-ffp-contract=off",
        f"-I{inc}", f"-I{px4_dir}",
        str(px4_dir / "portable_compile.cpp"), str(stub), "-o", str(so),
    ])
    import ctypes

    lib = ctypes.CDLL(str(so))
    lib.ae352_reset.argtypes = [ctypes.c_uint64]
    lib.ae352_load_runtime_profile.argtypes = [ctypes.c_char_p, ctypes.c_size_t]
    lib.ae352_load_runtime_profile.restype = ctypes.c_int
    lib.ae352_load_runtime_profile_file.argtypes = [ctypes.c_char_p]
    lib.ae352_load_runtime_profile_file.restype = ctypes.c_int
    lib.ae352_clear_runtime_profile.argtypes = []
    lib.ae352_has_runtime_profile.argtypes = []
    lib.ae352_has_runtime_profile.restype = ctypes.c_int
    lib.ae352_packet.argtypes = [ctypes.c_char_p, ctypes.c_size_t, ctypes.c_char_p]
    lib.ae352_packet.restype = ctypes.c_size_t
    return lib, ctypes


def _exchange(lib, ctypes, packet: Packet) -> Packet:
    raw = packet.encode()
    out_buf = ctypes.create_string_buffer(512)
    n = lib.ae352_packet(raw, len(raw), out_buf)
    assert n > 0
    return Packet.decode(out_buf.raw[:n])


def test_cpp_runtime_profile_matches_python_reference_for_custom_vehicles(tmp_path: Path):
    lib, ctypes = _compile_portable_test_lib(tmp_path)

    # 1. Verify custom scaled 8-rotor mass/inertia + custom 6-rotor hex both load and match Python < 1e-10.
    base_settings = load_configuration(CONFIG_PATH)
    cfg_ver = "31a65ef47579e2f66bc2b29d9cc336b5fc062e43905309057db6ae151a5e371b"

    custom8_dict = VehicleSpec.default_calibrated().to_dict()
    custom8_dict["mass_kg"] = 19.5
    custom8_dict["ixx"] = 1.25
    custom8_dict["iyy"] = 1.85
    custom8 = VehicleSpec.from_dict(custom8_dict)

    hex_spec = VehicleSpec.preset_hex()
    hex_settings, _, _ = optimize(spec=hex_spec)

    cases = [
        ("custom_8rotor", custom8, base_settings),
        ("hex_6rotor", hex_spec, hex_settings),
    ]

    for name, spec, settings in cases:
        model = build_aircraft_model(spec)
        blob = encode_runtime_profile(settings, model, config_version=cfg_ver)
        assert len(blob) == PROFILE_SIZE
        prof_path = tmp_path / f"{name}.bin"
        prof_path.write_bytes(blob)

        # Bad CRC file must be rejected cleanly
        bad_path = tmp_path / f"{name}_bad.bin"
        bad_arr = bytearray(blob)
        bad_arr[50] ^= 0xFF
        bad_path.write_bytes(bytes(bad_arr))
        assert lib.ae352_load_runtime_profile_file(str(bad_path).encode("utf-8")) == 0

        # Valid file loads and reports exact rotor count
        assert lib.ae352_load_runtime_profile_file(str(prof_path).encode("utf-8")) == 1
        assert lib.ae352_has_runtime_profile() == model.N_ROTORS

        # Run wire protocol Status + Reset + 10 armed ticks against PythonReferenceController
        lib.ae352_reset(1)
        st_rep = _exchange(lib, ctypes, Packet(Message.STATUS, 0, randbits(64), 0))
        rst_rep = _exchange(lib, ctypes, Packet(Message.RESET, st_rep.session, randbits(64), 0, cfg_ver.encode("ascii")))
        assert rst_rep.kind == Message.RESET | 0x80
        session = rst_rep.session

        py_ctrl = PythonReferenceController(settings, model=model)
        py_ctrl.reset()
        s = model.STATE0.copy()
        s[2] = -2.0
        p = model.PROP_STATE0.copy()
        cmd = (1.0, -0.5, -3.0, 0.2, -0.1, 0.15)
        for tick in range(10):
            inp = controller_input(s, p, cmd, True, tick, n_rotors=model.N_ROTORS)
            py_out = py_ctrl.step(inp)
            payload = STEP_INPUT.pack(
                *inp.position_ned, *inp.attitude_rad, *inp.velocity_ned, *inp.body_rates_rad_s,
                *inp.mission_cmd, inp.v_batt, inp.timestamp_s, int(inp.armed),
            )
            rep = _exchange(lib, ctypes, Packet(Message.STEP, session, tick + 1, tick, payload))
            cpp_vals = STEP_OUTPUT.unpack(rep.payload)
            cpp_thr = cpp_vals[6 : 6 + min(8, model.N_ROTORS)]
            assert np.allclose(cpp_thr, py_out.throttles[: min(8, model.N_ROTORS)], atol=1e-10), f"{name} mismatch at tick {tick}"
            pl = step_plant(s, p, py_out.throttles, True, model=model)
            s, p = pl.state, pl.propulsion

    lib.ae352_clear_runtime_profile()
    assert lib.ae352_has_runtime_profile() == 0
