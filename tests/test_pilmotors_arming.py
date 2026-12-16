"""Tests for pilmotors direct motor arming, firmware variant isolation, and host/Ch8 sync."""

from __future__ import annotations

import ctypes
from pathlib import Path
import shutil
import subprocess

import numpy as np
import pytest
import yaml

from ae352.configuration import load_configuration
from ae352.interfaces import ControllerOutput
from ae352.vehicle_spec import DEFAULT_MODEL
from dits.app import resolve_digital_twin_root
from dits.engine.realtime_loop import RealtimeEngine
from dits.hardware.px4_builder import FMU_V6X_OVERLAYS
from dits.hardware.safety_supervisor import SafetySupervisor

DT_ROOT = resolve_digital_twin_root()
CTRL_DIR = DT_ROOT / "dits"
INIT_DIR = DT_ROOT / "px4_extras" / "board" / "init"
CONFIG_PATH = DT_ROOT / "ae352_config.v1.json"
MISSIONS_PATH = DT_ROOT / "missions" / "ae352-v1.json"


def _compile_motor_output_lib(tmp_path: Path):
    if shutil.which("g++") is None:
        pytest.skip("g++ not available for C++ dits_motor_output.hpp test")
    wrapper = tmp_path / "motor_test_wrapper.cpp"
    wrapper.write_text(
        '#include "dits_motor_output.hpp"\n'
        '#include <cstdint>\n'
        'extern "C" int eval_motor_gate(\n'
        '    int out_enabled, int commander_armed, int lockdown, int kill,\n'
        '    int termination, int esc_calibration, int reply_valid, int reply_bad,\n'
        '    int host_armed, uint64_t reply_age_us, uint32_t rotor_count,\n'
        '    const double *throttles, const float *scale, float cap, float *out)\n'
        '{\n'
        '    dits_motor::Gate g{};\n'
        '    g.out_enabled = out_enabled != 0;\n'
        '    g.commander_armed = commander_armed != 0;\n'
        '    g.lockdown = lockdown != 0;\n'
        '    g.kill = kill != 0;\n'
        '    g.termination = termination != 0;\n'
        '    g.esc_calibration = esc_calibration != 0;\n'
        '    g.reply_valid = reply_valid != 0;\n'
        '    g.reply_bad = reply_bad != 0;\n'
        '    g.host_armed = host_armed != 0;\n'
        '    g.reply_age_us = reply_age_us;\n'
        '    g.rotor_count = rotor_count;\n'
        '    return int(dits_motor::compute(g, throttles, scale, cap, out));\n'
        '}\n',
        encoding="utf-8",
    )
    so = tmp_path / "libdits_motor_test.so"
    subprocess.check_call([
        "g++", "-shared", "-fPIC", "-std=c++17", "-O2",
        f"-I{CTRL_DIR}", str(wrapper), "-o", str(so),
    ])
    lib = ctypes.CDLL(str(so))
    lib.eval_motor_gate.argtypes = [
        ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int,
        ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int,
        ctypes.c_int, ctypes.c_uint64, ctypes.c_uint32,
        ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_float),
        ctypes.c_float, ctypes.POINTER(ctypes.c_float),
    ]
    lib.eval_motor_gate.restype = ctypes.c_int
    return lib


def test_dits_motor_output_cpp_gating_and_scaling(tmp_path: Path) -> None:
    lib = _compile_motor_output_lib(tmp_path)
    throttles = (ctypes.c_double * 8)(0.1, 0.2, 0.41, 0.6, 0.8, 0.9, 1.0, 0.5)
    scales = (ctypes.c_float * 12)(*([1.0] * 12))
    out = (ctypes.c_float * 12)()

    def run(**kw):
        args = dict(
            out_enabled=1, commander_armed=1, lockdown=0, kill=0,
            termination=0, esc_calibration=0, reply_valid=1, reply_bad=0,
            host_armed=1, reply_age_us=10_000, rotor_count=8, cap=1.0,
        )
        args.update(kw)
        reason = lib.eval_motor_gate(
            args["out_enabled"], args["commander_armed"], args["lockdown"], args["kill"],
            args["termination"], args["esc_calibration"], args["reply_valid"], args["reply_bad"],
            args["host_armed"], args["reply_age_us"], args["rotor_count"],
            throttles, scales, args["cap"], out,
        )
        return reason, [out[i] for i in range(12)]

    # 1. Full range when armed and fresh
    reason, vals = run(cap=1.0)
    assert reason == 0  # Reason::Ok
    assert vals[:8] == pytest.approx([0.1, 0.2, 0.41, 0.6, 0.8, 0.9, 1.0, 0.5], abs=1e-6)
    assert all(np.isnan(v) for v in vals[8:])

    # 2. HostDisarmed takes priority over NotArmed when host disarms
    reason, vals = run(host_armed=0, commander_armed=0)
    assert reason == 4  # Reason::HostDisarmed
    assert all(np.isnan(v) for v in vals)

    # 3. Commander not yet armed while host is armed fails closed to NaN
    reason, vals = run(host_armed=1, commander_armed=0)
    assert reason == 2  # Reason::NotArmed
    assert all(np.isnan(v) for v in vals)

    # 4. Stale/bad/missing/disabled/lockdown all fail closed to NaN
    assert run(out_enabled=0)[0] == 1       # Disabled
    assert run(lockdown=1)[0] == 3          # Lockdown
    assert run(kill=1)[0] == 3              # Lockdown
    assert run(termination=1)[0] == 3       # Lockdown
    assert run(reply_valid=0)[0] == 5       # NoReply
    assert run(reply_age_us=50_001)[0] == 6 # StaleReply
    assert run(reply_bad=1)[0] == 7         # BadReply
    assert run(rotor_count=9)[0] == 8       # Unsupported
    for kw in (
        dict(out_enabled=0), dict(kill=1), dict(reply_valid=0),
        dict(reply_age_us=50_001), dict(reply_bad=1),
    ):
        _, v = run(**kw)
        assert all(np.isnan(x) for x in v)


def test_pilmotors_defaults_and_pil_simulation_isolation() -> None:
    motor_params = yaml.safe_load((CTRL_DIR / "dits_motor_params.yaml").read_text(encoding="utf-8"))
    defs = motor_params["parameters"][0]["definitions"]
    assert defs["DITS_OUT_EN"]["default"] == 1
    assert defs["DITS_OUT_MAX"]["default"] == pytest.approx(1.0)

    # px4_fmu-v6x_pil remains simulation-only and untouched
    pil_opts = FMU_V6X_OVERLAYS["pil"]
    assert "CONFIG_DITS_MOTOR_OUTPUT=n" in pil_opts
    assert "CONFIG_DRIVERS_ENNOID_BMS=n" in pil_opts
    assert not any("HX711" in opt for opt in pil_opts)
    assert 'CONFIG_BOARD_ADDITIONAL_INIT="rc.dits_pil"' in pil_opts

    rc_pil = (INIT_DIR / "rc.dits_pil").read_text(encoding="utf-8")
    assert "DITS_BENCH_DRIVERS 0" in rc_pil
    assert "CBRK_" not in rc_pil
    assert "DITS_PILMOTORS_ARM_BYPASS" not in rc_pil

    # px4_fmu-v6x_pilmotors enables motor output, gated bench arm bypasses, and safe GCC 16+LTO stack sizes
    pm_opts = FMU_V6X_OVERLAYS["pilmotors"]
    assert "CONFIG_DITS_MOTOR_OUTPUT=y" in pm_opts
    assert "CONFIG_LOGGER_STACK_SIZE=8192" in pm_opts
    assert "CONFIG_WQ_UAVCAN_STACKSIZE=6144" in pm_opts
    assert 'CONFIG_BOARD_ADDITIONAL_INIT="rc.dits_pilmotors"' in pm_opts

    rc_pm = (INIT_DIR / "rc.dits_pilmotors").read_text(encoding="utf-8")
    assert "if param greater -s DITS_OUT_EN -1" in rc_pm
    assert "set DITS_PILMOTORS_ARM_BYPASS 1" in rc_pm
    assert "CBRK_IO_SAFETY 22027" in rc_pm
    assert "CBRK_USB_CHK 197848" in rc_pm
    assert "CBRK_SUPPLY_CHK 894281" in rc_pm
    assert "CBRK_FLIGHTTERM 121212" in rc_pm

    rc_extras = (INIT_DIR / "rc.board_extras").read_text(encoding="utf-8")
    assert 'if [ "$DITS_PILMOTORS_ARM_BYPASS" = "1" ]' in rc_extras
    assert "hx711_loadcell" not in rc_extras
    assert "battery_status stop" not in rc_extras
    assert "param set BAT1_SOURCE" not in rc_extras
    assert "dits start" in rc_extras
    for expected in (
        "COM_DISARM_PRFLT -1",
        "COM_DISARM_LAND -1",
        "COM_SPOOLUP_TIME 0",
        "COM_ARM_HFLT_CHK 0",
        "COM_ARM_BAT_MIN -1",
        "COM_ARM_CHK_ESCS 0",
        "COM_ARM_MAG_STR 0",
        "FD_FAIL_R 0",
        "FD_FAIL_P 0",
    ):
        assert expected in rc_extras

    serial_cpp = (CTRL_DIR / "serial_controller.cpp").read_text(encoding="utf-8")
    assert "VEHICLE_CMD_COMPONENT_ARM_DISARM" in serial_cpp
    assert "21196.0f" in serial_cpp
    assert "if (size < 36)" in serial_cpp
    assert "(now - _last_host_pkt_us) < 200000ULL" in serial_cpp


def test_realtime_engine_keyboard_and_rc_ch8_arming_sync() -> None:
    class FakePilBackend:
        def __init__(self):
            self.step_armed: list[bool] = []
            self.step_rc_armed: list[bool] = []
            self.next_rc_arm_switch = False
            self.resets = 0
            self.reset_ticks: list[int] = []

        def reset(self):
            self.resets += 1

        def reset_at_tick(self, tick: int):
            self.reset_ticks.append(int(tick))

        def step(self, inp):
            self.step_armed.append(bool(inp.armed))
            thr = tuple([0.41 if inp.armed else 0.0] * 8)
            return ControllerOutput(inp.seq_id, 0.0, 0.0, 0.0, (0.0, 0.0, 0.0), thr, (0.0, 0.0, 0.0, 0.0), 1e-4, frozenset())

        def step_rc(self, state, xy, climb, v_batt, t_s, tick, armed, *, sync_target=False):
            self.step_rc_armed.append(bool(armed))
            thr = tuple([0.41 if armed else 0.0] * 8)
            out = ControllerOutput(tick, 0.0, 0.0, 0.0, (0.0, 0.0, 0.0), thr, (0.0, 0.0, 0.0, 0.0), 1e-4, frozenset())
            cmd = [float(state[0]), float(state[1]), float(state[2]), 0.0, 0.0, float(state[5])]
            rc_status = {"valid": True, "arm_switch_mapped": True, "arm_switch_on": self.next_rc_arm_switch}
            return out, (0.0, 0.0, 0.0, 0.0), cmd, rc_status

    settings = load_configuration(CONFIG_PATH)
    safety = SafetySupervisor()
    engine = RealtimeEngine(settings, MISSIONS_PATH, safety)
    backend = FakePilBackend()

    # 1. KEYBOARD mode: Arm/Disarm and E-Stop
    with engine._lock:
        engine.primary_backend = backend
        engine.step_mode = 4
        engine.input_mode = "KEYBOARD"
        engine._init_sim_state()
    assert engine.armed is True
    engine.step_once()
    assert backend.step_armed[-1] is True

    assert engine.toggle_arm() is False
    assert backend.reset_ticks[-1] == 1
    assert backend.resets == 1  # only initial _init_sim_state() reset(0)
    engine.step_once()
    assert backend.step_armed[-1] is False

    assert engine.toggle_arm() is True
    assert backend.reset_ticks[-1] == 2
    engine.step_once()
    assert backend.step_armed[-1] is True

    safety.trigger_estop("bench estop")
    assert engine.armed is False
    assert engine.paused is True
    safety.clear_estop()

    # 2. RC mode: Ch8 switch arms/disarms host, and E-Stop blocks Ch8 arming
    with engine._lock:
        engine.primary_backend = backend
        engine.step_mode = 4
        engine.input_mode = "RC"
        engine._init_sim_state()
    assert engine.armed is False

    backend.next_rc_arm_switch = False
    engine.step_once()
    assert engine.armed is False

    # Flip Ch8 on -> host arms on next tick
    backend.next_rc_arm_switch = True
    engine.step_once()
    assert engine.armed is True
    engine.step_once()
    assert backend.step_rc_armed[-1] is True

    # Flip Ch8 off -> host disarms immediately
    backend.next_rc_arm_switch = False
    engine.step_once()
    assert engine.armed is False
    engine.step_once()
    assert backend.step_rc_armed[-1] is False

    # E-Stop latched prevents Ch8 from arming
    safety.trigger_estop("estop latched")
    engine.paused = False
    backend.next_rc_arm_switch = True
    engine.step_once()
    assert engine.armed is False
    assert backend.step_rc_armed[-1] is False


def test_realtime_engine_runs_all_14_missions_in_stage4_mode() -> None:
    from dits.engine.workbench_missions import WORKBENCH_MISSIONS

    class CountingPilBackend:
        def __init__(self):
            self.ticks = 0
            self.armed_seen = False

        def reset(self):
            pass

        def step(self, inp):
            self.ticks += 1
            if inp.armed:
                self.armed_seen = True
            thr = tuple([0.41 if inp.armed else 0.0] * 8)
            return ControllerOutput(inp.seq_id, 0.0, 0.0, 0.0, (0.0, 0.0, 0.0), thr, (0.0, 0.0, 0.0, 0.0), 1e-4, frozenset())

    settings = load_configuration(CONFIG_PATH)
    engine = RealtimeEngine(settings, MISSIONS_PATH, SafetySupervisor())
    for mission in WORKBENCH_MISSIONS:
        backend = CountingPilBackend()
        with engine._lock:
            engine.primary_backend = backend
            engine.step_mode = 4
            engine.input_mode = "MISSION"
            engine.case_key = mission["id"]
            engine._init_sim_state()
        assert engine.armed is True
        for _ in range(3):
            engine.step_once()
        assert backend.ticks == 3
        assert backend.armed_seen is True


def test_screen4b_uorb_readback_ulog_extraction_and_ui_elements(tmp_path: Path) -> None:
    import json
    from ae352.interfaces.pil import PixhawkPILController
    from ae352.interfaces.sitl import CONFIG_SHA256
    from ae352.interfaces.udp_protocol import Message, Packet, UORB_TELEMETRY_OUTPUT
    from dits.engine.ulog_parser import extract_4b_plots_from_ulog
    from dits.server import DesktopBackendHub, UI_DIR

    # 1. C++ UorbTelemetry (kind == 7) reply roundtrip through PixhawkPILController.read_px4_uorb()
    if shutil.which("g++") is not None:
        (tmp_path / "identity.hpp").write_text(
            f'#pragma once\n#define AE352_BUILD_HASH "{"c" * 64}"\n#define AE352_CONFIG_HASH "{CONFIG_SHA256}"\n',
            encoding="utf-8",
        )
        shim = tmp_path / "shim.cpp"
        shim.write_text('extern "C" unsigned long long hrt_absolute_time() { return 5000ULL; }\n', encoding="utf-8")
        so = tmp_path / "libuorb_test.so"
        subprocess.check_call([
            "g++", "-shared", "-fPIC", "-std=c++17", "-O2",
            f"-I{tmp_path}", f"-I{CTRL_DIR}",
            str(CTRL_DIR / "portable_compile.cpp"), str(shim), "-o", str(so),
        ])
        lib = ctypes.CDLL(str(so))
        lib.ae352_reset.argtypes = [ctypes.c_uint64]
        lib.ae352_packet.argtypes = [ctypes.c_char_p, ctypes.c_size_t, ctypes.c_char_p]
        lib.ae352_packet.restype = ctypes.c_size_t
        lib.ae352_build_uorb_reply.argtypes = [
            ctypes.c_char_p, ctypes.c_size_t, ctypes.c_char_p, ctypes.c_size_t, ctypes.c_char_p,
        ]
        lib.ae352_build_uorb_reply.restype = ctypes.c_size_t

        uorb_payload = UORB_TELEMETRY_OUTPUT.pack(
            1_250_000, 42, 1 | 2 | 8 | 16,
            1.0, 2.0, -3.5,          # pos_ned
            0.5, -0.2, -0.1,         # vel_ned
            0.05, -0.04, 0.2,        # att_rad
            0.01, 0.02, -0.03,       # rates_rad_s
            1.2, 2.1, -4.0, 0.4, 0.0, 0.25,  # cmd
            0.41, 0.42, 0.41, 0.42, 0.41, 0.42, 0.41, 0.42,  # dits throttles
            0.40, 0.41, 0.40, 0.41, 0.40, 0.41, 0.40, 0.41,  # actuator_motors
            44.2, float("nan"), float("nan"),
        )

        class FakeTransport:
            def exchange(self, wire):
                out = ctypes.create_string_buffer(512)
                pkt = Packet.decode(wire)
                if pkt.kind == Message.UORB_TELEMETRY:
                    n = lib.ae352_build_uorb_reply(wire, len(wire), uorb_payload, len(uorb_payload), out)
                else:
                    n = lib.ae352_packet(wire, len(wire), out)
                assert n > 0
                return out.raw[:n]

            def close(self):
                pass

        lib.ae352_reset(77)
        ctrl = object.__new__(PixhawkPILController)
        ctrl.transport = FakeTransport()
        ctrl.paced = False
        ctrl.record_samples = False
        ctrl.expected_build = "c" * 64
        ctrl.session = ctrl.next_tick = ctrl.deadline = None
        ctrl.deadline_misses = ctrl.timeouts = 0
        ctrl.samples = []
        ctrl.metadata = {}
        ctrl.reset()

        snap = ctrl.read_px4_uorb()
        assert snap is not None
        assert snap["ctrl_log_valid"] is True
        assert snap["px4_armed"] is True and snap["motors_active"] is True
        assert snap["seq_id"] == 42
        assert snap["v_batt"] == pytest.approx(44.2, abs=1e-4)
        assert snap["i_batt"] is None

        # Verify RealtimeEngine stores and formats Screen 4B traces without NaN
        eng = RealtimeEngine(load_configuration(CONFIG_PATH), MISSIONS_PATH, SafetySupervisor())
        eng._record_px4_uorb(snap)
        traces = eng.px4_uorb_traces()
        assert traces is not None
        assert traces["power"]["i_batt"] is None
        assert len(traces["throttles"]["rotors"]) == 8
        json.dumps(traces, allow_nan=False)

    # 2. ULog fallback extraction (dits_control_log)
    fake_ulog = {
        "topics": [
            {
                "name": "dits_control_log",
                "fields": [
                    {"name": "pos_ned[0]", "time_s": [10.0, 10.1], "values": [1.0, 1.5]},
                    {"name": "pos_ned[1]", "time_s": [10.0, 10.1], "values": [0.0, 0.2]},
                    {"name": "pos_ned[2]", "time_s": [10.0, 10.1], "values": [-2.0, -2.5]},
                    {"name": "cmd[0]", "time_s": [10.0, 10.1], "values": [1.0, 1.5]},
                    {"name": "cmd[1]", "time_s": [10.0, 10.1], "values": [0.0, 0.2]},
                    {"name": "cmd[2]", "time_s": [10.0, 10.1], "values": [-2.0, -2.5]},
                    {"name": "v_batt_used", "time_s": [10.0, 10.1], "values": [44.8, 44.7]},
                    {"name": "throttles[0]", "time_s": [10.0, 10.1], "values": [0.41, 0.42]},
                ],
            }
        ]
    }
    p4b = extract_4b_plots_from_ulog(fake_ulog)
    assert p4b is not None and p4b["source"] == "ulog:dits_control_log"
    assert p4b["t"] == pytest.approx([0.0, 0.1])
    assert p4b["pos"]["z"] == pytest.approx([2.0, 2.5])
    assert p4b["power"]["i_batt"] is None
    json.dumps(p4b, allow_nan=False)

    # 3. REST route /api/step4b/live returns empty/none cleanly when idle, and UI elements exist
    hub = DesktopBackendHub(DT_ROOT)
    code, live_doc = hub.handle_rest("GET", "/api/step4b/live", {})
    assert code == 200 and live_doc["ok"] is True and live_doc["active"] is False and live_doc["traces"] is None

    html = (UI_DIR / "index.html").read_text(encoding="utf-8")
    assert 'id="s4-motor-pole"' in html
    assert "Props Off / Drone Tied Down" in html
    for i in range(6):
        assert f'id="p4b-{i}"' in html
    charts_js = (UI_DIR / "charts.js").read_text(encoding="utf-8")
    assert "renderPx4Grid" in charts_js
    app_js = (UI_DIR / "app.js").read_text(encoding="utf-8")
    assert "/api/step4b/live" in app_js
    assert "syncMotorPoleUI" in app_js


def test_pil_transient_serial_retry_and_idempotent_step(tmp_path: Path) -> None:
    if shutil.which("g++") is None:
        pytest.skip("g++ not available for C++ idempotent retry test")

    from ae352.interfaces.pil import PixhawkPILController
    from ae352.interfaces.sitl import CONFIG_SHA256
    from ae352.interfaces.udp_protocol import Message, Packet
    from ae352.simulation import controller_input

    (tmp_path / "identity.hpp").write_text(
        f'#pragma once\n#define AE352_BUILD_HASH "{"d" * 64}"\n#define AE352_CONFIG_HASH "{CONFIG_SHA256}"\n',
        encoding="utf-8",
    )
    shim = tmp_path / "shim.cpp"
    shim.write_text('extern "C" unsigned long long hrt_absolute_time() { return 10000ULL; }\n', encoding="utf-8")
    so = tmp_path / "libretry_test.so"
    subprocess.check_call([
        "g++", "-shared", "-fPIC", "-std=c++17", "-O2",
        f"-I{tmp_path}", f"-I{CTRL_DIR}",
        str(CTRL_DIR / "portable_compile.cpp"), str(shim), "-o", str(so),
    ])
    lib = ctypes.CDLL(str(so))
    lib.ae352_reset.argtypes = [ctypes.c_uint64]
    lib.ae352_packet_rc.argtypes = [
        ctypes.c_char_p, ctypes.c_size_t,
        ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint8,
        ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double,
        ctypes.c_char_p,
    ]
    lib.ae352_packet_rc.restype = ctypes.c_size_t

    class FlakyTransport:
        def __init__(self):
            self.drop_next_request = False
            self.drop_next_reply = False

        def exchange(self, wire):
            pkt = Packet.decode(wire)
            if self.drop_next_request and pkt.kind in (Message.STEP, Message.STEP_RC):
                self.drop_next_request = False
                raise TimeoutError("Pixhawk serial response deadline")
            out = ctypes.create_string_buffer(512)
            n = lib.ae352_packet_rc(wire, len(wire), 1, 1, 1, 0.0, 0.0, 0.0, 0.0, out)
            assert n > 0
            if self.drop_next_reply and pkt.kind in (Message.STEP, Message.STEP_RC):
                self.drop_next_reply = False
                raise TimeoutError("Pixhawk serial response deadline")
            return out.raw[:n]

        def close(self):
            pass

    lib.ae352_reset(99)
    transport = FlakyTransport()
    ctrl = object.__new__(PixhawkPILController)
    ctrl.transport = transport
    ctrl.paced = False
    ctrl.record_samples = False
    ctrl.expected_build = "d" * 64
    ctrl.session = ctrl.next_tick = ctrl.deadline = None
    ctrl.deadline_misses = ctrl.timeouts = 0
    ctrl.samples = []
    ctrl.metadata = {}
    ctrl.reset()

    state = DEFAULT_MODEL.STATE0.copy()
    state[2] = -2.5
    prop = DEFAULT_MODEL.PROP_STATE0.copy()
    cmd = [0.0, 0.0, -2.5, 0.0, 0.0, 0.0]

    # Tick 0: simulated dropped request frame recovers seamlessly
    transport.drop_next_request = True
    out0 = ctrl.step(controller_input(state, prop, cmd, True, 0))
    assert ctrl.timeouts == 1
    assert ctrl.next_tick == 1

    # Tick 1: simulated dropped reply frame replays exact cached response without double-stepping
    transport.drop_next_reply = True
    out1 = ctrl.step(controller_input(state, prop, cmd, True, 1))
    assert ctrl.timeouts == 2
    assert ctrl.next_tick == 2
    assert all(np.isfinite(out1.throttles))

    # Tick 2: StepRC dropped reply also replays cleanly
    transport.drop_next_reply = True
    out2, _, _, rc_st = ctrl.step_rc(state, 3.0, 1.4, float(prop[-2]), 0.02, 2, True)
    assert ctrl.timeouts == 3
    assert ctrl.next_tick == 3
    assert rc_st["arm_switch_on"] is True
    assert all(np.isfinite(out2.throttles))

    # Exhausting all 3 attempts still fails closed
    class DeadTransport:
        def exchange(self, wire):
            raise TimeoutError("Pixhawk serial response deadline")

        def close(self):
            pass

    ctrl.transport = DeadTransport()
    with pytest.raises(ValueError, match="Pixhawk serial response deadline"):
        ctrl.step(controller_input(state, prop, cmd, True, 3))
    assert ctrl.session is None


def test_stage4b_adaptive_low_priority_logging_and_rate_reporting() -> None:
    from dits.server import UI_DIR

    settings = load_configuration(CONFIG_PATH)
    eng = RealtimeEngine(settings, MISSIONS_PATH, SafetySupervisor())

    # 1. Normal headroom -> 10 Hz (stride 10)
    eng._cached_rss_mb = 120.0
    eng._last_uorb_rss_check = 1e12  # freeze RSS cache during synthetic checks
    stride, hz, reason = eng._uorb_poll_policy(rtt_s=0.002)
    assert (stride, hz, reason) == (10, 10.0, "normal")

    # 2. Tight serial RTT or lower RTF/phys_hz -> backs off to 4 Hz or 2 Hz ("load/timing")
    assert eng._uorb_poll_policy(rtt_s=0.006) == (25, 4.0, "load/timing")
    eng.rtf = 0.80
    assert eng._uorb_poll_policy(rtt_s=0.002) == (50, 2.0, "load/timing")
    eng.rtf = 1.0

    # 3. High RSS memory -> backs off to 2 Hz then 1 Hz ("memory")
    eng._cached_rss_mb = 600.0
    assert eng._uorb_poll_policy(rtt_s=0.002) == (50, 2.0, "memory")
    eng._cached_rss_mb = 820.0
    assert eng._uorb_poll_policy(rtt_s=0.002) == (100, 1.0, "memory")

    # 4. Recording samples tracks rate_hz, target_hz, and decimates 2x under >=90% fill + >=768 MB RSS
    eng._px4_uorb_target_hz = 1.0
    eng._px4_uorb_throttle_reason = "memory"
    base_snap = {
        "ctrl_log_valid": True,
        "timestamp_us": 1_000_000,
        "seq_id": 1,
        "dits_armed": True,
        "px4_armed": True,
        "motors_active": True,
        "bms_connected": False,
        "pos_ned": [0.0, 0.0, -2.5],
        "vel_ned": [0.0, 0.0, 0.0],
        "att_rad": [0.0, 0.0, 0.0],
        "rates_rad_s": [0.0, 0.0, 0.0],
        "cmd": [0.0, 0.0, -2.5, 0.0, 0.0, 0.0],
        "throttles": [0.41] * 8,
        "actuator_motors": [0.41] * 8,
        "v_batt": 45.0,
        "i_batt": None,
    }
    fill_threshold = int(eng.px4_uorb_history.maxlen * 0.90)
    for k in range(fill_threshold + 2):
        s = dict(base_snap, timestamp_us=1_000_000 + k * 100_000, seq_id=k)
        eng._record_px4_uorb(s)
    # After hitting 90% under high RSS, 2x decimation halves buffer length cleanly
    assert len(eng.px4_uorb_history) < fill_threshold

    traces = eng.px4_uorb_traces()
    assert traces is not None
    meta = traces["meta"]
    assert meta["throttled"] is True
    assert meta["throttle_reason"] == "memory"
    assert meta["target_hz"] == pytest.approx(1.0)
    assert meta["rate_hz"] >= 0.0
    assert meta["rss_mb"] == pytest.approx(820.0)

    snap_doc = eng.snapshot()
    assert snap_doc["uorb_log"]["throttle_reason"] == "memory"
    assert snap_doc["uorb_log"]["live_enabled"] is False
    assert "Log Rate:" in (UI_DIR / "app.js").read_text(encoding="utf-8")


def test_usb_c_px4_log_list_download_and_preserve_on_disconnect(tmp_path: Path, monkeypatch) -> None:
    from types import SimpleNamespace
    from dits.hardware.px4_ulog_usb import LOG_CHUNK_BYTES, download_px4_log, list_px4_logs
    from dits.server import DesktopBackendHub

    payload = b"ULog01\x12\x35" + bytes((i * 29) % 256 for i in range(250))

    class FakeMavSender:
        def __init__(self, parent):
            self.p = parent

        def log_request_list_send(self, sysid, compid, start, end):
            self.p.rx.append(SimpleNamespace(
                _type="LOG_ENTRY", id=12, num_logs=1, last_log_num=12,
                time_utc=1734190000, size=len(payload),
            ))

        def log_request_data_send(self, sysid, compid, log_id, ofs, count):
            end = min(len(payload), ofs + count)
            pos = ofs
            while pos < end:
                chunk = payload[pos : min(end, pos + LOG_CHUNK_BYTES)]
                # Drop second chunk on first attempt to verify missing-chunk retry recovery.
                if pos == LOG_CHUNK_BYTES and not self.p.dropped_once:
                    self.p.dropped_once = True
                else:
                    self.p.rx.append(SimpleNamespace(
                        _type="LOG_DATA", id=log_id, ofs=pos, count=len(chunk), data=chunk,
                    ))
                pos += LOG_CHUNK_BYTES

        def log_request_end_send(self, sysid, compid):
            self.p.ended = True

    class FakeMav:
        def __init__(self):
            self.rx = [SimpleNamespace(_type="HEARTBEAT", type=2, get_srcSystem=lambda: 1, get_srcComponent=lambda: 1)]
            self.mav = FakeMavSender(self)
            self.dropped_once = False
            self.ended = False
            self.closed = False

        def recv_match(self, type=None, blocking=False, timeout=0.0):
            for i, msg in enumerate(self.rx):
                if type is None or msg._type == type:
                    return self.rx.pop(i)
            return None

        def close(self):
            self.closed = True

    listed = list_px4_logs("/dev/cu.usbmodem01", mav_factory=lambda p, b: FakeMav())
    assert listed["ok"] is True and listed["count"] == 1
    assert listed["logs"][0]["id"] == 12
    assert listed["logs"][0]["size_bytes"] == len(payload)

    # Speed up retry gap check for unit test
    import dits.hardware.px4_ulog_usb as usb_mod
    real_mono = usb_mod.time.monotonic
    t_step = [0.0]

    def fast_mono():
        t_step[0] += 0.2
        return real_mono() + t_step[0]

    monkeypatch.setattr(usb_mod.time, "monotonic", fast_mono)
    dl = download_px4_log(
        "/dev/cu.usbmodem01", 12, len(payload), tmp_path,
        mav_factory=lambda p, b: FakeMav(),
    )
    assert dl["ok"] is True
    assert dl["retries"] >= 1
    assert dl["packet_loss_pct"] > 0.0
    assert Path(dl["path"]).read_bytes() == payload

    # Verify disconnect_pil preserves 4B uORB trace instead of wiping it
    hub = DesktopBackendHub(DT_ROOT)
    hub.engine._record_px4_uorb({
        "ctrl_log_valid": True,
        "timestamp_us": 1_000_000,
        "seq_id": 7,
        "dits_armed": True,
        "px4_armed": True,
        "motors_active": True,
        "bms_connected": False,
        "pos_ned": [0.0, 0.0, -2.5],
        "vel_ned": [0.0, 0.0, 0.0],
        "att_rad": [0.0, 0.0, 0.0],
        "rates_rad_s": [0.0, 0.0, 0.0],
        "cmd": [0.0, 0.0, -2.5, 0.0, 0.0, 0.0],
        "throttles": [0.41] * 8,
        "actuator_motors": [0.41] * 8,
        "v_batt": 45.0,
        "i_batt": None,
    })
    code, res = hub.handle_rest("POST", "/api/step4/disconnect_pil", {})
    assert code == 200 and res["ok"] is True
    code2, live_doc = hub.handle_rest("GET", "/api/step4b/live", {})
    assert code2 == 200 and live_doc["active"] is True and live_doc["traces"]["meta"]["count"] == 1


def test_lag_and_packet_loss_diagnostics_report_causes() -> None:
    from dits.engine.pil_diagnostics import summarize_pil_timing

    ok_summary = summarize_pil_timing(
        [0.002, 0.003, 0.0025], [150.0, 180.0, 160.0], 0,
        packets_sent=100, packet_timeouts=0, packets_failed=0,
        sim_hz=100.0, rtf=1.0, rss_mb=150.0,
    )
    assert ok_summary["lag_status"] == "On-time (100 Hz)"
    assert ok_summary["packet_loss_pct"] == 0.0

    slow_summary = summarize_pil_timing(
        [0.009, 0.0095, 0.0092], [6000.0, 6200.0, 6100.0], 2,
        packets_sent=100, packet_timeouts=3, packets_failed=0,
        sim_hz=82.0, rtf=0.82, rss_mb=820.0,
    )
    assert slow_summary["lag_status"].startswith("Slow:")
    assert "Serial RTT" in slow_summary["lag_status"]
    assert "Packet retries/loss" in slow_summary["lag_status"]
    assert "PX4 compute" in slow_summary["lag_status"]
    assert "Memory" in slow_summary["lag_status"]
    assert slow_summary["packet_loss_pct"] == 3.0


def test_generated_motor_params_use_1a_esc_scale_and_ulog_4b_merges_actuators(tmp_path: Path) -> None:
    from ae352.vehicle_spec import VehicleSpec, build_aircraft_model
    from dits.engine.ulog_parser import extract_4b_plots_from_ulog
    from dits.hardware.px4_builder import generate_cpp_controller_files

    settings = load_configuration(CONFIG_PATH)
    spec = VehicleSpec.default_calibrated()
    model = build_aircraft_model(spec)
    gen = generate_cpp_controller_files(settings, model, tmp_path / "mod")
    motor_yaml = yaml.safe_load((tmp_path / "mod" / "dits_motor_params.yaml").read_text(encoding="utf-8"))
    defs = motor_yaml["parameters"][0]["definitions"]
    for idx, expected_scale in enumerate(model.ESC_THROTTLE_SCALE, start=1):
        assert defs[f"DITS_ESC_SCL{idx}"]["default"] == pytest.approx(float(expected_scale), abs=1e-4)
    for idx in range(model.N_ROTORS + 1, 13):
        assert defs[f"DITS_ESC_SCL{idx}"]["default"] == pytest.approx(1.0)
    assert gen["header_path"].is_file()

    # StepRC log.cmd uses STEP_RC_OUTPUT rc_command (out_rc + 185) rather than raw sticks.
    serial_cpp = (CTRL_DIR / "serial_controller.cpp").read_text(encoding="utf-8")
    assert "out_rc + 185 + i * 8" in serial_cpp

    # ULog 4B extraction prefers finite actuator_motors while armed and real battery_status when > 5 V.
    fake_ulog = {
        "topics": [
            {
                "name": "dits_control_log",
                "fields": [
                    {"name": "armed", "time_s": [10.0, 10.1], "values": [1.0, 1.0]},
                    {"name": "pos_ned[0]", "time_s": [10.0, 10.1], "values": [0.0, 0.1]},
                    {"name": "pos_ned[1]", "time_s": [10.0, 10.1], "values": [0.0, 0.0]},
                    {"name": "pos_ned[2]", "time_s": [10.0, 10.1], "values": [-2.0, -2.0]},
                    {"name": "cmd[0]", "time_s": [10.0, 10.1], "values": [0.5, 0.5]},
                    {"name": "cmd[1]", "time_s": [10.0, 10.1], "values": [0.0, 0.0]},
                    {"name": "cmd[2]", "time_s": [10.0, 10.1], "values": [-2.0, -2.0]},
                    {"name": "v_batt_used", "time_s": [10.0, 10.1], "values": [44.0, 44.0]},
                    {"name": "throttles[0]", "time_s": [10.0, 10.1], "values": [0.40, 0.40]},
                ],
            },
            {
                "name": "actuator_motors",
                "fields": [
                    {"name": "control[0]", "time_s": [10.0, 10.1], "values": [0.50, 0.50]},
                ],
            },
            {
                "name": "battery_status",
                "fields": [
                    {"name": "voltage_v", "time_s": [10.0, 10.1], "values": [45.6, 45.5]},
                    {"name": "current_a", "time_s": [10.0, 10.1], "values": [18.0, 18.5]},
                ],
            },
        ]
    }
    p4b = extract_4b_plots_from_ulog(fake_ulog)
    assert p4b is not None
    assert p4b["throttles"]["rotors"][0] == pytest.approx([0.50, 0.50])
    assert p4b["power"]["v_batt"] == pytest.approx([45.6, 45.5])
    assert p4b["power"]["i_batt"] == pytest.approx([18.0, 18.5])


