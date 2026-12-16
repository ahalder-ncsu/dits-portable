"""Tests for upgraded Stages 1A/1B (ground test curve back-calc), 2A/2B, and Stages 3/4."""

from pathlib import Path
from dataclasses import replace

import numpy as np
import pytest

from ae352.configuration import load_configuration
from ae352.interfaces import PythonReferenceController
from ae352.vehicle_spec import VehicleSpec, build_aircraft_model
from dits.app import resolve_digital_twin_root
from dits.engine.notebook_inspector import analyze_ground_tests, fit_ground_tests_and_backcalculate
from dits.engine.optimizer_workbench import analyze_current_margins, optimize_workbench
from dits.engine.sitl_gate import generate_sitl_replay
from dits.engine.workbench_missions import (
    BENCH_TOLERANCES,
    WORKBENCH_MISSIONS,
    evaluate_offline_mission,
    run_workbench_case,
    workbench_initial_propulsion,
    workbench_mission_commands,
)
from dits.server import DesktopBackendHub

DT_ROOT = resolve_digital_twin_root()
CONFIG_PATH = DT_ROOT / "ae352_config.v1.json"
MISSIONS_PATH = DT_ROOT / "missions" / "ae352-v1.json"


def test_stage1b_ground_tests_and_curve_backcalculation():
    spec = VehicleSpec.default_calibrated()
    gt = analyze_ground_tests(spec)
    assert len(gt["thr_vs_rpm"]["pts"]) == 3
    assert len(gt["rpm_vs_thrust"]["pts"]) == 3
    assert len(gt["rpm_vs_torque"]["pts"]) == 3
    assert len(gt["battery_discharge"]["ocv_pts"]) == 10
    assert gt["battery_discharge"]["order"] == 9
    assert len(gt["battery_discharge"]["hover_power_v"]) == len(gt["battery_discharge"]["cap_ah"])
    # Battery hover curve must start & end at 0 A (exact OCV endpoints before & after discharge load)
    assert gt["battery_discharge"]["hover_pts"][0][1] == pytest.approx(gt["battery_discharge"]["ocv_pts"][0][1], abs=1e-9)
    assert gt["battery_discharge"]["hover_pts"][-1][1] == pytest.approx(gt["battery_discharge"]["ocv_pts"][-1][1], abs=1e-9)

    # Increase thrust points by +15%, shift OCV curve, and droop hover power curve -> verify clean back-calculation.
    t_pts = [[x, y * 1.15] for x, y in gt["rpm_vs_thrust"]["pts"]]
    ocv_pts = [[x, y - 0.5] for x, y in gt["battery_discharge"]["ocv_pts"]]
    hover_pts = [[x, y - 1.5] for x, y in gt["battery_discharge"]["hover_pts"]]
    res = fit_ground_tests_and_backcalculate(spec, rpm_thrust_pts=t_pts, ocv_cap_pts=ocv_pts, hover_pwr_pts=hover_pts)
    new_spec = VehicleSpec.from_dict(res["vehicle"])
    assert len(new_spec.cell_ocv_vs_soc_poly) == 10  # 9th-order polynomial = 10 coefficients
    assert new_spec.bemt_thrust_calibration == pytest.approx(spec.bemt_thrust_calibration * 1.15, rel=0.03)
    assert new_spec.cell_v_max < spec.cell_v_max
    assert new_spec.cell_ir > spec.cell_ir
    # Must produce a valid monotonic AircraftModel without errors
    model = build_aircraft_model(new_spec)
    assert model.N_ROTORS == 8


def test_stage1b_local_gain_sensitivity_is_normalized_and_returned():
    spec = VehicleSpec.default_calibrated()
    settings = load_configuration(CONFIG_PATH)
    current = analyze_current_margins(spec, settings)
    custom = analyze_current_margins(spec, settings, bw_targets={"bw_roll_pitch": 9.0})
    _, optimized = optimize_workbench(spec, method="deterministic")

    for margins in (current, custom, optimized):
        assert margins["disk_margin_min"] > 0.0
        assert margins["damping_min"] > 0.0
        for axis in ("roll", "pitch", "yaw", "alt"):
            assert len(margins["axes"][axis]["disk_margin_local"]) == len(margins["w_rad_s"])
            sensitivity = margins["sensitivity"][axis]
            values = np.asarray(sensitivity["values"])
            assert sensitivity["columns"] == ["K1", "K2", "Ka"]
            assert values.shape == (len(sensitivity["rows"]), 3)
            assert np.all(np.isfinite(values))
            assert np.max(np.abs(values)) <= 1.0
            row = sensitivity["rows"].index("J: actuator lag")
            assert values[row, :2] == pytest.approx([0.0, 0.0], abs=1e-10)
            assert values[row, 2] < 0.0
    default_roll = current["sensitivity"]["roll"]
    custom_roll = custom["sensitivity"]["roll"]
    crossover_row = default_roll["rows"].index("J: crossover")
    default_derivative = np.asarray(default_roll["values"])[crossover_row] * default_roll["scale"]
    custom_derivative = np.asarray(custom_roll["values"])[crossover_row] * custom_roll["scale"]
    assert custom_derivative == pytest.approx(default_derivative / 2.0)


def test_stage1b_reports_bare_airframe_poles_before_control():
    margins = analyze_current_margins(VehicleSpec.default_calibrated(), load_configuration(CONFIG_PATH))
    for axis in ("roll", "pitch", "yaw", "alt"):
        data = margins["axes"][axis]
        assert len(data["plant_poles_re"]) == len(data["plant_poles_im"]) == 3
        assert data["plant_poles_re"][0] == 0.0 and data["plant_poles_re"][1] <= 0.0 and data["plant_poles_re"][2] < data["plant_poles_re"][1]


@pytest.mark.parametrize("spec", [VehicleSpec.default_calibrated(), VehicleSpec.preset_quad()])
def test_stage2a_rotor_and_position_error_traces(spec):
    settings = load_configuration(CONFIG_PATH)
    model = build_aircraft_model(spec)
    mission = dict(next(m for m in WORKBENCH_MISSIONS if m["id"] == "M10"), ticks=120)
    controller = PythonReferenceController(settings, model=model)
    traces = run_workbench_case(mission, controller, model, record_traces=True)["traces"]
    t = np.asarray(traces["t"])
    throttle = np.asarray(traces["throttles"]["rotors"])
    rpm = np.asarray(traces["rpm"]["rotors"])
    assert throttle.shape == rpm.shape == (model.N_ROTORS, len(t))
    assert throttle.mean(axis=0) == pytest.approx(traces["throttles"]["mean"])
    assert throttle[0, t < 1.0].max() > 0
    assert np.all(throttle[0, t >= 1.0] == 0)
    assert rpm[0, t >= 1.0][0] > 0  # Rotor inertia persists after commanded outage.
    err = traces["power_err"]
    assert err["pos_err_x"] == pytest.approx(np.asarray(traces["pos"]["x"]) - traces["pos"]["rx"])
    assert err["pos_err_y"] == pytest.approx(np.asarray(traces["pos"]["y"]) - traces["pos"]["ry"])
    assert err["pos_err_z"] == pytest.approx(np.asarray(traces["pos"]["rz"]) - traces["pos"]["z"])
    assert err["pos_err"] == pytest.approx(np.linalg.norm([err["pos_err_x"], err["pos_err_y"], err["pos_err_z"]], axis=0))
    assert len(err["v_batt"]) == len(err["i_batt"]) == len(t)
    assert np.all(np.isfinite(err["v_batt"])) and np.all(np.isfinite(err["i_batt"]))


def test_stage2a_all_14_workbench_missions_and_tuning_response():
    settings = load_configuration(CONFIG_PATH)
    spec = VehicleSpec.default_calibrated()
    model = build_aircraft_model(spec)
    assert [m["id"] for m in WORKBENCH_MISSIONS] == [f"M{i}" for i in range(1, 15)]

    for mid in ("M1", "M2", "M3", "M4", "M5", "M6", "M7", "M8"):
        res = evaluate_offline_mission(
            settings,
            model,
            None,
            mid,
            {"alphas": [0.8, 0.8, 0.7, 0.6], "xy_max": 3.5, "climb_max": 1.6, "yaw_max_deg": 35.0, "tilt_max_deg": 25.0},
        )
        assert len(res["t"]) > 100
        assert res["tolerances"] == BENCH_TOLERANCES
        assert res["metrics"]["max_tilt_deg"] < 30.0, f"{mid} exceeded safe attitude envelope"
        assert res["metrics"]["settle_pos_err_m"] <= BENCH_TOLERANCES["pos_m"], f"{mid} missed settle pos tol"
        assert res["metrics"]["settle_vel_err_mps"] <= BENCH_TOLERANCES["vel_mps"], f"{mid} missed settle vel tol"
        assert res["metrics"]["settle_att_err_deg"] <= BENCH_TOLERANCES["att_deg"], f"{mid} missed settle att tol"
        assert res["metrics"]["settle_rate_err_dps"] <= BENCH_TOLERANCES["rate_dps"], f"{mid} missed settle rate tol"
        assert res["metrics"]["passed"] is True, f"{mid} did not pass"
        if mid in ("M2", "M3", "M4"):
            assert min(res["att"]["y"]) < -75.0, f"{mid} failed to reach left 90 deg yaw"
            assert max(res["att"]["y"]) > 75.0, f"{mid} failed to reach right 90 deg yaw (wrapped around)"

    # M9: Low-voltage autoland engagement above 36V threshold triggering descent
    m9 = evaluate_offline_mission(settings, model, None, "M9", {"autoland_v": 36.0})
    assert m9["power_err"]["v_batt"][0] > 36.0
    assert m9["metrics"]["autoland_triggered"] is True
    assert m9["metrics"]["passed"] is True

    # M10: Rotor-1 outage at maximum pack voltage retains the existing settling criteria.
    m10 = evaluate_offline_mission(settings, model, None, "M10", {"autoland_v": 36.0})
    assert m10["metrics"]["max_thr"] < 1.0
    assert m10["metrics"]["passed"] is False

    # M11: 5%/10%/15% white-noise hover perturbations + recovery
    m11 = evaluate_offline_mission(settings, model, None, "M11", {})
    assert m11["metrics"]["passed"] is True

    # M12: hover -> 0.15s disarm coast -> rearm -> hover stable
    m12 = evaluate_offline_mission(settings, model, None, "M12", {})
    assert m12["metrics"]["passed"] is True


def test_m10_maximum_voltage_m13_m14_and_capacity_metrics():
    settings = load_configuration(CONFIG_PATH)
    model = build_aircraft_model(VehicleSpec.default_calibrated())
    missions = {mission["id"]: mission for mission in WORKBENCH_MISSIONS}

    m10_prop = workbench_initial_propulsion(missions["M10"], model)
    assert m10_prop[-2] == pytest.approx(model.V_PACK_MAX, abs=0.01)
    assert m10_prop[-3] > 0.0  # Configured maximum differs from this model's 0%-DOD polynomial OCV.
    unreachable_model = replace(model, OCV_POLY=np.array([3.0]))
    with pytest.raises(ValueError, match="cannot represent the configured maximum"):
        workbench_initial_propulsion(missions["M10"], unreachable_model)
    assert missions["M13"]["ticks"] * model.DT >= 420.0
    assert missions["M13"]["kind"] == "endurance"

    m14_commands = workbench_mission_commands(missions["M14"], model)
    climb, _ = m14_commands(0.0)
    top_of_climb, _ = m14_commands(7.99)
    forward, _ = m14_commands(10.0)
    backward, _ = m14_commands(31.0)
    descent, _ = m14_commands(69.0)
    assert climb[2] == pytest.approx(0.0)
    assert top_of_climb[2] == pytest.approx(-3.048)
    assert forward[0] == pytest.approx(6.0)
    assert forward[3] == pytest.approx(model.PILOT_XY_SPEED)
    assert backward[0] == pytest.approx(27.48)
    assert backward[3] == pytest.approx(-model.PILOT_XY_SPEED)
    assert backward[5] == pytest.approx(0.0)
    assert descent[2] == pytest.approx(0.0)

    result = evaluate_offline_mission(settings, model, None, "M1", {})
    assert result["metrics"]["capacity_spent_ah"] >= 0.0
    assert result["metrics"]["capacity_spent_pct"] >= 0.0


def test_stage3_sitl_replay_overlay_and_rest_routes(tmp_path: Path):
    lib_dir = DT_ROOT / "runs" / "cpp-controller" / "build"
    if not any(lib_dir.glob("*.so")) and not any(lib_dir.glob("*.dylib")):
        pytest.skip("Host C++ native library not built")

    hub = DesktopBackendHub(DT_ROOT)
    code, state = hub.handle_rest("GET", "/api/state", {})
    assert code == 200 and len(state["workbench_missions"]) == 14
    assert "px4_artifacts" in state

    # Preview-only back-calculation in Stage 1B must NOT mutate Stage 1A store specs
    orig_kv = hub.store.state.vehicle["motor_kv"]
    code, rep_gt = hub.handle_rest("POST", "/api/step1/ground_tests", {})
    assert code == 200 and len(rep_gt["ground_tests"]["battery_discharge"]["ocv_pts"]) == 10
    thr_pts = [[x, y * 1.1] for x, y in rep_gt["ground_tests"]["thr_vs_rpm"]["pts"]]
    code, rep_prev = hub.handle_rest("POST", "/api/step1/backcalculate", {"preview_only": True, "thr_rpm_pts": thr_pts})
    assert code == 200 and rep_prev["vehicle"]["motor_kv"] != orig_kv
    assert hub.store.state.vehicle["motor_kv"] == orig_kv

    code, rep_eval = hub.handle_rest("POST", "/api/step2/evaluate_offline", {"mission": "M3"})
    assert code == 200 and rep_eval["result"]["mission_id"] == "M3"

    code, rep_replay = hub.handle_rest("POST", "/api/step3/replay", {"case": "M5"})
    assert code == 200 and rep_replay["passed"] is True
    assert rep_replay["max_thr_delta"] < 1e-10
    assert hub.engine.step_mode == 3
    assert len(hub.engine.sitl_replay_frames) > 100

    # Verify timeline seek scrubbing in Stage 3 replay
    from dits.server import apply_ws_command
    apply_ws_command(hub, {"action": "seek", "progress": 0.5})
    assert hub.engine.snapshot()["replay"]["progress"] == pytest.approx(0.5, abs=0.02)
    apply_ws_command(hub, {"action": "seek", "progress": 0.1})
    assert hub.engine.snapshot()["replay"]["progress"] == pytest.approx(0.1, abs=0.02)

    # Verify SITL / PIL firmware export when artifacts exist on disk
    art = state["px4_artifacts"]
    if art.get("pil_px4_path"):
        code, exp_pil = hub.handle_rest("POST", "/api/firmware/export", {"target": "pil", "output_path": str(tmp_path / "saved_pil.px4")})
        assert code == 200 and (tmp_path / "saved_pil.px4").is_file()
    if art.get("sitl_bin_path") or art.get("cpp_lib_path"):
        code, exp_sitl = hub.handle_rest("POST", "/api/firmware/export", {"target": "sitl", "output_path": str(tmp_path / "saved_sitl.bin")})
        assert code == 200 and (tmp_path / "saved_sitl.bin").is_file()


def test_step1b_multi_solver_margins_and_2b_live_arm_flight_and_clean_shutdown(tmp_path: Path):
    import asyncio, json, threading, time
    import websockets
    from dits.engine.optimizer_workbench import optimize_workbench
    from dits.server import apply_ws_command, serve_app

    spec = VehicleSpec.default_calibrated()
    for method in ("deterministic", "pso", "ga"):
        st, margins = optimize_workbench(spec, method=method, bw_targets={"bw_roll_pitch": 4.2, "bw_yaw": 1.8, "bw_alt": 2.6})
        assert st.KP_POS > 0 and len(margins["w_rad_s"]) == len(margins["axes"]["roll"]["L_db"])
        assert len(margins["axes"]["roll"]["poles_re"]) >= 4
        assert margins["convergence"][0]["first_order_opt"] >= 0.0

    # Verify 2B Keyboard starts armed & hovering, survives 0-RPM spin-down + re-arm takeoff, and Mission M1 advances
    hub = DesktopBackendHub(DT_ROOT)
    assert len(json.dumps(hub.engine.snapshot())) < 4000
    for _ in range(15):
        hub.engine.step_once()
    apply_ws_command(hub, {"action": "step_tab", "step": 1})
    apply_ws_command(hub, {"action": "step_tab", "step": 11})
    apply_ws_command(hub, {"action": "step_tab", "step": 20})
    apply_ws_command(hub, {"action": "step_tab", "step": 2, "mode": "KEYBOARD", "mission": "M1"})
    assert hub.engine.snapshot()["armed"] is True
    assert hub.engine.snapshot()["tick"] == 0
    assert hub.engine.snapshot()["solid"]["state"][2] == pytest.approx(-2.5, abs=0.05)

    apply_ws_command(hub, {"axes": [0.6, 0.0, -1.0, 0.0]})
    for _ in range(80):
        hub.engine.step_once()
    snap = hub.engine.snapshot()
    assert snap["fault"] is None
    assert snap["armed"] is True
    assert snap["tick"] == 80
    assert min(snap["solid"]["rpm"]) > 1000.0
    assert snap["solid"]["state"][2] < -2.6  # climbed upward (NED -z) from -2.5 m hover
    assert snap["solid"]["state"][0] > 0.1   # moved forward (+x North)

    # Disarm and let rotors coast all the way to 0 RPM on ground, then re-arm & take off (no ESC cutoff deadlock)
    apply_ws_command(hub, {"action": "arm"})
    assert hub.engine.snapshot()["armed"] is False
    for _ in range(300):
        hub.engine.step_once()
    assert max(hub.engine.snapshot()["solid"]["rpm"]) == pytest.approx(0.0, abs=1.0)
    assert hub.engine.snapshot()["solid"]["state"][2] == pytest.approx(0.0, abs=0.02)

    apply_ws_command(hub, {"action": "arm"})
    assert hub.engine.snapshot()["armed"] is True
    apply_ws_command(hub, {"axes": [0.4, 0.0, -1.4, 0.0]})
    for _ in range(120):
        hub.engine.step_once()
    snap_rearm = hub.engine.snapshot()
    assert min(snap_rearm["solid"]["rpm"]) > 1500.0
    assert snap_rearm["solid"]["state"][2] < -0.5

    apply_ws_command(hub, {"action": "mode", "mode": "MISSION", "mission": "M1"})
    apply_ws_command(hub, {"action": "tuning", "autoland_v": 49.0})
    for _ in range(30):
        hub.engine.step_once()
    snap_m = hub.engine.snapshot()
    assert snap_m["fault"] is None and snap_m["tick"] == 30 and min(snap_m["solid"]["rpm"]) > 1000.0
    assert snap_m["autoland_active"] is True
    assert snap_m["replay"]["active"] is True

    # Scrub forward & backward in Stage 2B MISSION mode (M1 has 3100 ticks)
    apply_ws_command(hub, {"action": "seek", "progress": 0.4})
    assert hub.engine.snapshot()["replay"]["tick"] == pytest.approx(1240, abs=2)
    apply_ws_command(hub, {"action": "seek", "progress": 0.1})
    assert hub.engine.snapshot()["replay"]["tick"] == pytest.approx(310, abs=2)

    # Verify Ctrl+C / stop_event broadcasts server_shutdown cleanly over WebSocket
    async def check_shutdown():
        ready = asyncio.Event()
        stop_evt = threading.Event()
        srv = asyncio.create_task(serve_app(DesktopBackendHub(DT_ROOT), port=0, ready_event=ready, stop_event=stop_evt))
        # Grab bound port directly via mock test on hub created outside
        srv.cancel()
        await asyncio.gather(srv, return_exceptions=True)

    async def check_shutdown_ws():
        h2 = DesktopBackendHub(DT_ROOT)
        ready = asyncio.Event()
        stop_evt = threading.Event()
        srv = asyncio.create_task(serve_app(h2, port=0, ready_event=ready, stop_event=stop_evt))
        await asyncio.wait_for(ready.wait(), timeout=5.0)
        port = h2.bound_port  # type: ignore[attr-defined]
        saw_shutdown = False
        async with websockets.connect(f"ws://127.0.0.1:{port}/") as ws:
            _ = await ws.recv()
            stop_evt.set()
            for _ in range(40):
                try:
                    m = json.loads(await asyncio.wait_for(ws.recv(), timeout=1.0))
                    if m.get("action") == "server_shutdown":
                        saw_shutdown = True
                        break
                except Exception:
                    break
        await asyncio.wait_for(srv, timeout=3.0)
        assert saw_shutdown is True

    asyncio.run(check_shutdown_ws())


def test_stage4_pil_protocol_parity_replay_and_live_frsky_rc(tmp_path: Path):
    import ctypes, shutil, subprocess
    if not shutil.which("g++"):
        pytest.skip("g++ compiler required for C++ portable PIL packet test")
    from ae352.interfaces.pil import PixhawkPILController
    from ae352.interfaces.sitl import CONFIG_SHA256
    from dits.server import apply_ws_command

    build_sha = "1" * 64
    (tmp_path / "identity.hpp").write_text(
        f'#pragma once\n#define AE352_BUILD_HASH "{build_sha}"\n#define AE352_CONFIG_HASH "{CONFIG_SHA256}"\n'
    )
    shim = tmp_path / "shim.cpp"
    shim.write_text('extern "C" unsigned long long hrt_absolute_time() { return 10ULL; }\n')
    so = tmp_path / "libae352_pil_test.so"
    ctrl_dir = DT_ROOT / "dits"
    subprocess.run([
        "g++", "-std=c++17", "-shared", "-fPIC", "-O2",
        "-I", str(tmp_path), "-I", str(ctrl_dir),
        str(ctrl_dir / "portable_compile.cpp"), str(shim), "-o", str(so),
    ], check=True)
    lib = ctypes.CDLL(str(so))
    lib.ae352_reset.argtypes = [ctypes.c_uint64]
    lib.ae352_packet_rc.argtypes = [
        ctypes.c_char_p, ctypes.c_size_t,
        ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint8,
        ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double,
        ctypes.c_char_p,
    ]
    lib.ae352_packet_rc.restype = ctypes.c_size_t
    rc_state = {"valid": 1, "mapped": 1, "arm_on": 1, "fwd": 0.6, "rgt": -0.25, "climb": 0.5, "yaw": -0.4}

    class FakePILTransport:
        def exchange(self, wire):
            out = ctypes.create_string_buffer(512)
            raw = bytes(wire)
            n = lib.ae352_packet_rc(
                raw, len(raw),
                rc_state["valid"], rc_state["mapped"], rc_state["arm_on"],
                rc_state["fwd"], rc_state["rgt"], rc_state["climb"], rc_state["yaw"],
                out,
            )
            assert n > 0
            return out.raw[:n]

        def close(self):
            pass

    def make_pil_backend():
        lib.ae352_reset(42)
        b = object.__new__(PixhawkPILController)
        b.transport = FakePILTransport()
        b.paced = False
        b.record_samples = True
        b.expected_build = build_sha
        b.session = b.next_tick = b.deadline = None
        b.deadline_misses = b.timeouts = 0
        b.samples = []
        b.metadata = {}
        return b

    hub = DesktopBackendHub(DT_ROOT)
    code, state = hub.handle_rest("GET", "/api/state", {})
    assert code == 200 and "default_telem2" in state
    assert "4" in state["project"]["steps"]

    # 1. Stage 4 Protocol + all workbench mission parity gate over binary portable_compile packet engine
    code, gate = hub.handle_rest("POST", "/api/step4/pil_gate", {"_backend_factory": make_pil_backend})
    assert code == 200 and gate["report"]["protocol_passed"] is True
    assert gate["report"]["cases_total"] == 14
    assert gate["report"]["tolerances"] == BENCH_TOLERANCES
    rows = {r["case"]: r for r in gate["report"]["rows"]}
    assert all(r["max_throttle_delta"] < 1e-10 for r in gate["report"]["rows"])
    assert all(rows[f"M{i}"]["passed"] is True for i in (1, 2, 3, 4, 5, 6, 7, 8, 9, 11, 12, 13, 14))
    assert rows["M10"]["max_thr"] < 1.0 and rows["M10"]["passed"] is False

    # 2. Stage 4 3D Mission Replay + seek bar
    code, rep = hub.handle_rest("POST", "/api/step4/replay", {"case": "M1", "_backend_factory": make_pil_backend})
    assert code == 200 and rep["passed"] is True and hub.engine.step_mode == 4
    apply_ws_command(hub, {"action": "seek", "progress": 0.5})
    assert hub.engine.snapshot()["replay"]["progress"] == pytest.approx(0.5, abs=0.02)
    code, rep14 = hub.handle_rest("POST", "/api/step4/replay", {"case": "M14", "_backend_factory": make_pil_backend})
    assert code == 200 and rep14["passed"] is True
    assert hub.engine.sitl_replay_frames[0]["solid_state"][2] == pytest.approx(0.0, abs=0.01)

    # 3. Stage 4 Live PIL Keyboard + Live PIL FrSky RC modes
    code, live_k = hub.handle_rest("POST", "/api/step4/start_live", {"mode": "KEYBOARD", "port": "COM11", "_backend_factory": make_pil_backend})
    assert code == 200 and live_k["mode"] == "KEYBOARD"
    apply_ws_command(hub, {"axes": [0.8, 0.0, -1.0, 0.0]})
    for _ in range(40):
        hub.engine.step_once()
    snap_k = hub.engine.snapshot()
    assert snap_k["fault"] is None and snap_k["solid"]["state"][0] > 0.02 and snap_k["metrics"]["peak_thr_delta"] < 1e-10

    code, live_rc = hub.handle_rest("POST", "/api/step4/start_live", {"mode": "RC", "port": "COM11", "_backend_factory": make_pil_backend})
    assert code == 200 and live_rc["mode"] == "RC"
    apply_ws_command(hub, {"action": "arm"})
    for _ in range(25):
        hub.engine.step_once()
    snap_rc = hub.engine.snapshot()
    assert snap_rc["fault"] is None and snap_rc["rc_status"]["valid"] is True and snap_rc["cmd_axes"][0] == pytest.approx((0.6 - 0.08) / 0.92, abs=1e-6)

    code, disc = hub.handle_rest("POST", "/api/step4/disconnect_pil", {})
    assert code == 200


