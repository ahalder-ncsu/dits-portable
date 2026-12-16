"""Tests for Jupyter-equivalent inspection blocks and Screens 1-3 parity gates."""

from pathlib import Path

import numpy as np
import pytest

from ae352.configuration import load_configuration
from ae352.interfaces import PythonReferenceController
from ae352.mission_suite import mission_cases, mission_commands, initial_conditions
from ae352.simulation import controller_input, step_plant
from ae352.vehicle_spec import VehicleSpec
from dits.app import resolve_digital_twin_root
from dits.engine.notebook_inspector import inspect_module_block
from dits.engine.realtime_loop import RealtimeEngine
from dits.engine.sitl_gate import run_host_cpp_parity_gate
from dits.engine.workbench_missions import BENCH_TOLERANCES, run_offline_benchmark_gate
from dits.engine.ulog_parser import parse_ulog, topic_group
from dits.hardware.safety_supervisor import SafetySupervisor

DT_ROOT = resolve_digital_twin_root()
CONFIG_PATH = DT_ROOT / "ae352_config.v1.json"
MISSIONS_PATH = DT_ROOT / "missions" / "ae352-v1.json"


def test_notebook_inspector_blocks_across_airframes():
    for spec in (VehicleSpec.default_calibrated(), VehicleSpec.preset_quad(), VehicleSpec.preset_hex()):
        bemt = inspect_module_block(spec, "bemt")
        assert len(bemt["mu"]) == 40
        assert len(bemt["ct_hover"]) == len(spec.rotor_rot)

        mot = inspect_module_block(spec, "motor_esc")
        assert len(mot["rpm_by_rotor"]) == len(spec.rotor_rot)
        assert mot["rpm_hover"] > 1000.0

        batt = inspect_module_block(spec, "battery")
        assert batt["v_pack_max"] > batt["v_pack_min"] > 0.0

        alloc = inspect_module_block(spec, "allocator")
        assert len(alloc["throttles"]) == len(spec.rotor_rot)
        assert alloc["hover_twr"] > 1.0


def test_screen2_realtime_engine_matches_reference_mission():
    settings = load_configuration(CONFIG_PATH)
    engine = RealtimeEngine(settings, MISSIONS_PATH, SafetySupervisor())
    with engine._lock:
        engine.input_mode = "MISSION"
        engine.case_key = "T00/default"
        engine._init_sim_state()
        engine.armed = True

    for _ in range(100):
        engine.step_once()

    defn, var, z0 = next(x for x in mission_cases(MISSIONS_PATH) if x[0]["id"] == "T00" and x[1]["id"] == "default")
    s, p, bias = initial_conditions(defn, var, z0)
    cmds = mission_commands(defn)
    ref = PythonReferenceController(settings, model=engine.model)
    ref.reset()
    for tick in range(100):
        cmd, armed = cmds(tick * 0.01)
        out = ref.step(controller_input(s, p, cmd, armed, tick, bias))
        pl = step_plant(s, p, out.throttles, armed, model=engine.model)
        s, p = pl.state, pl.propulsion

    assert np.allclose(engine.solid_state, s, atol=1e-12)
    last_cmd, _ = cmds(99 * 0.01)
    assert np.allclose(engine.ghost_state[:3], last_cmd[:3], atol=1e-12)


def test_screen3_host_cpp_parity_gate_workbench_missions():
    lib_dir = DT_ROOT / "runs" / "cpp-controller" / "build"
    report = run_host_cpp_parity_gate(MISSIONS_PATH, CONFIG_PATH, lib_dir if lib_dir.exists() else None)
    assert report["cases_total"] == 14
    assert report["tolerances"] == BENCH_TOLERANCES
    assert [r["case"] for r in report["rows"]] == [f"M{i}" for i in range(1, 15)]
    assert max(r["max_throttle_delta"] for r in report["rows"]) < 1e-10
    rows = {r["case"]: r for r in report["rows"]}
    assert all(rows[f"M{i}"]["passed"] is True for i in (1, 2, 3, 4, 5, 6, 7, 8, 9, 11, 12, 13, 14))
    assert rows["M10"]["max_thr"] < 1.0 and rows["M10"]["passed"] is False


def test_stage2_gate_and_m10_voltage_variants():
    settings = load_configuration(CONFIG_PATH)
    model = __import__("ae352.vehicle_spec", fromlist=["DEFAULT_MODEL"]).DEFAULT_MODEL
    report = run_offline_benchmark_gate(
        settings,
        model,
        None,
        {
            "alphas": [0.5] * 4,
            "xy_max": 3.0,
            "climb_max": 1.409521484375,
            "yaw_max_deg": 31.8017578125,
            "tilt_max_deg": 25.0,
            "autoland_v": 36.0,
        },
    )
    assert report["cases_total"] == 14
    assert [r["case"] for r in report["rows"]] == [f"M{i}" for i in range(1, 15)]
    assert len(report["m10_variants"]) == 3
    variants = {v["variant"]: v for v in report["m10_variants"]}
    assert set(variants) == {"vmax", "nominal", "current"}
    assert variants["nominal"]["pack_voltage_v"] == pytest.approx(43.2)
    assert variants["nominal"]["capacity_spent_ah"] >= 0.0
    assert variants["nominal"]["capacity_spent_pct"] >= 0.0
    m10 = {r["case"]: r for r in report["rows"]}["M10"]
    assert m10["initial_v_batt_v"] == pytest.approx(model.V_PACK_MAX, abs=0.01)
    assert m10["passed"] == variants["vmax"]["passed"]
    assert m10["failure_reasons"] or m10["passed"]


def test_ulog_parser_requires_real_ulg_and_groups_topics():
    assert topic_group("vehicle_local_position") == "Positions"
    assert topic_group("battery_status") == "Battery"
    with pytest.raises(ValueError, match="ULog file not found"):
        parse_ulog("/tmp/does-not-exist.ulg")
