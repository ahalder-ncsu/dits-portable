"""Tests for .ditsproj workspace persistence, checksum integrity, and config export."""

import json
from pathlib import Path

import pytest

from ae352.optimization import optimize
from ae352.vehicle_spec import EnvironmentConfig, VehicleSpec
from dits.workspace.project_store import ProjectStore


def test_project_save_load_roundtrip_and_checksum(tmp_path: Path):
    proj_dir = tmp_path / "demo.ditsproj"
    store = ProjectStore(proj_dir)
    spec = VehicleSpec.preset_hex()
    env = EnvironmentConfig(lat0_deg=35.78, lon0_deg=-78.67, wind_ned=(1.5, -0.5, 0.0), scene_mode="rural")
    store.state.name = "Hex Wind Test"
    store.state.current_step = 4
    store.state.vehicle = spec.to_dict()
    store.state.environment = env.to_dict()
    store.state.tuning["xy_max"] = 2.4

    artifact_src = tmp_path / "notes.txt"
    artifact_src.write_text("bench verification passed\n")
    store.mark_step(3, passed=True, summary="SITL 14/14 passed", artifacts={"report": artifact_src})

    saved = store.save()
    assert (saved / "manifest.json").is_file()
    assert (saved / "step3" / "notes.txt").is_file()

    reloaded = ProjectStore.load(proj_dir)
    assert reloaded.state.name == "Hex Wind Test"
    assert reloaded.state.current_step == 4
    assert reloaded.vehicle_spec().rotor_rot == spec.rotor_rot
    assert reloaded.environment_config().scene_mode == "rural"
    assert reloaded.state.steps["3"]["passed"] is True

    # Tampering with manifest state without updating SHA-256 must fail loudly.
    doc = json.loads((saved / "manifest.json").read_text())
    doc["state"]["current_step"] = 7
    (saved / "manifest.json").write_text(json.dumps(doc))
    with pytest.raises(ValueError, match="checksum mismatch"):
        ProjectStore.load(proj_dir)


def test_save_optimized_config_and_cache_firmware(tmp_path: Path):
    proj_dir = tmp_path / "calib.ditsproj"
    store = ProjectStore(proj_dir)
    store.save()
    settings, inner, outer = optimize(spec=VehicleSpec.default_calibrated())
    cfg_path = store.save_optimized_config(settings, inner, outer)
    assert cfg_path.is_file()
    doc = json.loads(cfg_path.read_text())
    assert doc["controller"]["K_ROLL"] == list(settings.K_ROLL)
    assert doc["vehicle_spec"]["esc_throttle_scale"][0] == 0.8
    assert doc["aircraft"]["ESC_THROTTLE_SCALE"][:2] == [0.8, 1.0]
    assert doc["configuration_version"] == store.state.controller_config_version

    fake_px4 = tmp_path / "px4_fmu-v6x_default.px4"
    fake_px4.write_text('{"board_id": 53, "image": ""}')
    cached = store.cache_firmware_artifact(fake_px4, "a" * 64)
    assert cached.parent == proj_dir / "firmware"
    assert (proj_dir / "firmware" / "firmware.sha256").is_file()
