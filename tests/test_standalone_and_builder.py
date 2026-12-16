"""Unit tests for standalone DITS packaging and out-of-tree PX4-Autopilot builder."""

from __future__ import annotations

from pathlib import Path
from unittest.mock import patch

import ae352
from ae352.configuration import load_configuration
from ae352.vehicle_spec import DEFAULT_MODEL

from dits.app import resolve_digital_twin_root
from dits.hardware.px4_builder import (
    FMU_PILMOTORS_TARGET,
    FMU_PIL_TARGET,
    FMU_TARGET,
    SITL_TARGET,
    build_px4_target,
    check_build_environment,
    find_px4_autopilot,
    prepare_px4_build_tree,
)
from dits.server import DesktopBackendHub, UI_DIR


def test_resolve_digital_twin_root_uses_bundled_resources() -> None:
    root = resolve_digital_twin_root()
    assert root.name == "resources"
    assert (root / "ae352_config.v1.json").is_file()
    assert (root / "missions" / "ae352-v1.json").is_file()
    assert (root / "cpp_native" / "native.cpp").is_file()
    assert (root / "px4_extras" / "msg" / "DitsBattery.msg").is_file()
    assert (root / "px4_extras" / "ennoid_bms" / "ennoid_bms.cpp").is_file()
    assert not (root / "px4_extras" / "hx711_loadcell").exists()
    assert not (root / "px4_extras" / "msg" / "DitsLoadCell.msg").exists()


def test_ae352_imported_from_digital_twin_app() -> None:
    pkg_path = Path(ae352.__file__).resolve()
    assert "DigitalTwinApp" in pkg_path.parts or "dits-portable" in pkg_path.parts


def test_find_px4_autopilot_valid_and_invalid(tmp_path: Path) -> None:
    bad = tmp_path / "PX4-Autopilot"
    bad.mkdir()
    assert find_px4_autopilot(explicit_path=bad) is None

    (bad / "CMakeLists.txt").write_text("project(px4)\n", encoding="utf-8")
    (bad / "src" / "modules").mkdir(parents=True)
    assert find_px4_autopilot(explicit_path=bad) == bad.resolve()


def test_prepare_px4_build_tree_does_not_modify_px4_dir(tmp_path: Path) -> None:
    px4_dir = tmp_path / "PX4-Autopilot"
    (px4_dir / "src" / "modules").mkdir(parents=True)
    (px4_dir / "CMakeLists.txt").write_text("project(px4)\n", encoding="utf-8")

    build_root = tmp_path / "dits_build"
    settings = load_configuration(resolve_digital_twin_root() / "ae352_config.v1.json")
    staged = prepare_px4_build_tree(px4_dir, build_root, settings, DEFAULT_MODEL, target=SITL_TARGET)

    assert staged["header_path"].is_file()
    assert (staged["external_modules_dir"] / "src" / "CMakeLists.txt").is_file()
    assert staged["cmake_path"].is_file()
    assert staged["cpp_path"].is_file()
    assert not (px4_dir / "src" / "modules" / "dits").exists()


def test_build_px4_target_dry_run_sitl_and_fmu(tmp_path: Path) -> None:
    px4_dir = tmp_path / "PX4-Autopilot"
    (px4_dir / "src" / "modules").mkdir(parents=True)
    (px4_dir / "CMakeLists.txt").write_text("project(px4)\n", encoding="utf-8")

    settings = load_configuration(resolve_digital_twin_root() / "ae352_config.v1.json")
    with patch("dits.hardware.px4_builder.shutil.which", return_value="/usr/bin/mock"):
        env_sitl = check_build_environment(px4_dir, target=SITL_TARGET)
        assert env_sitl["ok"] is True

        res_sitl = build_px4_target(
            px4_dir, tmp_path / "b1", settings, DEFAULT_MODEL, target=SITL_TARGET, dry_run=True
        )
        assert res_sitl["ok"] is True
        assert f"-DCONFIG={SITL_TARGET}" in res_sitl["configure_cmd"]
        assert any(arg.startswith("-DEXTERNAL_MODULES_LOCATION=") for arg in res_sitl["configure_cmd"])

        res_fmu = build_px4_target(
            px4_dir, tmp_path / "b2", settings, DEFAULT_MODEL, target=FMU_TARGET, dry_run=True
        )
        assert res_fmu["ok"] is True
        assert f"-DCONFIG={FMU_TARGET}" in res_fmu["configure_cmd"]

        for fmu_t in (FMU_PIL_TARGET, FMU_PILMOTORS_TARGET):
            res_var = build_px4_target(
                px4_dir, tmp_path / f"b_{fmu_t}", settings, DEFAULT_MODEL, target=fmu_t, dry_run=True
            )
            assert res_var["ok"] is True
            assert f"-DCONFIG={fmu_t}" in res_var["configure_cmd"]


def test_px4_build_failure_has_full_copyable_report(tmp_path: Path) -> None:
    from types import SimpleNamespace

    px4_dir = tmp_path / "PX4-Autopilot"
    (px4_dir / "src" / "modules").mkdir(parents=True)
    (px4_dir / "CMakeLists.txt").write_text("project(px4)\n", encoding="utf-8")
    settings = load_configuration(resolve_digital_twin_root() / "ae352_config.v1.json")
    out = "configuration output\n" + "x" * 5000
    with (
        patch("dits.hardware.px4_builder.check_build_environment", return_value={
            "ok": True, "tools": {"ninja": True}, "px4_python": "", "arm_gcc": "",
        }),
        patch("dits.hardware.px4_builder.subprocess.run", return_value=SimpleNamespace(
            returncode=2, stdout=out, stderr="CMake Error: failed configuration\n",
        )),
    ):
        result = build_px4_target(px4_dir, tmp_path / "build", settings, DEFAULT_MODEL, target=FMU_PIL_TARGET)
    assert result["ok"] is False
    assert result["build_stage"] == "CMake configure"
    assert result["exit_code"] == 2
    assert result["stdout"] == out
    assert out in result["error_report"]
    assert "CMake Error: failed configuration" in result["error_report"]


def test_server_px4_check_and_stage3_replay_and_ui_rpc() -> None:
    hub = DesktopBackendHub(resolve_digital_twin_root())
    code, payload = hub.handle_rest("GET", "/api/px4/check", {})
    assert code == 200
    assert "ok" in payload
    assert "tools" in payload

    code_rep, rep = hub.handle_rest("POST", "/api/step3/replay", {"case": "M1"})
    assert code_rep == 200 and rep["ok"] is True and rep["passed"] is True
    assert rep["max_thr_delta"] < 1e-10

    app_js = (UI_DIR / "app.js").read_text(encoding="utf-8")
    assert "await post(" not in app_js
    assert "rpc('/api/px4/build'" in app_js
    assert "Copy error report" in app_js


def test_load_configuration_tolerates_cross_platform_ulp_rounding(tmp_path: Path) -> None:
    import json
    import pytest
    from ae352.configuration import load_configuration, _version

    cfg_src = resolve_digital_twin_root() / "ae352_config.v1.json"
    doc = json.loads(cfg_src.read_text(encoding="utf-8"))
    # Simulate ARM64 / Accelerate 1e-15 ULP drift in PROP_STATE0 and OMEGA_HOVER.
    doc["aircraft"]["PROP_STATE0"][0] *= 1.0 + 1e-15
    doc["aircraft"]["OMEGA_HOVER"][0] *= 1.0 - 1e-15
    payload = {
        "schema_version": doc["schema_version"],
        "reference_sha256": doc["reference_sha256"],
        "mission_version": doc["mission_version"],
        "waypoints": doc["waypoints"],
        "conventions": doc["conventions"],
        "aircraft": doc["aircraft"],
        "controller": doc["controller"],
    }
    doc["configuration_version"] = _version(payload)
    p = tmp_path / "mac_cfg.json"
    p.write_text(json.dumps(doc), encoding="utf-8")
    settings = load_configuration(p)
    assert settings.KP_POS > 0

    # Larger change (> 1e-12) must still be rejected.
    doc["aircraft"]["PROP_STATE0"][0] *= 1.0 + 1e-6
    payload["aircraft"] = doc["aircraft"]
    doc["configuration_version"] = _version(payload)
    p.write_text(json.dumps(doc), encoding="utf-8")
    with pytest.raises(ValueError, match="PROP_STATE0"):
        load_configuration(p)


def test_ensure_px4_autopilot_auto_clones_when_missing(tmp_path: Path) -> None:
    from types import SimpleNamespace
    from dits.hardware import px4_builder
    from dits.hardware.px4_builder import ensure_px4_autopilot

    target = tmp_path / "PX4-Autopilot"
    seen_cmds: list[list[str]] = []
    real_find = px4_builder.find_px4_autopilot

    def fake_find(*, explicit_path=None, search_roots=None):
        if explicit_path is not None:
            return real_find(explicit_path=explicit_path, search_roots=search_roots)
        return None

    def fake_run(cmd, **kwargs):
        seen_cmds.append(cmd)
        dest = Path(cmd[-1])
        (dest / "src" / "modules").mkdir(parents=True)
        (dest / "CMakeLists.txt").write_text("project(px4)\n", encoding="utf-8")
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    with (
        patch("dits.hardware.px4_builder.find_px4_autopilot", side_effect=fake_find),
        patch("dits.hardware.px4_builder.subprocess.run", side_effect=fake_run),
    ):
        res = ensure_px4_autopilot(search_roots=[tmp_path], target_dir=target)
    assert res == target.resolve()
    assert seen_cmds and "--branch" in seen_cmds[0] and "v1.18.0" in seen_cmds[0]


def test_clean_px4_env_puts_python_shim_ahead_of_darwin_homebrew(tmp_path: Path) -> None:
    import os
    from dits.hardware.px4_builder import _clean_px4_env

    fake_py_dir = tmp_path / "venv" / "bin"
    fake_py_dir.mkdir(parents=True)
    fake_py = fake_py_dir / "python3.11"
    fake_py.write_text("#!/bin/sh\n", encoding="utf-8")
    shim_dir = tmp_path / "build" / ".px4_bin"
    arm_dir = tmp_path / "arm" / "bin"
    arm_dir.mkdir(parents=True)
    fake_gcc = arm_dir / "arm-none-eabi-gcc"
    fake_gcc.write_text("", encoding="utf-8")

    with (
        patch("dits.hardware.px4_builder.platform.system", return_value="Darwin"),
        patch.dict(os.environ, {"PATH": "/usr/bin:/bin", "VIRTUAL_ENV": "/tmp/v"}),
    ):
        env = _clean_px4_env(arm_gcc=fake_gcc, px4_python=str(fake_py), shim_dir=shim_dir)

    assert "VIRTUAL_ENV" not in env
    assert env["PYTHON_EXECUTABLE"] == str(fake_py)
    path_parts = env["PATH"].split(os.pathsep)
    assert path_parts[0] == str(shim_dir)
    assert (shim_dir / "python3").is_symlink()
    assert (shim_dir / "python").is_symlink()
    assert path_parts.index(str(shim_dir)) < path_parts.index(str(arm_dir))
    assert env["CC"] == str(fake_gcc)
    assert env["CXX"] == str(arm_dir / "arm-none-eabi-g++")


def test_find_arm_gcc_skips_incomplete_path_toolchain(tmp_path: Path) -> None:
    from dits.hardware.px4_builder import _find_arm_gcc

    broken = tmp_path / "homebrew" / "bin" / "arm-none-eabi-gcc"
    complete = Path("/Applications/ArmGNUToolchain/16.2.rel1/arm-none-eabi/bin/arm-none-eabi-gcc")
    with (
        patch("dits.hardware.px4_builder._which_tool", return_value=str(broken)),
        patch.object(Path, "glob", autospec=True, side_effect=lambda self, pattern: [complete] if str(self) == "/Applications/ArmGNUToolchain" and pattern == "*/arm-none-eabi/bin/arm-none-eabi-gcc" else []),
        patch("dits.hardware.px4_builder._arm_toolchain_missing_specs", side_effect=lambda gcc: ["nosys.specs"] if Path(gcc) == broken else []),
    ):
        assert _find_arm_gcc() == complete.resolve()


def test_cortex_m7_overlay_allows_gcc_unused_bookkeeping_warning() -> None:
    from dits.hardware.px4_builder import _patch_cortex_m7_toolchain

    source = "set(CMAKE_CXX_FLAGS \"${cpu_flags}\" CACHE STRING \"\" FORCE)\n"
    patched = _patch_cortex_m7_toolchain(source)
    assert "-Wno-error=unused-but-set-variable" in patched
    assert _patch_cortex_m7_toolchain(patched) == patched


def test_check_build_environment_requires_make_hostcc_and_python_for_fmu(tmp_path: Path) -> None:
    px4_dir = tmp_path / "PX4-Autopilot"
    (px4_dir / "src" / "modules").mkdir(parents=True)
    (px4_dir / "msg").mkdir(parents=True)
    (px4_dir / "CMakeLists.txt").write_text("project(px4)\n", encoding="utf-8")
    (px4_dir / "msg" / "CMakeLists.txt").write_text("set(msg_files)\n", encoding="utf-8")

    def which_no_make(name: str):
        return "/usr/bin/mock" if name in ("cmake", "ninja") else None

    with (
        patch("dits.hardware.px4_builder._which_tool", side_effect=which_no_make),
        patch("dits.hardware.px4_builder._find_arm_gcc", return_value=Path("/opt/arm/bin/arm-none-eabi-gcc")),
        patch("dits.hardware.px4_builder._find_px4_python", return_value=None),
    ):
        chk = check_build_environment(px4_dir, target=FMU_PIL_TARGET)
    assert chk["ok"] is False
    assert any("make" in m for m in chk["missing"])
    assert any("host C compiler" in m for m in chk["missing"])
    assert any("px4_python" in m for m in chk["missing"])


def test_check_build_environment_reports_missing_arm_newlib_specs(tmp_path: Path) -> None:
    px4_dir = tmp_path / "PX4-Autopilot"
    px4_dir.mkdir(parents=True)
    (px4_dir / "CMakeLists.txt").write_text("project(px4)\n", encoding="utf-8")
    gcc = tmp_path / "arm" / "bin" / "arm-none-eabi-gcc"
    gcc.parent.mkdir(parents=True)
    gcc.write_text("", encoding="utf-8")

    def which_tool(name: str):
        return "/usr/bin/mock" if name in ("cmake", "ninja", "make", "cc", "g++") else None

    with (
        patch("dits.hardware.px4_builder._which_tool", side_effect=which_tool),
        patch("dits.hardware.px4_builder._find_arm_gcc", return_value=gcc),
        patch("dits.hardware.px4_builder._find_px4_python", return_value="/usr/bin/python3"),
        patch("dits.hardware.px4_builder._arm_toolchain_missing_specs", return_value=["nosys.specs"]),
    ):
        result = check_build_environment(px4_dir, target=FMU_PIL_TARGET)
    assert result["ok"] is False
    assert result["arm_specs_missing"] == ["nosys.specs"]
    assert "nosys.specs (GNU Arm Embedded newlib specs)" in result["missing"]
    assert "arm-none-eabi-g++ -print-file-name=nosys.specs" in result["message"]


def test_stage4_ui_labels_port_discovery_and_artifact_inspect(tmp_path: Path) -> None:
    from types import SimpleNamespace
    from dits.hardware.port_discovery import list_serial_ports
    from dits.server import discover_px4_artifacts

    html = (UI_DIR / "index.html").read_text(encoding="utf-8")
    assert "Linked from Stage 3" not in html
    assert 'id="s4-env-status"' in html
    assert 'id="s4-port-select"' in html
    assert 'id="s4-refresh-ports"' in html
    app_js = (UI_DIR / "app.js").read_text(encoding="utf-8")
    assert "syncPx4ArtifactsUI(res.px4_artifacts, false, true)" in app_js

    fake_ports = [
        SimpleNamespace(device="/dev/tty.usbserial-AB12", description="FT232R USB UART", manufacturer="FTDI", hwid="USB VID:PID=0403:6001", vid=0x0403, pid=0x6001),
        SimpleNamespace(device="/dev/cu.usbserial-AB12", description="USB-Serial Controller", manufacturer="", hwid="USB VID:PID=0403:6001", vid=0x0403, pid=0x6001),
    ]
    with patch("serial.tools.list_ports.comports", return_value=fake_ports):
        ports = list_serial_ports()
    assert len(ports) == 1
    assert ports[0]["device"] == "/dev/cu.usbserial-AB12"
    assert ports[0]["role"] == "telem2_uart"

    hub = DesktopBackendHub(resolve_digital_twin_root())
    code_chk, chk = hub.handle_rest("POST", "/api/px4/check", {"target": FMU_PIL_TARGET})
    assert code_chk == 200 and "ok" in chk
    code_pts, pts = hub.handle_rest("GET", "/api/ports", {})
    assert code_pts == 200 and pts["ok"] is True

    px4_img = tmp_path / "px4_fmu-v6x_pil.px4"
    px4_img.write_text("{}", encoding="utf-8")
    sha = "a" * 64
    (tmp_path / "px4_fmu-v6x_pil.px4.sha256").write_text(f"build_sha={sha}\n", encoding="utf-8")
    code_ins, ins = hub.handle_rest("POST", "/api/px4/inspect", {"path": str(px4_img)})
    assert code_ins == 200 and ins["ok"] is True and ins["build_sha"] == sha

    store_dir = tmp_path / "proj"
    def_dir = store_dir / "px4_build" / "px4_fmu-v6x_default"
    def_dir.mkdir(parents=True)
    (def_dir / "px4_fmu-v6x_default.px4").write_text("{}", encoding="utf-8")
    (def_dir / "px4_fmu-v6x_default.px4.sha256").write_text(f"build_sha={'b' * 64}\n", encoding="utf-8")
    art = discover_px4_artifacts(resolve_digital_twin_root(), store_dir)
    assert art["default_build_sha"] == "b" * 64

    with patch("dits.server.default_telem2_device", return_value=""):
        code_err, err = hub.handle_rest("POST", "/api/step4/start_live", {"port": "", "build_sha": sha})
    assert code_err == 400 and "TELEM2" in err["error"]


def test_generated_cpp_profile_header_encodes_valid_ae352p01_blob(tmp_path: Path) -> None:
    import re
    from ae352.vehicle_spec import VehicleSpec, build_aircraft_model
    from dits.hardware.px4_builder import generate_cpp_controller_files
    from dits.hardware.runtime_profile import PROFILE_SIZE, decode_runtime_profile

    settings = load_configuration(resolve_digital_twin_root() / "ae352_config.v1.json")
    model = build_aircraft_model(VehicleSpec.preset_hex())
    gen = generate_cpp_controller_files(settings, model, tmp_path / "mod")
    text = gen["header_path"].read_text(encoding="utf-8")
    assert "AE352_HAS_COMPILED_PROFILE 1" in text
    raw_bytes = bytes(int(h, 16) for h in re.findall(r"0x([0-9a-fA-F]{2})", text))
    assert len(raw_bytes) == PROFILE_SIZE
    decoded = decode_runtime_profile(raw_bytes)
    assert decoded["n_rotors"] == 6
    assert decoded["mass"] == model.MASS


def test_macos_pyserial_sets_ftdi_low_latency_ioctl(monkeypatch) -> None:
    import fcntl
    import struct
    import sys
    from ae352.interfaces.pil import open_serial_transport

    calls = []

    class FakeSerial:
        def __init__(self, **kwargs):
            pass

        def fileno(self):
            return 42

        def close(self):
            pass

    def fake_ioctl(fd, request, buf, mutate=False):
        calls.append((fd, request, list(buf), mutate))
        if len(calls) > 1:
            raise OSError("not supported")

    fake_mod = type(sys)("serial")
    fake_mod.EIGHTBITS = 8
    fake_mod.PARITY_NONE = "N"
    fake_mod.STOPBITS_ONE = 1
    fake_mod.SerialTimeoutException = OSError
    fake_mod.Serial = FakeSerial
    monkeypatch.setitem(sys.modules, "serial", fake_mod)
    monkeypatch.setattr(sys, "platform", "darwin")
    monkeypatch.setattr(fcntl, "ioctl", fake_ioctl)

    t1 = open_serial_transport("/dev/cu.usbserial-1420")
    t2 = open_serial_transport("/dev/cu.usbserial-1420")
    t1.close()
    t2.close()
    expected_req = 0x80000000 | (struct.calcsize("L") << 16) | (ord("T") << 8)
    assert calls == [
        (42, expected_req, [1], True),
        (42, expected_req, [1], True),
    ]


def test_build_px4_target_passes_python3_executable_and_normalizes_crlf(tmp_path: Path) -> None:
    from dits.hardware.px4_builder import _copy_normalized

    crlf_src = tmp_path / "controller.hpp"
    crlf_src.write_bytes(b"line1\r\nline2\r\n")
    lf_dst = tmp_path / "out" / "controller.hpp"
    lf_dst.parent.mkdir(parents=True)
    _copy_normalized(crlf_src, lf_dst)
    assert lf_dst.read_bytes() == b"line1\nline2\n"

    px4_dir = tmp_path / "PX4-Autopilot"
    (px4_dir / "src" / "modules").mkdir(parents=True)
    (px4_dir / "CMakeLists.txt").write_text("project(px4)\n", encoding="utf-8")
    settings = load_configuration(resolve_digital_twin_root() / "ae352_config.v1.json")
    with (
        patch("dits.hardware.px4_builder._which_tool", return_value="/usr/bin/mock"),
        patch("dits.hardware.px4_builder._find_px4_python", return_value="/opt/venv/bin/python"),
    ):
        res = build_px4_target(px4_dir, tmp_path / "bld", settings, DEFAULT_MODEL, target=SITL_TARGET, dry_run=True)
    assert res["ok"] is True
    assert "-DPYTHON_EXECUTABLE=/opt/venv/bin/python" in res["configure_cmd"]
    assert "-DPython3_EXECUTABLE=/opt/venv/bin/python" in res["configure_cmd"]
    assert "-DPython_EXECUTABLE=/opt/venv/bin/python" in res["configure_cmd"]


def test_wsl_drvfs_build_root_falls_back_to_linux_cache(tmp_path: Path) -> None:
    from dits.hardware.px4_builder import is_windows_drvfs_path
    from dits.server import _resolve_px4_build_root

    with patch("dits.hardware.px4_builder.is_wsl", return_value=True):
        assert is_windows_drvfs_path(Path("/mnt/c/Users/test/dits-portable")) is True
        assert is_windows_drvfs_path(Path("/home/test/dits-portable")) is False
        resolved = _resolve_px4_build_root(Path("/mnt/c/Users/test/dits-portable/dits/resources"), Path("/mnt/c/proj"))
    assert resolved == Path.home() / ".cache" / "dits" / "px4_build"


def test_ensure_px4_submodules_detects_missing_mavlink_submodule(tmp_path: Path) -> None:
    from types import SimpleNamespace
    from dits.hardware.px4_builder import ensure_px4_submodules

    px4_dir = tmp_path / "PX4-Autopilot"
    (px4_dir / ".git").mkdir(parents=True)
    (px4_dir / "msg").mkdir(parents=True)
    (px4_dir / "msg" / "CMakeLists.txt").write_text("set(msg_files)\n", encoding="utf-8")
    (px4_dir / "boards" / "px4" / "fmu-v6x").mkdir(parents=True)
    (px4_dir / "boards" / "px4" / "fmu-v6x" / "default.px4board").write_text("", encoding="utf-8")
    (px4_dir / "boards" / "px4" / "sitl").mkdir(parents=True)
    (px4_dir / "boards" / "px4" / "sitl" / "default.px4board").write_text("", encoding="utf-8")
    (px4_dir / "src" / "modules" / "logger").mkdir(parents=True)
    (px4_dir / "src" / "modules" / "logger" / "logged_topics.cpp").write_text("", encoding="utf-8")

    seen: list[list[str]] = []

    def fake_run(cmd, **kwargs):
        seen.append(cmd)
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    with patch("dits.hardware.px4_builder.subprocess.run", side_effect=fake_run):
        ok, err = ensure_px4_submodules(px4_dir)
    assert ok is True
    assert err == {}
    assert seen and seen[0][-4:] == ["submodule", "update", "--init", "--recursive"]


def test_server_px4_build_skips_auto_clone_when_toolchain_missing_and_ui_has_s3_env_check() -> None:
    hub = DesktopBackendHub(resolve_digital_twin_root())
    html = (UI_DIR / "index.html").read_text(encoding="utf-8")
    app_js = (UI_DIR / "app.js").read_text(encoding="utf-8")
    assert 'id="s3-env-status"' in html
    assert "checkPx4Env('px4_sitl_default', 's3-env-status')" in app_js

    missing_env = {
        "ok": False,
        "target": SITL_TARGET,
        "px4_dir": "",
        "platform": "Windows",
        "wsl": False,
        "tools": {"cmake": True, "ninja": False, "make": False, "cxx": False, "host_cc": False, "px4_python": True},
        "px4_python": "python.exe",
        "arm_gcc": "",
        "arm_specs_missing": [],
        "missing": ["PX4-Autopilot", "ninja or make", "C++ compiler (g++/clang++)"],
        "message": "Missing prerequisites for px4_sitl_default: PX4-Autopilot, ninja or make, C++ compiler (g++/clang++)",
    }
    with (
        patch("dits.server.find_px4_autopilot", return_value=None),
        patch("dits.server.check_build_environment", return_value=missing_env),
        patch("dits.server.ensure_px4_autopilot_with_status") as mock_clone,
    ):
        code, payload = hub.handle_rest("POST", "/api/px4/build", {"target": SITL_TARGET})
    assert code == 400
    assert payload["ok"] is False
    mock_clone.assert_not_called()


def test_requirements_include_all_px4_build_modules() -> None:
    root = Path(__file__).resolve().parent.parent
    req_text = (root / "requirements.txt").read_text(encoding="utf-8")
    pyproject_text = (root / "pyproject.toml").read_text(encoding="utf-8")
    for pkg in (
        "kconfiglib",
        "empy",
        "pyros-genmsg",
        "jinja2",
        "jsonschema",
        "pyyaml",
        "packaging",
        "future",
        "toml",
        "nunavut",
        "cerberus",
        "lxml",
        "lark",
        "pycryptodome",
        "pyelftools",
        "pygments",
        "psutil",
        "requests",
        "argcomplete",
    ):
        assert pkg in req_text, f"{pkg} missing from requirements.txt"
        assert pkg in pyproject_text, f"{pkg} missing from pyproject.toml"


def test_main_enforces_python_310_minimum_before_app_import() -> None:
    import importlib
    import sys
    import pytest

    class _FakeVersion(tuple):
        major = 3
        minor = 8
        micro = 10

    main_path = Path(__file__).resolve().parent.parent / "dits" / "__main__.py"
    src = main_path.read_text(encoding="utf-8")
    assert src.index("MIN_PYTHON = (3, 10)") < src.index("from dits.app import")
    with (
        patch.object(sys, "version_info", _FakeVersion((3, 8, 10, "final", 0))),
        pytest.raises(SystemExit) as exc_info,
    ):
        import dits.__main__ as dits_main
        importlib.reload(dits_main)
    assert exc_info.value.code == 1
