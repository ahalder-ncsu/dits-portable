"""Out-of-tree PX4-Autopilot firmware and SITL builder for DITS.

Reads an unmodified upstream PX4-Autopilot checkout without mutating it,
stages DITS modules/messages/drivers/board overlays in an isolated build tree
(or optionally installs them directly when requested), and builds SITL or
Pixhawk 6X FMU targets into a DITS-managed build directory.
"""

from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import platform
import re
import shutil
import subprocess
import sys
from typing import Any

from ae352.configuration import ControllerSettings, json_ready
from ae352.mission_suite import CONFIG_VERSION
from ae352.vehicle_spec import AircraftModel

from .runtime_profile import decode_runtime_profile, encode_runtime_profile


SITL_TARGET = "px4_sitl_default"
FMU_PIL_TARGET = "px4_fmu-v6x_pil"
FMU_PILMOTORS_TARGET = "px4_fmu-v6x_pilmotors"
FMU_TARGET = "px4_fmu-v6x_default"

OWNED_OPTIONS = (
    "CONFIG_MODULES_DITS=",
    "CONFIG_MODULES_DIGITAL_TWIN_CTRL=",
    "CONFIG_BOARD_LTO=",
    "CONFIG_DRIVERS_ENNOID_BMS=",
    "CONFIG_DITS_MOTOR_OUTPUT=",
    "CONFIG_BOARD_ADDITIONAL_INIT=",
    "CONFIG_BOARD_SERIAL_TEL1=",
    "CONFIG_BOARD_SERIAL_TEL2=",
)

DEFAULT_OPTIONS = [
    "CONFIG_MODULES_DITS=y",
    "CONFIG_BOARD_LTO=y",
    "CONFIG_DRIVERS_ENNOID_BMS=y",
    'CONFIG_BOARD_ADDITIONAL_INIT="rc.dits_pilmotors"',
]

FMU_V6X_OVERLAYS = {
    "pil": [
        "CONFIG_DRIVERS_ENNOID_BMS=n",
        "CONFIG_DITS_MOTOR_OUTPUT=n",
        'CONFIG_BOARD_SERIAL_TEL1="/dev/ttyS6"',
        'CONFIG_BOARD_ADDITIONAL_INIT="rc.dits_pil"',
    ],
    "pilmotors": [
        "CONFIG_DRIVERS_ENNOID_BMS=y",
        "CONFIG_DITS_MOTOR_OUTPUT=y",
        # GCC 16 + LTO inlines Logger::run/write_formats (~4+ KB) and uavcan callbacks (~3.6+ KB);
        # raise pilmotors stack sizes so arming + ULog startup never overflow NuttX stacks.
        "CONFIG_LOGGER_STACK_SIZE=8192",
        "CONFIG_WQ_UAVCAN_STACKSIZE=6144",
        'CONFIG_BOARD_ADDITIONAL_INIT="rc.dits_pilmotors"',
    ],
}


def _resources_dir() -> Path:
    return Path(__file__).resolve().parent.parent / "resources"


def find_px4_autopilot(
    explicit_path: str | Path | None = None,
    search_roots: list[Path] | None = None,
) -> Path | None:
    """Locate a PX4-Autopilot directory without modifying it."""
    candidates: list[Path] = []
    if explicit_path:
        resolved = Path(explicit_path).expanduser().resolve()
        if (resolved / "CMakeLists.txt").is_file() and (resolved / "src" / "modules").is_dir():
            return resolved
        return None
    env_dir = os.environ.get("DITS_PX4_AUTOPILOT_DIR", "").strip()
    if env_dir:
        candidates.append(Path(env_dir).expanduser())
    if search_roots:
        for root in search_roots:
            candidates.append(Path(root) / "PX4-Autopilot")
    here = Path(__file__).resolve()
    for parent in here.parents:
        candidates.append(parent / "PX4-Autopilot")
    candidates.append(Path.home() / "PX4-Autopilot")
    candidates.append(Path.home() / ".cache" / "dits" / "PX4-Autopilot")

    seen: set[Path] = set()
    for cand in candidates:
        try:
            resolved = cand.resolve()
            if resolved in seen:
                continue
            seen.add(resolved)
            if (resolved / "CMakeLists.txt").is_file() and (resolved / "src" / "modules").is_dir():
                return resolved
        except OSError:
            continue
    return None


PX4_DEFAULT_REPO_URL = "https://github.com/PX4/PX4-Autopilot.git"
PX4_DEFAULT_TAG = "v1.18.0"

_TEXT_SUFFIXES = frozenset({
    ".hpp", ".cpp", ".h", ".c", ".in", ".cmake", ".px4board",
    ".yaml", ".yml", ".msg", ".json", ".py", ".sh",
})
_TEXT_NAMES = frozenset({"CMakeLists.txt", "Kconfig"})


def is_wsl() -> bool:
    """Return True when running inside Windows Subsystem for Linux (WSL/WSL2)."""
    if platform.system() != "Linux":
        return False
    if os.environ.get("WSL_DISTRO_NAME") or os.environ.get("WSL_INTEROP"):
        return True
    try:
        return "microsoft" in Path("/proc/version").read_text(encoding="utf-8", errors="ignore").lower()
    except OSError:
        return False


def is_windows_drvfs_path(path: Path) -> bool:
    """Return True on WSL when path lives on a Windows drive mount (/mnt/<letter>/...)."""
    if not is_wsl():
        return False
    try:
        parts = path.resolve(strict=False).parts
    except OSError:
        parts = path.parts
    return len(parts) >= 3 and parts[0] == "/" and parts[1] == "mnt" and len(parts[2]) == 1 and parts[2].isalpha()


def _is_text_template(path: str | os.PathLike[str]) -> bool:
    p = Path(os.fspath(path))
    return p.suffix.lower() in _TEXT_SUFFIXES or p.name in _TEXT_NAMES or p.name.startswith("rc.")


def _copy_normalized(src: str | os.PathLike[str], dst: str | os.PathLike[str]) -> None:
    """Copy src to dst, normalizing CRLF to LF for text build/config files."""
    src_p = Path(os.fspath(src))
    dst_p = Path(os.fspath(dst))
    if _is_text_template(src_p):
        raw = src_p.read_bytes()
        if b"\r\n" in raw:
            dst_p.write_bytes(raw.replace(b"\r\n", b"\n"))
            shutil.copystat(src_p, dst_p)
            return
    shutil.copy2(src_p, dst_p)


def ensure_px4_autopilot_with_status(
    explicit_path: str | Path | None = None,
    search_roots: list[Path] | None = None,
    target_dir: Path | None = None,
) -> tuple[Path | None, str]:
    """Locate PX4-Autopilot, or clone upstream v1.18.0 automatically, returning (path, error)."""
    existing = find_px4_autopilot(explicit_path=explicit_path, search_roots=search_roots)
    if existing is not None:
        return existing, ""
    if explicit_path:
        return None, f"Specified PX4-Autopilot directory is invalid or incomplete: {explicit_path}"
    git_exe = _which_tool("git") or shutil.which("git")
    if not git_exe:
        return None, "git is not installed or not on PATH; install git to clone PX4-Autopilot v1.18.0."
    dest = target_dir
    if dest is None:
        here = Path(__file__).resolve()
        ws = next((p for p in here.parents if (p / "DigitalTwinApp").is_dir()), None)
        if ws is not None and not is_windows_drvfs_path(ws):
            dest = ws / "PX4-Autopilot"
        else:
            dest = Path.home() / ".cache" / "dits" / "PX4-Autopilot"
    dest = dest.expanduser().resolve()
    if dest.exists() and any(dest.iterdir()):
        return None, (
            f"Directory {dest} already exists and is non-empty, but is not a complete PX4-Autopilot checkout "
            f"(missing CMakeLists.txt or src/modules). Remove {dest} or set DITS_PX4_AUTOPILOT_DIR."
        )
    dest.parent.mkdir(parents=True, exist_ok=True)
    proc = subprocess.run(
        [
            git_exe,
            "clone",
            "--branch",
            PX4_DEFAULT_TAG,
            "--depth",
            "1",
            "--recurse-submodules",
            "--shallow-submodules",
            PX4_DEFAULT_REPO_URL,
            str(dest),
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    if proc.returncode != 0:
        shutil.rmtree(dest, ignore_errors=True)
        detail = "\n".join(p for p in (proc.stderr.strip(), proc.stdout.strip()) if p)
        return None, f"Failed to clone PX4-Autopilot {PX4_DEFAULT_TAG} into {dest}: {detail or f'git exit {proc.returncode}'}"
    found = find_px4_autopilot(explicit_path=dest)
    if found is None:
        return None, f"Cloned {dest}, but it does not look like a valid PX4-Autopilot tree."
    return found, ""


def ensure_px4_autopilot(
    explicit_path: str | Path | None = None,
    search_roots: list[Path] | None = None,
    target_dir: Path | None = None,
) -> Path | None:
    """Locate PX4-Autopilot, or clone upstream v1.18.0 automatically when missing."""
    px4_dir, _ = ensure_px4_autopilot_with_status(
        explicit_path=explicit_path,
        search_roots=search_roots,
        target_dir=target_dir,
    )
    return px4_dir


def _which_tool(name: str) -> str | None:
    found = shutil.which(name)
    if found:
        return found
    if platform.system() == "Darwin":
        for prefix in ("/opt/homebrew/bin", "/usr/local/bin"):
            cand = Path(prefix) / name
            if cand.is_file():
                return str(cand)
    return None


def _find_arm_gcc() -> Path | None:
    candidates: list[Path] = []
    which_gcc = _which_tool("arm-none-eabi-gcc")
    if which_gcc:
        candidates.append(Path(which_gcc))
    search_bases = (
        Path.home() / ".local" / "opt",
        Path("/opt"),
        Path("/Applications/ArmGNUToolchain"),
        Path("/opt/homebrew/opt"),
        Path("/usr/local/opt"),
        Path("/opt/homebrew/Caskroom/gcc-arm-embedded"),
        Path("/usr/local/Caskroom/gcc-arm-embedded"),
    )
    for base in search_bases:
        if base.is_dir():
            for pattern in (
                "arm-gnu-toolchain-*/bin/arm-none-eabi-gcc",
                "arm-gcc-bin*/bin/arm-none-eabi-gcc",
                "*/arm-none-eabi/bin/arm-none-eabi-gcc",
                "*/*/bin/arm-none-eabi-gcc",
            ):
                for cand in sorted(base.glob(pattern), reverse=True):
                    if cand.is_file():
                        candidates.append(cand)
    seen: set[Path] = set()
    incomplete: Path | None = None
    for candidate in candidates:
        resolved = candidate.resolve()
        if resolved in seen:
            continue
        seen.add(resolved)
        if not _arm_toolchain_missing_specs(resolved):
            return resolved
        if incomplete is None:
            incomplete = resolved
    # Return an incomplete compiler only when no complete installation exists,
    # so the environment check can explain exactly which specs are missing.
    return incomplete


def _arm_toolchain_missing_specs(gcc: Path | None) -> list[str]:
    """Return required GNU Arm specs absent from this compiler's installation."""
    if gcc is None:
        return []
    missing: list[str] = []
    # PX4's NuttX link uses nosys.specs. It normally ships beside the newlib
    # specs in the GCC installation's arm-none-eabi/lib directory.
    for name in ("nosys.specs", "nano.specs"):
        try:
            proc = subprocess.run(
                [str(gcc), "-print-file-name=" + name],
                capture_output=True,
                text=True,
                timeout=5,
                check=False,
            )
            resolved = proc.stdout.strip()
            if proc.returncode != 0 or not resolved or resolved == name or not Path(resolved).is_file():
                missing.append(name)
        except (OSError, subprocess.TimeoutExpired):
            missing.append(name)
    return missing


def _find_px4_python() -> str | None:
    """Find Python with PX4's dependencies, including legacy pkg_resources."""
    candidates: list[str] = []
    for cand in (
        sys.executable,
        "/opt/homebrew/bin/python3",
        "/opt/homebrew/bin/python3.11",
        "/opt/homebrew/bin/python3.12",
        "/opt/homebrew/bin/python3.10",
        "/usr/local/bin/python3",
        "/usr/local/bin/python3.11",
        shutil.which("python3"),
        "/usr/bin/python3",
    ):
        if cand and cand not in candidates and Path(cand).is_file():
            candidates.append(str(cand))
    core_probe = "import kconfiglib, em, genmsg, jinja2, jsonschema, yaml, packaging, pkg_resources; assert hasattr(em, 'RAW_OPT')"
    full_probe = core_probe + "; import nunavut, toml, cerberus, lxml, lark"
    fallback: str | None = None
    for py in candidates:
        try:
            proc = subprocess.run([py, "-c", full_probe], capture_output=True, text=True, timeout=5, check=False)
            if proc.returncode == 0:
                return py
            if fallback is None:
                proc2 = subprocess.run([py, "-c", core_probe], capture_output=True, text=True, timeout=5, check=False)
                if proc2.returncode == 0:
                    fallback = py
        except OSError:
            continue
    return fallback


def _prepare_python_shim(px4_python: str | None, shim_dir: Path | None) -> Path | None:
    """Create a shim dir so bare `python3`/`python` invocations (e.g. NuttX kconfig-conf) use px4_python."""
    if not px4_python or shim_dir is None:
        return None
    target = Path(px4_python)
    if not target.is_file():
        return None
    try:
        shim_dir.mkdir(parents=True, exist_ok=True)
        for name in ("python3", "python"):
            link = shim_dir / name
            if link.is_symlink() or link.exists():
                if link.is_symlink() and link.resolve() == target.resolve():
                    continue
                link.unlink(missing_ok=True)
            os.symlink(target, link)
        return shim_dir
    except OSError:
        return target.parent


def _clean_px4_env(
    arm_gcc: Path | None = None,
    px4_python: str | None = None,
    shim_dir: Path | None = None,
) -> dict[str, str]:
    env = os.environ.copy()
    env.pop("VIRTUAL_ENV", None)
    env.pop("PYTHONHOME", None)
    extra_dirs: list[str] = []
    # Keep the verified PX4 Python first so NuttX's kconfig-conf (`command -v python3`) never picks a bare Homebrew/system python3.
    py_dir = _prepare_python_shim(px4_python, shim_dir)
    if py_dir is not None:
        extra_dirs.append(str(py_dir))
    elif px4_python:
        extra_dirs.append(str(Path(px4_python).parent))
    if arm_gcc is not None:
        extra_dirs.append(str(arm_gcc.parent))
        # CMake otherwise discovers a compiler from PATH before considering
        # PATH ordering; explicitly pin the matching C and C++ toolchain.
        env["CC"] = str(arm_gcc.parent / "arm-none-eabi-gcc")
        env["CXX"] = str(arm_gcc.parent / "arm-none-eabi-g++")
    if platform.system() == "Darwin":
        extra_dirs.extend(["/opt/homebrew/bin", "/usr/local/bin"])
    parts = [p for p in env.get("PATH", "").split(os.pathsep) if p]
    for d in reversed(extra_dirs):
        if not d or not Path(d).is_dir():
            continue
        if d in parts:
            parts.remove(d)
        parts.insert(0, d)
    env["PATH"] = os.pathsep.join(parts)
    if px4_python:
        env["PYTHON_EXECUTABLE"] = px4_python
    return env


def check_build_environment(px4_dir: Path | None, target: str = SITL_TARGET) -> dict[str, Any]:
    """Check whether PX4-Autopilot and required build tools are available."""
    arm_gcc = _find_arm_gcc() if target != SITL_TARGET else None
    arm_specs_missing = _arm_toolchain_missing_specs(arm_gcc) if target != SITL_TARGET else []
    px4_python = _find_px4_python()
    tools = {
        "cmake": _which_tool("cmake") is not None,
        "ninja": _which_tool("ninja") is not None,
        "make": _which_tool("make") is not None,
        "cxx": any(_which_tool(c) is not None for c in ("g++", "clang++", "cl")),
        "host_cc": any(_which_tool(c) is not None for c in ("cc", "clang", "gcc")),
        "px4_python": px4_python is not None,
    }
    if target != SITL_TARGET:
        tools["arm_none_eabi_gcc"] = arm_gcc is not None

    missing: list[str] = []
    if px4_dir is None or not (px4_dir / "CMakeLists.txt").is_file():
        missing.append("PX4-Autopilot")
    if not tools["cmake"]:
        missing.append("cmake")
    if not (tools["ninja"] or tools["make"]):
        missing.append("ninja or make")
    if target != SITL_TARGET and not tools["make"]:
        missing.append("make (required by NuttX)")
    if target != SITL_TARGET and not tools["host_cc"]:
        missing.append("host C compiler (cc/clang/gcc)")
    if target == SITL_TARGET and not tools["cxx"]:
        missing.append("C++ compiler (g++/clang++)")
    if target != SITL_TARGET and not tools.get("arm_none_eabi_gcc", False):
        missing.append("arm-none-eabi-gcc")
    if target != SITL_TARGET and arm_specs_missing:
        missing.extend(f"{spec} (GNU Arm Embedded newlib specs)" for spec in arm_specs_missing)
    if px4_python is None and px4_dir is not None and (px4_dir / "msg" / "CMakeLists.txt").is_file():
        missing.append("px4_python (kconfiglib, empy<4, pyros-genmsg, nunavut, cerberus, lxml)")

    ok = len(missing) == 0
    if ok:
        msg = f"Ready to build {target} from {px4_dir}"
    else:
        hint = ""
        if platform.system() == "Windows":
            hint = (
                " (Native Windows cannot build PX4 SITL or .px4 firmware. "
                "Stage 3 C++ Parity Gate works natively via ae352_native.dll; "
                "to build PX4 SITL or .px4 firmware on Windows, run DITS inside WSL2 Ubuntu — see README Section 1.B.)"
            )
        elif platform.system() == "Darwin":
            hint = " (On macOS: install the complete GNU Arm Embedded toolchain, including newlib specs; then verify with arm-none-eabi-g++ -print-file-name=nosys.specs. For Homebrew: brew reinstall --cask gcc-arm-embedded.)"
        msg = f"Missing prerequisites for {target}: {', '.join(missing)}{hint}"
    return {
        "ok": ok,
        "target": target,
        "px4_dir": str(px4_dir) if px4_dir else "",
        "platform": platform.system(),
        "wsl": is_wsl(),
        "tools": tools,
        "px4_python": px4_python or "",
        "arm_gcc": str(arm_gcc) if arm_gcc else "",
        "arm_specs_missing": arm_specs_missing,
        "missing": missing,
        "message": msg,
    }


def _copy_files_flat(source: Path, destination: Path) -> None:
    destination.mkdir(parents=True, exist_ok=True)
    for path in sorted(source.iterdir()):
        if path.is_file():
            _copy_normalized(path, destination / path.name)


def _patch_message_list(src_text: str) -> str:
    lines = [line for line in src_text.splitlines() if "Ae352" not in line]
    messages = ["\tDitsBattery.msg", "\tDitsControlLog.msg"]
    lines = [line for line in lines if line not in messages and line != "\tDitsLoadCell.msg"]
    anchor = "\tDistanceSensorModeChangeRequest.msg"
    if anchor in lines:
        idx = lines.index(anchor) + 1
    else:
        idx = next((i + 1 for i, line in enumerate(lines) if line.strip().startswith("set(msg_files")), 1)
    lines[idx:idx] = messages
    return "\n".join(lines) + "\n"


def _patch_logged_topics(text: str) -> str:
    text = text.replace('\tadd_topic("actuator_motors", 100);', '\tadd_topic("actuator_motors", 20);')
    pattern = re.compile(
        r'\tadd_topic_multi\("battery_status", \d+, 3\);\n'
        r'(?:\tadd_optional_topic\("(?:ae352|dits)_[a-z_]+", \d+\);\n)*'
    )
    match = pattern.search(text)
    if match is None:
        return text
    existing_header = match.group(0).splitlines()[0]
    block = (
        f"{existing_header}\n"
        '\tadd_optional_topic("dits_battery", 50);\n'
        '\tadd_optional_topic("dits_control_log", 10);\n'
    )
    return pattern.sub(lambda _: block, text, count=1)


def _write_fmu_v6x_boards(board_dir: Path, default_source: Path) -> None:
    base = [
        line for line in default_source.read_text(encoding="utf-8").splitlines()
        if not line.startswith(OWNED_OPTIONS)
    ]
    for label, options in FMU_V6X_OVERLAYS.items():
        (board_dir / f"{label}.px4board").write_text("\n".join(options) + "\n", encoding="utf-8")
    (board_dir / "default.px4board").write_text("\n".join([*base, *DEFAULT_OPTIONS]) + "\n", encoding="utf-8")


def _write_sitl_board(board_dir: Path, default_source: Path) -> None:
    lines = [
        line for line in default_source.read_text(encoding="utf-8").splitlines()
        if not line.startswith(("CONFIG_MODULES_DIGITAL_TWIN_CTRL=", "CONFIG_MODULES_DITS="))
    ]
    lines.append("CONFIG_MODULES_DITS=y")
    (board_dir / "default.px4board").write_text("\n".join(lines) + "\n", encoding="utf-8")


def _patch_cortex_m7_toolchain(text: str) -> str:
    """Keep PX4 v1.18 buildable with GCC 16's new unused-variable warning."""
    flag = "-Wno-error=unused-but-set-variable"
    if flag in text:
        return text
    return text.rstrip() + f"\n\n# DITS compatibility with recent GCC releases.\nset(CMAKE_CXX_FLAGS \"${{CMAKE_CXX_FLAGS}} {flag}\" CACHE STRING \"\" FORCE)\n"


def _symlink_children(src_dir: Path, dst_dir: Path, skip: set[str]) -> None:
    dst_dir.mkdir(parents=True, exist_ok=True)
    for existing in list(dst_dir.iterdir()):
        if existing.is_symlink() and not existing.exists():
            existing.unlink(missing_ok=True)
    for child in src_dir.iterdir():
        if child.name in skip:
            continue
        dst = dst_dir / child.name
        if dst.is_symlink():
            if dst.resolve() == child.resolve():
                continue
            dst.unlink()
        elif dst.exists():
            continue
        os.symlink(child, dst, target_is_directory=child.is_dir())


def _is_full_px4_tree(px4_dir: Path) -> bool:
    return (
        (px4_dir / "msg" / "CMakeLists.txt").is_file()
        and (px4_dir / "boards" / "px4" / "fmu-v6x" / "default.px4board").is_file()
        and (px4_dir / "boards" / "px4" / "sitl" / "default.px4board").is_file()
        and (px4_dir / "src" / "modules" / "logger" / "logged_topics.cpp").is_file()
    )


def _stage_px4_overlay_source(
    px4_dir: Path,
    overlay_dir: Path,
    settings: ControllerSettings,
    model: AircraftModel,
) -> tuple[Path, dict[str, Any]]:
    """Mirror px4_dir via symlinks into overlay_dir with DITS modules/msgs/boards applied without mutating px4_dir."""
    res_dir = _resources_dir()
    extras_dir = res_dir / "px4_extras"

    _symlink_children(px4_dir, overlay_dir, skip={"msg", "boards", "src", "build", "platforms"})

    # PX4's cortex-m7 platform file forces CMAKE_CXX_FLAGS in the cache, so
    # configure-time CXXFLAGS are discarded. Copy just that file into the
    # overlay and add a narrow GCC 16 warning exception without touching PX4.
    platforms_dst = overlay_dir / "platforms"
    if platforms_dst.is_symlink():
        platforms_dst.unlink()
    _symlink_children(px4_dir / "platforms", platforms_dst, skip={"nuttx"})
    nuttx_dst = platforms_dst / "nuttx"
    _symlink_children(px4_dir / "platforms" / "nuttx", nuttx_dst, skip={"cmake"})
    nuttx_cmake_dst = nuttx_dst / "cmake"
    _symlink_children(px4_dir / "platforms" / "nuttx" / "cmake", nuttx_cmake_dst, skip={"Platform"})
    platform_dst = nuttx_cmake_dst / "Platform"
    source_platform_dir = px4_dir / "platforms" / "nuttx" / "cmake" / "Platform"
    _symlink_children(source_platform_dir, platform_dst, skip={"Generic-arm-none-eabi-gcc-cortex-m7.cmake"})
    cortex_m7_file = platform_dst / "Generic-arm-none-eabi-gcc-cortex-m7.cmake"
    cortex_m7_file.write_text(
        _patch_cortex_m7_toolchain((source_platform_dir / cortex_m7_file.name).read_text(encoding="utf-8")),
        encoding="utf-8",
    )

    # 1. msg/
    msg_dst = overlay_dir / "msg"
    _symlink_children(px4_dir / "msg", msg_dst, skip={"CMakeLists.txt"})
    (msg_dst / "DitsLoadCell.msg").unlink(missing_ok=True)
    if (extras_dir / "msg").is_dir():
        _copy_files_flat(extras_dir / "msg", msg_dst)
    msg_cmake = msg_dst / "CMakeLists.txt"
    if msg_cmake.is_symlink():
        msg_cmake.unlink()
    msg_cmake.write_text(_patch_message_list((px4_dir / "msg" / "CMakeLists.txt").read_text(encoding="utf-8")), encoding="utf-8")

    # 2. boards/
    boards_dst = overlay_dir / "boards"
    _symlink_children(px4_dir / "boards", boards_dst, skip={"px4"})
    px4_boards_dst = boards_dst / "px4"
    _symlink_children(px4_dir / "boards" / "px4", px4_boards_dst, skip={"sitl", "fmu-v6x"})

    sitl_dst = px4_boards_dst / "sitl"
    _symlink_children(px4_dir / "boards" / "px4" / "sitl", sitl_dst, skip={"default.px4board"})
    if (sitl_dst / "default.px4board").is_symlink():
        (sitl_dst / "default.px4board").unlink()
    _write_sitl_board(sitl_dst, px4_dir / "boards" / "px4" / "sitl" / "default.px4board")

    v6x_dst = px4_boards_dst / "fmu-v6x"
    _symlink_children(
        px4_dir / "boards" / "px4" / "fmu-v6x",
        v6x_dst,
        skip={"default.px4board", "pil.px4board", "pilmotors.px4board", "init"},
    )
    for cfg_name in ("default.px4board", "pil.px4board", "pilmotors.px4board"):
        cfg_file = v6x_dst / cfg_name
        if cfg_file.is_symlink():
            cfg_file.unlink()
    _write_fmu_v6x_boards(v6x_dst, px4_dir / "boards" / "px4" / "fmu-v6x" / "default.px4board")

    init_dst = v6x_dst / "init"
    _symlink_children(
        px4_dir / "boards" / "px4" / "fmu-v6x" / "init",
        init_dst,
        skip={"rc.board_extras", "rc.dits_pil", "rc.dits_pilmotors"},
    )
    if (extras_dir / "board" / "init").is_dir():
        _copy_files_flat(extras_dir / "board" / "init", init_dst)

    # 3. src/ (drivers + modules)
    src_dst = overlay_dir / "src"
    _symlink_children(px4_dir / "src", src_dst, skip={"drivers", "modules"})

    drv_dst = src_dst / "drivers"
    _symlink_children(px4_dir / "src" / "drivers", drv_dst, skip={"ennoid_bms", "hx711_loadcell"})
    if (drv_dst / "hx711_loadcell").exists() or (drv_dst / "hx711_loadcell").is_symlink():
        shutil.rmtree(drv_dst / "hx711_loadcell", ignore_errors=True)
    if (extras_dir / "ennoid_bms").is_dir():
        _copy_files_flat(extras_dir / "ennoid_bms", drv_dst / "ennoid_bms")

    mod_dst = src_dst / "modules"
    _symlink_children(px4_dir / "src" / "modules", mod_dst, skip={"logger", "digital_twin_ctrl", "dits"})
    stale_mod = mod_dst / "digital_twin_ctrl"
    if stale_mod.is_symlink():
        stale_mod.unlink()
    elif stale_mod.is_dir():
        shutil.rmtree(stale_mod, ignore_errors=True)
    logger_dst = mod_dst / "logger"
    _symlink_children(px4_dir / "src" / "modules" / "logger", logger_dst, skip={"logged_topics.cpp"})
    logged_cpp = logger_dst / "logged_topics.cpp"
    if logged_cpp.is_symlink():
        logged_cpp.unlink()
    logged_cpp.write_text(
        _patch_logged_topics((px4_dir / "src" / "modules" / "logger" / "logged_topics.cpp").read_text(encoding="utf-8")),
        encoding="utf-8",
    )

    gen = generate_cpp_controller_files(settings, model, mod_dst / "dits")
    return overlay_dir, gen


def install_px4_controller_in_tree(
    px4_dir: Path,
    settings: ControllerSettings,
    model: AircraftModel,
) -> dict[str, Any]:
    """Install DITS module, drivers, messages, and board configs directly into a PX4-Autopilot checkout."""
    px4_dir = px4_dir.resolve()
    if not _is_full_px4_tree(px4_dir):
        raise ValueError(f"Not a complete PX4-Autopilot checkout: {px4_dir}")
    extras_dir = _resources_dir() / "px4_extras"
    gen = generate_cpp_controller_files(settings, model, px4_dir / "src" / "modules" / "dits")
    for src_sub, dst_sub in (
        ("ennoid_bms", "src/drivers/ennoid_bms"),
        ("msg", "msg"),
        ("board/init", "boards/px4/fmu-v6x/init"),
    ):
        if (extras_dir / src_sub).is_dir():
            _copy_files_flat(extras_dir / src_sub, px4_dir / dst_sub)
    msg_cmake = px4_dir / "msg" / "CMakeLists.txt"
    msg_cmake.write_text(_patch_message_list(msg_cmake.read_text(encoding="utf-8")), encoding="utf-8")
    logged = px4_dir / "src" / "modules" / "logger" / "logged_topics.cpp"
    logged.write_text(_patch_logged_topics(logged.read_text(encoding="utf-8")), encoding="utf-8")
    _write_sitl_board(px4_dir / "boards" / "px4" / "sitl", px4_dir / "boards" / "px4" / "sitl" / "default.px4board")
    _write_fmu_v6x_boards(px4_dir / "boards" / "px4" / "fmu-v6x", px4_dir / "boards" / "px4" / "fmu-v6x" / "default.px4board")
    return {"px4_dir": str(px4_dir), **gen}


def _write_motor_params_with_model_scales(module_dir: Path, model: AircraftModel) -> None:
    """Write dits_motor_params.yaml with DITS_ESC_SCL1..12 defaults taken from Screen 1A AircraftModel."""
    motor_yaml = module_dir / "dits_motor_params.yaml"
    scales_raw = list(getattr(model, "ESC_THROTTLE_SCALE", ()))
    lines = [
        "module_name: dits",
        "parameters:",
        "- group: DITS",
        "  definitions:",
        "    DITS_OUT_EN:",
        "      description:",
        "        short: Enable motor output from the PIL controller",
        "        long: |",
        "          1 (default in pilmotors) = dits publishes controller throttles to actuator_motors whenever armed by the DITS host (Arm control or FrSky Ch8 switch) and replies are fresh and valid, and automatically force-arms/disarms commander to match. 0 = software mute (always NaN = disarmed output). Output pins are chosen separately with PWM_MAIN_FUNCn / PWM_AUX_FUNCn Motor1..Motor12 assignments.",
        "      type: int32",
        "      default: 1",
        "      min: 0",
        "      max: 1",
        "      values:",
        "        0: Disabled (always NaN = disarmed output)",
        "        1: Enabled (armed by DITS host / FrSky Ch8)",
        "    DITS_OUT_MAX:",
        "      description:",
        "        short: Motor output cap",
        "        long: Upper bound applied to every published motor value after DITS_ESC_SCLn scaling (normalized thrust 0..1; 1.0 default for full tied-down bench range, lower e.g. to 0.30 for props-off or initial checks).",
        "      type: float",
        "      default: 1.0",
        "      min: 0.0",
        "      max: 1.0",
        "      decimal: 2",
        "      increment: 0.05",
    ]
    for idx in range(1, 13):
        val = float(scales_raw[idx - 1]) if idx - 1 < len(scales_raw) else 1.0
        val = max(0.1, min(1.0, val))
        lines.extend([
            f"    DITS_ESC_SCL{idx}:",
            "      description:",
            f"        short: Motor {idx} ESC throttle scale",
            f"        long: Per-motor ESC throttle scale s. ESC {idx} responds with an equivalent throttle command*s, so the published motor value is min(throttle/s, 1.0), then capped by DITS_OUT_MAX. Motor {idx} is rotor ID {idx} (Motor1..Motor12 output functions).",
            "      type: float",
            f"      default: {val:.4f}",
            "      min: 0.1",
            "      max: 1.0",
            "      decimal: 3",
            "      increment: 0.01",
        ])
    motor_yaml.write_text("\n".join(lines) + "\n", encoding="utf-8")


def generate_cpp_controller_files(
    settings: ControllerSettings,
    model: AircraftModel,
    module_dir: Path,
) -> dict[str, Any]:
    """Generate C++ runtime profile header and stage the dits PX4 module."""
    template_dir = _resources_dir() / "dits"
    if template_dir.is_dir() and template_dir.resolve() != module_dir.resolve():
        shutil.copytree(template_dir, module_dir, copy_function=_copy_normalized, dirs_exist_ok=True)
    else:
        module_dir.mkdir(parents=True, exist_ok=True)

    blob = encode_runtime_profile(settings, model, config_version=CONFIG_VERSION)
    profile = decode_runtime_profile(blob)
    _write_motor_params_with_model_scales(module_dir, model)
    byte_lines = [
        ", ".join(f"0x{b:02x}" for b in blob[i : i + 16])
        for i in range(0, len(blob), 16)
    ]
    lines = [
        "#pragma once",
        "#include <cstddef>",
        "#include <cstdint>",
        "#define AE352_HAS_COMPILED_PROFILE 1",
        "namespace ae352_tuning {",
        f"inline constexpr uint8_t COMPILED_RUNTIME_PROFILE[{len(blob)}] = {{",
        *[f"    {line}," for line in byte_lines],
        "};",
        "} // namespace ae352_tuning",
        "",
    ]
    header_text = "\n".join(lines)
    build_sha = hashlib.sha256(header_text.encode("utf-8")).hexdigest()

    header_path = module_dir / "ae352_runtime_profile.hpp"
    header_path.write_text(header_text, encoding="utf-8")

    identity_path = module_dir / "identity.hpp"
    if not (module_dir / "identity.hpp.in").is_file():
        identity_path.write_text(
            f'#pragma once\ninline constexpr const char* DITS_BUILD_SHA = "{build_sha}";\n',
            encoding="utf-8",
        )

    meta_path = module_dir / "dits_params.json"
    meta_path.write_text(
        json.dumps({"build_sha": build_sha, "profile": json_ready(profile)}, indent=2),
        encoding="utf-8",
    )

    cmake_path = module_dir / "CMakeLists.txt"
    if not cmake_path.exists():
        cmake_path.write_text(
            "px4_add_module(\n"
            "\tMODULE modules__dits\n"
            "\tMAIN dits\n"
            "\tSRCS\n"
            "\t\tdits.cpp\n"
            "\tDEPENDS\n"
            "\t)\n",
            encoding="utf-8",
        )

    cpp_path = module_dir / "dits.cpp"
    if not cpp_path.exists():
        cpp_path.write_text(
            '#include "ae352_runtime_profile.hpp"\n'
            '#include "identity.hpp"\n'
            "\n"
            'extern "C" int dits_main(int argc, char *argv[]) {\n'
            "    (void)argc; (void)argv;\n"
            "    return 0;\n"
            "}\n",
            encoding="utf-8",
        )

    return {
        "build_sha": build_sha,
        "header_path": header_path,
        "identity_path": identity_path,
        "meta_path": meta_path,
        "cmake_path": cmake_path,
        "cpp_path": cpp_path,
    }


def prepare_px4_build_tree(
    px4_dir: Path,
    build_root: Path,
    settings: ControllerSettings,
    model: AircraftModel,
    target: str = SITL_TARGET,
) -> dict[str, Any]:
    """Stage out-of-tree PX4 source overlay (or external module) and build directory without touching px4_dir."""
    target_build_dir = build_root / target
    target_build_dir.mkdir(parents=True, exist_ok=True)
    if _is_full_px4_tree(px4_dir):
        overlay_dir = build_root / "px4_source"
        source_dir, gen = _stage_px4_overlay_source(px4_dir, overlay_dir, settings, model)
        return {
            "px4_dir": px4_dir,
            "source_dir": source_dir,
            "build_dir": target_build_dir,
            "external_modules_dir": None,
            "target": target,
            **gen,
        }

    ext_root = build_root / "external_modules"
    ext_src = ext_root / "src"
    ext_src.mkdir(parents=True, exist_ok=True)
    (ext_src / "CMakeLists.txt").write_text(
        "add_subdirectory(modules/dits)\n",
        encoding="utf-8",
    )
    mod_dir = ext_src / "modules" / "dits"
    gen = generate_cpp_controller_files(settings, model, mod_dir)
    return {
        "px4_dir": px4_dir,
        "source_dir": px4_dir,
        "build_dir": target_build_dir,
        "external_modules_dir": ext_root,
        "target": target,
        **gen,
    }


def expected_artifact_path(build_dir: Path, target: str) -> Path:
    """Return the expected output binary/firmware path for a PX4 target."""
    if target == SITL_TARGET:
        exe = "px4.exe" if platform.system() == "Windows" else "px4"
        return build_dir / "bin" / exe
    return build_dir / f"{target}.px4"


def _read_compiled_build_hash(build_dir: Path) -> str:
    for rel in (
        "src/modules/dits/identity.hpp",
        "external_modules/modules/dits/identity.hpp",
        "src/modules/digital_twin_ctrl/identity.hpp",
        "external_modules/modules/digital_twin_ctrl/identity.hpp",
    ):
        cand = build_dir / rel
        if cand.is_file():
            m = re.search(r'#define\s+AE352_BUILD_HASH\s+"([0-9a-fA-F]{64})"', cand.read_text(encoding="utf-8"))
            if m:
                return m.group(1)
    return ""


def ensure_px4_submodules(
    px4_dir: Path,
    *,
    env: dict[str, str] | None = None,
    target: str = SITL_TARGET,
) -> tuple[bool, dict[str, Any]]:
    """Ensure required PX4-Autopilot git submodules are initialized when .git is present."""
    if not (px4_dir / ".git").exists() or not _is_full_px4_tree(px4_dir):
        return True, {}
    sentinel_paths = [
        px4_dir / "src" / "lib" / "cdrstream" / "cyclonedds" / "CMakeLists.txt",
        px4_dir / "src" / "modules" / "mavlink" / "mavlink" / "CMakeLists.txt",
        px4_dir / "src" / "modules" / "uxrce_dds_client" / "Micro-XRCE-DDS-Client" / "CMakeLists.txt",
        px4_dir / "src" / "lib" / "events" / "libevents" / "CMakeLists.txt",
        px4_dir / "src" / "drivers" / "gps" / "devices" / "src" / "ubx.cpp",
        px4_dir / "platforms" / "nuttx" / "NuttX" / "nuttx" / "Makefile",
        px4_dir / "platforms" / "nuttx" / "NuttX" / "apps" / "Makefile",
    ]
    if all(p.is_file() for p in sentinel_paths):
        return True, {}
    git_exe = _which_tool("git") or "git"
    sub_proc = subprocess.run(
        [git_exe, "-C", str(px4_dir), "submodule", "update", "--init", "--recursive"],
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )
    if sub_proc.returncode == 0:
        return True, {}
    detail = "\n".join(p for p in (sub_proc.stdout.strip(), sub_proc.stderr.strip()) if p)
    return False, {
        "error": f"Failed to initialize PX4 submodules: {detail}",
        "error_report": _build_error_report(target, "PX4 submodule initialization", sub_proc.returncode, sub_proc.stdout, sub_proc.stderr),
        "exit_code": sub_proc.returncode,
        "stdout": sub_proc.stdout,
        "stderr": sub_proc.stderr,
    }


def build_px4_target(
    px4_dir: Path | None,
    build_root: Path,
    settings: ControllerSettings,
    model: AircraftModel,
    target: str = SITL_TARGET,
    dry_run: bool = False,
) -> dict[str, Any]:
    """Configure and build a PX4 SITL or FMU target out-of-tree from unmodified PX4-Autopilot."""
    env_check = check_build_environment(px4_dir, target=target)
    if not env_check["ok"] or px4_dir is None:
        return {
            "ok": False,
            "target": target,
            "artifact_path": "",
            "build_sha": "",
            "error": env_check["message"],
            "env": env_check,
        }

    staged = prepare_px4_build_tree(px4_dir, build_root, settings, model, target=target)
    source_dir: Path = staged["source_dir"]
    build_dir: Path = staged["build_dir"]
    ext_dir: Path | None = staged["external_modules_dir"]
    artifact = expected_artifact_path(build_dir, target)

    generator = "Ninja" if env_check["tools"].get("ninja") else "Unix Makefiles"
    cmake_exe = _which_tool("cmake") or "cmake"
    configure_cmd = [
        cmake_exe,
        "-S", str(source_dir),
        "-B", str(build_dir),
        "-G", generator,
        f"-DCONFIG={target}",
    ]
    if ext_dir is not None:
        configure_cmd.append(f"-DEXTERNAL_MODULES_LOCATION={ext_dir}")
    px4_python = env_check.get("px4_python") or ""
    if px4_python:
        configure_cmd.append(f"-DPYTHON_EXECUTABLE={px4_python}")
        configure_cmd.append(f"-DPython3_EXECUTABLE={px4_python}")
        configure_cmd.append(f"-DPython_EXECUTABLE={px4_python}")
    build_cmd = [cmake_exe, "--build", str(build_dir), "-j"]

    if dry_run:
        return {
            "ok": True,
            "dry_run": True,
            "target": target,
            "artifact_path": str(artifact),
            "build_sha": staged["build_sha"],
            "configure_cmd": configure_cmd,
            "build_cmd": build_cmd,
            "env": env_check,
        }

    arm_gcc = Path(env_check["arm_gcc"]) if env_check.get("arm_gcc") else None
    sub_env = _clean_px4_env(
        arm_gcc=arm_gcc,
        px4_python=px4_python or None,
        shim_dir=build_root / ".px4_bin",
    )

    # If the user cloned PX4-Autopilot without --recurse-submodules (or a shallow clone aborted), initialize submodules.
    sub_ok, sub_err = ensure_px4_submodules(px4_dir, env=sub_env, target=target)
    if not sub_ok:
        return {
            "ok": False,
            "target": target,
            "artifact_path": "",
            "build_sha": staged["build_sha"],
            "error": sub_err.get("error", "Failed to initialize PX4 submodules"),
            "error_report": sub_err.get("error_report", ""),
            "build_stage": "PX4 submodule initialization",
            "exit_code": sub_err.get("exit_code"),
            "stdout": sub_err.get("stdout", ""),
            "stderr": sub_err.get("stderr", ""),
        }

    try:
        # Remove CMakeCache if switching source dir, generator, or Python interpreter.
        cache_file = build_dir / "CMakeCache.txt"
        if cache_file.is_file():
            cache_text = cache_file.read_text(encoding="utf-8", errors="ignore")
            cache_stale = (
                f"CMAKE_HOME_DIRECTORY:INTERNAL={source_dir}" not in cache_text
                or f"CMAKE_GENERATOR:INTERNAL={generator}" not in cache_text
                or (px4_python and f"Python3_EXECUTABLE:FILEPATH={px4_python}" not in cache_text and f"PYTHON_EXECUTABLE:FILEPATH={px4_python}" not in cache_text)
            )
            if cache_stale:
                cache_file.unlink(missing_ok=True)
                shutil.rmtree(build_dir / "CMakeFiles", ignore_errors=True)

        cfg_proc = subprocess.run(configure_cmd, env=sub_env, capture_output=True, text=True, check=False)
        if cfg_proc.returncode != 0:
            # Avoid poisoning future retries with a broken partial CMakeCache.
            cache_file.unlink(missing_ok=True)
            detail = "\n".join(p for p in (cfg_proc.stdout.strip(), cfg_proc.stderr.strip()) if p)
            return {
                "ok": False,
                "target": target,
                "artifact_path": "",
                "build_sha": staged["build_sha"],
                "error": detail or "CMake configure failed",
                "error_report": _build_error_report(target, "CMake configure", cfg_proc.returncode, cfg_proc.stdout, cfg_proc.stderr, configure_cmd),
                "build_stage": "CMake configure",
                "exit_code": cfg_proc.returncode,
                "stdout": cfg_proc.stdout,
                "stderr": cfg_proc.stderr,
            }
        bld_proc = subprocess.run(build_cmd, env=sub_env, capture_output=True, text=True, check=False)
        if bld_proc.returncode != 0:
            detail = "\n".join(p for p in (bld_proc.stdout.strip(), bld_proc.stderr.strip()) if p)
            return {
                "ok": False,
                "target": target,
                "artifact_path": "",
                "build_sha": staged["build_sha"],
                "error": detail or "CMake build failed",
                "error_report": _build_error_report(target, "CMake build", bld_proc.returncode, bld_proc.stdout, bld_proc.stderr, build_cmd),
                "build_stage": "CMake build",
                "exit_code": bld_proc.returncode,
                "stdout": bld_proc.stdout,
                "stderr": bld_proc.stderr,
            }
    except Exception as exc:
        import traceback
        report = _build_error_report(target, "Build setup or execution", None, "", "", exception=traceback.format_exc())
        return {
            "ok": False,
            "target": target,
            "artifact_path": "",
            "build_sha": staged["build_sha"],
            "error": str(exc),
            "error_report": report,
            "build_stage": "Build setup or execution",
        }

    compiled_sha = _read_compiled_build_hash(build_dir) or staged["build_sha"]
    if artifact.is_file() and compiled_sha:
        artifact.with_suffix(artifact.suffix + ".sha256").write_text(
            f"build_sha={compiled_sha}\nsource={artifact}\n",
            encoding="utf-8",
        )

    return {
        "ok": artifact.is_file(),
        "target": target,
        "artifact_path": str(artifact) if artifact.is_file() else "",
        "build_sha": compiled_sha,
        "error": "" if artifact.is_file() else f"Build completed but artifact missing: {artifact}",
    }


def _build_error_report(
    target: str,
    stage: str,
    exit_code: int | None,
    stdout: str,
    stderr: str,
    command: list[str] | None = None,
    exception: str = "",
) -> str:
    """Format complete, copyable diagnostics for a failed firmware build."""
    parts = ["DITS PX4 firmware build failed", f"Target: {target}", f"Stage: {stage}"]
    if exit_code is not None:
        parts.append(f"Exit code: {exit_code}")
    if command:
        parts.extend(["Command:", " ".join(command)])
    if exception:
        parts.extend(["Exception:", exception.rstrip()])
    if stdout:
        parts.extend(["stdout:", stdout.rstrip()])
    if stderr:
        parts.extend(["stderr:", stderr.rstrip()])
    return "\n".join(parts)
