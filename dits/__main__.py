"""CLI entrypoint (`python -m dits`)."""

import sys

MIN_PYTHON = (3, 10)
if sys.version_info < MIN_PYTHON:
    sys.stderr.write(
        "Error: DITS requires Python {0}.{1}+ (Python 3.11 recommended), "
        "but found Python {2}.{3}.{4}.\n"
        "Please install Python 3.11 and recreate your .venv "
        "(see README for Ubuntu/WSL2/macOS upgrade steps).\n".format(
            MIN_PYTHON[0],
            MIN_PYTHON[1],
            sys.version_info.major,
            sys.version_info.minor,
            sys.version_info.micro,
        )
    )
    sys.exit(1)

import argparse
from pathlib import Path

from dits.app import launch_app, resolve_digital_twin_root


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command")
    inst = sub.add_parser("install-px4", help="Install DITS modules, messages, and board configs into a PX4-Autopilot checkout")
    inst.add_argument("px4_dir", type=Path, help="Path to PX4-Autopilot directory")
    sub.add_parser("setup", help="Prepare native C++ parity library and PX4-Autopilot v1.18.0 checkout")

    parser.add_argument("--port", type=int, default=8770)
    parser.add_argument("--headless", action="store_true", help="Run HTTP/WebSocket backend without creating a native WebView window")
    parser.add_argument("--project", help="Optional .ditsproj directory to load at startup")
    args = parser.parse_args()
    if args.command == "setup":
        import platform
        from ae352.mission_suite import CONFIG_VERSION
        from dits.engine.sitl_gate import _resolve_cpp_library
        from dits.hardware.px4_builder import (
            FMU_PIL_TARGET,
            SITL_TARGET,
            check_build_environment,
            ensure_px4_autopilot_with_status,
            ensure_px4_submodules,
        )

        root = resolve_digital_twin_root()
        try:
            _, lib_file = _resolve_cpp_library(root / "ae352_config.v1.json", None, CONFIG_VERSION)
            print(f"Native C++ controller ready: {lib_file}")
        except Exception as exc:
            print(f"Warning: Could not build native C++ controller (check CMake / C++ compiler): {exc}")

        if platform.system() == "Windows":
            print(
                "Note: Native Windows runs Stages 1-3 (native C++ parity) and Stages 4-5 (Pixhawk over COM*). "
                "To build PX4 SITL or .px4 FMU firmware on Windows, run `python -m dits setup` inside WSL2 Ubuntu (README Section 1.B)."
            )
            return

        px4_dir, clone_err = ensure_px4_autopilot_with_status(search_roots=list(root.parents))
        if px4_dir is not None:
            print(f"PX4-Autopilot ready: {px4_dir}")
            sub_ok, sub_err = ensure_px4_submodules(px4_dir)
            if not sub_ok:
                print(f"Warning: {sub_err.get('error', 'Failed to initialize PX4 submodules.')}")
        else:
            print(f"Warning: {clone_err or 'Could not locate or clone PX4-Autopilot automatically (check git/network).'}")

        for tgt in (SITL_TARGET, FMU_PIL_TARGET):
            chk = check_build_environment(px4_dir, target=tgt)
            status = "OK" if chk["ok"] else f"MISSING -> {chk['message']}"
            print(f"Toolchain [{tgt}]: {status}")
        return
    if args.command == "install-px4":
        from ae352.configuration import load_configuration
        from ae352.vehicle_spec import DEFAULT_MODEL
        from dits.hardware.px4_builder import install_px4_controller_in_tree

        root = resolve_digital_twin_root()
        settings = load_configuration(root / "ae352_config.v1.json")
        res = install_px4_controller_in_tree(args.px4_dir, settings, DEFAULT_MODEL)
        print(f"Installed DITS controller, drivers, messages, and board configs into {res['px4_dir']}")
        return
    launch_app(port=args.port, headless=args.headless, project_dir=args.project)


if __name__ == "__main__":
    main()
