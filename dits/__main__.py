"""CLI entrypoint (`python -m dits`)."""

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
        from ae352.mission_suite import CONFIG_VERSION
        from dits.engine.sitl_gate import _resolve_cpp_library
        from dits.hardware.px4_builder import ensure_px4_autopilot

        root = resolve_digital_twin_root()
        _, lib_file = _resolve_cpp_library(root / "ae352_config.v1.json", None, CONFIG_VERSION)
        print(f"Native C++ controller ready: {lib_file}")
        px4_dir = ensure_px4_autopilot(search_roots=list(root.parents))
        if px4_dir is not None:
            print(f"PX4-Autopilot ready: {px4_dir}")
        else:
            print("Warning: Could not locate or clone PX4-Autopilot automatically (check git/network).")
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
