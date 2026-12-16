"""Export the standalone browser simulation with the pinned Stage 1 configuration."""

import json
from pathlib import Path

from ._live_sim_page import PAGE

CONFIG_PATH = Path(__file__).resolve().parents[1] / "ae352_config.v1.json"
CONFIG_VERSION = "f55e57a17f38584bfebeec498db5aefe1bad31102a925f9121b6a80783893fe6"
BROWSER_MODULES = (
    "__init__", "aircraft", "aircraft_inputs", "allocation", "battery",
    "configuration", "controllers", "dynamics", "interfaces/__init__",
    "interfaces/controller", "interfaces/python_reference", "live_sim_runtime",
    "mission", "motor_esc", "recording", "rotor", "simulation",
)


def export_html(output):
    from .configuration import load_configuration

    load_configuration(CONFIG_PATH, expected_version=CONFIG_VERSION)
    package = Path(__file__).parent
    payload = {
        "files": {
            f"ae352/{name}.py": (package / f"{name}.py").read_text(encoding="utf-8")
            for name in BROWSER_MODULES
        },
        "configuration": CONFIG_PATH.read_text(encoding="utf-8"),
        "version": CONFIG_VERSION,
    }
    # Escape angle brackets so embedded source cannot terminate the script element.
    data = json.dumps(payload, allow_nan=False).replace("<", r"\u003c")
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(PAGE.substitute(payload=data), encoding="utf-8")
    print(f"Live simulator written to {output}")


def add_arguments(parser):
    parser.add_argument("--output", type=Path, required=True, help="browser simulator HTML")
    parser.set_defaults(handler=lambda args: export_html(args.output))
