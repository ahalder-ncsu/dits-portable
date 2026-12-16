"""Command-line entry point for AE352 standalone verification."""
import argparse
import json
import math
from pathlib import Path


def _optimize(args):
    from .configuration import export_configuration, json_ready
    from .optimization import optimize, optimizer_summary
    from .plotting import print_conduit_report, print_envelope_report

    settings, inner, outer = optimize()
    version = export_configuration(args.output, settings, optimizer_summary(inner, outer))
    if args.diagnostics:
        data = json_ready({"inner": inner, "outer": outer})
        args.diagnostics.write_text(json.dumps(data, allow_nan=False) + "\n")
    print_conduit_report(inner)
    print_envelope_report(outer)
    print(f"Configuration {version} written to {args.output}")


def _simulate(args):
    import numpy as np
    from .configuration import load_configuration
    from .simulation import run_mission

    settings = load_configuration(args.config, expected_version=args.expect_version)
    rows = run_mission(settings, args.duration)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(args.output, **rows)
    print(f"Wrote {len(rows['t'])} simulated samples to {args.output}")


def _plot(args):
    import matplotlib
    import numpy as np
    matplotlib.use("Agg")
    from .plotting import flight_figures, plot_conduit_results, plot_envelope_steps, plot_mission, plot_motor_sweep

    args.output.parent.mkdir(parents=True, exist_ok=True)
    if args.kind == "flight":
        from matplotlib import pyplot as plt
        from matplotlib.backends.backend_pdf import PdfPages

        recordings = {}
        for path in [args.input, *args.compare]:
            with np.load(path, allow_pickle=False) as rows:
                if "pre_state" not in rows or "controller_t" not in rows:
                    raise ValueError(f"{path} needs detailed flight data from ae352 simulate or scripts.run_suite")
                recordings[f"{len(recordings) + 1}. {path.stem}"] = dict(rows)
        with PdfPages(args.output) as pdf:
            for figure in flight_figures(recordings):
                pdf.savefig(figure)
                plt.close(figure)
        print(f"Flight plots written to {args.output}")
        return
    if args.kind == "design":
        figure = plot_motor_sweep()
    elif args.kind == "mission":
        with np.load(args.input, allow_pickle=False) as rows:
            figure = plot_mission(rows)
    else:
        diagnostics = json.loads(args.input.read_text())
        plot = plot_conduit_results if args.kind == "inner" else plot_envelope_steps
        figure = plot(diagnostics[args.kind])
    figure.savefig(args.output)
    print(f"Plot written to {args.output}")


def _visualize(args):
    from .visualization import export_html

    export_html(args.output, args.input, ghost=args.ghost)
    print(f"Replay written to {args.output}")


def _preflight(args):
    from .configuration import load_configuration
    from .diagnostics import preflight_convergence

    settings = load_configuration(args.config, expected_version=args.expect_version)
    print(json.dumps(preflight_convergence(settings), indent=2))


def _duration(value):
    duration = float(value)
    if not math.isfinite(duration) or round(duration / 0.01) < 1:
        raise argparse.ArgumentTypeError("duration must contain at least one 0.01 s step")
    return duration


def _npz_path(value):
    path = Path(value)
    if path.suffix != ".npz":
        raise argparse.ArgumentTypeError("output must have an .npz extension")
    return path


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="operation", required=True)

    optimizer = commands.add_parser("optimize", help="synthesize gains and export versioned JSON")
    optimizer.add_argument("--output", type=Path, required=True)
    optimizer.add_argument("--diagnostics", type=Path, help="save optimizer data for plotting")
    optimizer.set_defaults(handler=_optimize)

    simulator = commands.add_parser("simulate", help="run the headless mission using saved gains")
    simulator.add_argument("--output", type=_npz_path, required=True)
    simulator.add_argument("--duration", type=_duration, default=12.0)
    simulator.set_defaults(handler=_simulate)

    plotter = commands.add_parser("plot", help="save a static plot")
    plotter.add_argument("--kind", choices=("mission", "flight", "design", "inner", "outer"), default="mission")
    plotter.add_argument("--input", type=Path, help="mission NPZ or optimizer diagnostic JSON")
    plotter.add_argument("--compare", action="append", type=Path, default=[], help="overlay an additional flight NPZ")
    plotter.add_argument("--output", type=Path, required=True)
    plotter.set_defaults(handler=_plot)

    visualizer = commands.add_parser("visualize", help="export a browser-based 3D recorded-flight replay")
    visualizer.add_argument("--input", type=Path, required=True, help="recorded flight NPZ")
    visualizer.add_argument("--ghost", type=Path, help="optional comparison flight NPZ")
    visualizer.add_argument("--output", type=Path, required=True)
    visualizer.set_defaults(handler=_visualize)

    from .live_sim import add_arguments as add_live_sim_arguments

    live_sim = commands.add_parser("live-sim", help="export the interactive browser simulator")
    add_live_sim_arguments(live_sim)

    preflight = commands.add_parser("preflight", help="print the numerical convergence diagnostics")
    preflight.set_defaults(handler=_preflight)

    for operation in (simulator, preflight):
        operation.add_argument("--config", type=Path, required=True)
        operation.add_argument("--expect-version", help="require this configuration digest")

    args = parser.parse_args(argv)
    if args.operation == "plot" and args.kind != "design" and args.input is None:
        parser.error("plot requires --input for mission, flight, inner, or outer plots")
    if args.operation == "plot" and args.kind == "flight" and args.output.suffix.lower() != ".pdf":
        parser.error("flight plots require a .pdf output")
    if args.operation == "plot" and args.compare and args.kind != "flight":
        parser.error("--compare requires --kind flight")
    try:
        args.handler(args)
    except (OSError, ValueError, KeyError) as exc:
        parser.exit(1, f"{args.operation}: {exc}\n")


if __name__ == "__main__":
    main()
