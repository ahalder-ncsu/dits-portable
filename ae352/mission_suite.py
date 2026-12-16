"""Run and archive the standalone standardized mission suite."""

import argparse
from bisect import bisect_right
from dataclasses import replace
import hashlib
import json
from pathlib import Path
import subprocess
from uuid import uuid4

import numpy as np

from .aircraft import PROP_STATE0, STATE0
from .aircraft_inputs import BATT_I_MAX, DT, ESC_THROTTLE_CUTOFF, OMEGA_TIP_LIMIT, TILT_MAX
from .battery import battery_ocv_polynomial
from .configuration import REFERENCE_SHA256, load_configuration
from .interfaces import ControllerInput, PythonReferenceController
from .mission import WAYPOINTS, student_mission_commands
from .simulation import run_mission

CONFIG_VERSION = "f55e57a17f38584bfebeec498db5aefe1bad31102a925f9121b6a80783893fe6"


def mission_cases(path):
    suite = json.loads(path.read_text())
    if suite["schema_version"] != 1 or suite["dt_s"] != DT:
        raise ValueError("unsupported mission suite schema or tick period")
    if [mission["id"] for mission in suite["missions"]] != [f"T{i:02}" for i in range(11)]:
        raise ValueError("expected missions T00 through T10 in order")
    for definition in suite["missions"]:
        for variant in definition.get("variants", [{"id": "default"}]):
            yield definition, variant, suite["airborne_z_m"]


def mission_commands(definition):
    if definition.get("profile") == "source_waypoints":
        return student_mission_commands
    segments = definition["segments"]
    starts = [segment[0] for segment in segments]
    ramp = definition.get("ramp")

    def command(t):
        tick = round(t / DT)
        start, values, armed = segments[bisect_right(starts, tick) - 1]
        values = list(values)
        if ramp and ramp["start_tick"] <= tick < ramp["end_tick"]:
            values[ramp["position_index"]] += (tick - start) * DT * ramp["velocity_m_s"]
        return values, armed

    return command


def initial_conditions(definition, variant, airborne_z):
    state = STATE0.copy()
    prop = PROP_STATE0.copy()
    if definition.get("initial") != "source":
        state[2] = airborne_z
    if "initial_dod" in variant:
        prop[-3] = variant["initial_dod"]
        prop[-2] = battery_ocv_polynomial(prop[-3])
    voltage_bias = 0.0
    if "seed" in variant:
        rng = np.random.default_rng(variant["seed"])
        state += rng.normal(scale=variant["state_sigma"])
        voltage_bias = float(rng.normal(scale=variant["voltage_bias_sigma_v"]))
    return state, prop, voltage_bias


def controller_probes(backend, state, prop, cmd):
    inp = ControllerInput(
        0, 0.0, state[:3], state[3:6], state[6:9], state[9:], cmd, prop[-2], True,
    )
    backend.reset()
    first = backend.step(inp)
    rejected = {}
    for name, value in {
        "mission_cmd": (0.0,) * 5, "attitude_rad": (0.0, np.nan, 0.0),
        "timestamp_s": -1.0, "seq_id": -1, "v_batt": 0.0, "armed": 1,
    }.items():
        try:
            backend.step(replace(inp, **{name: value}))
        except ValueError:
            rejected[name] = True
        else:
            rejected[name] = False
    after_invalid = backend.step(replace(inp, seq_id=1, timestamp_s=DT))
    backend.reset()
    first_after_reset = backend.step(inp)
    control_second = backend.step(replace(inp, seq_id=1, timestamp_s=DT))
    return {
        "invalid_inputs_rejected": rejected,
        "invalid_inputs_preserved_state": after_invalid.a_hat == control_second.a_hat,
        "reset_reproduced_first_step": first.a_hat == first_after_reset.a_hat,
    }


def run_case(settings, definition, variant, airborne_z, *, backend=None, after_mission=None):
    state, prop, bias = initial_conditions(definition, variant, airborne_z)
    mission = mission_commands(definition)
    if backend is None:
        backend = PythonReferenceController(settings)
    rows = run_mission(
        settings, definition["ticks"] * DT, backend=backend, mission=mission,
        initial_state=state, initial_propulsion=prop, controller_trace=True,
        controller_voltage_bias_v=bias,
    )
    extra = after_mission(rows) if after_mission else {}
    probes = {}
    if definition.get("controller_probes"):
        probes = controller_probes(backend, state, prop, mission(0)[0])
    return rows, {
        "initial_state": state.tolist(), "initial_propulsion": prop.tolist(),
        "initial_a_hat": [0.0] * 4, "controller_voltage_bias_v": bias,
        "controller_probes": probes, **extra,
    }


def check_case(definition, variant, rows, details):
    """Return named outcomes with numerical limits in SI units."""
    mission_id = definition["id"]
    state, throttle = rows["state"], rows["throttle"]
    start = np.asarray(details["initial_state"])
    t = np.arange(definition["ticks"]) * DT
    cutoff = rows["propulsion"][:, -1].astype(bool)
    checks = {
        "100_hz": np.array_equal(rows["controller_t"], t) and np.array_equal(rows["t"], t + DT),
        "sequence": np.array_equal(rows["seq_id"], np.arange(len(t))),
        "finite": all(np.all(np.isfinite(values)) for key, values in rows.items()
                      if key not in {"saturation_flags", "controller_status_flags", "communication_time_s"})
        and np.all(~np.isinf(rows["communication_time_s"])),
        "throttle_limits": np.all((throttle == 0) | ((throttle >= ESC_THROTTLE_CUTOFF) & (throttle <= 1))),
        "command_throttle_limits": np.all((rows["throttle_cmd"] >= 0) & (rows["throttle_cmd"] <= 1)),
        "tilt_limit": np.all(np.linalg.norm(rows["roll_pitch_cmd"], axis=1) <= TILT_MAX + 1e-12),
        "rpm_limits": np.all((rows["rpm"] >= 0) & (rows["rpm"] <= OMEGA_TIP_LIMIT * 60 / (2 * np.pi) + 1e-9)),
        "pack_current_limits": np.all((rows["i_batt"] >= 0) & (rows["i_batt"] <= BATT_I_MAX + 1e-8)),
        "battery_bounds": np.all((rows["soc"] >= 0) & (rows["soc"] <= 100))
        and np.all(np.diff(rows["soc"]) <= 0) and np.all(rows["v_batt"] >= 0),
        "cutoff_latched": np.all(cutoff[:-1] <= cutoff[1:])
        and not np.any(rows["armed"][1:][cutoff[:-1]])
        and not np.any(throttle[1:][cutoff[:-1]]),
    }
    if mission_id == "T00":
        checks["hover"] = np.max(np.abs(state[:, :3] - start[:3])) < 0.5
    if mission_id in {"T01", "T02", "T03", "T04"}:
        axis, excursion, residual = {
            "T01": (2, -0.7, 0.4), "T02": (0, 2.2, 0.5),
            "T03": (1, 2.2, 0.5), "T04": (5, 1.2, 0.35),
        }[mission_id]
        delta = state[:, axis] - start[axis]
        step_tick, return_tick = (segment[0] for segment in definition["segments"][1:])
        signed_delta = np.sign(excursion) * delta[step_tick:return_tick]
        checks["step_direction_and_excursion"] = np.max(signed_delta) >= abs(excursion)
        checks["return"] = abs(delta[-1]) < residual
    if mission_id == "T05":
        checks["forward_and_brake"] = np.max(state[100:400, 6]) > 1.5 and abs(state[-1, 6]) < 0.5
    if mission_id == "T07" and variant["id"] == "cutoff":
        checks["cutoff_exercised"] = cutoff[0] and not np.any(throttle[1:])
    if mission_id == "T07" and variant["id"] == "lower_voltage":
        checks["lower_initial_voltage"] = rows["controller_v_batt"][0] < PROP_STATE0[-2]
        checks["hover_at_lower_voltage"] = np.max(np.abs(state[:, 2] - start[2])) < 0.5 and not np.any(cutoff)
    if mission_id == "T08":
        flags = set(",".join(rows["saturation_flags"]).split(","))
        checks["saturation_exercised"] = {
            "waypoint_tilt", "yaw_error", "thrust_floor", "mixer_collective",
            "mixer_roll_pitch", "mixer_yaw",
        } <= flags
    if mission_id == "T09":
        checks["recovers_hover"] = np.linalg.norm(state[-1, :3] - [0, 0, -10]) < 0.6
    if mission_id == "T10":
        checks["disarm_coast"] = not np.any(throttle[100:125]) and not np.any(rows["a_hat"][100:125]) and np.all(
            np.diff(rows["rpm"][99:125], axis=0) <= 0)
        checks["rearm"] = np.any(throttle[125:] > 0)
        probes = details["controller_probes"]
        checks["controller_probes"] = all(probes["invalid_inputs_rejected"].values()) and all(
            probes[key] for key in ("invalid_inputs_preserved_state", "reset_reproduced_first_step"))
    return {name: bool(result) for name, result in checks.items()}


def archive_suite(missions, config, output, *, backend=None, after_mission=None):
    settings = load_configuration(config, expected_version=CONFIG_VERSION)
    source = Path(__file__).resolve().parent
    commit = subprocess.check_output(["git", "-C", str(source), "rev-parse", "HEAD"], text=True).strip()
    config_hash = hashlib.sha256(config.read_bytes()).hexdigest()
    suite_hash = hashlib.sha256(missions.read_bytes()).hexdigest()
    dirty = subprocess.check_output(
        ["git", "-C", str(source), "status", "--porcelain", "--untracked-files=no", "--", ".."], text=True,
    ).strip()
    suite_dir = output / str(uuid4())
    suite_dir.mkdir(parents=True)
    summary = []
    for definition, variant, airborne_z in mission_cases(missions):
        run_id = str(uuid4())
        try:
            rows, details = run_case(settings, definition, variant, airborne_z,
                                     backend=backend, after_mission=after_mission)
            checks = check_case(definition, variant, rows, details)
        except ValueError as exc:
            if backend is None:
                raise
            fault = {"complete": False, "mission_id": definition["id"], "variant": variant["id"],
                     "error": str(exc), "completed_controller_ticks": len(backend.samples),
                     "controller_transport": backend.metadata, "run_id": run_id,
                     "missing_samples": definition["ticks"] - len(backend.samples),
                     "timeouts": getattr(backend, "timeouts", 0)}
            (suite_dir / "invalid.json").write_text(json.dumps(fault, indent=2) + "\n")
            raise ValueError(f"Invalid suite at {suite_dir}: {exc}") from exc
        meta = {
            "run_id": run_id, "source_git_commit": commit, "source_worktree_changes": dirty.splitlines(),
            "configuration_version": CONFIG_VERSION,
            "configuration_sha256": config_hash,
            "reference_sha256": REFERENCE_SHA256, "mission": definition, "variant": variant,
            "mission_suite_sha256": suite_hash,
            "dt_s": DT, "backend": type(backend).__name__ if backend is not None else "PythonReferenceController",
            "rotor_ids": list(range(1, 9)), "checks": checks, **details,
        }
        if definition.get("profile") == "source_waypoints":
            meta["source_waypoints_s_m_deg"] = WAYPOINTS.tolist()
        np.savez_compressed(suite_dir / f"{run_id}.npz", **rows)
        (suite_dir / f"{run_id}.json").write_text(json.dumps(meta, indent=2) + "\n")
        summary.append({"mission_id": definition["id"], "variant": variant["id"],
                        "run_id": run_id, "failed": [key for key, ok in checks.items() if not ok]})
    (suite_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return suite_dir, summary


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--missions", type=Path, required=True)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)
    try:
        suite_dir, summary = archive_suite(args.missions, args.config, args.output)
    except (FileNotFoundError, ValueError) as exc:
        parser.error(str(exc))
    failed = [run for run in summary if run["failed"]]
    print(f"{len(summary) - len(failed)}/{len(summary)} runs passed. Evidence: {suite_dir}")
    for run in failed:
        print(f"{run['mission_id']}/{run['variant']}: {', '.join(run['failed'])}")
    raise SystemExit(bool(failed))


if __name__ == "__main__":
    main()
