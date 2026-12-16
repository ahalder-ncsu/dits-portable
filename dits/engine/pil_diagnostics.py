"""Screen 4 PIL protocol/parity verifier, timing profiler, and delay proxy helper."""

from dataclasses import replace
from pathlib import Path
from time import monotonic, perf_counter
from typing import Any, Sequence
from zlib import crc32

import numpy as np

from ae352.configuration import ControllerSettings, load_configuration
from ae352.interfaces import ControllerInput, PythonReferenceController
from ae352.interfaces.udp_protocol import CHECKSUM, Message, Packet, STEP_INPUT
from ae352.mission_suite import initial_conditions, mission_cases, mission_commands
from ae352.simulation import controller_input, step_plant
from ae352.vehicle_spec import DEFAULT_MODEL
from .workbench_missions import (
    BENCH_TOLERANCES,
    WORKBENCH_MISSIONS,
    apply_workbench_tick_effects,
    run_workbench_case,
    workbench_initial_propulsion,
    workbench_mission_commands,
)


def default_telem2_device(ports: Sequence[dict[str, Any]] | None = None) -> str:
    """Return the auto-detected TELEM2 UART/FTDI device, or an empty string when none is found."""
    for p in ports or ():
        if p.get("role") == "telem2_uart" and p.get("device"):
            return str(p["device"])
    return ""


def summarize_pil_timing(
    rtt_samples_s: Sequence[float],
    compute_samples_us: Sequence[float] | None = None,
    deadline_misses: int = 0,
    *,
    packets_sent: int = 0,
    packet_timeouts: int = 0,
    packets_failed: int = 0,
    sim_hz: float = 100.0,
    rtf: float = 1.0,
    rss_mb: float = 0.0,
) -> dict[str, Any]:
    """Compute RTT p50/p95/p99, jitter, compute latency, packet loss, and lag diagnosis."""
    sent = max(int(packets_sent), len(rtt_samples_s))
    timeouts = int(packet_timeouts)
    failed = int(packets_failed)
    loss_pct = (100.0 * float(timeouts + failed) / float(sent)) if sent > 0 else 0.0

    if not rtt_samples_s:
        return {
            "count": 0,
            "rtt_p50_us": 0.0,
            "rtt_p95_us": 0.0,
            "rtt_p99_us": 0.0,
            "jitter_std_us": 0.0,
            "compute_p95_us": 0.0,
            "deadline_misses": int(deadline_misses),
            "packets_sent": sent,
            "packet_timeouts": timeouts,
            "packets_failed": failed,
            "packet_loss_pct": round(loss_pct, 2),
            "sim_hz": round(float(sim_hz), 1),
            "rtf": round(float(rtf), 2),
            "rss_mb": round(float(rss_mb), 1),
            "lag_status": "Idle",
            "recommended_ctrl_delay_s": 0.015,
            "within_100hz_budget": True,
        }
    rtt_us = np.asarray(rtt_samples_s, dtype=float) * 1e6
    p50 = float(np.percentile(rtt_us, 50))
    p95 = float(np.percentile(rtt_us, 95))
    p99 = float(np.percentile(rtt_us, 99))
    jitter = float(np.std(rtt_us))
    comp_p95 = float(np.percentile(np.asarray(compute_samples_us, dtype=float), 95)) if compute_samples_us else 0.0
    # Half RTT + 10ms ZOH control frame / ESC transport baseline as physical delay proxy.
    rec_delay = round(0.012 + (p95 * 1e-6), 4)
    within = p95 < 10000.0 and int(deadline_misses) == 0

    causes: list[str] = []
    if p95 >= 8000.0:
        causes.append(f"Serial RTT ({p95 / 1000.0:.1f} ms)")
    if timeouts > 0 or failed > 0:
        causes.append(f"Packet retries/loss ({timeouts + failed})")
    if comp_p95 >= 5000.0:
        causes.append(f"PX4 compute ({comp_p95 / 1000.0:.1f} ms)")
    if float(rss_mb) >= 768.0:
        causes.append(f"Memory ({rss_mb:.0f} MB)")
    if (int(deadline_misses) > 0 or float(rtf) < 0.92 or float(sim_hz) < 92.0) and not causes:
        causes.append(f"Host loop ({sim_hz:.0f} Hz / {rtf:.2f}x)")
    lag_status = "On-time (100 Hz)" if not causes else ("Slow: " + ", ".join(causes))

    return {
        "count": int(len(rtt_us)),
        "rtt_p50_us": p50,
        "rtt_p95_us": p95,
        "rtt_p99_us": p99,
        "jitter_std_us": jitter,
        "compute_p95_us": comp_p95,
        "deadline_misses": int(deadline_misses),
        "packets_sent": sent,
        "packet_timeouts": timeouts,
        "packets_failed": failed,
        "packet_loss_pct": round(loss_pct, 2),
        "sim_hz": round(float(sim_hz), 1),
        "rtf": round(float(rtf), 2),
        "rss_mb": round(float(rss_mb), 1),
        "lag_status": lag_status,
        "recommended_ctrl_delay_s": rec_delay,
        "within_100hz_budget": within,
    }


def load_replay_summary(report_path: Path) -> dict[str, Any]:
    import json

    if not report_path.is_file():
        return {}
    return json.loads(report_path.read_text())


def _run_pil_protocol_checks(pil_backend: Any) -> bool:
    """Execute key DigitalTwin check_sitl_protocol assertions over an active PIL/SITL backend."""
    transport = getattr(pil_backend, "transport", None)
    if transport is None:
        return True
    inp = ControllerInput(0, 0.0, (0, 0, -10), (0, 0, 0), (0, 0, 0), (0, 0, 0), (1, 0, -10, 0, 0, 0), 48.0, True)
    pil_backend.reset()
    status = Packet.decode(transport.exchange(Packet(Message.STATUS, 0, 1, 0).encode()))
    bad_cfg = Packet.decode(transport.exchange(Packet(Message.RESET, status.session, 2, 0, b"0" * 64).encode()))
    if (bad_cfg.kind, bad_cfg.payload) != (Message.ERROR, b"\x03"):
        raise ValueError("PIL protocol check failed: config mismatch error code expected 3")
    pil_backend.reset()
    fields = (*inp.position_ned, *inp.attitude_rad, *inp.velocity_ned, *inp.body_rates_rad_s, *inp.mission_cmd, inp.v_batt)
    packet = Packet(Message.STEP, pil_backend.session, 1, 0, STEP_INPUT.pack(*fields, 0.0, 1))
    gap_err = Packet.decode(transport.exchange(replace(packet, sequence=2).encode()))
    if (gap_err.kind, gap_err.payload) != (Message.ERROR, b"\x04"):
        raise ValueError("PIL protocol check failed: sequence error code expected 4")
    body = bytearray(packet.encode()[:-4])
    body[4] = 2
    ver_err = Packet.decode(transport.exchange(bytes(body + CHECKSUM.pack(crc32(body)))))
    if (ver_err.kind, ver_err.payload) != (Message.ERROR, b"\x01"):
        raise ValueError("PIL protocol check failed: version error code expected 1")
    disarmed = pil_backend.step(replace(inp, seq_id=0, timestamp_s=0.0, armed=False))
    if any(disarmed.throttles + disarmed.a_hat):
        raise ValueError("PIL protocol check failed: disarmed step produced nonzero outputs")
    pil_backend.reset()
    return True


def run_pil_protocol_and_parity_gate(
    pil_backend: Any,
    missions_path: Path,
    config_path: Path,
    *,
    settings: ControllerSettings | None = None,
    model: Any | None = None,
    autoland_v: float = 36.0,
    progress_cb: Any | None = None,
) -> dict[str, Any]:
    """Run protocol checks and workbench Pixhawk PIL vs Python parity/performance gate."""
    active_settings = load_configuration(config_path) if settings is None else settings
    active_model = DEFAULT_MODEL if model is None else model
    if progress_cb is not None:
        progress_cb(0, len(WORKBENCH_MISSIONS), "Protocol checks", "running")
    proto_ok = _run_pil_protocol_checks(pil_backend)
    if progress_cb is not None:
        progress_cb(0, len(WORKBENCH_MISSIONS), "Protocol checks", "passed" if proto_ok else "failed")
    py_ctrl = PythonReferenceController(active_settings, autoland_v=float(autoland_v), model=active_model)
    rows: list[dict[str, Any]] = []
    rtt_samples: list[float] = []
    comp_samples_us: list[float] = []
    all_ok = proto_ok

    class _TimingBackend:
        def reset(self) -> None:
            pil_backend.reset()

        def step(self, inp: Any) -> Any:
            t0 = perf_counter()
            out = pil_backend.step(inp)
            rtt_samples.append(perf_counter() - t0)
            comp_samples_us.append(out.exec_time_s * 1e6)
            return out

    timed = _TimingBackend()
    for index, defn in enumerate(WORKBENCH_MISSIONS):
        if progress_cb is not None:
            progress_cb(index + 1, len(WORKBENCH_MISSIONS), defn["id"], "running")
        res = run_workbench_case(defn, timed, active_model, ref_ctrl=py_ctrl, autoland_v=float(defn.get("autoland_v", autoland_v)))
        all_ok = all_ok and bool(res["passed"])
        rows.append(res)
        if progress_cb is not None:
            progress_cb(index + 1, len(WORKBENCH_MISSIONS), defn["id"], "passed" if res["passed"] else "failed")

    timing = summarize_pil_timing(
        rtt_samples,
        comp_samples_us,
        int(getattr(pil_backend, "deadline_misses", 0)),
        packets_sent=int(getattr(pil_backend, "packets_sent", len(rtt_samples))),
        packet_timeouts=int(getattr(pil_backend, "timeouts", 0)),
        packets_failed=int(getattr(pil_backend, "packets_failed", 0)),
    )
    return {
        "passed": bool(all_ok),
        "protocol_passed": bool(proto_ok),
        "cases_total": len(rows),
        "cases_passed": sum(1 for r in rows if r["passed"]),
        "tolerances": dict(BENCH_TOLERANCES),
        "rows": rows,
        "timing": timing,
    }


def generate_pil_mission_replay(
    case_key: str,
    pil_backend: Any,
    missions_path: Path,
    config_path: Path,
    *,
    settings: ControllerSettings | None = None,
    model: Any | None = None,
    autoland_v: float = 36.0,
) -> dict[str, Any]:
    """Execute a pinned or workbench mission with Pixhawk PIL (Solid) vs Python (Ghost)."""
    active_settings = load_configuration(config_path) if settings is None else settings
    active_model = DEFAULT_MODEL if model is None else model
    wb = next((m for m in WORKBENCH_MISSIONS if m["id"] == case_key), None)
    if wb is not None:
        defn = wb
        py_ctrl = PythonReferenceController(
            active_settings,
            autoland_v=float(defn.get("autoland_v", autoland_v)),
            model=active_model,
        )
        py_ctrl.reset()
        pil_backend.reset()
        cmds = workbench_mission_commands(defn, active_model)
        first_cmd, _ = cmds(0.0)
        s_py = active_model.STATE0.copy()
        s_py[:3] = first_cmd[:3]
        s_py[2] = -float(defn.get("initial_altitude_m", abs(first_cmd[2])))
        s_py[5] = first_cmd[5]
        s_pil = s_py.copy()
        p_py = workbench_initial_propulsion(defn, active_model)
        p_pil = p_py.copy()
        rng = np.random.default_rng(int(defn.get("noise_seed", 35211)))
        bias = 0.0
        label = f"{wb['id']} · {wb['name']}"
        plant_model = active_model
    else:
        py_ctrl = PythonReferenceController(active_settings)
        py_ctrl.reset()
        pil_backend.reset()
        found = next((x for x in mission_cases(missions_path) if f"{x[0]['id']}/{x[1]['id']}" == case_key), None)
        if found is None:
            found = next(iter(mission_cases(missions_path)))
        defn, var, z0 = found
        s_py, p_py, bias = initial_conditions(defn, var, z0)
        s_pil, p_pil = s_py.copy(), p_py.copy()
        rng = None
        cmds = mission_commands(defn)
        label = f"{defn['id']}/{var['id']} · {defn['name']}"
        plant_model = None

    frames: list[dict[str, Any]] = []
    max_pos_sep = 0.0
    max_vel_sep = 0.0
    max_thr_d = 0.0
    max_att_sep = 0.0
    max_rate_sep = 0.0
    rtt_samples: list[float] = []
    comp_samples_us: list[float] = []

    n_rot = plant_model.N_ROTORS if plant_model is not None else 8
    for tick in range(int(defn["ticks"])):
        cmd, armed_cmd = cmds(tick * 0.01)
        s_py_in, _ = apply_workbench_tick_effects(defn, tick, s_py, (), rng)
        s_pil_in = (s_pil + (s_py_in - s_py)) if s_py_in is not s_py else s_pil
        inp_py = controller_input(s_py_in, p_py, cmd, armed_cmd, tick, bias, n_rotors=n_rot)
        inp_pil = controller_input(s_pil_in, p_pil, cmd, armed_cmd, tick, bias, n_rotors=n_rot)
        out_py = py_ctrl.step(inp_py)
        t0 = perf_counter()
        out_pil = pil_backend.step(inp_pil)
        rtt_samples.append(perf_counter() - t0)
        comp_samples_us.append(out_pil.exec_time_s * 1e6)

        pos_sep = float(np.linalg.norm(s_pil[:3] - s_py[:3]))
        vel_sep = float(np.linalg.norm(s_pil[6:9] - s_py[6:9]))
        att_sep = float(np.max(np.abs(np.degrees(s_pil[3:6] - s_py[3:6]))))
        rate_sep = float(np.max(np.abs(np.degrees(s_pil[9:12] - s_py[9:12]))))
        thr_d = float(np.max(np.abs(np.subtract(out_py.throttles, out_pil.throttles))))
        max_pos_sep = max(max_pos_sep, pos_sep)
        max_vel_sep = max(max_vel_sep, vel_sep)
        max_att_sep = max(max_att_sep, att_sep)
        max_rate_sep = max(max_rate_sep, rate_sep)
        max_thr_d = max(max_thr_d, thr_d)

        _, thr_py = apply_workbench_tick_effects(defn, tick, s_py, out_py.throttles, None)
        _, thr_pil = apply_workbench_tick_effects(defn, tick, s_pil, out_pil.throttles, None)
        if plant_model is not None:
            pl_py = step_plant(s_py, p_py, thr_py, inp_py.armed, model=plant_model)
            pl_pil = step_plant(s_pil, p_pil, thr_pil, inp_pil.armed, model=plant_model)
        else:
            pl_py = step_plant(s_py, p_py, thr_py, inp_py.armed)
            pl_pil = step_plant(s_pil, p_pil, thr_pil, inp_pil.armed)
        s_py, p_py = pl_py.state, pl_py.propulsion
        s_pil, p_pil = pl_pil.state, pl_pil.propulsion

        if tick % 2 == 0:
            frames.append({
                "tick": tick,
                "t": round(tick * 0.01, 3),
                "armed": bool(inp_pil.armed),
                "solid_state": s_pil.tolist(),
                "ghost_state": s_py.tolist(),
                "solid_rpm": pl_pil.rpm.tolist(),
                "ghost_rpm": pl_py.rpm.tolist(),
                "solid_thr": list(out_pil.throttles),
                "ghost_thr": list(out_py.throttles),
                "cmd": list(cmd),
                "v_batt": float(p_pil[-2]),
                "i_batt": float(pl_pil.current_a),
                "dod": float(p_pil[-3]),
                "pos_sep": pos_sep,
                "vel_sep": vel_sep,
                "att_sep_deg": att_sep,
                "rate_sep_dps": rate_sep,
                "thr_delta": thr_d,
            })

    return {
        "case": case_key,
        "label": label,
        "ticks": int(defn["ticks"]),
        "max_pos_sep": max_pos_sep,
        "max_vel_sep": max_vel_sep,
        "max_att_sep_deg": max_att_sep,
        "max_rate_sep_dps": max_rate_sep,
        "max_thr_delta": max_thr_d,
        "passed": max_thr_d <= 1e-10 and max_pos_sep <= 1e-10,
        "frames": frames,
        "timing": summarize_pil_timing(
            rtt_samples,
            comp_samples_us,
            int(getattr(pil_backend, "deadline_misses", 0)),
            packets_sent=int(getattr(pil_backend, "packets_sent", len(rtt_samples))),
            packet_timeouts=int(getattr(pil_backend, "timeouts", 0)),
            packets_failed=int(getattr(pil_backend, "packets_failed", 0)),
        ),
    }
