"""Isolated 100 Hz real-time engine thread feeding non-blocking 30-60 Hz UI snapshots."""

from collections import deque
from dataclasses import asdict, replace
try:
    import resource
except ImportError:
    resource = None  # type: ignore[assignment]
import sys
import threading
import time
from typing import Any

import numpy as np

from ae352.configuration import ControllerSettings, load_configuration
from ae352.interfaces import ControllerBackend, PythonReferenceController
from ae352.mission_suite import initial_conditions, mission_cases, mission_commands
from ae352.pilot import Pilot
from ae352.simulation import controller_input, step_plant
from ae352.vehicle_spec import AircraftModel, DEFAULT_MODEL, EnvironmentConfig, VehicleSpec, build_aircraft_model
from ..hardware.safety_supervisor import SafetySupervisor
from .pil_diagnostics import summarize_pil_timing
from .tandem_session import TandemSession
from .workbench_missions import (
    WORKBENCH_MISSIONS,
    apply_model_tuning,
    apply_workbench_tick_effects,
    workbench_initial_propulsion,
    workbench_mission_cases,
    workbench_mission_commands,
)


class RealtimeEngine:
    """Runs deterministic 100 Hz control ticks in a background thread separated from UI rendering."""

    def __init__(self, settings: ControllerSettings, missions_path, safety: SafetySupervisor):
        self.base_settings = settings
        self.settings = settings
        self.missions_path = missions_path
        self.safety = safety
        self.model: AircraftModel = DEFAULT_MODEL
        self.ctrl_model: AircraftModel = DEFAULT_MODEL
        self.env = EnvironmentConfig()
        self.cases = {f"{d['id']}/{v['id']}": (d, v, z) for d, v, z in mission_cases(missions_path)}
        self.workbench_cases = workbench_mission_cases()
        self.case_key = "M1"
        self.step_mode = 2  # Active step screen (1, 11=1B, 20=2A, 2=2B, 3..7)
        self.input_mode = "KEYBOARD"  # KEYBOARD | JOYSTICK | MISSION
        self.tuning = {
            "alphas": [0.5, 0.5, 0.5, 0.5],
            "xy_max": 3.0,
            "climb_max": settings.PILOT_CLIMB_SPEED,
            "yaw_max_deg": float(np.degrees(settings.YAW_RATE_MAX)),
            "tilt_max_deg": 25.0,
            "autoland_v": 36.0,
        }
        self._lock = threading.Lock()
        self._stop_evt = threading.Event()
        self._thread: threading.Thread | None = None
        self.paused = False
        self.armed = False
        self.armed_ticks = 0
        self.axes = (0.0, 0.0, 0.0, 0.0)
        self.last_axes_time = time.monotonic()
        self.tick = 0
        self.phys_hz = 100.0
        self.rtf = 1.0
        self._last_hz_wall = time.monotonic()
        self._ticks_since_hz = 0
        self.last_i_batt = 0.0
        self.history: deque[dict[str, float]] = deque(maxlen=400)
        self.rtt_samples: deque[float] = deque(maxlen=1000)
        self.compute_samples_us: deque[float] = deque(maxlen=1000)
        self.px4_uorb_history: deque[dict[str, Any]] = deque(maxlen=2400)
        self._px4_uorb_wall_times: deque[float] = deque(maxlen=25)
        self._px4_uorb_t0_us: int | None = None
        self._px4_uorb_target_hz: float = 10.0
        self._px4_uorb_throttle_reason: str = "normal"
        self.live_uorb_enabled: bool = False
        self._uorb_req_ok: int = 0
        self._uorb_req_fail: int = 0
        self._last_idle_uorb_poll: float = 0.0
        self._last_uorb_rss_check: float = 0.0
        self._cached_rss_mb: float = 0.0
        self.deadline_misses = 0
        self.fault: str | None = None

        self.primary_backend: Any = PythonReferenceController(settings, model=self.ctrl_model)
        self.ghost_backend = PythonReferenceController(settings, model=self.ctrl_model)
        self.pilot = Pilot(settings, model=self.ctrl_model)
        self.tandem_session: TandemSession | None = None
        self.sitl_replay_frames: list[dict[str, Any]] = []
        self.sitl_replay_idx: int = 0
        self.sitl_replay_label: str = ""
        self._rc_sync: bool = True
        self._prev_rc_arm: bool | None = None
        self.rc_status: dict[str, Any] = {"valid": False, "arm_switch_mapped": False, "arm_switch_on": False}
        self.safety.register_estop_callback(self.emergency_stop)
        self._init_sim_state()

    def _init_sim_state(self, *, preserve_uorb: bool = False) -> None:
        self.primary_backend.reset()
        self.ghost_backend.reset()
        self.solid_state = self.model.STATE0.copy()
        self.ghost_state = self.model.STATE0.copy()
        self.mission_defn: dict[str, Any] | None = None
        self._wb_rng: np.random.Generator | None = None
        if self.input_mode == "MISSION":
            if self.case_key in self.workbench_cases:
                defn = self.workbench_cases[self.case_key]
                self.mission_defn = defn
                self._wb_rng = np.random.default_rng(int(defn.get("noise_seed", 35211)))
                self.mission_fn = workbench_mission_commands(defn, self.ctrl_model)
                first_cmd, _ = self.mission_fn(0.0)
                self.solid_state[:3] = first_cmd[:3]
                self.solid_state[2] = -float(defn.get("initial_altitude_m", abs(first_cmd[2])))
                self.solid_state[5] = first_cmd[5]
                self.ghost_state = self.solid_state.copy()
                self.solid_prop = workbench_initial_propulsion(defn, self.ctrl_model)
                self.ghost_prop = self.solid_prop.copy()
                self.mission_bias = 0.0
                self.mission_ticks = int(defn["ticks"])
            elif self.model.N_ROTORS == 8 and self.case_key in self.cases:
                defn, var, z0 = self.cases[self.case_key]
                s0, p0, bias0 = initial_conditions(defn, var, z0)
                self.solid_state, self.ghost_state = s0.copy(), s0.copy()
                self.solid_prop, self.ghost_prop = p0.copy(), p0.copy()
                self.mission_bias = float(bias0)
                self.mission_fn = mission_commands(defn)
                self.mission_ticks = int(defn["ticks"])
            else:
                self.solid_prop = self.model.PROP_STATE0.copy()
                self.ghost_prop = self.solid_prop.copy()
                self.mission_bias = 0.0
                self.mission_fn = None
                self.mission_ticks = None
        else:
            self.solid_state[2] = self.ghost_state[2] = 0.0 if (self.step_mode == 4 and self.input_mode == "RC") else -2.5
            self.solid_prop = self.model.PROP_STATE0.copy()
            self.ghost_prop = self.solid_prop.copy()
            self.mission_bias = 0.0
            self.mission_fn = None
            self.mission_ticks = None
        self._rc_sync = True
        self._prev_rc_arm = None
        self.rc_status = {"valid": False, "arm_switch_mapped": False, "arm_switch_on": False}
        self.solid_rpm = np.zeros(self.model.N_ROTORS)
        self.ghost_rpm = np.zeros(self.model.N_ROTORS)
        self.solid_thr = np.zeros(self.model.N_ROTORS)
        self.ghost_thr = np.zeros(self.model.N_ROTORS)
        self.last_cmd = [float(self.solid_state[0]), float(self.solid_state[1]), float(self.solid_state[2]), 0.0, 0.0, float(self.solid_state[5])]
        self.pilot.sync(self.solid_state)
        self.tick = 0
        self.armed_ticks = 0
        self.armed = (self.step_mode in (2, 3)) or (self.step_mode == 4 and self.input_mode != "RC")
        self.paused = (self.step_mode == 4 and type(self.primary_backend) is PythonReferenceController and not self.sitl_replay_frames)
        self.sitl_replay_idx = 0
        self.last_i_batt = 0.0
        self.fault = None
        self.peak_pos_sep = 0.0
        self.peak_vel_sep = 0.0
        self.peak_thr_delta = 0.0
        self.history.clear()
        if not preserve_uorb:
            self.px4_uorb_history.clear()
            self._px4_uorb_wall_times.clear()
            self._px4_uorb_t0_us = None
            self._px4_uorb_target_hz = 10.0
            self._px4_uorb_throttle_reason = "normal"
            self._uorb_req_ok = 0
            self._uorb_req_fail = 0

    def apply_vehicle_and_settings(self, spec: VehicleSpec, settings: ControllerSettings, env: EnvironmentConfig) -> None:
        with self._lock:
            self.model = build_aircraft_model(spec)
            self.ctrl_model = self.model
            self.env = env
            self.base_settings = settings
            self.settings = settings
            self.primary_backend = PythonReferenceController(settings, model=self.ctrl_model)
            self.ghost_backend = PythonReferenceController(settings, model=self.ctrl_model)
            self.pilot = Pilot(settings, model=self.ctrl_model)
            self.tandem_session = None
            self._init_sim_state()

    def apply_runtime_tuning(self, *, alphas=None, xy_max=None, climb_max=None, yaw_max_deg=None, tilt_max_deg=None, autoland_v=None) -> dict[str, Any]:
        with self._lock:
            if alphas is not None:
                self.tuning["alphas"] = list(alphas)
            if xy_max is not None:
                self.tuning["xy_max"] = float(xy_max)
            if climb_max is not None:
                self.tuning["climb_max"] = float(climb_max)
            if yaw_max_deg is not None:
                self.tuning["yaw_max_deg"] = float(yaw_max_deg)
            if tilt_max_deg is not None:
                self.tuning["tilt_max_deg"] = float(tilt_max_deg)
            if autoland_v is not None:
                self.tuning["autoland_v"] = float(autoland_v)

            tuned, xy, tilt_rad, summary = apply_model_tuning(
                self.base_settings,
                self.model,
                alphas=self.tuning["alphas"],
                xy_max=self.tuning["xy_max"],
                climb_max=self.tuning["climb_max"],
                yaw_max_deg=self.tuning["yaw_max_deg"],
                tilt_max_deg=self.tuning["tilt_max_deg"],
                autoland_v=self.tuning["autoland_v"],
            )
            self.ctrl_model = replace(self.model, TILT_MAX=tilt_rad) if abs(tilt_rad - self.model.TILT_MAX) > 1e-6 else self.model
            self.settings = tuned
            self.pilot.apply_tuning(tuned, xy)
            for b in (self.primary_backend, self.ghost_backend):
                if hasattr(b, "model"):
                    b.model = self.ctrl_model
                setter = getattr(b, "set_tuning", None)
                if callable(setter):
                    setter(tuned, tilt_max=tilt_rad, autoland_v=self.tuning["autoland_v"])
            return summary

    def toggle_arm(self) -> bool:
        """Mirror DigitalTwin PilotSession.toggle_arm: prime coasted rotors above ESC cutoff & reset backend."""
        with self._lock:
            n_rot = self.model.N_ROTORS
            batt_empty = bool(self.solid_prop[-1] >= 0.5)
            self.armed = bool((not self.armed) and (not batt_empty))
            for backend in (self.primary_backend, self.ghost_backend):
                reset_at_tick = getattr(backend, "reset_at_tick", None)
                if callable(reset_at_tick):
                    reset_at_tick(self.tick)
                else:
                    backend.reset()
            if self.armed:
                # Prime stopped/coasted motors above 250 rad/s self-start floor (prevents 0 RPM cutoff deadlock)
                spindle = np.maximum(self.solid_prop[:n_rot], 250.0)
                if not np.array_equal(spindle, self.solid_prop[:n_rot]):
                    self.solid_prop[:n_rot] = spindle
                    self.solid_rpm = spindle * (60.0 / (2.0 * np.pi))
                self.pilot.sync(self.solid_state)
                if self.solid_state[2] >= -0.02:
                    self.pilot.target[2] = 0.0
            return self.armed

    def enter_step2(self, mode: str | None = None, mission: str | None = None) -> None:
        """Enter Stage 2B cleanly with active keyboard/joystick/mission sync and primed rotors."""
        with self._lock:
            prev_step = self.step_mode
            self.step_mode = 2
            if mode in ("KEYBOARD", "JOYSTICK", "MISSION"):
                self.input_mode = str(mode)
            if mission in self.workbench_cases or mission in self.cases:
                self.case_key = str(mission)
            n_rot = self.model.N_ROTORS
            need_init = (
                (prev_step != 2)
                or bool(self.fault)
                or bool(self.paused)
                or (not self.armed)
                or bool(self.solid_prop[-1] >= 0.5)
            )
            if need_init:
                self._init_sim_state()
            else:
                self.fault = None
                self.paused = False
                self.armed = True
                self.solid_prop[:n_rot] = np.maximum(self.solid_prop[:n_rot], 250.0)
                self.pilot.sync(self.solid_state)

    def attach_tandem(self, session: TandemSession) -> None:
        with self._lock:
            self.tandem_session = session
            self.step_mode = 7

    def emergency_stop(self) -> None:
        """Immediate non-blocking E-Stop called from UI hotkey, button, or watchdog."""
        with self._lock:
            self.armed = False
            self.paused = True
            self.axes = (0.0, 0.0, 0.0, 0.0)

    def set_axes(self, axes: tuple[float, float, float, float]) -> None:
        with self._lock:
            self.axes = tuple(float(a) for a in axes)
            self.last_axes_time = time.monotonic()

    def attach_sitl_replay(self, frames: list[dict[str, Any]], label: str, *, step_mode: int = 3) -> None:
        with self._lock:
            self.sitl_replay_frames = list(frames)
            self.sitl_replay_label = label
            self.sitl_replay_idx = 0
            self.tick = 0
            self.armed_ticks = 0
            self.step_mode = int(step_mode)
            self.paused = False
            self.peak_pos_sep = 0.0
            self.peak_vel_sep = 0.0
            self.peak_thr_delta = 0.0
            self.history.clear()
            if self.sitl_replay_frames:
                self._apply_sitl_frame(self.sitl_replay_frames[0])

    def _apply_sitl_frame(self, fr: dict[str, Any]) -> None:
        self.solid_state = np.asarray(fr["solid_state"], dtype=float)
        self.ghost_state = np.asarray(fr["ghost_state"], dtype=float)
        self.solid_rpm = np.asarray(fr["solid_rpm"], dtype=float)
        self.ghost_rpm = np.asarray(fr["ghost_rpm"], dtype=float)
        self.solid_thr = np.asarray(fr["solid_thr"], dtype=float)
        self.ghost_thr = np.asarray(fr["ghost_thr"], dtype=float)
        self.last_cmd = list(fr["cmd"])
        self.armed = bool(fr["armed"])
        self.last_i_batt = float(fr["i_batt"])
        self.solid_prop[-2] = float(fr["v_batt"])
        self.solid_prop[-3] = float(fr["dod"])
        self.tick = int(fr["tick"])
        self.peak_pos_sep = max(self.peak_pos_sep, float(fr["pos_sep"]))
        self.peak_vel_sep = max(self.peak_vel_sep, float(fr["vel_sep"]))
        self.peak_thr_delta = max(self.peak_thr_delta, float(fr["thr_delta"]))

    def seek_replay(self, progress: float) -> None:
        """Scrub timeline cleanly forward or backward in Stage 3 SITL Replay or Stage 2B MISSION mode."""
        frac = max(0.0, min(1.0, float(progress)))
        with self._lock:
            if self.step_mode in (3, 4) and self.sitl_replay_frames:
                idx = min(len(self.sitl_replay_frames) - 1, max(0, int(round(frac * (len(self.sitl_replay_frames) - 1)))))
                self.sitl_replay_idx = idx
                self.peak_pos_sep = max((float(f["pos_sep"]) for f in self.sitl_replay_frames[: idx + 1]), default=0.0)
                self.peak_vel_sep = max((float(f["vel_sep"]) for f in self.sitl_replay_frames[: idx + 1]), default=0.0)
                self.peak_thr_delta = max((float(f["thr_delta"]) for f in self.sitl_replay_frames[: idx + 1]), default=0.0)
                self._apply_sitl_frame(self.sitl_replay_frames[idx])
                return
            if self.step_mode == 2 and self.input_mode == "MISSION" and self.mission_fn is not None and self.mission_ticks:
                target_tick = min(self.mission_ticks, max(0, int(round(frac * self.mission_ticks))))
                was_paused = self.paused
                self._init_sim_state()
                self.armed = True
                dt = self.ctrl_model.DT
                bias = float(self.mission_bias)
                for _ in range(target_tick):
                    cmd, m_arm = self.mission_fn(self.tick * dt)
                    eff_arm = bool(self.armed and m_arm)
                    s_in = self.solid_state
                    if self.mission_defn is not None:
                        s_in, _ = apply_workbench_tick_effects(self.mission_defn, self.tick, self.solid_state, (), self._wb_rng)
                    inp_p = controller_input(s_in, self.solid_prop, cmd, eff_arm, self.tick, bias, n_rotors=self.ctrl_model.N_ROTORS)
                    out_p = self.primary_backend.step(inp_p)
                    thr_app = out_p.throttles
                    if self.mission_defn is not None:
                        _, thr_app = apply_workbench_tick_effects(self.mission_defn, self.tick, self.solid_state, out_p.throttles, None)
                    pl_p = step_plant(self.solid_state, self.solid_prop, thr_app, inp_p.armed, dt=dt, model=self.ctrl_model, env=self.env, t=self.tick * dt)
                    self.solid_state, self.solid_prop, self.solid_rpm, self.solid_thr = pl_p.state, pl_p.propulsion, pl_p.rpm, np.asarray(thr_app)
                    self.last_cmd = list(cmd)
                    self.last_i_batt = float(pl_p.current_a)
                    self.ghost_state = np.zeros(12)
                    self.ghost_state[:3] = cmd[:3]
                    self.ghost_state[5] = cmd[5]
                    self.ghost_thr = self.solid_thr.copy()
                    self.ghost_rpm = self.solid_rpm.copy()
                    if inp_p.armed:
                        self.armed_ticks += 1
                    self.tick += 1
                self.paused = was_paused

    def step_once(self) -> dict[str, Any] | None:
        with self._lock:
            if self.fault:
                return None
            if self.step_mode in (1, 11, 20):
                # Inspection & offline plotting screens hold stationary preview centered cleanly.
                self.solid_rpm = np.zeros(self.model.N_ROTORS)
                self.ghost_rpm = np.zeros(self.model.N_ROTORS)
                return None
            if self.step_mode in (3, 4) and self.sitl_replay_frames:
                if self.sitl_replay_idx >= len(self.sitl_replay_frames):
                    self.paused = True
                    return None
                fr = self.sitl_replay_frames[self.sitl_replay_idx]
                if self.tick % 2 == 0:
                    self.solid_state = np.asarray(fr["solid_state"], dtype=float)
                    self.ghost_state = np.asarray(fr["ghost_state"], dtype=float)
                    self.solid_rpm = np.asarray(fr["solid_rpm"], dtype=float)
                    self.ghost_rpm = np.asarray(fr["ghost_rpm"], dtype=float)
                    self.solid_thr = np.asarray(fr["solid_thr"], dtype=float)
                    self.ghost_thr = np.asarray(fr["ghost_thr"], dtype=float)
                    self.last_cmd = list(fr["cmd"])
                    self.armed = bool(fr["armed"])
                    if self.armed:
                        self.armed_ticks += 2
                    self.last_i_batt = float(fr["i_batt"])
                    self.solid_prop[-2] = float(fr["v_batt"])
                    self.solid_prop[-3] = float(fr["dod"])
                    self.peak_pos_sep = max(self.peak_pos_sep, float(fr["pos_sep"]))
                    self.peak_vel_sep = max(self.peak_vel_sep, float(fr["vel_sep"]))
                    self.peak_thr_delta = max(self.peak_thr_delta, float(fr["thr_delta"]))
                    self.history.append({
                        "t": fr["t"],
                        "z": float(-self.solid_state[2]),
                        "vin": float(np.hypot(self.solid_state[6], self.solid_state[7])),
                        "vz": float(self.solid_state[8]),
                        "roll_deg": float(np.degrees(self.solid_state[3])),
                        "pitch_deg": float(np.degrees(self.solid_state[4])),
                        "v_batt": float(fr["v_batt"]),
                        "i_batt": float(fr["i_batt"]),
                        "pos_err": float(fr["pos_sep"]),
                        "thr_delta": float(fr["thr_delta"]),
                    })
                    self.sitl_replay_idx += 1
                self.tick += 1
                return fr
            if (time.monotonic() - self.last_axes_time) > 0.5 and self.input_mode in ("KEYBOARD", "JOYSTICK"):
                self.axes = (0.0, 0.0, 0.0, 0.0)

            if self.step_mode == 7 and self.tandem_session is not None:
                row = self.tandem_session.step(self.axes)
                self.solid_state = self.tandem_session.real_state
                self.ghost_state = self.tandem_session.ghost_state
                self.tick = self.tandem_session.tick
                self.history.append({
                    "t": row["t_sim_s"],
                    "z": float(self.solid_state[2]),
                    "pos_sep": row["pos_separation_m"],
                    "att_sep": row["att_separation_deg"],
                    "v_batt": row["real_v_batt"],
                })
                return row

            if self.mission_ticks is not None and self.tick >= self.mission_ticks:
                self.paused = True
                return None

            dt = self.ctrl_model.DT
            eff_arm = bool(self.armed and not self.safety.estop_latched)
            bias = float(self.mission_bias) if self.input_mode == "MISSION" else 0.0
            if self.input_mode == "RC" and callable(getattr(self.primary_backend, "step_rc", None)):
                v_batt = float(self.solid_prop[-2]) + bias
                t0 = time.perf_counter()
                out_p, rc_axes, cmd, self.rc_status = self.primary_backend.step_rc(
                    self.solid_state,
                    self.pilot.xy_speed,
                    self.pilot.climb_speed,
                    v_batt,
                    self.tick * dt,
                    self.tick,
                    eff_arm,
                    sync_target=self._rc_sync,
                )
                rtt = time.perf_counter() - t0
                self._rc_sync = False
                self.axes = tuple(float(x) for x in rc_axes)
                self.last_cmd = list(cmd)
                inp_p = controller_input(self.solid_state, self.solid_prop, cmd, eff_arm, self.tick, bias, n_rotors=self.ctrl_model.N_ROTORS)
                inp_g = controller_input(self.ghost_state, self.ghost_prop, cmd, eff_arm, self.tick, bias, n_rotors=self.ctrl_model.N_ROTORS)
                self.rtt_samples.append(rtt)
                self.compute_samples_us.append(out_p.exec_time_s * 1e6)
                if self.rc_status.get("arm_switch_mapped"):
                    arm_on = bool(self.rc_status.get("arm_switch_on"))
                    if self._prev_rc_arm is None:
                        self._prev_rc_arm = arm_on
                    elif arm_on != self._prev_rc_arm:
                        self._prev_rc_arm = arm_on
                        if arm_on != self.armed and (not arm_on or not self.safety.estop_latched):
                            self.armed = arm_on
                            if self.armed:
                                spindle = np.maximum(self.solid_prop[:self.model.N_ROTORS], 250.0)
                                self.solid_prop[:self.model.N_ROTORS] = spindle
                                self.pilot.sync(self.solid_state)
            else:
                if self.input_mode == "MISSION" and self.mission_fn is not None:
                    cmd, m_arm = self.mission_fn(self.tick * dt)
                    eff_arm = bool(eff_arm and m_arm)
                else:
                    if eff_arm:
                        cmd = self.pilot.command(self.solid_state, *self.axes)
                    else:
                        self.pilot.sync(self.solid_state)
                        cmd = [float(self.solid_state[0]), float(self.solid_state[1]), float(self.solid_state[2]), 0.0, 0.0, float(self.solid_state[5])]
                self.last_cmd = list(cmd)
                s_in = self.solid_state
                g_in = self.ghost_state
                if self.input_mode == "MISSION" and self.mission_defn is not None:
                    s_in, _ = apply_workbench_tick_effects(self.mission_defn, self.tick, self.solid_state, (), self._wb_rng)
                    if s_in is not self.solid_state:
                        g_in = self.ghost_state + (s_in - self.solid_state)
                inp_p = controller_input(s_in, self.solid_prop, cmd, eff_arm, self.tick, bias, n_rotors=self.ctrl_model.N_ROTORS)
                inp_g = controller_input(g_in, self.ghost_prop, cmd, eff_arm, self.tick, bias, n_rotors=self.ctrl_model.N_ROTORS)

                t0 = time.perf_counter()
                out_p = self.primary_backend.step(inp_p)
                rtt = time.perf_counter() - t0
                self.rtt_samples.append(rtt)
                self.compute_samples_us.append(out_p.exec_time_s * 1e6)

            thr_p = out_p.throttles
            if self.input_mode == "MISSION" and self.mission_defn is not None:
                _, thr_p = apply_workbench_tick_effects(self.mission_defn, self.tick, self.solid_state, out_p.throttles, None)
            pl_p = step_plant(self.solid_state, self.solid_prop, thr_p, inp_p.armed, dt=dt, model=self.ctrl_model, env=self.env, t=self.tick * dt)
            self.solid_state, self.solid_prop, self.solid_rpm, self.solid_thr = pl_p.state, pl_p.propulsion, pl_p.rpm, np.asarray(thr_p)
            self.last_i_batt = float(pl_p.current_a)
            if inp_p.armed:
                self.armed_ticks += 1

            # In Screen 2 (Python only), overlay Ghost onto Reference Setpoint so deviation from command is visible!
            if self.step_mode == 2 and type(self.primary_backend) is PythonReferenceController:
                self.ghost_state = np.zeros(12)
                self.ghost_state[:3] = cmd[:3]
                self.ghost_state[5] = cmd[5]
                self.ghost_thr = self.solid_thr.copy()
                self.ghost_rpm = self.solid_rpm.copy()
            else:
                out_g = self.ghost_backend.step(inp_g)
                thr_g = out_g.throttles
                if self.input_mode == "MISSION" and self.mission_defn is not None:
                    _, thr_g = apply_workbench_tick_effects(self.mission_defn, self.tick, self.ghost_state, out_g.throttles, None)
                pl_g = step_plant(self.ghost_state, self.ghost_prop, thr_g, inp_g.armed, dt=dt, model=self.ctrl_model, env=self.env, t=self.tick * dt)
                self.ghost_state, self.ghost_prop, self.ghost_rpm, self.ghost_thr = pl_g.state, pl_g.propulsion, pl_g.rpm, np.asarray(thr_g)

            pos_sep = float(np.linalg.norm(self.solid_state[:3] - self.ghost_state[:3]))
            vel_sep = float(np.linalg.norm(self.solid_state[6:9] - self.ghost_state[6:9]))
            thr_d = float(np.max(np.abs(self.solid_thr - self.ghost_thr)))
            self.peak_pos_sep = max(self.peak_pos_sep, pos_sep)
            self.peak_vel_sep = max(self.peak_vel_sep, vel_sep)
            self.peak_thr_delta = max(self.peak_thr_delta, thr_d)
            if self.live_uorb_enabled and callable(getattr(self.primary_backend, "read_px4_uorb", None)):
                stride, target_hz, reason = self._uorb_poll_policy(rtt)
                self._px4_uorb_target_hz = target_hz
                self._px4_uorb_throttle_reason = reason
                if (self.tick % stride == 0) and (self.tick == 0 or rtt < 0.0085):
                    snap = self.primary_backend.read_px4_uorb()
                    if snap is not None:
                        self._uorb_req_ok += 1
                        self._record_px4_uorb(snap)
                    else:
                        self._uorb_req_fail += 1
            self.tick += 1
            self._ticks_since_hz += 1
            now_hz = time.monotonic()
            if (now_hz - self._last_hz_wall) >= 0.25:
                dt_wall = max(now_hz - self._last_hz_wall, 1e-6)
                self.phys_hz = float(self._ticks_since_hz / dt_wall)
                self.rtf = float((self._ticks_since_hz * dt) / dt_wall)
                self._ticks_since_hz = 0
                self._last_hz_wall = now_hz
            self.history.append({
                "t": self.tick * dt,
                "z": float(-self.solid_state[2]),
                "vin": float(np.hypot(self.solid_state[6], self.solid_state[7])),
                "vz": float(self.solid_state[8]),
                "roll_deg": float(np.degrees(self.solid_state[3])),
                "pitch_deg": float(np.degrees(self.solid_state[4])),
                "v_batt": float(self.solid_prop[-2]),
                "i_batt": float(pl_p.current_a),
                "pos_err": pos_sep,
                "thr_delta": thr_d,
                "rtt_us": rtt * 1e6,
            })
            return None

    def _process_rss_mb(self) -> float:
        now = time.monotonic()
        if (now - self._last_uorb_rss_check) >= 0.5 or self._cached_rss_mb <= 0.0:
            self._last_uorb_rss_check = now
            if resource is not None:
                raw = float(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
                # macOS reports ru_maxrss in bytes; Linux reports KiB.
                self._cached_rss_mb = raw / (1024.0 * 1024.0) if sys.platform == "darwin" else raw / 1024.0
            else:
                self._cached_rss_mb = 0.0
        return round(self._cached_rss_mb, 1)

    def _uorb_poll_policy(self, rtt_s: float = 0.0) -> tuple[int, float, str]:
        """Choose low-priority Stage 4B logging cadence based on memory and 100 Hz loop headroom."""
        rss_mb = self._process_rss_mb()
        maxlen = max(1, int(self.px4_uorb_history.maxlen or 2400))
        fill = len(self.px4_uorb_history) / float(maxlen)
        if rss_mb >= 768.0 or fill >= 0.90:
            return 100, 1.0, "memory"
        if rss_mb >= 512.0 or fill >= 0.70:
            return 50, 2.0, "memory"
        if self.phys_hz < 85.0 or self.rtf < 0.85 or rtt_s > 0.0075:
            return 50, 2.0, "load/timing"
        if self.phys_hz < 95.0 or self.rtf < 0.95 or rtt_s > 0.0055:
            return 25, 4.0, "load/timing"
        return 10, 10.0, "normal"

    def _uorb_log_metrics_locked(self) -> dict[str, Any]:
        times = list(self._px4_uorb_wall_times)
        now = time.monotonic()
        rate_hz = 0.0
        if len(times) >= 2 and (now - times[-1]) <= 2.5:
            span = max(times[-1] - times[0], 1e-3)
            rate_hz = round((len(times) - 1) / span, 1)
        elif len(times) == 1 and (now - times[0]) <= 2.5:
            rate_hz = round(float(self._px4_uorb_target_hz), 1)
        total_uorb = self._uorb_req_ok + self._uorb_req_fail
        loss_pct = (100.0 * self._uorb_req_fail / total_uorb) if total_uorb > 0 else 0.0
        return {
            "live_enabled": bool(self.live_uorb_enabled),
            "rate_hz": rate_hz,
            "target_hz": float(self._px4_uorb_target_hz),
            "throttled": bool(self._px4_uorb_target_hz < 10.0),
            "throttle_reason": str(self._px4_uorb_throttle_reason),
            "packet_loss_pct": round(loss_pct, 2),
            "rss_mb": self._process_rss_mb(),
            "samples": len(self.px4_uorb_history),
        }

    def _record_px4_uorb(self, snap: dict[str, Any] | None) -> None:
        if not snap or not snap.get("ctrl_log_valid"):
            return
        ts_us = int(snap["timestamp_us"])
        if self._px4_uorb_t0_us is None or ts_us < self._px4_uorb_t0_us:
            self._px4_uorb_t0_us = ts_us
        if self.px4_uorb_history and self.px4_uorb_history[-1]["timestamp_us"] == ts_us:
            return
        if (
            self.px4_uorb_history.maxlen
            and len(self.px4_uorb_history) >= int(self.px4_uorb_history.maxlen * 0.90)
            and self._process_rss_mb() >= 768.0
        ):
            # Decimate older history 2x under high memory pressure rather than blocking control ticks.
            kept = list(self.px4_uorb_history)[::2]
            self.px4_uorb_history.clear()
            self.px4_uorb_history.extend(kept)
        self._px4_uorb_wall_times.append(time.monotonic())
        self.px4_uorb_history.append({
            "timestamp_us": ts_us,
            "t": round((ts_us - self._px4_uorb_t0_us) * 1e-6, 4),
            "seq_id": int(snap["seq_id"]),
            "dits_armed": bool(snap["dits_armed"]),
            "px4_armed": bool(snap["px4_armed"]),
            "motors_active": bool(snap["motors_active"]),
            "bms_connected": bool(snap["bms_connected"]),
            "pos_ned": list(snap["pos_ned"]),
            "vel_ned": list(snap["vel_ned"]),
            "att_rad": list(snap["att_rad"]),
            "rates_rad_s": list(snap["rates_rad_s"]),
            "cmd": list(snap["cmd"]),
            "throttles": list(snap["throttles"]),
            "actuator_motors": list(snap["actuator_motors"]),
            "v_batt": snap.get("v_batt"),
            "i_batt": snap.get("i_batt"),
        })

    def px4_uorb_traces(self) -> dict[str, Any] | None:
        with self._lock:
            rows = list(self.px4_uorb_history)
            n_rot = min(8, int(self.model.N_ROTORS))
            log_metrics = self._uorb_log_metrics_locked()
        if not rows:
            return None
        rad2deg = 180.0 / np.pi
        t = [float(r["t"]) for r in rows]
        has_i = any(r.get("i_batt") is not None and np.isfinite(r["i_batt"]) for r in rows)
        throttles = []
        for i in range(n_rot):
            series = []
            for r in rows:
                act_val = r["actuator_motors"][i] if i < len(r["actuator_motors"]) else None
                if r["motors_active"] and act_val is not None and np.isfinite(act_val):
                    series.append(float(act_val))
                else:
                    series.append(float(r["throttles"][i]) if i < len(r["throttles"]) else 0.0)
            throttles.append(series)
        last = rows[-1]
        return {
            "source": "px4_uorb",
            "t": t,
            "pos": {
                "x": [float(r["pos_ned"][0]) for r in rows],
                "rx": [float(r["cmd"][0]) for r in rows],
                "y": [float(r["pos_ned"][1]) for r in rows],
                "ry": [float(r["cmd"][1]) for r in rows],
                "z": [float(-r["pos_ned"][2]) for r in rows],
                "rz": [float(-r["cmd"][2]) for r in rows],
            },
            "vel": {
                "vx": [float(r["vel_ned"][0]) for r in rows],
                "rvx": [float(r["cmd"][3]) for r in rows],
                "vy": [float(r["vel_ned"][1]) for r in rows],
                "rvy": [float(r["cmd"][4]) for r in rows],
                "vz": [float(r["vel_ned"][2]) for r in rows],
            },
            "att": {
                "r": [float(r["att_rad"][0] * rad2deg) for r in rows],
                "p": [float(r["att_rad"][1] * rad2deg) for r in rows],
                "y": [float(r["att_rad"][2] * rad2deg) for r in rows],
                "cy": [float(r["cmd"][5] * rad2deg) for r in rows],
            },
            "rates": {
                "p": [float(r["rates_rad_s"][0] * rad2deg) for r in rows],
                "q": [float(r["rates_rad_s"][1] * rad2deg) for r in rows],
                "r": [float(r["rates_rad_s"][2] * rad2deg) for r in rows],
            },
            "throttles": {"rotors": throttles},
            "power": {
                "v_batt": [float(r["v_batt"]) if (r.get("v_batt") is not None and np.isfinite(r["v_batt"])) else None for r in rows],
                "i_batt": [float(r["i_batt"]) if (r.get("i_batt") is not None and np.isfinite(r["i_batt"])) else None for r in rows] if has_i else None,
            },
            "meta": {
                "count": len(rows),
                "seq_id": int(last["seq_id"]),
                "dits_armed": bool(last["dits_armed"]),
                "px4_armed": bool(last["px4_armed"]),
                "motors_active": bool(last["motors_active"]),
                "bms_connected": bool(last["bms_connected"]),
                **log_metrics,
            },
        }

    def _tandem_status(self) -> dict[str, Any] | None:
        session = self.tandem_session
        if self.step_mode != 7 or session is None or not session.logs:
            return None
        row = session.logs[-1]
        stamp = float(session.bridge.latest.stamp_rx_s)
        return {
            "pos_sep_m": float(row["pos_separation_m"]),
            "att_sep_deg": float(row["att_separation_deg"]),
            "real_v": float(row["real_v_batt"]),
            "ghost_v": float(row["ghost_v_batt"]),
            "age_s": (time.monotonic() - stamp) if stamp > 0.0 else None,
        }

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            timing = summarize_pil_timing(
                self.rtt_samples,
                self.compute_samples_us,
                self.deadline_misses,
                packets_sent=int(getattr(self.primary_backend, "packets_sent", len(self.rtt_samples))),
                packet_timeouts=int(getattr(self.primary_backend, "timeouts", 0)),
                packets_failed=int(getattr(self.primary_backend, "packets_failed", 0)),
                sim_hz=self.phys_hz,
                rtf=self.rtf,
                rss_mb=self._process_rss_mb(),
            )
            return {
                "step": self.step_mode,
                "tick": self.tick,
                "time_s": round(self.tick * self.model.DT, 3),
                "armed_time_s": round(self.armed_ticks * self.model.DT, 3),
                "phys_hz": round(self.phys_hz, 1),
                "rtf": round(self.rtf, 2),
                "paused": self.paused,
                "armed": self.armed,
                "autoland_active": bool(getattr(self.primary_backend, "_autoland_active", False)),
                "input_mode": self.input_mode,
                "rc_status": dict(self.rc_status),
                "mission": self.case_key,
                "sitl_replay_label": self.sitl_replay_label,
                "replay": (
                    {
                        "active": True,
                        "tick": int(self.sitl_replay_frames[min(self.sitl_replay_idx, len(self.sitl_replay_frames) - 1)]["tick"]),
                        "total": int(self.sitl_replay_frames[-1]["tick"]),
                        "progress": float(self.sitl_replay_idx / max(len(self.sitl_replay_frames) - 1, 1)),
                    }
                    if (self.step_mode in (3, 4) and self.sitl_replay_frames)
                    else (
                        {
                            "active": True,
                            "tick": int(self.tick),
                            "total": int(self.mission_ticks),
                            "progress": float(min(1.0, self.tick / max(self.mission_ticks, 1))),
                        }
                        if (self.step_mode == 2 and self.input_mode == "MISSION" and self.mission_ticks)
                        else {"active": False, "tick": 0, "total": 0, "progress": 0.0}
                    )
                ),
                "n_rotors": self.model.N_ROTORS,
                "nb": int(self.model.NB),
                "rotor_c": float(self.model.ROTOR_R / self.model.ROTOR_AR),
                "max_arm": float(self.model.ARM_LENGTHS.max()),
                "rotor_pos_x": self.model.POS_X.tolist(),
                "rotor_pos_y": self.model.POS_Y.tolist(),
                "rotor_rot": [int(r) for r in self.model.ROT_DIR],
                "rotor_d": float(self.model.ROTOR_D),
                "rpm_hover": float(self.model.RPM_ARM),
                "rpm_max": float(self.model.RPM_MAX_STATIC),
                "throttle_hover": float(self.model.THROTTLE_ARM),
                "esc_cutoff": float(self.model.ESC_THROTTLE_CUTOFF),
                "mixer_min": float(self.model.MIXER_THROTTLE_MIN),
                "v_batt_min": float(self.model.V_PACK_MIN),
                "v_batt_max": float(self.model.V_PACK_MAX),
                "cmd": list(self.last_cmd),
                "cmd_axes": list(self.axes),
                "kp_pos": float(self.settings.KP_POS),
                "kd_pos": float(self.settings.KD_POS),
                "k_gains": {
                    "roll": list(self.settings.K_ROLL),
                    "pitch": list(self.settings.K_PITCH),
                    "yaw": list(self.settings.K_YAW),
                    "alt": list(self.settings.K_ALT),
                },
                "solid": {
                    "state": self.solid_state.tolist(),
                    "rpm": self.solid_rpm.tolist(),
                    "throttle": self.solid_thr.tolist(),
                    "v_batt": float(self.solid_prop[-2]),
                    "i_batt": float(self.last_i_batt),
                    "soc": float(max(0.0, min(100.0, (1.0 - float(self.solid_prop[-3])) * 100.0))),
                    "cutoff": bool(self.solid_prop[-1] >= 0.5),
                },
                "ghost": {
                    "state": self.ghost_state.tolist(),
                    "rpm": self.ghost_rpm.tolist(),
                    "throttle": self.ghost_thr.tolist(),
                    "v_batt": float(self.ghost_prop[-2]),
                    "cutoff": bool(self.ghost_prop[-1] >= 0.5),
                },
                "metrics": {
                    "peak_pos_sep_m": self.peak_pos_sep,
                    "peak_vel_sep_mps": self.peak_vel_sep,
                    "peak_thr_delta": self.peak_thr_delta,
                },
                "tuning": dict(self.tuning),
                "env": self.env.to_dict(),
                "safety": self.safety.status_dict(),
                "timing": timing,
                "uorb_log": self._uorb_log_metrics_locked(),
                "tandem": self._tandem_status(),
                "fault": self.fault,
            }

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_evt.clear()
        self._thread = threading.Thread(target=self._run_loop, name="dits-100hz-engine", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_evt.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    def _run_loop(self) -> None:
        dt = 0.01
        next_deadline = time.monotonic() + dt
        while not self._stop_evt.is_set():
            now = time.monotonic()
            if not self.paused:
                try:
                    self.step_once()
                except Exception as exc:
                    with self._lock:
                        self.fault = str(exc)
                        self.paused = True
            elif self.live_uorb_enabled and (now - self._last_idle_uorb_poll) >= (1.0 / max(1.0, min(5.0, self._px4_uorb_target_hz))):
                self._last_idle_uorb_poll = now
                with self._lock:
                    _, target_hz, reason = self._uorb_poll_policy(0.0)
                    self._px4_uorb_target_hz = target_hz
                    self._px4_uorb_throttle_reason = reason
                    if callable(getattr(self.primary_backend, "read_px4_uorb", None)) and getattr(self.primary_backend, "session", None) is not None:
                        snap = self.primary_backend.read_px4_uorb()
                        if snap is not None:
                            self._uorb_req_ok += 1
                            self._record_px4_uorb(snap)
                        else:
                            self._uorb_req_fail += 1
            next_deadline += dt
            remaining = next_deadline - time.monotonic()
            if remaining < -0.02:
                with self._lock:
                    self.deadline_misses += 1
                next_deadline = time.monotonic() + dt
            elif remaining > 0:
                time.sleep(remaining)
