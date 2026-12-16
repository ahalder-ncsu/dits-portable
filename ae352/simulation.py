"""Coupled aircraft step and fixed-tick headless mission runner."""

from time import perf_counter

import numpy as np
from .aircraft import (
    CP_HOVER,
    CT_HOVER,
    PROP_STATE0,
    STATE0,
)
from .aircraft_inputs import (
    DT,
    N_ROTORS,
    OMEGA_LOW,
)
from .battery import (
    battery_model,
)
from .dynamics import (
    euler_to_rotmat,
    ground_model,
    prop_parser,
    state_parser,
    step_6dof_rk4,
)
from .interfaces import ControllerBackend, ControllerInput, PythonReferenceController
from .recording import FlightRecorder, PlantStep
from .mission import (
    student_mission_commands,
)
from .motor_esc import (
    motor_esc_model,
)
from .rotor import (
    bemt_coefficients,
    propeller_coefficients,
    propeller_loads,
)


def quadcopter_model_block(state, prop_state, throttles, armed, *, dt=DT, model=None, env=None, t=0.0):
    result = step_plant(state, prop_state, throttles, armed, dt=dt, model=model, env=env, t=t)
    return result.state, result.propulsion, result.rpm, result.throttle, result.current_a


def step_plant(state, prop_state, throttles, armed, *, dt=DT, model=None, env=None, t=0.0):
    n_rot = N_ROTORS if model is None else model.N_ROTORS
    omega_low = OMEGA_LOW if model is None else model.OMEGA_LOW
    ct_h = CT_HOVER if model is None else model.CT_HOVER
    cp_h = CP_HOVER if model is None else model.CP_HOVER
    xyz, euler, vel, pqr = state_parser(state)
    omega_m, dod, v_batt, empty = prop_parser(prop_state, n_rotors=n_rot)
    omega_m = np.maximum(0.0, omega_m)
    R321, _ = euler_to_rotmat(euler)
    vel_air = vel if env is None else (vel - env.wind_at(xyz, t))
    vel_body = R321.T @ vel_air
    armed_eff = bool(armed) and not (empty > 0.5)
    throttle_cmd = np.clip(np.asarray(throttles, dtype=float), 0.0, 1.0) if armed_eff else np.zeros(n_rot)
    if model is not None:
        # Output-stage ESC calibration: the signal sent to ESC i is throttle_i / scale_i (at most 1.0),
        # and that ESC responds with scale_i times the signal. Weaker ESCs therefore saturate at
        # equivalent throttle scale_i. A scale of 1.0 leaves the command unchanged.
        esc_scale = np.asarray(model.ESC_THROTTLE_SCALE, dtype=float)
        throttle_cmd = np.minimum(throttle_cmd / esc_scale, 1.0) * esc_scale
    ct = np.broadcast_to(ct_h, n_rot).astype(float).copy()
    cp = np.broadcast_to(cp_h, n_rot).astype(float).copy()
    active = (omega_m >= omega_low) & armed_eff
    if np.any(active):
        mu_sq, lambda_c = propeller_coefficients(vel_body, pqr, omega_m, model=model)
        ct_all, cp_all = bemt_coefficients(mu_sq, lambda_c, model=model)
        ct[active] = ct_all[active]
        cp[active] = cp_all[active]
    _, Q_now = propeller_loads(ct, cp, omega_m, model=model)
    omega_next, I_batt_motors, throttle_eff = motor_esc_model(throttle_cmd, v_batt, omega_m, Q_now, armed_eff, dt=dt, model=model)
    F_rotors, Q_rotors = propeller_loads(ct, cp, omega_next, model=model)
    I_batt_total = float(np.sum(I_batt_motors))
    dod_next, v_batt_next, empty_now = battery_model(dod, I_batt_total, dt=dt, model=model)
    empty_next = 1.0 if ((empty > 0.5) or empty_now) else 0.0
    next_prop_state = np.concatenate([omega_next, [dod_next, v_batt_next, empty_next]])
    next_state = step_6dof_rk4(state, F_rotors, Q_rotors, dt=dt, model=model, env=env, t=t)
    ground_z = 0.0 if env is None else env.ground_height(float(next_state[0]), float(next_state[1]))
    next_state = ground_model(next_state, bool(armed) and not (empty_next > 0.5), dt=dt, ground_z=ground_z, model=model)
    rpm = omega_next * 60.0 / (2.0 * np.pi)
    return PlantStep(next_state, next_prop_state, rpm, throttle_eff, I_batt_total, F_rotors, Q_rotors)


def controller_input(state, prop, cmd, armed_cmd, k, controller_voltage_bias_v=0.0, *, n_rotors=N_ROTORS):
    t = k * DT
    armed = bool(armed_cmd) and prop[n_rotors + 2] < 0.5
    position, attitude, velocity, body_rates = state_parser(state)
    return ControllerInput(
        seq_id=k,
        timestamp_s=t,
        position_ned=tuple(position),
        attitude_rad=tuple(attitude),
        velocity_ned=tuple(velocity),
        body_rates_rad_s=tuple(body_rates),
        mission_cmd=tuple(cmd),
        v_batt=float(prop[n_rotors + 1]) + controller_voltage_bias_v,
        armed=armed,
    )


def controller_tick(backend, state, prop, cmd, armed_cmd, k, recorder=None,
                    controller_voltage_bias_v=0.0, *, model=None, env=None):
    n_rot = N_ROTORS if model is None else model.N_ROTORS
    inp = controller_input(state, prop, cmd, armed_cmd, k, controller_voltage_bias_v, n_rotors=n_rot)
    start = perf_counter()
    output = backend.step(inp)
    round_trip_s = perf_counter() - start
    if output.seq_id != inp.seq_id:
        raise ValueError(f"controller reply sequence {output.seq_id} does not match tick {inp.seq_id}")
    result = step_plant(state, prop, output.throttles, inp.armed, model=model, env=env, t=inp.timestamp_s)
    if recorder is not None:
        recorder.record(inp, output, prop, result, round_trip_s, bool(armed_cmd))
    return result


def run_mission(settings, t_end, *, backend: ControllerBackend | None = None,
                mission=student_mission_commands, initial_state=None,
                initial_propulsion=None, controller_trace=False,
                controller_voltage_bias_v=0.0, model=None, env=None):
    """Run a mission and record every tick. The legacy trace option is now redundant."""
    if backend is None:
        backend = PythonReferenceController(settings, model=model)
    backend.reset()
    s0 = STATE0 if (initial_state is None and model is None) else (model.STATE0 if initial_state is None else initial_state)
    p0 = PROP_STATE0 if (initial_propulsion is None and model is None) else (model.PROP_STATE0 if initial_propulsion is None else initial_propulsion)
    state = np.array(s0, dtype=float, copy=True)
    prop = np.array(p0, dtype=float, copy=True)
    n = int(round(t_end / DT))
    recorder = FlightRecorder()
    for k in range(n):
        t = k * DT
        cmd, armed_cmd = mission(t)
        result = controller_tick(backend, state, prop, cmd, armed_cmd, k,
                                 recorder, controller_voltage_bias_v, model=model, env=env)
        state, prop = result.state, result.propulsion
    return recorder.arrays()
