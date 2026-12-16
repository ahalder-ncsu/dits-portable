"""Loopback WebSocket adapter and wall-clock scheduler for the live cockpit."""

import asyncio
from html import escape
from http import HTTPStatus
import json
import math
import re
from time import perf_counter
import webbrowser

from websockets.asyncio.server import serve
from websockets.exceptions import ConnectionClosed

from . import aircraft, aircraft_inputs as inputs
from ._pilot_page import CONTROLS, PAGE
from .diagnostics import preflight_convergence
from .pilot_session import PilotSession


def cockpit_params(settings):
    return {
        "num_rotors": inputs.N_ROTORS, "max_arm": float(inputs.ARM_LENGTHS.max()),
        "rotor_d": inputs.ROTOR_D, "c": inputs.ROTOR_R / inputs.ROTOR_AR, "Nb": inputs.NB,
        "rotor_rot": list(inputs.ROTOR_ROT), "rotor_pos_x": inputs.POS_X.tolist(),
        "rotor_pos_y": inputs.POS_Y.tolist(), "rpm_hover": float(aircraft.RPM_ARM),
        "throttle_hover": float(aircraft.THROTTLE_ARM), "rpm_max": float(inputs.RPM_TIP_LIMIT),
        "v_batt_max": inputs.V_PACK_MAX, "v_batt_min": inputs.V_PACK_MIN,
        "pilot_xy_speed": inputs.PILOT_XY_SPEED, "pilot_climb_speed": settings.PILOT_CLIMB_SPEED,
        "yaw_rate_max": settings.YAW_RATE_MAX, "esc_cutoff": inputs.ESC_THROTTLE_CUTOFF,
    }


def render_cockpit(settings, cases):
    params = cockpit_params(settings)
    convergence = preflight_convergence(settings)
    labels = {
        "params": json.dumps(params), "controls": CONTROLS, "num_rotors": inputs.N_ROTORS,
        "missions": "".join(
            f'<option value="{escape(key)}">{escape(key)} · {escape(case[0]["name"])}</option>'
            for key, case in cases.items()
        ),
        "v_min": f"{inputs.V_PACK_MIN:.1f}", "v_max": f"{inputs.V_PACK_MAX:.1f}",
        "v_nominal": f"{inputs.V_PACK_MAX:.2f}", "soc": f"{(1 - inputs.DOD_START) * 100:.1f}",
        "cutoff": f"{inputs.ESC_THROTTLE_CUTOFF * 100:.0f}",
        "guard": f"{inputs.MIXER_THROTTLE_MIN * 100:.0f}", "rpm_max": int(params["rpm_max"]),
        "kp": f"{settings.KP_POS:.2f}", "kd": f"{settings.KD_POS:.2f}",
        "climb": f"{settings.PILOT_CLIMB_SPEED:.2f}", "yaw_rate": f"{math.degrees(settings.YAW_RATE_MAX):.1f}",
        "position_error": f"{convergence['position']:.3g}", "attitude_error": f"{convergence['attitude']:.3g}",
    }
    for axis in ("roll", "pitch", "yaw", "alt"):
        k1, k2, lag = getattr(settings, f"K_{axis.upper()}")
        labels[f"{axis}_alpha"] = f"{getattr(inputs, f'ALPHA_{axis.upper()}'):.2f}"
        labels[f"{axis}_k1"] = f"{k1:.1f}" if axis in ("roll", "pitch") else f"{k1:.2f}"
        labels[f"{axis}_k2"] = f"{k2:.2f}"
        labels[f"{axis}_lag"] = f"{lag:.2f}"
    return re.sub(r"@@(\w+)@@", lambda match: str(labels[match[1]]), PAGE)


def apply_message(session, message, directory):
    if not isinstance(message, dict):
        raise ValueError("Expected a flight control object.")
    action = message.get("action")
    if "axes" in message:
        axes = message["axes"]
        if not isinstance(axes, list) or len(axes) != 4 or not all(
            type(value) in (int, float) and math.isfinite(value) for value in axes
        ):
            raise ValueError("Expected four finite pilot axes.")
        session.axes = tuple(axes)
    elif action == "mode":
        mode, case = message.get("mode"), message.get("mission")
        if mode not in ("KEYBOARD", "JOYSTICK", "MISSION") or not isinstance(case, str) or case not in session.cases:
            raise ValueError("Unknown flight mode or mission.")
        session.axes = (0.0,) * 4
        session.select_mode(mode, case)
    elif action == "arm":
        session.toggle_arm()
    elif action == "reset":
        session.reset()
    elif action == "record":
        session.start_recording()
        return "Recording"
    elif action == "stop":
        session.stop_recording()
        return "Recording stopped"
    elif action == "save":
        path = session.save_recording(directory)
        return f"Saved {path}"
    else:
        raise ValueError("Unknown flight action.")
    return None


async def fly_connection(connection, settings, make_backend, cases, initial_case, directory, provenance):
    session = PilotSession(settings, make_backend(settings), cases, initial_case, provenance=provenance)
    if initial_case:
        session.start_recording()
    clock = asyncio.get_running_loop()
    last_axes = clock.time()

    async def receive():
        nonlocal last_axes
        async for raw in connection:
            try:
                message = json.loads(raw)
                status = apply_message(session, message, directory)
                if "axes" in message:
                    last_axes = clock.time()
            except (ValueError, OSError) as exc:
                status = str(exc)
            if status:
                await connection.send(json.dumps({"message": status}))

    receiver = asyncio.create_task(receive())
    deadline = first_tick = last_sample = last_publish = clock.time()
    generation = session.generation
    measured_ticks = 0
    hz = 0.0
    try:
        while not receiver.done():
            now = clock.time()
            if session.generation != generation:
                deadline = first_tick = now
                generation = session.generation
            if now - last_axes > 0.5:
                session.axes = (0.0,) * 4
            # Keep each scheduled tick. Limit each burst so input and telemetry
            # still run when the process is temporarily behind wall time.
            for _ in range(4):
                if deadline > now or not session.step():
                    break
                measured_ticks += 1
                deadline += inputs.DT
            if session.finished:
                deadline = now + inputs.DT
            if now - last_sample >= 0.5:
                hz = measured_ticks / (now - last_sample)
                measured_ticks, last_sample = 0, now
            if now - last_publish >= 1 / 60:
                await connection.send(json.dumps({
                    "buffer": session.telemetry(), "generation": generation, "mode": session.mode,
                    "mission": session.case, "hz": hz, "rtf": hz * inputs.DT,
                    "cmd_axes": list(session.cmd_axes),
                    "plant_throttle": session.throttle.tolist(),
                    "elapsed_s": clock.time() - first_tick,
                    "finished": session.finished, "recording": session.recorder is not None,
                    "has_flight": bool(session.saved) or (
                        session.recorder is not None and session.seq > 0
                    ),
                }, allow_nan=False))
                last_publish = now
            await asyncio.sleep(max(0, min(deadline - clock.time(), inputs.DT)))
    except ConnectionClosed:
        pass
    finally:
        receiver.cancel()
        await asyncio.gather(receiver, return_exceptions=True)


async def serve_local(page, handle, port, open_browser, title, start, assets=None):
    assets = assets or {}
    origin = ""

    def request(connection, req):
        if req.headers.get("Host") != origin.removeprefix("http://"):
            return connection.respond(HTTPStatus.FORBIDDEN, "Use the printed loopback URL.\n")
        if req.path == "/":
            response = connection.respond(HTTPStatus.OK, page)
            response.headers["Content-Type"] = "text/html; charset=utf-8"
            return response
        if req.path in assets:
            body, content_type = assets[req.path]
            response = connection.respond(HTTPStatus.OK, body)
            response.headers["Content-Type"] = content_type
            return response
        if req.path == "/flight" and req.headers.get("Origin") == origin:
            return None
        if req.path == "/flight":
            return connection.respond(HTTPStatus.FORBIDDEN, "Use the local cockpit page.\n")
        return connection.respond(HTTPStatus.NOT_FOUND, "Page unavailable.\n")

    async with serve(handle, "127.0.0.1", port, process_request=request, max_size=4096) as server:
        if not server.sockets:
            raise OSError("Could not bind the loopback socket.")
        origin = f"http://127.0.0.1:{server.sockets[0].getsockname()[1]}"
        print(f"{title} at {origin}/ (preflight {perf_counter() - start:.2f} s)", flush=True)
        if open_browser:
            asyncio.create_task(asyncio.to_thread(webbrowser.open, origin + "/"))
        await server.serve_forever()


async def serve_cockpit(settings, make_backend, cases, initial_case, directory, port, open_browser, provenance):
    start = perf_counter()
    page = render_cockpit(settings, cases)

    async def handle(connection):
        await fly_connection(connection, settings, make_backend, cases, initial_case, directory, provenance)

    await serve_local(page, handle, port, open_browser, "Live cockpit", start)
