"""Browser transport for standalone host comparison sessions."""
import asyncio
from html import escape
import json
import math
from pathlib import Path
from time import perf_counter

from websockets.exceptions import ConnectionClosed

from . import aircraft_inputs as inputs
from ._pilot_page import with_pilot_components
from .compare_session import CompareSession, INPUT_TIMEOUT, MISSION_START_HINT, NEUTRAL
from .interfaces.native import NativeController
from .pilot_server import cockpit_params, serve_local

ASSETS = Path(__file__).with_name("compare_web")
SOURCES = {"KEYBOARD": "keyboard", "JOYSTICK": "gamepad", "MISSION": "mission", "RC": "rc"}


def apply_control(session, msg):
    if not isinstance(msg, dict):
        raise ValueError("Expected a control object.")
    action = msg.get("action")
    if session.fault and action != "reset":
        return False
    if "axes" in msg:
        axes = msg["axes"]
        if not isinstance(axes, list) or len(axes) != 4 or not all(
            type(axis) in (int, float) and math.isfinite(axis) for axis in axes
        ):
            raise ValueError("Expected four finite pilot axes.")
        if msg.get("source", session.source) == session.source and session.source != "mission":
            session.axes = tuple(axes)
            return True
    elif action in ("mode", "source"):
        source, case = msg.get("source"), msg.get("mission")
        if action == "mode":
            mode = msg.get("mode")
            source = SOURCES.get(mode) if isinstance(mode, str) else None
        if source not in ("keyboard", "gamepad", "mission", "rc") or not isinstance(case, str) or case not in session.cases:
            raise ValueError("Unknown input source or mission.")
        session.select_source(source, case)
    elif action == "arm":
        session.toggle_arm()
    elif action == "pause":
        session.toggle_pause()
    elif action == "step":
        if session.waiting_for_mission_arm:
            raise ValueError(MISSION_START_HINT)
        session.step(single=True)
    elif action == "reset":
        session.reset()
    else:
        raise ValueError("Unknown comparison action.")
    return False


async def compare_connection(connection, session, *, sitl=False):
    clock = asyncio.get_running_loop()
    last_axes = deadline = last_publish = clock.time()
    last_rc_poll = last_tuning_poll = 0.0

    async def receive():
        nonlocal last_axes
        async for raw in connection:
            try:
                if apply_control(session, json.loads(raw)):
                    last_axes = clock.time()
            except ValueError as exc:
                if sitl and session.primary.backend.session is None:
                    session.paused = True
                    session.fault = str(exc)
                await connection.send(json.dumps({"message": str(exc)}))

    receiver = asyncio.create_task(receive())
    try:
        while not receiver.done():
            now = clock.time()
            if now - last_axes > INPUT_TIMEOUT:
                session.axes = NEUTRAL
            if session.paused or session.finished:
                deadline = now + inputs.DT
                if sitl and session.source == "rc" and not session.finished and not session.fault and now - last_rc_poll >= 0.02:
                    last_rc_poll = now
                    try:
                        session.poll_rc()
                    except ValueError as exc:
                        session.paused = True
                        session.fault = str(exc)
                elif sitl and not session.finished and not session.fault and now - last_tuning_poll >= 0.25:
                    last_tuning_poll = now
                    try:
                        session.sync_tuning()
                    except ValueError as exc:
                        session.paused = True
                        session.fault = str(exc)
            else:
                for _ in range(4):
                    try:
                        if deadline > now or not session.step():
                            break
                    except ValueError as exc:
                        if not sitl:
                            raise
                        session.paused = True
                        session.fault = str(exc)
                        break
                    deadline += inputs.DT
            if now - last_publish >= 1 / 60:
                await connection.send(json.dumps(session.telemetry(), allow_nan=False))
                last_publish = now
            await asyncio.sleep(max(0, min(deadline - clock.time(), inputs.DT)))
    except ConnectionClosed:
        pass
    finally:
        receiver.cancel()
        await asyncio.gather(receiver, return_exceptions=True)


async def serve_compare(settings, library, cases, initial_case, port, open_browser,
                        *, backend_factory=None, backend_label="C++", initial_source=None):
    sitl = backend_factory is not None
    if backend_factory is None:
        backend_factory = lambda: NativeController(library)
    start = perf_counter()
    params = {
        **cockpit_params(settings), "precision": "double" if sitl else library.precision,
        "dt": inputs.DT, "version": library.version, "backendLabel": backend_label,
    }
    options = "".join(
        f'<option value="{escape(key)}"{" selected" if key == initial_case else ""}>'
        f'{escape(key)} · {escape(case[0]["name"])}</option>'
        for key, case in cases.items()
    )
    page = with_pilot_components((ASSETS / "index.html").read_text(encoding="utf-8"))
    page = page.replace("@@PARAMS@@", json.dumps(params)).replace("@@MISSIONS@@", options)
    page = page.replace("@@SOURCE@@", "RC" if initial_source == "rc" else ("MISSION" if initial_case else "KEYBOARD"))
    page = page.replace("C++", backend_label)
    js = with_pilot_components((ASSETS / "compare.js").read_text(encoding="utf-8"))
    css = (ASSETS / "compare.css").read_text(encoding="utf-8")
    assets = {
        "/compare.js": (js, "text/javascript; charset=utf-8"),
        "/compare.css": (css, "text/css; charset=utf-8"),
    }

    active = False

    async def handle(connection):
        nonlocal active
        if sitl and active:
            await connection.close(reason=f"{backend_label} comparison already connected")
            return
        active = True
        backend = None
        try:
            backend = backend_factory()
            if sitl:
                while True:
                    try:
                        session = CompareSession(settings, backend, cases, initial_case,
                                                 initial_source=initial_source)
                        break
                    except ValueError as exc:
                        await connection.send(json.dumps({"message": str(exc), "startupFault": True}))
                        await asyncio.sleep(0.5)
            else:
                session = CompareSession(settings, backend, cases, initial_case,
                                         initial_source=initial_source)
            await compare_connection(connection, session, sitl=sitl)
        except ConnectionClosed:
            pass
        except (ValueError, OSError) as exc:
            if backend is not None or not sitl:
                raise
            await connection.send(json.dumps({"message": str(exc), "startupFault": True}))
            await connection.wait_closed()
        finally:
            active = False
            if sitl and backend is not None:
                backend.close()

    await serve_local(page, handle, port, open_browser, "AE352 comparison", start, assets)
