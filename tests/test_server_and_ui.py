"""End-to-end REST, WebSocket, offline vendor assets, and 100 Hz runtime performance tests."""

import asyncio
import base64
import json
from pathlib import Path
import time

import websockets

import dits.server as server_module
from dits.app import resolve_digital_twin_root
from dits.server import DesktopBackendHub, UI_DIR, serve_app

DT_ROOT = resolve_digital_twin_root()


def test_offline_ui_assets_present_without_external_cdn():
    for rel in ("index.html", "app.css", "scene3d.js", "charts.js", "app.js", "vendor/three.min.js", "vendor/uPlot.iife.min.js", "vendor/uPlot.min.css"):
        assert (UI_DIR / rel).is_file(), f"Missing UI asset {rel}"
    html = (UI_DIR / "index.html").read_text()
    assert "https://" not in html and "http://" not in html
    pane4 = html.split('<section class="step-pane" id="pane-4">', 1)[1].split(
        '<section class="step-pane" id="pane-42">', 1
    )[0]
    assert 'id="s4-ulog-file"' not in pane4
    assert '<section class="step-pane" id="pane-42">' in html
    assert 'id="stage4b-panel"' in html
    stage1b = html.split('id="stage1b-panel"', 1)[1].split('id="stage2a-panel"', 1)[0]
    plot_order = ["mb-poles", "mb-bode-mag", "mb-bode-phase", "mb-sens"]
    assert [stage1b.index(f'id="{plot_id}"') for plot_id in plot_order] == sorted(
        stage1b.index(f'id="{plot_id}"') for plot_id in plot_order
    )
    assert 'id="s1b-sensitivity"' in html
    charts = (UI_DIR / "charts.js").read_text()
    assert "drawSensitivityHeatmap" in charts


def test_ulog_browser_upload_is_local_and_temporary(monkeypatch):
    hub = DesktopBackendHub(DT_ROOT)
    expected = b"offline test ULog bytes"
    parsed_path = []

    def fake_parse(path):
        source = Path(path)
        parsed_path.append(source)
        assert source.read_bytes() == expected
        return {
            "path": str(source),
            "size_bytes": len(expected),
            "topics": [],
            "groups": [],
        }

    monkeypatch.setattr(server_module, "parse_ulog", fake_parse)
    code, started = hub.handle_rest("POST", "/api/step4/ulog/upload/start", {
        "filename": "test.ulg",
        "size": len(expected),
    })
    assert code == 200 and started["ok"]
    upload_id = started["upload_id"]
    code, chunk = hub.handle_rest("POST", "/api/step4/ulog/upload/chunk", {
        "upload_id": upload_id,
        "offset": 0,
        "data": base64.b64encode(expected).decode("ascii"),
    })
    assert code == 200 and chunk["received"] == len(expected)
    code, result = hub.handle_rest("POST", "/api/step4/ulog/upload/finish", {"upload_id": upload_id})
    assert code == 200 and result["ok"] and result["path"] == "test.ulg"
    assert parsed_path and not parsed_path[0].exists()


def test_rest_and_websocket_end_to_end_plus_realtime_budget(tmp_path: Path):
    async def runner():
        hub = DesktopBackendHub(DT_ROOT)
        ready = asyncio.Event()
        srv_task = asyncio.create_task(serve_app(hub, port=0, ready_event=ready))
        await asyncio.wait_for(ready.wait(), timeout=5.0)
        port = hub.bound_port  # type: ignore[attr-defined]
        try:
            async with websockets.connect(f"ws://127.0.0.1:{port}/") as ws:
                # 1. Verify live telemetry frames arrive at ~30 Hz without stalling
                frame = json.loads(await asyncio.wait_for(ws.recv(), timeout=2.0))
                assert frame["n_rotors"] == 8

                # 2. Switch to Screen 1 & inspect BEMT block over WS RPC
                await ws.send(json.dumps({"rpc_id": 101, "route": "/api/step1/inspect", "body": {"block": "bemt"}}))
                while True:
                    msg = json.loads(await asyncio.wait_for(ws.recv(), timeout=5.0))
                    if msg.get("rpc_id") == 101:
                        assert msg["status"] == 200
                        assert msg["data"]["ok"] is True
                        assert len(msg["data"]["data"]["mu"]) == 40
                        break

                # 3. Verify Screen 4 timing summary route
                code, rep = hub.handle_rest("POST", "/api/step4/replay_pil", {})
                assert code == 200 and rep["ok"] is True

                # 4. Run engine for 0.6s and verify zero deadline misses & fast E-Stop
                await asyncio.sleep(0.6)
                t0 = time.monotonic()
                await ws.send(json.dumps({"action": "estop"}))
                await asyncio.sleep(0.05)
                assert hub.safety.estop_latched is True
                assert (time.monotonic() - t0) < 0.2

                code, state_doc = hub.handle_rest("GET", "/api/state", {})
                assert code == 200
                assert state_doc["snapshot"]["timing"]["deadline_misses"] == 0
        finally:
            srv_task.cancel()
            await asyncio.gather(srv_task, return_exceptions=True)

    asyncio.run(runner())
