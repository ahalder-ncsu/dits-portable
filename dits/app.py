"""Desktop pywebview launcher and headless server runner."""

import asyncio
from pathlib import Path
import sys
import threading

from .server import DesktopBackendHub, serve_app


def resolve_digital_twin_root() -> Path:
    """Locate DITS resource directory whether running from source checkout or PyInstaller bundle."""
    if getattr(sys, "frozen", False) and hasattr(sys, "_MEIPASS"):
        for sub in ("dits/resources", "DigitalTwin"):
            bundled = Path(sys._MEIPASS) / sub
            if (bundled / "ae352_config.v1.json").is_file():
                return bundled
    here = Path(__file__).resolve()
    local_res = here.parent / "resources"
    if (local_res / "ae352_config.v1.json").is_file():
        return local_res
    for parent in here.parents:
        candidate = parent / "DigitalTwin"
        if (candidate / "ae352_config.v1.json").is_file():
            return candidate
    raise FileNotFoundError("Could not locate DITS workspace resources")


def launch_app(*, port: int = 8770, headless: bool = False, project_dir: str | None = None) -> None:
    hub = DesktopBackendHub(resolve_digital_twin_root(), Path(project_dir) if project_dir else None)
    ready = threading.Event()
    stop_evt = threading.Event()

    def run_server() -> None:
        try:
            asyncio.run(serve_app(hub, port=port, ready_event=ready, stop_event=stop_evt))
        except KeyboardInterrupt:
            stop_evt.set()

    if headless:
        print(f"DITS server starting in headless mode on http://127.0.0.1:{port}/")
        run_server()
        return

    server_thread = threading.Thread(target=run_server, name="dits-http-ws", daemon=True)
    server_thread.start()
    ready.wait(timeout=10.0)
    bound = getattr(hub, "bound_port", port)
    url = f"http://127.0.0.1:{bound}/"
    try:
        import webview

        window = webview.create_window("DITS · Digital Twin Simulator", url, width=1400, height=900, min_size=(960, 640))
        webview.start()
    except Exception as exc:
        print(f"Desktop WebView unavailable ({exc}); open {url} in a browser. Press Ctrl+C to quit.")
        try:
            while server_thread.is_alive():
                server_thread.join(timeout=0.5)
        except KeyboardInterrupt:
            print("\nStopping DITS server and notifying browser...")
    finally:
        stop_evt.set()
        server_thread.join(timeout=2.0)
