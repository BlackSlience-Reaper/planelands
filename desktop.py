"""Native Windows launcher for the Planelands simulator."""
from __future__ import annotations

import argparse
import asyncio
import multiprocessing
import os
import sys
import threading
import traceback
from concurrent.futures import Future
from contextlib import redirect_stderr, redirect_stdout
from html import escape
from http.client import HTTPConnection
from pathlib import Path

WEBVIEW_FLAGS = (
    "--force_high_performance_gpu",
    "--disable-renderer-backgrounding",
    "--disable-background-timer-throttling",
    "--disable-backgrounding-occluded-windows",
    "--autoplay-policy=no-user-gesture-required",
)

F11_SHORTCUT = """
if (!window.planelandsFullscreenShortcut) {
    window.planelandsFullscreenShortcut = true;
    addEventListener('keydown', event => {
        if (event.code !== 'F11') return;
        event.preventDefault();
        if (!event.repeat) window.pywebview.api.toggle_fullscreen();
    }, {capture: true});
}
"""


def status_page(title, detail):
    return f"""<!doctype html>
<html lang="en"><meta charset="utf-8"><title>Planelands</title>
<style>
  body {{ margin: 0; min-height: 100vh; display: grid; place-items: center;
          background: #101923; color: #eaf2f8; font: 16px system-ui, sans-serif; }}
  main {{ max-width: 34em; margin: 2em; }} h1 {{ font-size: 1.5rem; }}
  p {{ color: #abc0d0; line-height: 1.6; overflow-wrap: anywhere; }}
</style>
<main><h1>{escape(title)}</h1><p>{escape(detail)}</p></main></html>"""


def run_backend(args, stop, ready):
    import server

    httpd = None

    def on_listening(ws_port):
        nonlocal httpd
        if stop.done():
            return
        # Port zero lets the OS bind both listeners without a find-then-bind race.
        httpd = server.start_http(args.host, 0, ws_port)
        args.http_port = httpd.server_port
        http = HTTPConnection(args.host, args.http_port, timeout=5)
        try:
            http.request("GET", "/")
            with http.getresponse() as response:
                if response.status != 200:
                    raise RuntimeError(f"Simulator page returned HTTP {response.status}")
                response.read()
        finally:
            http.close()
        url = f"http://{args.host}:{args.http_port}/"
        print(f"[desktop] ready http={url} ws=ws://{args.host}:{ws_port}", flush=True)
        ready.set_result(url)

    async def serve():
        closing = asyncio.wrap_future(stop)
        simulation = asyncio.create_task(server.main_async(args, on_listening=on_listening))
        await asyncio.wait((closing, simulation), return_when=asyncio.FIRST_COMPLETED)
        if closing.done() and not simulation.done():
            simulation.cancel()
        try:
            await simulation
        except asyncio.CancelledError:
            if not closing.done():
                raise

    try:
        # The frozen build already contains the generated data; its install directory may be read-only.
        if not getattr(sys, "frozen", False):
            from worldgen.build import ensure_assets
            ensure_assets()
        if not stop.done():
            asyncio.run(serve())
    except Exception as exc:
        traceback.print_exc()
        if not ready.done():
            ready.set_exception(exc)
    finally:
        if not ready.done():
            ready.set_result(None)
        if httpd is not None:
            httpd.shutdown()
            httpd.server_close()
        # Guidance closes its executor without waiting for a plan already in progress.
        for child in multiprocessing.active_children():
            child.join()


def launch(log_path):
    import server
    import webview

    ap = argparse.ArgumentParser(description="Planelands Windows desktop launcher")
    server.add_simulator_args(ap)
    ap.add_argument("--fullscreen", action="store_true", help="start in fullscreen")
    args = ap.parse_args()
    args.host, args.http_port, args.ws_port = "127.0.0.1", 0, 0

    env_key = "WEBVIEW2_ADDITIONAL_BROWSER_ARGUMENTS"
    existing = os.environ.get(env_key, "")
    os.environ[env_key] = " ".join(filter(None, (existing, *WEBVIEW_FLAGS)))

    window = webview.create_window(
        "Planelands",
        html=status_page("Starting Planelands", "Preparing the world and flight model. The first launch may take about a minute."),
        maximized=True, fullscreen=args.fullscreen, background_color="#101923",
    )

    def require_webview2(renderer):
        return renderer == "edgechromium"

    def toggle_fullscreen():
        window.toggle_fullscreen()

    def install_shortcut():
        window.run_js(F11_SHORTCUT)

    window.events.initialized += require_webview2
    window.expose(toggle_fullscreen)
    window.events.loaded += install_shortcut

    stop, ready = Future(), Future()
    backend = threading.Thread(target=run_backend, args=(args, stop, ready), name="simulator")

    def open_simulator():
        try:
            url = ready.result()
            if url and window.events.loaded.wait(20) and not window.events.closed.is_set():
                window.load_url(url)
            elif url and not window.events.closed.is_set():
                print("[desktop] WebView2 did not load the startup page", flush=True)
                window.set_title("Planelands — WebView2 failed to load")
        except Exception:
            if not window.events.closed.is_set():
                traceback.print_exc()
                window.load_html(status_page("Planelands could not start", f"See {log_path} for details."))

    backend.start()
    try:
        webview.start(open_simulator, gui="edgechromium")
        if not window.events.shown.is_set():
            raise RuntimeError("Microsoft Edge WebView2 Runtime is required.")
    finally:
        stop.set_result(None)
        backend.join()


def main():
    log_path = Path(os.environ["LOCALAPPDATA"]) / "Planelands" / "desktop.log"
    log_path.parent.mkdir(parents=True, exist_ok=True)
    with log_path.open("a", encoding="utf-8", buffering=1) as log, redirect_stdout(log), redirect_stderr(log):
        print(f"[desktop] starting pid={os.getpid()}", flush=True)
        try:
            launch(log_path)
        except Exception as exc:
            traceback.print_exc()
            from ctypes import windll
            windll.user32.MessageBoxW(None, f"{exc}\n\nSee {log_path} for details.", "Planelands", 0x10)
            return 1
        finally:
            print(f"[desktop] stopped pid={os.getpid()}", flush=True)
    return 0


if __name__ == "__main__":
    multiprocessing.freeze_support()
    raise SystemExit(main())
