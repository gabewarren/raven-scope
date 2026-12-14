"""RavenScope command-line entry point.

Examples
--------
    raven-scope                     # auto-detect WiFi, open dashboard
    raven-scope --simulate          # preview with the physics simulator
    raven-scope --backend ping      # universal gateway-jitter fallback
    raven-scope --backend esp32     # CSI from an ESP32 (see firmware/)
    raven-scope --calibrate 45      # longer baseline learning
    raven-scope --port 9000 --no-browser
"""

from __future__ import annotations

import argparse
import sys
import threading
import time
import webbrowser

from .capture import select_backend
from .capture.esp32_csi import DEFAULT_KEY_PATH, Esp32CsiBackend
from .capture.ruview_csi import probe as probe_ruview
from .engine import SensingEngine
from .server import make_server
from .state import StateConfig
from .store import Store

_BANNER = r"""
 ___                   ___
| _ \__ ___ _____ _ _ / __| __ ___ _ __  ___   WiFi Motion Radar
|   / _` \ V / -_) ' \__ \/ _/ _ \ '_ \/ -_)  no camera · no extra hardware
|_|_\__,_|\_/\___|_||_|___/\__\___/ .__/\___|  RuView "$0 / Any WiFi" tier
                                  |_|
"""


def main(argv=None) -> int:
    p = argparse.ArgumentParser(
        prog="raven-scope",
        description="Turn your laptop's WiFi into a live motion/presence radar.")
    p.add_argument("--backend", default="auto",
                   choices=["auto", "linux", "macos", "windows", "ping", "simulate",
                            "esp32"],
                   help="capture backend (default: auto-detect)")
    p.add_argument("--simulate", action="store_true",
                   help="run the built-in physics simulator (no radio needed)")
    p.add_argument("--iface", default=None, help="WiFi interface name override")
    p.add_argument("--ping-host", default=None,
                   help="host for the ping fallback (default: gateway)")
    p.add_argument("--esp32-port", default=None,
                   help="esp32: serial device (default: first USB serial port)")
    p.add_argument("--esp32-ssid", default=None,
                   help="esp32: network to sense (default: the one in the env "
                        "file, else the strongest in range)")
    p.add_argument("--esp32-env", default=".env",
                   help="esp32: file with ssid= and password= lines; with a "
                        "password the board joins the network (default .env)")
    p.add_argument("--esp32-save", action="store_true",
                   help="esp32: over USB, store the network and its password "
                        "on the board so it can then run from any power "
                        "source, with no USB connection to this computer")
    p.add_argument("--esp32-wifi", nargs="?", const="", default=None,
                   metavar="ADDRESS",
                   help="esp32: reach a board set up with --esp32-save over "
                        "the network even if one is on USB; ADDRESS skips "
                        "discovery")
    p.add_argument("--esp32-forget", action="store_true",
                   help="esp32: over USB, erase the saved network from the "
                        "board, delete its key here, and exit")
    p.add_argument("--esp32-key", default=DEFAULT_KEY_PATH,
                   help=f"esp32: file holding the key shared with the board "
                        f"(default {DEFAULT_KEY_PATH})")
    p.add_argument("--allow-sudo", action="store_true",
                   help="macOS: permit `sudo wdutil` for faster RSSI")
    p.add_argument("--interval", type=float, default=0.4,
                   help="seconds between samples (default 0.4)")
    p.add_argument("--calibrate", type=float, default=30.0,
                   help="baseline calibration seconds (default 30)")
    p.add_argument("--db", default="ravenscope.db", help="SQLite log path")
    p.add_argument("--no-store", action="store_true", help="disable logging")
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=8731)
    p.add_argument("--no-browser", action="store_true")
    p.add_argument("--headless", action="store_true",
                   help="no server/UI; print state to the terminal")
    args = p.parse_args(argv)

    kind = "simulate" if args.simulate else args.backend

    if args.esp32_forget:
        b = Esp32CsiBackend(port=args.esp32_port, key_path=args.esp32_key)
        if not b.forget():
            print(f"  ✗ could not erase the saved network: {b.error}",
                  file=sys.stderr)
            return 2
        print("  saved network erased from the board; key deleted")
        return 0

    print(_BANNER)
    try:
        backend = select_backend(kind=kind, iface=args.iface,
                                 allow_sudo=args.allow_sudo,
                                 ping_host=args.ping_host,
                                 esp32_port=args.esp32_port,
                                 esp32_ssid=args.esp32_ssid,
                                 esp32_env=args.esp32_env,
                                 esp32_wifi=args.esp32_wifi,
                                 esp32_save=args.esp32_save,
                                 esp32_key=args.esp32_key)
    except RuntimeError as e:
        print(f"  ✗ {e}", file=sys.stderr)
        return 2

    rv = probe_ruview()
    print(f"  capture backend : {backend.name} — {backend.description}")
    print(f"  RuView CSI core : {'detected v'+str(rv.version) if rv.installed else 'not installed'}")
    print(f"  sample interval : {args.interval:.2f}s   calibration: {args.calibrate:.0f}s")
    if backend.quantity == "proxy":
        print("  note            : using ping-jitter proxy (no RSSI tool found)")
    capability_note = rv.note
    if backend.quantity == "csi":
        print("  note            : CSI links are sub-bands of one access point; "
              "no direction")
        if getattr(backend, "saved", False):
            print("  note            : network saved on the board; it now joins "
                  "by itself and needs USB only for power")
            print(f"                    key kept in {args.esp32_key}; undo with "
                  "--esp32-forget")
        # The probe's note tells the user to add a CSI source. One is in use.
        capability_note = (
            "CSI source active: motion and presence come from per-subcarrier "
            "amplitudes. Breathing, heart rate, pose and through-wall imaging "
            "are not implemented.")
    print()

    store = None if args.no_store else Store(args.db)
    engine = SensingEngine(
        backend=backend, store=store, interval=args.interval,
        calibrate_seconds=args.calibrate, state_cfg=StateConfig(),
        ruview_note=capability_note, ruview_installed=rv.installed)
    engine.start()

    if args.headless:
        return _headless_loop(engine)

    httpd = make_server(engine, store, host=args.host, port=args.port)
    url = f"http://{args.host}:{args.port}/"
    print(f"  ▶ dashboard live at  {url}")
    print("    (Ctrl-C to stop)\n")
    if not args.no_browser:
        threading.Timer(0.8, lambda: _open(url)).start()
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\n  stopping…")
    finally:
        httpd.shutdown()
        engine.stop()
        if store:
            store.close()
    return 0


def _open(url):
    try:
        webbrowser.open(url)
    except Exception:
        pass


def _headless_loop(engine) -> int:
    try:
        while True:
            s = engine.get_snapshot()
            bar = "█" * int(min(1.0, s.get("energy", 0)) * 30)
            cal = " [calibrating]" if s.get("calibrating") else ""
            sys.stdout.write(
                f"\r{s.get('state','?'):>7}  energy {s.get('energy',0):.3f} "
                f"|{bar:<30}| links {s.get('n_links',0)}{cal}   ")
            sys.stdout.flush()
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("\n  stopping…")
        engine.stop()
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
