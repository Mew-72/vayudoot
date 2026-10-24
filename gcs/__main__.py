"""python -m gcs [--config gcs_config.json] [--cli] [--duration S] [--host 127.0.0.1] [--port 8000]

Web UI (default): connects every drone in the config and serves the offline GCS at http://127.0.0.1:<port>/.
--cli: no web server; prints the live fleet status table once per second (Ctrl+C or --duration to exit).
"""
from __future__ import annotations

import argparse
import dataclasses
import logging
import sys
import threading
import time

import os
os.environ.setdefault("MAVLINK20", "1")

from gcs.config import ConfigError, load_config  # noqa: E402
from gcs.fleet import Fleet  # noqa: E402
from gcs.server import LOOPBACK  # noqa: E402

log = logging.getLogger("gcs")


def parse_args(argv=None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(prog="python -m gcs", description="RescueSwarm multi-drone ground control station")
    ap.add_argument("--config", default="gcs_config.json", help="fleet config (default gcs_config.json)")
    ap.add_argument("--cli", action="store_true", help="print live fleet status in the terminal instead of serving the UI")
    ap.add_argument("--duration", type=float, default=None, metavar="S", help="exit after S seconds (default: run until Ctrl+C)")
    ap.add_argument("--host", default=None, help="bind address (default from config, normally 127.0.0.1)")
    ap.add_argument("--port", type=int, default=None, help="HTTP port (default from config, normally 8000)")
    ap.add_argument("--log-level", default="INFO", choices=["DEBUG", "INFO", "WARNING", "ERROR"])
    a = ap.parse_args(argv)
    if a.port is not None and not 1 <= a.port <= 65535:
        ap.error("--port must be 1..65535")
    return a


def apply_overrides(cfg, host: str | None, port: int | None):
    """--host/--port go into the config itself so the origin check compares against the effective values."""
    changes = {}
    if host is not None:
        changes["host"] = host
    if port is not None:
        changes["port"] = port
    return dataclasses.replace(cfg, gcs=dataclasses.replace(cfg.gcs, **changes)) if changes else cfg


def run_cli(fleet: Fleet, duration: float | None, out=sys.stdout) -> None:
    end = None if duration is None else time.monotonic() + duration
    while end is None or time.monotonic() < end:
        time.sleep(1.0)
        print(time.strftime("%H:%M:%S"), file=out)
        print(fleet.cli_table(), file=out, flush=True)
        print(file=out, flush=True)


def run_server(cfg, fleet: Fleet, duration: float | None) -> None:
    from werkzeug.serving import make_server

    from gcs.board_view import EmptyBoard
    from gcs.orchestrator import Orchestrator
    from gcs.server import AppContext, create_app
    from gcs.session_log import SessionLog
    from gcs.settings import SettingsStore

    store = SettingsStore(cfg)
    board = EmptyBoard()                       # MissionBoard from G4
    session_root = cfg.resolve(cfg.gcs.session_root)
    orch = Orchestrator(cfg, fleet, store, board, session_factory=lambda: SessionLog(session_root))
    orch.start()
    app = create_app(AppContext(cfg=cfg, orchestrator=orch, fleet=fleet, store=store, board=board))
    host, port = cfg.gcs.host, cfg.gcs.port
    if host not in LOOPBACK:
        log.warning("GCS UI has no authentication; binding to %s exposes abort/recall to the network", host)
    srv = make_server(host, port, app, threaded=True)
    if duration is not None:
        timer = threading.Timer(duration, srv.shutdown)
        timer.daemon = True
        timer.start()
    print(f"RescueSwarm GCS: open http://127.0.0.1:{port}/  (Ctrl+C to stop)", flush=True)
    try:
        srv.serve_forever()
    finally:
        srv.server_close()
        orch.stop()
        if orch.session is not None:
            orch.session.close()


def main(argv=None) -> int:
    a = parse_args(argv)
    logging.basicConfig(level=getattr(logging, a.log_level), format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    try:
        cfg = apply_overrides(load_config(a.config), a.host, a.port)
    except ConfigError as e:
        print(f"config error: {e}", file=sys.stderr)
        return 2
    fleet = Fleet(cfg)
    fleet.start()
    for d in cfg.drones:
        log.info("%s (%s, sysid %d) on %s", d.id, d.role, d.sysid, d.connection)
    try:
        if a.cli:
            run_cli(fleet, a.duration)
        else:
            run_server(cfg, fleet, a.duration)
    except KeyboardInterrupt:
        pass
    finally:
        fleet.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
