"""Flask app for the offline GCS UI (design section 23).

Binds to 127.0.0.1 by default. There is NO authentication: anyone who can reach the port can use the
operator controls, so only bind to another address on the team's own isolated network.

G1 routes: /, /static/<path>, /api/health, /api/state, /tiles/<z>/<x>/<y>, /api/tiles/info.
Every /api/* response is Cache-Control: no-store. POST routes (G2+) use @require_post_guard.
"""
from __future__ import annotations

import functools
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from flask import Flask, Response, current_app, jsonify, request, send_file

from gcs import api_state
from gcs.tiles import find_tile, grid_png, tile_info, valid_tile

STATIC_DIR = Path(__file__).resolve().parent / "static"
LOOPBACK = {"127.0.0.1", "localhost", "[::1]"}
MAX_CONTENT_LENGTH = 6 * 1024 * 1024          # review fix #15: multipart mission file <= 5 MB + headroom
TILE_MAX_AGE_S = 86400


@dataclass
class AppContext:
    cfg: Any
    orchestrator: Any
    fleet: Any = None
    store: Any = None                         # SettingsStore (G2)
    board: Any = None                         # MissionBoard (G4)
    videos: dict = field(default_factory=dict)
    tiles_dir: str | Path | None = None       # default: cfg.tiles_dir


def _origin_ok(req, cfg) -> bool:
    """Same-origin check for POSTs: Host must be ours (blocks DNS rebinding), Origin (if any) must match Host."""
    host = req.host                                   # Host header, e.g. "localhost:8000"
    name, _, port = host.rpartition(":")
    if not port.isdigit() or int(port) != cfg.gcs.port:
        return False
    bound_loopback = cfg.gcs.host in LOOPBACK
    if bound_loopback and name not in LOOPBACK:       # loopback bind: only loopback Host names
        return False
    if not bound_loopback and cfg.gcs.host not in ("0.0.0.0", "::") and name not in LOOPBACK | {cfg.gcs.host}:
        return False                                  # specific-IP bind: that IP or loopback
    origin = req.headers.get("Origin")
    return origin is None or origin == f"http://{host}"


def require_post_guard(fn):
    """POST guard: header X-RescueSwarm: 1 and a same-origin request, else 403."""
    @functools.wraps(fn)
    def wrapper(*args, **kwargs):
        ctx: AppContext = current_app.config["RSW_CTX"]
        if request.headers.get("X-RescueSwarm") != "1" or not _origin_ok(request, ctx.cfg):
            return jsonify({"error": "FORBIDDEN", "detail": "missing X-RescueSwarm header or cross-origin request"}), 403
        return fn(*args, **kwargs)
    return wrapper


def create_app(ctx: AppContext) -> Flask:
    app = Flask(__name__, static_folder=str(STATIC_DIR), static_url_path="/static")
    app.config["MAX_CONTENT_LENGTH"] = MAX_CONTENT_LENGTH
    app.config["RSW_CTX"] = ctx
    tiles_dir = Path(ctx.tiles_dir) if ctx.tiles_dir is not None else Path(ctx.cfg.tiles_dir)

    @app.after_request
    def _headers(resp: Response) -> Response:
        if request.path.startswith("/api/"):
            resp.headers["Cache-Control"] = "no-store"
        resp.headers.setdefault("X-Content-Type-Options", "nosniff")
        return resp

    @app.get("/")
    def index():
        resp = send_file(STATIC_DIR / "index.html", mimetype="text/html", max_age=0)
        resp.headers["Cache-Control"] = "no-cache"
        return resp

    @app.get("/api/health")
    def health():
        return jsonify({"ok": True})

    @app.get("/api/state")
    def state():
        return jsonify(api_state.build(ctx.orchestrator.published(), ctx.cfg, ctx.videos))

    @app.get("/tiles/<int:z>/<int:x>/<int:y>")
    def tile(z: int, x: int, y: int):
        if not valid_tile(z, x, y):
            return jsonify({"error": "NOT_FOUND", "detail": "tile index out of range"}), 404
        path = find_tile(tiles_dir, z, x, y)
        if path is not None:
            mime = "image/png" if path.endswith(".png") else "image/jpeg"
            return send_file(path, mimetype=mime, max_age=TILE_MAX_AGE_S)
        resp = Response(grid_png(), mimetype="image/png")
        resp.headers["X-Tile-Fallback"] = "1"
        resp.headers["Cache-Control"] = "no-cache"
        return resp

    @app.get("/api/tiles/info")
    def tiles_info():
        return jsonify(tile_info(tiles_dir))

    return app
