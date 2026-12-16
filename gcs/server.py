"""Flask app for the offline GCS UI (design section 23).

Binds to 127.0.0.1 by default. There is NO authentication: anyone who can reach the port can use the
operator controls, so only bind to another address on the team's own isolated network.

G1 routes: /, /static/<path>, /api/health, /api/state, /tiles/<z>/<x>/<y>, /api/tiles/info.
G2 routes: GET/POST /api/settings, POST /api/settings/preset/load|save, POST /api/mission/load.
G3 routes: POST /api/preflight/diagnostics|placement, POST /api/mission/prepare|start|recall|abort.
Every /api/* response is Cache-Control: no-store. POST routes use @require_post_guard.
"""
from __future__ import annotations

import functools
import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from flask import Flask, Response, current_app, jsonify, request, send_file

from gcs import api_state
from gcs.tiles import find_tile, grid_png, tile_info, valid_tile

STATIC_DIR = Path(__file__).resolve().parent / "static"
LOOPBACK = {"127.0.0.1", "localhost", "[::1]"}
MAX_CONTENT_LENGTH = 6 * 1024 * 1024          # review fix #15: multipart mission file <= 5 MB + headroom
MAX_MISSION_FILE = 5 * 1024 * 1024
MAX_JSON_BODY = 65536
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

    # ------------------------------------------------------------------ G2: settings and mission file
    @app.get("/api/settings")
    def settings_get():
        store = ctx.store
        if store is None:
            return _err(503, "UNAVAILABLE", "settings store not configured")
        return jsonify({"schema": [s.to_dict() for s in store.schema.values()], "values": store.current(),
                        "validation": store.report().to_dict(), "locked": store.locked,
                        "presets": store.list_presets()})

    @app.post("/api/settings")
    @require_post_guard
    def settings_post():
        body, bad = _json_body({"values"})
        if bad:
            return bad
        if not isinstance(body["values"], dict):
            return _err(400, "BAD_REQUEST", "'values' must be an object")
        return _op_response(ctx.orchestrator.update_settings(body["values"]))

    @app.post("/api/settings/preset/load")
    @require_post_guard
    def preset_load():
        body, bad = _json_body({"name"})
        if bad:
            return bad
        if not isinstance(body["name"], str):
            return _err(400, "BAD_REQUEST", "'name' must be a string")
        return _op_response(ctx.orchestrator.load_preset(body["name"]))

    @app.post("/api/settings/preset/save")
    @require_post_guard
    def preset_save():
        body, bad = _json_body({"name"})
        if bad:
            return bad
        if not isinstance(body["name"], str):
            return _err(400, "BAD_REQUEST", "'name' must be a string")
        return _op_response(ctx.orchestrator.save_preset(body["name"]))

    @app.post("/api/mission/load")
    @require_post_guard
    def mission_load():
        f = request.files.get("file")
        if f is None or not f.filename:
            return _err(400, "NO_FILE", "multipart field 'file' is required")
        data = f.stream.read(MAX_MISSION_FILE + 1)
        if len(data) > MAX_MISSION_FILE:
            return _err(400, "FILE_TOO_LARGE", f"mission file larger than {MAX_MISSION_FILE // 2**20} MB")
        return _op_response(ctx.orchestrator.load_mission(f.filename, data))

    @app.post("/api/preflight/diagnostics")
    @require_post_guard
    def diagnostics():
        _, bad = _json_body(set())
        if bad:
            return bad
        return _op_response(ctx.orchestrator.call("diagnostics"))

    @app.post("/api/preflight/placement")
    @require_post_guard
    def placement():
        body, bad = _json_body({"run_id", "confirmed"})
        if bad:
            return bad
        if not isinstance(body["run_id"], str) or not isinstance(body["confirmed"], bool):
            return _err(400, "BAD_REQUEST", "Expected a diagnostic run ID and a boolean confirmation")
        return _op_response(ctx.orchestrator.call("placement", body))

    @app.post("/api/mission/prepare", defaults={"action": "prepare"})
    @app.post("/api/mission/recall", defaults={"action": "recall"})
    @app.post("/api/mission/abort", defaults={"action": "abort"})
    @require_post_guard
    def mission_command(action):
        # These commands take no arguments. Allow either no body or an empty JSON object.
        if request.content_length or request.headers.get("Transfer-Encoding"):
            _, bad = _json_body(set())
            if bad:
                return bad
        return _op_response(ctx.orchestrator.call(action))

    @app.post("/api/mission/start")
    @require_post_guard
    def mission_start():
        body, bad = _json_body({"confirm"})
        if bad:
            return bad
        if body["confirm"] is not True:
            return _err(400, "BAD_REQUEST", "'confirm' must be true")
        return _op_response(ctx.orchestrator.call("start", body))

    return app


def _err(status: int, code: str, detail: str):
    return jsonify({"error": code, "detail": detail}), status


def _json_body(keys: set[str]):
    """Parse a small JSON object body with exactly `keys` (review fix #15). Returns (body, None) or (None, resp)."""
    n = request.content_length
    if n is not None and n > MAX_JSON_BODY:
        return None, _err(413, "BODY_TOO_LARGE", f"JSON body larger than {MAX_JSON_BODY} bytes")
    if request.mimetype != "application/json":
        return None, _err(400, "BAD_CONTENT_TYPE", "Content-Type must be application/json")
    raw = request.get_data(cache=False)
    if len(raw) > MAX_JSON_BODY:
        return None, _err(413, "BODY_TOO_LARGE", f"JSON body larger than {MAX_JSON_BODY} bytes")
    try:
        body = json.loads(raw or b"null")
    except ValueError:
        return None, _err(400, "BAD_JSON", "body is not valid JSON")
    if not isinstance(body, dict):
        return None, _err(400, "BAD_REQUEST", "body must be a JSON object")
    unknown = sorted(set(body) - keys)
    missing = sorted(keys - set(body))
    if unknown or missing:
        detail = "; ".join(x for x in (f"unknown keys {unknown}" if unknown else "",
                                       f"missing keys {missing}" if missing else "") if x)
        return None, _err(400, "BAD_REQUEST", detail)
    return body, None


def _op_response(res):
    """OpResult -> HTTP (200/201/202/400/404/409/500)."""
    body = dict(res.data)
    body.setdefault("message", res.message)
    if not res.ok:
        body.setdefault("error", "FAILED")
        body.setdefault("detail", res.message)
    return jsonify(body), res.code
