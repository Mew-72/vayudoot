"""The route table is part of the safety design: no per-drone command, servo, waypoint or survivor-edit routes.
Each group extends EXPECTED_ROUTES with exactly the routes it adds (design section 23)."""
from pathlib import Path

from gcs.config import load_config
from gcs.published import PublishedState
from gcs.server import AppContext, create_app

EXPECTED_ROUTES = {
    ("/", "GET"),
    ("/static/<path:filename>", "GET"),
    ("/api/health", "GET"),
    ("/api/state", "GET"),
    ("/tiles/<int:z>/<int:x>/<int:y>", "GET"),
    ("/api/tiles/info", "GET"),
    # G2: settings and mission file
    ("/api/settings", "GET"),
    ("/api/settings", "POST"),
    ("/api/settings/preset/load", "POST"),
    ("/api/settings/preset/save", "POST"),
    ("/api/mission/load", "POST"),
    ("/api/preflight/placement", "POST"),
    ("/api/preflight/diagnostics", "POST"),
    ("/api/mission/prepare", "POST"),
    ("/api/mission/start", "POST"),
    ("/api/mission/recall", "POST"),
    ("/api/mission/abort", "POST"),
}


class _Orch:
    def published(self):
        return PublishedState()


def test_route_table_is_exact():
    cfg = load_config(Path(__file__).resolve().parent.parent / "gcs_config.json")
    app = create_app(AppContext(cfg=cfg, orchestrator=_Orch()))
    got = {(r.rule, m) for r in app.url_map.iter_rules() for m in r.methods if m not in ("HEAD", "OPTIONS")}
    assert got == EXPECTED_ROUTES
