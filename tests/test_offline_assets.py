"""The GCS UI must work with no internet: no CDN, no external fetches (design section 23, review fix #3).

Rules:
- every http(s) URL string in any served file must be in ALLOWED_URL_STRINGS (exact match). The two allowed
  strings are inside leaflet.js 1.9.4: the SVG namespace identifier (never fetched) and the project URL in its
  header/default attribution (the attribution prefix is overridden by app.js, see below).
- CSS comments are not part of the stylesheet, so /* ... */ blocks are stripped before scanning .css files.
  leaflet.css 1.9.4 has two browser-bug links inside comments (bugs.chromium.org, bugzilla.mozilla.org).
- our own files (index.html, app.js, app.css) contain no URL strings at all and no src=/href=/url(/import/
  fetch( value starting with http or //.
"""
import re
from html.parser import HTMLParser
from pathlib import Path

import pytest

from gcs.config import load_config
from gcs.published import PublishedState
from gcs.server import STATIC_DIR, AppContext, create_app

ALLOWED_URL_STRINGS = {"http://www.w3.org/2000/svg", "https://leafletjs.com"}
URL_RE = re.compile(r"https?://[^\s\"')<>]+")
CSS_COMMENT_RE = re.compile(r"/\*.*?\*/", re.S)
OWN_FILES = ["index.html", "app.js", "app.css"]
ATTR_RES = [re.compile(p, re.I) for p in (
    r"""\b(?:src|href)\s*=\s*["']?\s*(?:https?:|//)""",
    r"""url\(\s*["']?\s*(?:https?:|//)""",
    r"""@?import\b[^;\n]*["'(]\s*(?:https?:|//)""",
    r"""fetch\(\s*["'`]\s*(?:https?:|//)""",
)]


def _scan_text(name: str, text: str) -> str:
    return CSS_COMMENT_RE.sub("", text) if name.endswith(".css") else text


def _urls(name: str, text: str) -> set[str]:
    return set(URL_RE.findall(_scan_text(name, text)))


@pytest.fixture(scope="module")
def client():
    cfg = load_config(Path(__file__).resolve().parent.parent / "gcs_config.json")

    class O:
        def published(self):
            return PublishedState()

    app = create_app(AppContext(cfg=cfg, orchestrator=O()))
    return app.test_client()


class _Refs(HTMLParser):
    def __init__(self):
        super().__init__()
        self.refs = []

    def handle_starttag(self, tag, attrs):
        for k, v in attrs:
            if k in ("src", "href") and v:
                self.refs.append(v)


def test_every_static_file_uses_only_allowed_url_strings():
    files = [p for p in STATIC_DIR.rglob("*") if p.is_file() and p.suffix in (".html", ".js", ".css")]
    assert {p.name for p in files} >= {"index.html", "app.js", "app.css", "leaflet.js", "leaflet.css"}
    bad = {}
    for p in files:
        extra = _urls(p.name, p.read_text(encoding="utf-8", errors="replace")) - ALLOWED_URL_STRINGS
        if extra:
            bad[str(p.relative_to(STATIC_DIR))] = sorted(extra)
    assert bad == {}


def test_served_index_and_referenced_assets_are_local(client):
    with client.get("/") as r:
        assert r.status_code == 200
        html = r.get_data(as_text=True)
        assert URL_RE.findall(html) == []
    parser = _Refs()
    parser.feed(html)
    assert parser.refs, "index.html references no assets?"
    assert set(parser.refs) == {"/static/vendor/leaflet-1.9.4/leaflet.css", "/static/app.css",
                                "/static/vendor/leaflet-1.9.4/leaflet.js", "/static/app.js"}
    for ref in parser.refs:
        assert ref.startswith("/static/") and not ref.startswith("//")
        with client.get(ref) as resp:
            assert resp.status_code == 200, ref
            extra = _urls(ref, resp.get_data(as_text=True)) - ALLOWED_URL_STRINGS
            assert extra == set(), (ref, extra)
    # the CSS references images by relative path only, and they are served
    with client.get("/static/vendor/leaflet-1.9.4/leaflet.css") as resp:
        css = resp.get_data(as_text=True)
    for img in set(re.findall(r"url\((images/[^)]+)\)", css)):
        with client.get("/static/vendor/leaflet-1.9.4/" + img) as resp:
            assert resp.status_code == 200, img


@pytest.mark.parametrize("name", OWN_FILES)
def test_own_files_have_no_url_strings_or_remote_attributes(name):
    text = (STATIC_DIR / name).read_text(encoding="utf-8")
    assert URL_RE.findall(text) == []
    for rx in ATTR_RES:
        assert rx.search(text) is None, (name, rx.pattern)


def test_attribution_prefix_overridden_without_link():
    js = (STATIC_DIR / "app.js").read_text(encoding="utf-8")
    m = re.search(r"setPrefix\(\s*(['\"])(.*?)\1\s*\)", js)
    assert m is not None, "app.js must override the Leaflet attribution prefix"
    assert "<a" not in m.group(2)


def test_vendored_leaflet_matches_provenance():
    import hashlib
    src = (STATIC_DIR.parent.parent / "third_party" / "leaflet-1.9.4" / "SOURCE.txt").read_text()
    vend = STATIC_DIR / "vendor" / "leaflet-1.9.4"
    files = [p for p in vend.rglob("*") if p.is_file()]
    assert {p.relative_to(vend).as_posix() for p in files} == {
        "leaflet.js", "leaflet.css", "images/layers.png", "images/layers-2x.png", "images/marker-icon.png",
        "images/marker-icon-2x.png", "images/marker-shadow.png"}
    for p in files:
        digest = hashlib.sha256(p.read_bytes()).hexdigest()
        assert f"{digest}  {p.relative_to(vend).as_posix()}" in src
    assert "Leaflet 1.9.4" in (vend / "leaflet.js").read_text(encoding="utf-8")[:200]
