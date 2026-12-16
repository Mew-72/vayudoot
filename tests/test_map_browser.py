"""Offline Leaflet regression with the real Flask tile route and synthetic XYZ imagery."""
import base64
import threading
from types import SimpleNamespace

import pytest
from werkzeug.serving import make_server

from conftest import FAKES_CONFIG, FIXTURES
from gcs.config import load_config
from gcs.mission_file import parse_mission_file
from gcs.published import PublishedState
from gcs.server import AppContext, create_app


@pytest.mark.e2e
def test_field_zoom_and_partial_cache(tmp_path, chromium_browser):
    from playwright.sync_api import expect

    kml = FIXTURES / "missions" / "square.kml"
    state = PublishedState(mission_file=parse_mission_file(kml.name, kml.read_bytes()))
    ctx = AppContext(load_config(FAKES_CONFIG), SimpleNamespace(published=lambda: state), tiles_dir=tmp_path)
    server = make_server("127.0.0.1", 0, create_app(ctx), threaded=True)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        page = chromium_browser.new_page(viewport={"width": 1400, "height": 900})
        errors = []
        page.on("pageerror", lambda error: errors.append(str(error)))
        page.goto(f"http://127.0.0.1:{server.server_port}/")
        status = page.locator(".map-status")
        expect(status).to_have_text("z18 · Grid only · no cached imagery")
        expect(page.locator(".map-grid").first).to_be_visible()
        expect(page.locator(".leaflet-overlay-pane path").first).to_be_visible()
        expect(page.locator(".leaflet-control-scale-line")).to_contain_text("m")
        page.locator(".leaflet-control-zoom-in").click()
        expect(status).to_contain_text("z19 ·")
        with page.expect_response("**/api/state"):
            pass
        expect(status).to_contain_text("z19 ·")
        page.get_by_role("button", name="Fit field").click()
        expect(status).to_contain_text("z18 ·")

        # A detailed cache for another region must not count as coverage here.
        elsewhere = tmp_path / "18" / "1" / "1.png"
        elsewhere.parent.mkdir(parents=True)
        elsewhere.write_bytes(b"other region")
        page.reload()
        expect(status).to_have_text("z18 · Grid · no imagery at center")

        # The fixture center is in the third column and first row of this
        # parent tile's 4x4 descendants. Only that region is green.
        image = page.evaluate("""() => {
          const c = document.createElement('canvas');
          c.width = c.height = 256;
          const ctx = c.getContext('2d');
          ctx.fillStyle = '#00ff00';
          ctx.fillRect(128, 0, 64, 64);
          return c.toDataURL().split(',')[1];
        }""")
        parent = tmp_path / "16" / "59922" / "39658.png"
        parent.parent.mkdir(parents=True)
        parent.write_bytes(base64.b64decode(image))
        page.reload()
        expect(status).to_have_text("z18 · Center · z16 imagery ×4")
        tile = page.locator('[data-xyz="239690/158632/18"]')
        expect(tile).to_be_visible()
        assert tile.evaluate("t => [...t.getContext('2d').getImageData(128, 128, 1, 1).data]") == [0, 255, 0, 255]

        # With only z16 cached, Leaflet scales a single native tile, even
        # when an operator zooms in. Zooming past the cache must not go blank.
        elsewhere.unlink()
        page.reload()
        expect(status).to_have_text("z18 · Center · z16 imagery ×4")
        expect(page.locator('[data-xyz="59922/39658/16"]')).to_be_visible()
        page.locator(".leaflet-control-zoom-in").click()
        expect(status).to_have_text("z19 · Center · z16 imagery ×8")
        assert not errors
        page.close()
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)
