"""Every module that imports pymavlink must select MAVLink 2 first (DEBUG_FLOAT_ARRAY has no MAVLink 1 form)."""
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DIRS = [ROOT, ROOT / "gcs", ROOT / "companion", ROOT / "tools", ROOT / "tests"]
IMPORT_RE = re.compile(r"^\s*(from\s+pymavlink\b|import\s+pymavlink\b)", re.M)
SETDEFAULT = 'os.environ.setdefault("MAVLINK20", "1")'


def _files():
    for d in DIRS:
        if d.is_dir():
            yield from sorted(d.glob("*.py"))


def test_setdefault_precedes_first_pymavlink_import():
    checked, bad = [], []
    for p in _files():
        text = p.read_text(encoding="utf-8")
        m = IMPORT_RE.search(text)
        if not m:
            continue
        checked.append(p.name)
        pos = text.find(SETDEFAULT)
        if pos < 0 or pos > m.start():
            bad.append(str(p.relative_to(ROOT)))
    assert bad == []
    assert {"fake_autopilot.py", "vehicle.py", "conftest.py", "fc.py", "mission_io.py"} <= set(checked)


def test_no_hard_assignment_of_mavlink20():
    needle = re.compile(r"os\.environ\[\s*[\"']MAVLINK20[\"']\s*\]\s*=")
    for p in _files():
        assert needle.search(p.read_text(encoding="utf-8")) is None, p.name
