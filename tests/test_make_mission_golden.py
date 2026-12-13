"""make_mission.py keeps its CLI and byte-identical outputs after the planning code moved to gcs/planner.py."""
import hashlib
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
GOLDEN = ROOT / "tests" / "golden" / "make_mission_sitl"
# SHA256 of the pre-refactor baseline (environment.md); deterministic, no timestamps
SHA256 = {
    "fence.poly": "A0837D74BC3CA430FEBB07098585129690D6B05BD523B3F50BFAE89EF1DA3A7E",
    "mission.json": "2ADE02F2D4153B21452810AE289A0909B341BBBBBF2805DD940D9C4726DC5F2C",
    "mission.waypoints": "F766327C0038CD6998F6CA5F6EA22DEEFD924CCCF5DC8059F01851CB1E1AB7D8",
    "preview.geojson": "8FB2C72AB2E9793E565A4A940596338B1706FA363C7B790E949FB6A9660B28BA",
}


def _sha(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest().upper()


def test_golden_files_are_the_baseline():
    assert {p.name for p in GOLDEN.iterdir()} == set(SHA256)
    for name, digest in SHA256.items():
        assert _sha(GOLDEN / name) == digest, name


def test_make_mission_outputs_unchanged(tmp_path):
    out = tmp_path / "out"
    res = subprocess.run([sys.executable, str(ROOT / "make_mission.py"), str(ROOT / "sitl_test_field.json"),
                          "--out", str(out)], cwd=tmp_path, capture_output=True, text=True)
    assert res.returncode == 0, res.stderr
    assert "Waypoints 6 | path 299 m" in res.stdout
    assert {p.name for p in out.iterdir()} == set(SHA256)
    # The pinned Windows fixtures are raw CRLF bytes. The CLI writes in native
    # text mode. Translate only the reference so mixed or doubled CRs still fail.
    for name in SHA256:
        reference = (GOLDEN / name).read_bytes()
        expected = reference.replace(b"\r\n", os.linesep.encode("ascii"))
        assert (out / name).read_bytes() == expected, name


def test_make_mission_does_not_load_pymavlink():
    code = ("import sys, runpy; sys.argv = ['make_mission.py', '--help']\n"
            "try:\n    runpy.run_path('make_mission.py', run_name='__main__')\nexcept SystemExit:\n    pass\n"
            "print('pymavlink' in sys.modules)")
    res = subprocess.run([sys.executable, "-c", code], cwd=ROOT, capture_output=True, text=True)
    assert res.stdout.strip().splitlines()[-1] == "False", res.stderr
