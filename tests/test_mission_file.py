"""Mission boundary files (brief task 4): one fixture per format, plus bad/self-intersecting/oversized inputs."""
import io
import json
import zipfile
from pathlib import Path

import pytest

from geo import LocalFrame
from gcs import mission_file as mf
from gcs.mission_file import MissionFileError, parse_mission_file, validate_boundary

FIX = Path(__file__).resolve().parent / "fixtures" / "missions"
SQUARE = [(-35.363553, 149.164679), (-35.363553, 149.165781), (-35.362969, 149.165781), (-35.362969, 149.164679)]
HOME = (-35.363261, 149.165230)


def load(name):
    return parse_mission_file(name, (FIX / name).read_bytes())


def assert_square(m):
    assert len(m.boundary_ll) == 4
    for (a, b), (c, d) in zip(m.boundary_ll, SQUARE):
        assert a == pytest.approx(c, abs=1e-9) and b == pytest.approx(d, abs=1e-9)
    assert m.area_m2 / 10_000 == pytest.approx(0.65, abs=0.01)


@pytest.mark.parametrize("name,fmt", [("square.waypoints", "waypoints"), ("square_fence.waypoints", "waypoints"),
                                      ("square.poly", "poly"), ("square.kml", "kml"), ("square.geojson", "geojson"),
                                      ("square.csv", "csv"), ("square_noheader.csv", "csv")])
def test_every_format_parses_to_the_same_square(name, fmt):
    m = load(name)
    assert m.source_format == fmt and m.name == name
    assert_square(m)


def test_kmz_from_zipped_kml():
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("doc.kml", (FIX / "square.kml").read_bytes())
        z.writestr("files/readme.txt", "x")
    m = parse_mission_file("field.KMZ", buf.getvalue())
    assert m.source_format == "kmz"
    assert_square(m)


def test_kmz_without_doc_kml_uses_first_kml():
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w") as z:
        z.writestr("area/field.kml", (FIX / "square.kml").read_bytes())
    assert_square(parse_mission_file("x.kmz", buf.getvalue()))


def test_waypoints_home_and_fence_rows_preferred():
    m = load("square_fence.waypoints")
    assert m.home_ll == HOME
    assert any("5001" in w for w in m.warnings)
    assert load("square.waypoints").home_ll == HOME


def test_txt_accepted_only_with_qgc_header():
    data = (FIX / "square.waypoints").read_bytes()
    assert_square(parse_mission_file("mission.txt", data))
    with pytest.raises(MissionFileError) as e:
        parse_mission_file("notes.txt", b"hello")
    assert e.value.code == "UNSUPPORTED_FORMAT"


def test_poly_closing_duplicate_dropped():
    m = load("square.poly")
    assert m.boundary_ll[0] != m.boundary_ll[-1]


def test_noheader_csv_swap_warning():
    m = load("square_noheader.csv")
    assert any("swapped" in w for w in m.warnings)
    assert not load("square.csv").warnings


def test_bowtie_self_intersecting():
    with pytest.raises(MissionFileError) as e:
        load("bowtie.geojson")
    assert e.value.code == "SELF_INTERSECTING" and "Self-intersection" in e.value.detail


def test_too_big():
    with pytest.raises(MissionFileError) as e:
        load("too_big.kml")
    assert e.value.code == "AREA_TOO_LARGE"


def test_two_points():
    with pytest.raises(MissionFileError) as e:
        load("two_points.csv")
    assert e.value.code == "TOO_FEW_POINTS"


def test_bad_coordinate():
    with pytest.raises(MissionFileError) as e:
        parse_mission_file("x.poly", b"91 149.1\n-35.1 149.2\n-35.2 149.2\n")
    assert e.value.code == "BAD_COORDINATE"
    with pytest.raises(MissionFileError) as e:
        parse_mission_file("x.csv", b"lat,lon\n-35,181\n-35.1,149\n-35.2,149.1\n")
    assert e.value.code == "BAD_COORDINATE"


def test_unsupported_extension():
    with pytest.raises(MissionFileError) as e:
        parse_mission_file("brief.docx", b"PK..")
    assert e.value.code == "UNSUPPORTED_FORMAT"
    with pytest.raises(MissionFileError) as e:
        parse_mission_file("noext", b"1 2")
    assert e.value.code == "UNSUPPORTED_FORMAT"


def test_file_too_large():
    with pytest.raises(MissionFileError) as e:
        parse_mission_file("big.geojson", b" " * (6 * 1024 * 1024))
    assert e.value.code == "FILE_TOO_LARGE"


@pytest.mark.parametrize("decl", [b'<!DOCTYPE kml [<!ENTITY a "aaaa">]>', b'<!ENTITY x SYSTEM "file:///etc/passwd">'])
def test_kml_doctype_entity_rejected(decl):
    data = (FIX / "square.kml").read_bytes().replace(b"<kml", decl + b"\n<kml", 1)
    with pytest.raises(MissionFileError) as e:
        parse_mission_file("x.kml", data)
    assert e.value.code == "UNSAFE_XML"


def test_kmz_zip_bomb_rejected():
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("doc.kml", b" " * (21 * 1024 * 1024))      # compresses to a few KB
    assert len(buf.getvalue()) < mf.MAX_FILE_BYTES
    with pytest.raises(MissionFileError) as e:
        parse_mission_file("bomb.kmz", buf.getvalue())
    assert e.value.code == "FILE_TOO_LARGE"


def test_kmz_not_a_zip():
    with pytest.raises(MissionFileError) as e:
        parse_mission_file("x.kmz", b"not a zip")
    assert e.value.code == "PARSE_ERROR"


def test_l_shape_non_convex_warning():
    m = load("L_shape.geojson")
    assert any("non-convex" in w for w in m.warnings)
    assert 2.0 < m.area_m2 / 10_000 < 3.0


def _square_m(side_m, lat0=-35.3632, lon0=149.1652):
    f = LocalFrame(lat0, lon0)
    h = side_m / 2
    return [f.to_ll(x, y) for x, y in [(-h, -h), (h, -h), (h, h), (-h, h)]]


def test_area_tolerance_band():
    area, warnings = validate_boundary(_square_m(324.0))           # 10.5 ha: warning, not error
    assert 10.0 < area / 10_000 < 11.5 and any("above the 10 ha" in w for w in warnings)
    with pytest.raises(MissionFileError) as e:
        validate_boundary(_square_m(345.0))                         # 11.9 ha
    assert e.value.code == "AREA_TOO_LARGE"
    _, warnings = validate_boundary(_square_m(40.0))                 # 0.16 ha
    assert any("very small" in w for w in warnings)


def test_many_vertices_warning():
    import math
    f = LocalFrame(-35.3632, 149.1652)
    ring = [f.to_ll(100 * math.cos(2 * math.pi * i / 120), 100 * math.sin(2 * math.pi * i / 120)) for i in range(120)]
    _, warnings = validate_boundary(ring)
    assert any("120 vertices" in w for w in warnings)


def test_geojson_multipolygon_largest_and_bad_json():
    small = [[149.1652, -35.3632], [149.1653, -35.3632], [149.1653, -35.3633], [149.1652, -35.3632]]
    big = [[lo, la] for la, lo in SQUARE + SQUARE[:1]]
    doc = {"type": "MultiPolygon", "coordinates": [[small], [big]]}
    m = parse_mission_file("x.json", json.dumps(doc).encode())
    assert_square(m)
    assert any("largest" in w for w in m.warnings)
    with pytest.raises(MissionFileError) as e:
        parse_mission_file("x.geojson", b"{not json")
    assert e.value.code == "PARSE_ERROR"
    with pytest.raises(MissionFileError) as e:
        parse_mission_file("x.geojson", b'{"type": "Point", "coordinates": [1, 2]}')
    assert e.value.code == "PARSE_ERROR"


def test_csv_header_without_lat_lon_columns():
    with pytest.raises(MissionFileError) as e:
        parse_mission_file("x.csv", b"a,b\n1,2\n3,4\n5,6\n")
    assert e.value.code == "PARSE_ERROR"


def test_waypoints_bad_header():
    with pytest.raises(MissionFileError) as e:
        parse_mission_file("x.waypoints", b"hello\n1 2 3\n")
    assert e.value.code == "PARSE_ERROR"
