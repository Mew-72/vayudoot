"""gcs_config.json loader and validation (design section 5).

The config describes the fixed hardware of the fleet: one entry per drone (role, MAVLink connection,
expected SYSID_THISMAV, kits, servo, video URLs), the GCS web server, the offline tile sources and the
scout camera. Mission settings (altitudes, speeds, margins ...) live in gcs/settings.py, not here.

Any problem raises ConfigError with the JSON path of the offending value, e.g.
``drones[1].servo.hold_pwm: must be an int in 800..2200``.
"""
from __future__ import annotations

import json
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Any
from urllib.parse import urlparse

ID_RE = re.compile(r"^[A-Za-z][A-Za-z0-9_]{0,15}$")
BAUDS = (9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600)
URL_SCHEMES = ("http", "https", "rtsp", "udp")
TILE_EXTS = ("jpg", "png")
ROLES = ("scout", "delivery")


class ConfigError(ValueError):
    """Fatal configuration problem; message starts with the JSON path."""


@dataclass(frozen=True)
class GcsSection:
    host: str = "127.0.0.1"
    port: int = 8000
    sysid: int = 255
    compid: int = 190
    session_root: str = "."
    link_stale_s: float = 3.0


@dataclass(frozen=True)
class TileSource:
    name: str
    url: str
    ext: str
    max_zoom: int
    attribution: str


@dataclass(frozen=True)
class TilesSection:
    dir: str
    default_source: str
    sources: dict          # name -> TileSource


@dataclass(frozen=True)
class ServoConfig:
    channel: int
    hold_pwm: int
    release_pwm: int
    kit_channels: tuple[int, ...] | None = None


@dataclass(frozen=True)
class DroneConfig:
    id: str
    name: str
    role: str
    connection: str
    baud: int
    sysid: int
    color: str
    compid: int = 1
    companion_compid: int = 191
    kit_capacity: int = 0
    battery_cells: int = 0
    servo: ServoConfig | None = None
    video_url: str | None = None
    detection_url: str | None = None


@dataclass(frozen=True)
class GcsConfig:
    gcs: GcsSection
    tiles: TilesSection
    camera: dict
    drones: tuple[DroneConfig, ...]
    base_dir: str = "."           # directory of the config file; relative paths resolve against it

    def drone(self, drone_id: str) -> DroneConfig:
        for d in self.drones:
            if d.id == drone_id:
                return d
        raise KeyError(drone_id)

    def resolve(self, path: str) -> Path:
        p = Path(path)
        return p if p.is_absolute() else Path(self.base_dir) / p

    @property
    def tiles_dir(self) -> Path:
        return self.resolve(self.tiles.dir)


# ---------------------------------------------------------------------------------------------- helpers
def _is_int(v: Any) -> bool:
    return isinstance(v, int) and not isinstance(v, bool)


def _is_num(v: Any) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool)


def _int(obj: dict, key: str, path: str, lo: int, hi: int, default: Any = ...) -> int:
    if key not in obj:
        if default is ...:
            raise ConfigError(f"{path}.{key}: missing")
        return default
    v = obj[key]
    if not _is_int(v) or not lo <= v <= hi:
        raise ConfigError(f"{path}.{key}: must be an int in {lo}..{hi} (got {v!r})")
    return v


def _str(obj: dict, key: str, path: str, default: Any = ..., allow_empty: bool = False) -> str:
    if key not in obj:
        if default is ...:
            raise ConfigError(f"{path}.{key}: missing")
        return default
    v = obj[key]
    if not isinstance(v, str) or (not allow_empty and not v.strip()):
        raise ConfigError(f"{path}.{key}: must be a non-empty string (got {v!r})")
    return v


def _url(obj: dict, key: str, path: str) -> str | None:
    v = obj.get(key)
    if v is None:
        return None
    if not isinstance(v, str) or urlparse(v).scheme not in URL_SCHEMES:
        raise ConfigError(f"{path}.{key}: must be null or a URL with scheme in {URL_SCHEMES} (got {v!r})")
    return v


def _obj(v: Any, path: str) -> dict:
    if not isinstance(v, dict):
        raise ConfigError(f"{path}: must be an object")
    return v


# ---------------------------------------------------------------------------------------------- sections
def _gcs(raw: dict) -> GcsSection:
    g = _obj(raw.get("gcs", {}), "gcs")
    stale = g.get("link_stale_s", 3.0)
    if not _is_num(stale) or not 0.5 <= stale <= 60:
        raise ConfigError(f"gcs.link_stale_s: must be a number in 0.5..60 (got {stale!r})")
    return GcsSection(host=_str(g, "host", "gcs", "127.0.0.1"), port=_int(g, "port", "gcs", 1, 65535, 8000),
                      sysid=_int(g, "sysid", "gcs", 1, 255, 255), compid=_int(g, "compid", "gcs", 1, 255, 190),
                      session_root=_str(g, "session_root", "gcs", "."), link_stale_s=float(stale))


def _tiles(raw: dict) -> TilesSection:
    t = _obj(raw.get("tiles"), "tiles")
    srcs_raw = _obj(t.get("sources"), "tiles.sources")
    sources = {}
    for name, s in srcs_raw.items():
        p = f"tiles.sources.{name}"
        s = _obj(s, p)
        ext = s.get("ext")
        if ext not in TILE_EXTS:
            raise ConfigError(f"{p}.ext: must be one of {TILE_EXTS} (got {ext!r})")
        url = _str(s, "url", p, allow_empty=True)
        if url and urlparse(url).scheme not in ("http", "https"):
            raise ConfigError(f"{p}.url: must be empty or an http(s) URL template")
        sources[name] = TileSource(name=name, url=url, ext=ext, max_zoom=_int(s, "max_zoom", p, 0, 22),
                                   attribution=_str(s, "attribution", p, "", allow_empty=True))
    default = _str(t, "default_source", "tiles")
    if default not in sources:
        raise ConfigError(f"tiles.default_source: {default!r} is not in tiles.sources")
    return TilesSection(dir=_str(t, "dir", "tiles", "tiles"), default_source=default, sources=sources)


def _camera(raw: dict) -> dict:
    c = _obj(raw.get("camera"), "camera")
    hfov = c.get("hfov_deg")
    if not _is_num(hfov) or not 1 <= hfov <= 179:
        raise ConfigError(f"camera.hfov_deg: must be a number in 1..179 (got {hfov!r})")
    _int(c, "width", "camera", 1, 100000)
    _int(c, "height", "camera", 1, 100000)
    return dict(c)


def _servo(raw: Any, path: str, kit_capacity: int) -> ServoConfig:
    s = _obj(raw, path)
    channel = _int(s, "channel", path, 1, 16)
    hold = _int(s, "hold_pwm", path, 800, 2200)
    release = _int(s, "release_pwm", path, 800, 2200)
    if hold == release:
        raise ConfigError(f"{path}.release_pwm: must differ from hold_pwm")
    kc = s.get("kit_channels")
    if kc is not None:
        if not isinstance(kc, list) or len(kc) != kit_capacity:
            raise ConfigError(f"{path}.kit_channels: must be null or a list of length kit_capacity ({kit_capacity})")
        for i, ch in enumerate(kc):
            if not _is_int(ch) or not 1 <= ch <= 16:
                raise ConfigError(f"{path}.kit_channels[{i}]: must be an int in 1..16 (got {ch!r})")
        kc = tuple(kc)
    return ServoConfig(channel=channel, hold_pwm=hold, release_pwm=release, kit_channels=kc)


def _drone(raw: Any, i: int, gcs: GcsSection) -> DroneConfig:
    p = f"drones[{i}]"
    d = _obj(raw, p)
    did = d.get("id")
    if not isinstance(did, str) or not ID_RE.match(did):
        raise ConfigError(f"{p}.id: must match {ID_RE.pattern} (got {did!r})")
    role = d.get("role")
    if role not in ROLES:
        raise ConfigError(f"{p}.role: must be one of {ROLES} (got {role!r})")
    sysid = _int(d, "sysid", p, 1, 254)
    if sysid == gcs.sysid:
        raise ConfigError(f"{p}.sysid: must differ from gcs.sysid ({gcs.sysid})")
    baud = d.get("baud", 57600)
    if baud not in BAUDS or not _is_int(baud):
        raise ConfigError(f"{p}.baud: must be one of {BAUDS} (got {baud!r})")
    compid = _int(d, "compid", p, 1, 255, 1)
    comp_compid = _int(d, "companion_compid", p, 1, 255, 191)
    if comp_compid == compid:
        raise ConfigError(f"{p}.companion_compid: must differ from compid ({compid})")
    cells = _int(d, "battery_cells", p, 0, 14, 0)
    kit_capacity = 0
    servo = None
    if role == "delivery":
        kit_capacity = _int(d, "kit_capacity", p, 1, 10)
        if d.get("servo") is None:
            raise ConfigError(f"{p}.servo: required for a delivery drone")
        servo = _servo(d["servo"], f"{p}.servo", kit_capacity)
    return DroneConfig(id=did, name=_str(d, "name", p, did), role=role, connection=_str(d, "connection", p),
                       baud=baud, sysid=sysid, color=_str(d, "color", p, "#888888"), compid=compid,
                       companion_compid=comp_compid, kit_capacity=kit_capacity, battery_cells=cells, servo=servo,
                       video_url=_url(d, "video_url", p), detection_url=_url(d, "detection_url", p))


def config_from_dict(raw: dict, base_dir: str = ".") -> GcsConfig:
    raw = _obj(raw, "$")
    gcs = _gcs(raw)
    tiles = _tiles(raw)
    camera = _camera(raw)
    drones_raw = raw.get("drones")
    if not isinstance(drones_raw, list) or not drones_raw:
        raise ConfigError("drones: must be a non-empty list")
    drones = tuple(_drone(d, i, gcs) for i, d in enumerate(drones_raw))
    seen_ids, seen_sysids = set(), set()
    for i, d in enumerate(drones):
        if d.id in seen_ids:
            raise ConfigError(f"drones[{i}].id: duplicate id {d.id!r}")
        if d.sysid in seen_sysids:
            raise ConfigError(f"drones[{i}].sysid: duplicate sysid {d.sysid}")
        seen_ids.add(d.id)
        seen_sysids.add(d.sysid)
    n_scout = sum(d.role == "scout" for d in drones)
    if n_scout != 1:
        raise ConfigError(f"drones: exactly one scout required (found {n_scout})")
    if not any(d.role == "delivery" for d in drones):
        raise ConfigError("drones: at least one delivery drone required")
    return GcsConfig(gcs=gcs, tiles=tiles, camera=camera, drones=drones, base_dir=str(base_dir))


def load_config(path: str | Path) -> GcsConfig:
    path = Path(path)
    try:
        raw = json.loads(path.read_text(encoding="utf-8"))
    except OSError as e:
        raise ConfigError(f"$: cannot read {path}: {e}") from e
    except json.JSONDecodeError as e:
        raise ConfigError(f"$: {path} is not valid JSON: {e}") from e
    return config_from_dict(raw, base_dir=str(path.resolve().parent))
