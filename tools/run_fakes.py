"""Start one fake_autopilot.py process per drone in a GCS config (default gcs_config.fakes.json).

    python tools/run_fakes.py --config gcs_config.fakes.json [--time-scale 5] [--fw 4.7] [--record-dir out/fakes]

Each drone's connection must be udpin:HOST:PORT; the fake gets --sysid <drone sysid> --port PORT --host HOST.
Homes are spread 1.2 m apart east-west around the base home (one shared pad). The scout fake also gets
--companion-port 14561 (companion forwarding, used from G4 on). Ctrl+C stops all fakes.
"""
from __future__ import annotations

import argparse
import math
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

os.environ.setdefault("MAVLINK20", "1")
from gcs.config import ConfigError, load_config  # noqa: E402

BASE_HOME = (-35.363261, 149.165230)
HOME_SPACING_M = 1.2
COMPANION_PORT = 14561


def home_for(index: int, base=BASE_HOME) -> tuple[float, float]:
    lat, lon = base
    return lat, lon + index * HOME_SPACING_M / (111320.0 * math.cos(math.radians(lat)))


def udp_target(connection: str) -> tuple[str, int]:
    kind, _, rest = connection.partition(":")
    host, _, port = rest.rpartition(":")
    if kind != "udpin" or not port.isdigit():
        raise ConfigError(f"connection {connection!r}: run_fakes needs udpin:HOST:PORT connections")
    return host or "127.0.0.1", int(port)


def fake_commands(cfg, *, time_scale=None, fw=None, record_dir=None, base_home=BASE_HOME,
                  fake_companion=False) -> list[list[str]]:
    cmds = []
    for i, d in enumerate(cfg.drones):
        host, port = udp_target(d.connection)
        lat, lon = home_for(i, base_home)
        cmd = [sys.executable, str(ROOT / "fake_autopilot.py"), "--sysid", str(d.sysid), "--port", str(port),
               "--host", host, f"--home={lat:.7f},{lon:.7f}"]     # '=' form: a negative LAT is not an option
        if d.role == "scout":
            cmd += ["--companion-port", str(COMPANION_PORT)]
            if fake_companion:
                if host != "127.0.0.1":
                    raise ConfigError("--fake-companion requires a 127.0.0.1 scout listener")
                cmd += ["--fake-companion-id", str(d.companion_compid)]
        if time_scale is not None:
            cmd += ["--time-scale", str(time_scale)]
        if fw is not None:
            cmd += ["--fw", fw]
        if record_dir is not None:
            cmd += ["--record", str(Path(record_dir) / f"{d.id}.jsonl")]
        cmds.append(cmd)
    return cmds


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Run one fake autopilot per drone of a GCS config")
    ap.add_argument("--config", default=str(ROOT / "gcs_config.fakes.json"))
    ap.add_argument("--time-scale", type=float, default=None)
    ap.add_argument("--fw", choices=["4.6", "4.7"], default=None)
    ap.add_argument("--record-dir", default=None, help="each fake records received messages to DIR/<id>.jsonl")
    ap.add_argument("--fake-companion", action="store_true",
                    help="simulate the scout companion heartbeat on loopback only (no camera or detector)")
    a = ap.parse_args(argv)
    try:
        cfg = load_config(a.config)
        cmds = fake_commands(cfg, time_scale=a.time_scale, fw=a.fw, record_dir=a.record_dir,
                             fake_companion=a.fake_companion)
    except ConfigError as e:
        print(f"config error: {e}", file=sys.stderr)
        return 2
    if a.record_dir:
        Path(a.record_dir).mkdir(parents=True, exist_ok=True)
    procs = []
    try:
        for d, cmd in zip(cfg.drones, cmds):
            procs.append(subprocess.Popen(cmd + ["--quiet"]))
            print(f"started fake {d.id}: sysid {d.sysid} -> {d.connection} (pid {procs[-1].pid})", flush=True)
        while all(p.poll() is None for p in procs):
            time.sleep(0.5)
        print("a fake exited; stopping the others", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 0
    finally:
        for p in procs:
            if p.poll() is None:
                p.terminate()
        for p in procs:
            try:
                p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                p.kill()


if __name__ == "__main__":
    sys.exit(main())
