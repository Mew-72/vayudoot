"""Shared fixtures: free UDP ports, fake fleets over UDP, a started Fleet, a controllable clock."""
from __future__ import annotations

import dataclasses
from contextlib import ExitStack
import shutil
import socket
import subprocess
import threading
import time
from pathlib import Path

import os
os.environ.setdefault("MAVLINK20", "1")
import pytest  # noqa: E402
from pymavlink.dialects.v20 import ardupilotmega as mavlink2  # noqa: E402

from fake_autopilot import FakeAutopilot  # noqa: E402
from gcs.config import load_config  # noqa: E402
from gcs.fleet import Fleet  # noqa: E402
from gcs.vehicle import LinkStatus  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
FAKES_CONFIG = ROOT / "gcs_config.fakes.json"
FIXTURES = Path(__file__).resolve().parent / "fixtures"
BASE_HOME = (-35.363261, 149.165230)


def free_udp_ports(count: int) -> list[int]:
    # Hold earlier binds until the whole fleet has distinct port numbers.
    with ExitStack() as stack:
        ports = []
        for _ in range(count):
            sock = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
            sock.bind(("127.0.0.1", 0))
            ports.append(sock.getsockname()[1])
        return ports


def free_udp_port() -> int:
    return free_udp_ports(1)[0]


def wait_for(pred, timeout: float = 5.0, interval: float = 0.05) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(interval)
    return bool(pred())


class FakeClock:
    def __init__(self, t: float = 1000.0):
        self.now = t

    def __call__(self) -> float:
        return self.now

    def advance(self, dt: float) -> float:
        self.now += dt
        return self.now


class UdpMav:
    """A raw MAVLink endpoint sending to a GCS udpin port from its own ephemeral port (companion / intruder)."""

    def __init__(self, port: int, sysid: int, compid: int):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        dest = ("127.0.0.1", port)
        sock = self.sock

        class _W:
            def write(self, buf):
                sock.sendto(bytes(buf), dest)

        self.mav = mavlink2.MAVLink(_W(), srcSystem=sysid, srcComponent=compid)

    def close(self):
        self.sock.close()


def fakes_config(ports: list[int], **gcs_changes):
    cfg = load_config(FAKES_CONFIG)
    drones = tuple(dataclasses.replace(d, connection=f"udpin:127.0.0.1:{p}") for d, p in zip(cfg.drones, ports))
    gcs = dataclasses.replace(cfg.gcs, **gcs_changes) if gcs_changes else cfg.gcs
    return dataclasses.replace(cfg, drones=drones, gcs=gcs)


def home_for(i: int):
    import math
    lat, lon = BASE_HOME
    return lat, lon + i * 1.2 / (111320.0 * math.cos(math.radians(lat)))


@pytest.fixture
def chromium_browser():
    """Optional, isolated browser. An explicit binary takes precedence over Playwright and PATH."""
    pw = pytest.importorskip("playwright.sync_api")
    with pw.sync_playwright() as driver:
        path = os.environ.get("CHROMIUM_EXECUTABLE")
        try:
            browser = driver.chromium.launch(executable_path=path)
        except pw.Error as error:
            if path or "Executable doesn't exist" not in str(error):
                raise
            # A distro launcher can remain on PATH after the binary has been removed.
            for name in ("chromium", "google-chrome"):
                candidate = shutil.which(name)
                if not candidate:
                    continue
                probe = subprocess.run([candidate, "--version"], capture_output=True, timeout=10)
                if probe.returncode == 0:
                    browser = driver.chromium.launch(executable_path=candidate)
                    break
            else:
                pytest.skip("No Chromium available. Run python -m playwright install chromium")
        with browser:
            yield browser


@pytest.fixture
def fake_fleet():
    """Factory: fake_fleet(n=3, time_scale=1.0) -> (fakes, GcsConfig with substituted ports). Fakes stopped after."""
    started = []

    def make(n: int = 3, time_scale: float = 1.0, **fake_kw):
        ports = free_udp_ports(n)
        cfg = fakes_config(ports)
        cfg = dataclasses.replace(cfg, drones=cfg.drones[:n])
        fakes = []
        for i, (d, p) in enumerate(zip(cfg.drones, ports)):
            f = FakeAutopilot(d.sysid, p, home=home_for(i), time_scale=time_scale, **fake_kw).start()
            started.append(f)
            fakes.append(f)
        return fakes, cfg

    yield make
    for f in started:
        f.stop()


@pytest.fixture
def fleet(fake_fleet):
    """A started Fleet connected to 3 fakes (sysids 1..3); waits up to 10 s for every link to be OK."""
    fakes, cfg = fake_fleet(3)
    fl = Fleet(cfg)
    fl.start()
    try:
        assert wait_for(lambda: all(s.link_status == LinkStatus.OK for s in fl.snapshots().values()), 10.0), \
            {k: v.link_status for k, v in fl.snapshots().items()}
        fl.fakes = fakes
        fl.cfg = cfg
        yield fl
    finally:
        fl.close()


@pytest.fixture(scope="session", autouse=True)
def check_worker_cleanup():
    """Catch leaked workers after all test fixtures have torn down in CI."""
    if not os.environ.get("CHECK_TEST_WORKERS"):
        yield
        return

    import psutil

    process = psutil.Process()
    initial_threads = set(threading.enumerate())
    initial_children = set(process.children(recursive=True))
    yield

    def survivors():
        threads = [t.name for t in threading.enumerate() if t not in initial_threads]
        children = [p.pid for p in process.children(recursive=True) if p not in initial_children]
        return threads, children

    assert wait_for(lambda: survivors() == ([], []), timeout=3), survivors()
