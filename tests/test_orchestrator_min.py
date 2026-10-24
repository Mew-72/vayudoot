import time

import pytest

from conftest import wait_for
from gcs.orchestrator import OpResult, Orchestrator, link_health
from gcs.published import MissionState, PublishedState
from gcs.vehicle import LinkStatus


def test_link_health_mapping():
    assert link_health(LinkStatus.OK) == "ok"
    assert link_health(LinkStatus.STALE) == "stale"
    for s in (LinkStatus.LOST, LinkStatus.PORT_ERROR, LinkStatus.SYSID_MISMATCH, LinkStatus.CONNECTING):
        assert link_health(s) == "lost"


@pytest.mark.integration
def test_tick_publishes_snapshots_and_trails(fleet):
    orch = Orchestrator(fleet.cfg, fleet)
    first = orch.published()
    assert isinstance(first, PublishedState) and first.mission.state == MissionState.IDLE
    assert wait_for(lambda: all(s.lat is not None for s in fleet.snapshots().values()), 3.0)
    orch.tick(now=100.0)
    pub = orch.published()
    assert pub is not first
    assert set(pub.snaps) == {"scout", "deliveryA", "deliveryB"}
    assert pub.health == {"scout": "ok", "deliveryA": "ok", "deliveryB": "ok"}
    assert all(pub.commandable.values())
    assert all(len(tr) == 1 for tr in pub.trails.values())
    orch.tick(now=100.5)                       # < 1 s later: no new trail point
    assert all(len(tr) == 1 for tr in orch.published().trails.values())
    orch.tick(now=101.1)
    assert all(len(tr) == 2 for tr in orch.published().trails.values())
    for i in range(200):
        orch.tick(now=102.0 + i)
    assert all(len(tr) == 120 for tr in orch.published().trails.values())


@pytest.mark.integration
def test_health_follows_link(fleet):
    fleet.links["deliveryB"].stale_s = 0.5
    fleet.fakes[2].pause()
    orch = Orchestrator(fleet.cfg, fleet)
    assert wait_for(lambda: (orch.tick(), orch.published().health["deliveryB"])[1] == "stale", 3.0)
    assert orch.published().health["scout"] == "ok"


@pytest.mark.integration
def test_control_thread_and_inbox(fleet):
    orch = Orchestrator(fleet.cfg, fleet, tick_hz=20.0)
    orch.start()
    try:
        t0 = orch.published().t
        assert wait_for(lambda: orch.published().t > t0 and orch.published().snaps, 2.0)
        res = orch.call("no_such_op")
        assert isinstance(res, OpResult) and res.ok is False and res.code == 400
        orch._handlers["echo"] = lambda **kw: OpResult(True, 200, "ok", kw)
        assert orch.call("echo", {"a": 1}).data == {"a": 1}
    finally:
        orch.stop()


def test_call_times_out_as_pending_without_thread():
    class NoFleet:
        def snapshots(self):
            return {}

    from pathlib import Path
    from gcs.config import load_config
    cfg = load_config(Path(__file__).resolve().parent.parent / "gcs_config.json")
    orch = Orchestrator(cfg, NoFleet())
    t = time.monotonic()
    res = orch.call("anything", timeout=0.2)            # no control thread: stays queued
    assert res.code == 202 and res.data["pending"] is True and res.data["op_id"] and time.monotonic() - t < 1.0
    orch.tick()                                          # executed later, never dropped
    assert orch._inbox.empty()


def test_tick_survives_fleet_exception():
    class Boom:
        def snapshots(self):
            raise RuntimeError("boom")

    from pathlib import Path
    from gcs.config import load_config
    cfg = load_config(Path(__file__).resolve().parent.parent / "gcs_config.json")
    orch = Orchestrator(cfg, Boom())
    before = orch.published()
    orch.tick()
    assert orch.published() is before and orch._errors == 1
