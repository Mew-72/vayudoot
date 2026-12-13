"""Read-only diagnostics. Inputs are immutable snapshots, never vehicle links."""
from collections import Counter
from dataclasses import replace

from gcs.planner import pad_center
from gcs.preflight import CheckItem, check_state, checklist_of
from gcs.vehicle import LinkStatus


def _age_error(label, age, limit):
    if age is None:
        return f"No {label} telemetry"
    if age > limit:
        return f"Stale {label} ({age:.1f} s old, maximum {limit:g} s)"
    return None


def _link_error(d, snap, limit):
    if snap is None:
        return "No vehicle telemetry"
    if snap.link_status == LinkStatus.SYSID_MISMATCH or (
            snap.link_status == LinkStatus.OK and snap.sysid_seen != d.sysid):
        return f"Received sysid {snap.sysid_seen}, expected {d.sysid}"
    if snap.link_status != LinkStatus.OK:
        age = "" if snap.link_age_s is None else f", last heartbeat {snap.link_age_s:.1f} s ago"
        return f"Link {snap.link_status.value}{age}"
    return _age_error("heartbeat", snap.link_age_s, limit)


def _items(d, snap, plan, settings, limit):
    position = _age_error("position", snap.pos_age_s, limit)
    if snap.lat is None or snap.lon is None:
        position = "No position telemetry"
        snap = replace(snap, lat=None)
    status = _age_error("system status", snap.status_age_s, limit)
    gps = _age_error("GPS", snap.gps_age_s, limit)
    if snap.sats == 255:
        gps = "Satellite count unavailable"
    errors = {"gps": gps, "battery": status, "rc_failsafe": status,
              "in_fence": position, "near_pad": position}
    items = check_state(snap, d, settings, plan)
    return [replace(i, status="fail", detail=errors[i.id]) if errors.get(i.id) else i for i in items]


def evaluate(cfg, snaps, plan, settings):
    # Loaded plans have no launch pad. Derive it locally without mutating the mission.
    limit = cfg.gcs.link_stale_s
    errors = {d.id: _link_error(d, snaps.get(d.id), limit) for d in cfg.drones}
    homes = {d.id: snaps[d.id].home for d in cfg.drones if not errors[d.id] and snaps[d.id].home}
    ll, xy = pad_center(plan.areas, homes)
    local = replace(plan, pad_ll=ll, pad_xy=xy)
    checks = {}
    for d in cfg.drones:
        if errors[d.id]:
            items = [CheckItem("link", "Link and sysid", "fail", errors[d.id])]
        else:
            items = _items(d, snaps[d.id], local, settings, limit)
        checks[d.id] = checklist_of(d.id, items)
    return checks


def summary(checklists):
    counts = Counter(i.status for c in checklists.values() for i in c.items)
    status = next((s for s in ("fail", "pending", "warn", "pass") if counts[s]), "pending")
    return {"status": status, "counts": dict(counts)}


def statuses(checklists):
    return {(k, i.id): i.status for k, c in checklists.items() for i in c.items}
