"""Read-only diagnostics. Inputs are immutable snapshots, never vehicle links."""
import math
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


def _placement(frame, center, settings):
    angle = math.radians(settings["pad_bearing_deg"])
    c, s = math.cos(angle), math.sin(angle)
    half = settings["pad_side_ft"] * 0.3048 / 2
    corners = []
    if center is not None:
        for u, v in ((-half, -half), (half, -half), (half, half), (-half, half)):
            corners.append(frame.to_ll(center[0] + c*u + s*v, center[1] - s*u + c*v))
    return {"corners": corners, "side_ft": settings["pad_side_ft"], "bearing": settings["pad_bearing_deg"],
            "source": "fixed" if settings["pad_lat"] is not None else "estimated" if corners else "unknown"}


def _pad_item(snap, plan, settings, position_error):
    label = "GPS placement (advisory)"
    if position_error or plan.pad_xy is None:
        return CheckItem("near_pad", label, "warn", position_error or "No pad center available")
    x, y = plan.areas.frame.to_xy(snap.lat, snap.lon)
    dx, dy = x - plan.pad_xy[0], y - plan.pad_xy[1]
    angle = math.radians(settings["pad_bearing_deg"])
    c, s = math.cos(angle), math.sin(angle)
    # Inverse rotation into the square's local axes. Both must lie within the half-width.
    u, v = abs(c*dx - s*dy), abs(s*dx + c*dy)
    half = settings["pad_side_ft"] * 0.3048 / 2
    inside = max(u, v) <= half + 1e-6
    detail = f"{'Inside' if inside else 'Outside'} · offsets {u:.2f} / {v:.2f} m (limit {half:.4f} m per axis)"
    return CheckItem("near_pad", label, "pass" if inside else "warn", detail)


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
              "in_fence": position}
    items = check_state(snap, d, settings, plan)
    for index, item in enumerate(items):
        if item.id == "near_pad":
            items[index] = _pad_item(snap, plan, settings, position)
        elif errors.get(item.id):
            items[index] = replace(item, status="fail", detail=errors[item.id])
    return items


def evaluate(cfg, snaps, plan, settings):
    # Loaded plans have no launch pad. Derive it locally without mutating the mission.
    limit = cfg.gcs.link_stale_s
    errors = {d.id: _link_error(d, snaps.get(d.id), limit) for d in cfg.drones}
    homes = {d.id: snaps[d.id].home for d in cfg.drones if not errors[d.id] and snaps[d.id].home}
    if settings["pad_lat"] is not None:
        ll = settings["pad_lat"], settings["pad_lon"]
        xy = plan.areas.frame.to_xy(*ll)
    else:
        ll, xy = pad_center(plan.areas, homes)
    local = replace(plan, pad_ll=ll, pad_xy=xy)
    checks = {}
    for d in cfg.drones:
        if errors[d.id]:
            items = [CheckItem("link", "Link and sysid", "fail", errors[d.id])]
        else:
            items = _items(d, snaps[d.id], local, settings, limit)
        checks[d.id] = checklist_of(d.id, items)
    return checks, _placement(plan.areas.frame, xy, settings)


def summary(checklists):
    counts = Counter(i.status for c in checklists.values() for i in c.items)
    status = next((s for s in ("fail", "pending", "warn", "pass") if counts[s]), "pending")
    return {"status": status, "counts": dict(counts)}


def statuses(checklists):
    return {(k, i.id): i.status for k, c in checklists.items() for i in c.items}
