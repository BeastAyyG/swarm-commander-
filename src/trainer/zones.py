#!/usr/bin/env python3
"""
trainer/zones.py — Geofenced zones and degraded-comms regions
===============================================================
Defines static zones on the training range and a manager that watches
drone positions against them:

* "no_fly"        — entry by ANY drone is a violation
* "restricted"    — entry by HOSTILE drones is a violation (friendlies OK)
* "comms_degraded"— detection/command effectiveness reduced inside
* "gps_denied"    — navigation degraded inside (distinct kind, same effect API)

The manager emits ZONE_VIOLATION / COMMS_DEGRADED / COMMS_RESTORED on the
EventBus and exposes degradation_at() so the orchestrator can scale sensor
performance and add command latency inside degraded regions.

Coordinate frame: local 2-D + altitude, metres. East = +x, North = +y.
"""

import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from dataclasses import dataclass
from typing import Any, Dict, List

from trainer.common import EventBus, SimEvent, EventType, dist2d


# ── zone kinds (exact strings — part of the module contract) ──
NO_FLY = "no_fly"
RESTRICTED = "restricted"
COMMS_DEGRADED = "comms_degraded"
GPS_DENIED = "gps_denied"

ZONE_KINDS = (NO_FLY, RESTRICTED, COMMS_DEGRADED, GPS_DENIED)

# Kinds that produce violations vs kinds that produce comms transitions
_VIOLATION_KINDS = (NO_FLY, RESTRICTED)
_DEGRADED_KINDS = (COMMS_DEGRADED, GPS_DENIED)


@dataclass
class Zone:
    """A circular region on the training range."""
    id: str
    x: float
    y: float
    radius: float
    kind: str
    severity: float = 1.0   # 0..1; only meaningful for comms_degraded/gps_denied

    def contains(self, x: float, y: float) -> bool:
        """True when (x, y) is inside the zone; the boundary counts as inside."""
        return dist2d(x, y, self.x, self.y) <= self.radius


def load_zones(path: str) -> List[Zone]:
    """
    Load zones from a JSON file holding a list of zone dicts, e.g.::

        [{"id": "airport", "x": 500, "y": 0, "radius": 100,
          "kind": "no_fly"},
         {"id": "jammer-1", "x": -200, "y": 300, "radius": 150,
          "kind": "comms_degraded", "severity": 0.6}]

    Validates every entry; raises ValueError on bad input.
    Unknown extra keys are preserved on the Zone via __dict__ passthrough
    (forward compatibility) — they are ignored by the manager.
    """
    with open(path, "r", encoding="utf-8") as fh:
        try:
            raw = json.load(fh)
        except json.JSONDecodeError as exc:
            raise ValueError(f"{path}: not valid JSON: {exc}") from exc

    if not isinstance(raw, list):
        raise ValueError(f"{path}: top level must be a JSON list of zones")

    zones: List[Zone] = []
    for i, entry in enumerate(raw):
        where = f"zones[{i}]"
        if not isinstance(entry, dict):
            raise ValueError(f"{path}: {where} must be an object")
        zid = entry.get("id")
        if not isinstance(zid, str) or not zid:
            raise ValueError(f"{path}: {where} needs a non-empty string 'id'")
        for key in ("x", "y", "radius"):
            if key not in entry:
                raise ValueError(f"{path}: {where} (id={zid!r}) missing {key!r}")
            if not isinstance(entry[key], (int, float)):
                raise ValueError(
                    f"{path}: {where} (id={zid!r}) {key!r} must be a number")
        radius = float(entry["radius"])
        if radius <= 0:
            raise ValueError(
                f"{path}: {where} (id={zid!r}) 'radius' must be > 0")
        kind = entry.get("kind")
        if kind not in ZONE_KINDS:
            raise ValueError(
                f"{path}: {where} (id={zid!r}) 'kind' must be one of "
                f"{ZONE_KINDS}, got {kind!r}")
        severity = entry.get("severity", 1.0)
        if not isinstance(severity, (int, float)) or not 0.0 <= severity <= 1.0:
            raise ValueError(
                f"{path}: {where} (id={zid!r}) 'severity' must be in [0, 1]")

        zones.append(Zone(id=zid,
                          x=float(entry["x"]),
                          y=float(entry["y"]),
                          radius=radius,
                          kind=kind,
                          severity=float(severity)))
    return zones


def _drone_key(drone: Any) -> Any:
    """Stable identity key for a drone (Duck-typed DroneAgent)."""
    return getattr(drone, "drone_id", id(drone))


class ZoneManager:
    """
    Watches drone positions against a fixed zone list.

    Violation events fire once per (drone, zone) entry: a drone loitering
    inside a zone does not spam the bus; leaving and re-entering fires again.
    Comms/gps membership transitions fire COMMS_DEGRADED on entry and
    COMMS_RESTORED on exit.
    """

    def __init__(self, zones: List[Zone], bus: EventBus):
        self.zones = list(zones)
        self.bus = bus
        # drone_key -> set of violation-zone ids the drone is currently inside
        self._viol_inside: Dict[Any, set] = {}
        # drone_key -> set of degraded-zone ids the drone is currently inside
        self._comms_inside: Dict[Any, set] = {}

    # ── violations ──────────────────────────────────────────
    def check_drone(self, drone: Any, t: float) -> List[Dict[str, Any]]:
        """
        Evaluate one drone against no_fly/restricted zones.

        Returns a list of violation dicts {zone_id, kind, drone_id} for NEW
        violations only, and emits ZONE_VIOLATION for each.
        """
        key = _drone_key(drone)
        inside = self._viol_inside.setdefault(key, set())
        hostile = bool(getattr(drone, "hostile", False))
        new_violations: List[Dict[str, Any]] = []

        for zone in self.zones:
            if zone.kind not in _VIOLATION_KINDS:
                continue
            applies = (zone.kind == NO_FLY) or hostile
            if applies and zone.contains(drone.x, drone.y):
                if zone.id not in inside:
                    inside.add(zone.id)
                    violation = {"zone_id": zone.id,
                                 "kind": zone.kind,
                                 "drone_id": key}
                    new_violations.append(violation)
                    self.bus.emit(SimEvent(
                        t=t,
                        type=EventType.ZONE_VIOLATION,
                        actor_id=key,
                        details=dict(violation),
                    ))
            else:
                inside.discard(zone.id)

        return new_violations

    def check_all(self, drones: List[Any], t: float) -> List[Dict[str, Any]]:
        """Evaluate a whole fleet; returns all new violations."""
        out: List[Dict[str, Any]] = []
        for drone in drones:
            out.extend(self.check_drone(drone, t))
        return out

    # ── comms/gps degradation transitions ───────────────────
    def update_comms(self, drone: Any, t: float):
        """
        Track comms_degraded/gps_denied membership for one drone.
        Emits COMMS_DEGRADED on entry and COMMS_RESTORED on exit.
        """
        key = _drone_key(drone)
        inside = self._comms_inside.setdefault(key, set())

        for zone in self.zones:
            if zone.kind not in _DEGRADED_KINDS:
                continue
            if zone.contains(drone.x, drone.y):
                if zone.id not in inside:
                    inside.add(zone.id)
                    self.bus.emit(SimEvent(
                        t=t,
                        type=EventType.COMMS_DEGRADED,
                        actor_id=key,
                        details={"zone_id": zone.id,
                                 "kind": zone.kind,
                                 "severity": zone.severity,
                                 "drone_id": key},
                    ))
            else:
                if zone.id in inside:
                    inside.discard(zone.id)
                    self.bus.emit(SimEvent(
                        t=t,
                        type=EventType.COMMS_RESTORED,
                        actor_id=key,
                        details={"zone_id": zone.id,
                                 "kind": zone.kind,
                                 "drone_id": key},
                    ))

    # ── degradation query ───────────────────────────────────
    def degradation_at(self, x: float, y: float) -> float:
        """
        Max severity among comms_degraded/gps_denied zones containing (x, y);
        0.0 when the point is in no degraded region. The orchestrator uses
        this to scale sensor detection probability and add command latency.
        """
        worst = 0.0
        for zone in self.zones:
            if zone.kind in _DEGRADED_KINDS and zone.contains(x, y):
                worst = max(worst, zone.severity)
        return worst

    # ── lifecycle ───────────────────────────────────────────
    def reset(self):
        """Clear all per-drone inside-sets (fresh scenario run)."""
        self._viol_inside.clear()
        self._comms_inside.clear()
