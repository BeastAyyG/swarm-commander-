#!/usr/bin/env python3
"""
test_trainer_zones.py — Unit tests for the trainer zones module
================================================================
Tests geofenced zones (no_fly / restricted) and degraded-comms regions
(comms_degraded / gps_denied) plus the ZoneManager event behavior.

Run with:
    pytest tests/test_trainer_zones.py -v
or:
    python3 -m pytest tests/test_trainer_zones.py -v
"""

import json
import os
import sys
import tempfile
import unittest

# ── path setup ────────────────────────────────────────────
_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_SRC_DIR = os.path.join(_REPO_ROOT, "src")
if _SRC_DIR not in sys.path:
    sys.path.insert(0, _SRC_DIR)

from trainer.common import EventBus, EventType
from trainer.zones import (
    Zone, ZoneManager, load_zones,
    NO_FLY, RESTRICTED, COMMS_DEGRADED, GPS_DENIED,
)


# ── helpers ───────────────────────────────────────────────
class FakeDrone:
    """Duck-typed stand-in for cli_commander.DroneAgent."""

    def __init__(self, drone_id, x, y, hostile=False):
        self.drone_id = drone_id
        self.x = float(x)
        self.y = float(y)
        self.alt = 25.0
        self.hostile = hostile

    def move(self, x, y):
        self.x = float(x)
        self.y = float(y)


class EventLog:
    """Collects bus events by type."""

    def __init__(self, bus):
        self.events = []
        for etype in (EventType.ZONE_VIOLATION,
                      EventType.COMMS_DEGRADED,
                      EventType.COMMS_RESTORED):
            bus.subscribe(etype, self.events.append)

    def of(self, etype):
        return [e for e in self.events if e.type == etype]


def _write_json(data):
    tmp = tempfile.NamedTemporaryFile(
        mode="w", suffix=".json", delete=False, encoding="utf-8")
    json.dump(data, tmp)
    tmp.close()
    return tmp.name


# ══════════════════════════════════════════════════════════
#  1.  Zone geometry
# ══════════════════════════════════════════════════════════
class TestZoneGeometry(unittest.TestCase):

    def test_contains_boundary_counts_as_inside(self):
        z = Zone(id="a", x=0, y=0, radius=100, kind=NO_FLY)
        self.assertTrue(z.contains(100, 0))   # exactly on the boundary
        self.assertTrue(z.contains(0, 0))     # centre
        self.assertTrue(z.contains(50, 50))   # well inside

    def test_outside_is_not_contained(self):
        z = Zone(id="a", x=0, y=0, radius=100, kind=NO_FLY)
        self.assertFalse(z.contains(100.1, 0))
        self.assertFalse(z.contains(-200, 300))

    def test_default_severity_is_one(self):
        z = Zone(id="a", x=0, y=0, radius=10, kind=COMMS_DEGRADED)
        self.assertEqual(z.severity, 1.0)


# ══════════════════════════════════════════════════════════
#  2.  load_zones
# ══════════════════════════════════════════════════════════
class TestLoadZones(unittest.TestCase):

    def test_load_valid_file(self):
        path = _write_json([
            {"id": "airport", "x": 500, "y": 0, "radius": 100, "kind": "no_fly"},
            {"id": "jammer", "x": -200, "y": 300, "radius": 150,
             "kind": "comms_degraded", "severity": 0.6},
        ])
        try:
            zones = load_zones(path)
        finally:
            os.unlink(path)
        self.assertEqual(len(zones), 2)
        self.assertEqual(zones[0].kind, NO_FLY)
        self.assertEqual(zones[0].severity, 1.0)  # default
        self.assertEqual(zones[1].severity, 0.6)

    def test_rejects_bad_kind(self):
        path = _write_json([
            {"id": "x", "x": 0, "y": 0, "radius": 10, "kind": "lava"}])
        try:
            with self.assertRaises(ValueError):
                load_zones(path)
        finally:
            os.unlink(path)

    def test_rejects_severity_out_of_range(self):
        for bad in (-0.1, 1.5):
            path = _write_json([
                {"id": "x", "x": 0, "y": 0, "radius": 10,
                 "kind": "gps_denied", "severity": bad}])
            try:
                with self.assertRaises(ValueError):
                    load_zones(path)
            finally:
                os.unlink(path)

    def test_rejects_missing_id_and_bad_radius(self):
        for entry in ({"x": 0, "y": 0, "radius": 10, "kind": "no_fly"},
                      {"id": "x", "x": 0, "y": 0, "radius": 0,
                       "kind": "no_fly"},
                      {"id": "x", "x": 0, "y": 0, "radius": -5,
                       "kind": "no_fly"}):
            path = _write_json([entry])
            try:
                with self.assertRaises(ValueError):
                    load_zones(path)
            finally:
                os.unlink(path)

    def test_rejects_non_list_top_level(self):
        path = _write_json({"id": "x"})
        try:
            with self.assertRaises(ValueError):
                load_zones(path)
        finally:
            os.unlink(path)


# ══════════════════════════════════════════════════════════
#  3.  Violation detection
# ══════════════════════════════════════════════════════════
class TestViolations(unittest.TestCase):

    def setUp(self):
        self.bus = EventBus()
        self.log = EventLog(self.bus)
        self.zones = [
            Zone(id="nf", x=0, y=0, radius=100, kind=NO_FLY),
            Zone(id="rz", x=1000, y=0, radius=100, kind=RESTRICTED),
        ]
        self.mgr = ZoneManager(self.zones, self.bus)

    def test_no_fly_violation_emitted_once_for_loitering_drone(self):
        drone = FakeDrone(1, 10, 10)  # inside no_fly
        v1 = self.mgr.check_drone(drone, t=1.0)
        v2 = self.mgr.check_drone(drone, t=2.0)  # still inside
        v3 = self.mgr.check_drone(drone, t=3.0)
        self.assertEqual(len(v1), 1)
        self.assertEqual(v1[0], {"zone_id": "nf", "kind": NO_FLY,
                                 "drone_id": 1})
        self.assertEqual(v2, [])
        self.assertEqual(v3, [])
        self.assertEqual(len(self.log.of(EventType.ZONE_VIOLATION)), 1)
        self.assertEqual(self.log.of(EventType.ZONE_VIOLATION)[0].t, 1.0)

    def test_reentry_reemits_violation(self):
        drone = FakeDrone(1, 10, 10)
        self.mgr.check_drone(drone, t=1.0)
        drone.move(500, 500)  # leave the zone
        self.mgr.check_drone(drone, t=2.0)
        drone.move(10, 10)  # re-enter
        v = self.mgr.check_drone(drone, t=3.0)
        self.assertEqual(len(v), 1)
        self.assertEqual(len(self.log.of(EventType.ZONE_VIOLATION)), 2)

    def test_outside_drone_no_violation(self):
        drone = FakeDrone(1, 500, 500)
        self.assertEqual(self.mgr.check_drone(drone, t=1.0), [])
        self.assertEqual(self.log.of(EventType.ZONE_VIOLATION), [])

    def test_restricted_ignores_friendly_flags_hostile(self):
        friendly = FakeDrone(1, 1000, 0, hostile=False)
        hostile = FakeDrone(2, 1000, 0, hostile=True)
        self.assertEqual(self.mgr.check_drone(friendly, t=1.0), [])
        v = self.mgr.check_drone(hostile, t=1.0)
        self.assertEqual(len(v), 1)
        self.assertEqual(v[0]["zone_id"], "rz")
        self.assertEqual(v[0]["kind"], RESTRICTED)

    def test_no_fly_applies_to_hostiles_too(self):
        hostile = FakeDrone(9, 10, 10, hostile=True)
        v = self.mgr.check_drone(hostile, t=1.0)
        self.assertEqual(len(v), 1)
        self.assertEqual(v[0]["zone_id"], "nf")

    def test_check_all_aggregates_across_fleet(self):
        fleet = [FakeDrone(1, 10, 10),          # no_fly violation
                 FakeDrone(2, 500, 500),         # clean
                 FakeDrone(3, 1000, 0, hostile=True)]  # restricted violation
        out = self.mgr.check_all(fleet, t=5.0)
        self.assertEqual(len(out), 2)
        self.assertEqual({v["zone_id"] for v in out}, {"nf", "rz"})

    def test_reset_clears_violation_state(self):
        drone = FakeDrone(1, 10, 10)
        self.mgr.check_drone(drone, t=1.0)
        self.mgr.reset()
        v = self.mgr.check_drone(drone, t=2.0)  # still inside, state cleared
        self.assertEqual(len(v), 1)
        self.assertEqual(len(self.log.of(EventType.ZONE_VIOLATION)), 2)


# ══════════════════════════════════════════════════════════
#  4.  Comms / GPS degradation
# ══════════════════════════════════════════════════════════
class TestDegradedComms(unittest.TestCase):

    def setUp(self):
        self.bus = EventBus()
        self.log = EventLog(self.bus)
        self.zones = [
            Zone(id="jam", x=0, y=0, radius=100,
                 kind=COMMS_DEGRADED, severity=0.6),
            Zone(id="gps", x=1000, y=0, radius=100,
                 kind=GPS_DENIED, severity=0.9),
        ]
        self.mgr = ZoneManager(self.zones, self.bus)

    def test_entry_and_exit_transitions(self):
        drone = FakeDrone(1, 500, 500)
        self.mgr.update_comms(drone, t=1.0)  # outside: nothing
        self.assertEqual(self.log.of(EventType.COMMS_DEGRADED), [])
        self.assertEqual(self.log.of(EventType.COMMS_RESTORED), [])

        drone.move(10, 10)  # enter jam zone
        self.mgr.update_comms(drone, t=2.0)
        degraded = self.log.of(EventType.COMMS_DEGRADED)
        self.assertEqual(len(degraded), 1)
        self.assertEqual(degraded[0].details["zone_id"], "jam")
        self.assertEqual(degraded[0].details["severity"], 0.6)
        self.assertEqual(degraded[0].details["kind"], COMMS_DEGRADED)

        self.mgr.update_comms(drone, t=3.0)  # still inside: no repeat
        self.assertEqual(len(self.log.of(EventType.COMMS_DEGRADED)), 1)

        drone.move(500, 500)  # exit
        self.mgr.update_comms(drone, t=4.0)
        restored = self.log.of(EventType.COMMS_RESTORED)
        self.assertEqual(len(restored), 1)
        self.assertEqual(restored[0].details["zone_id"], "jam")

    def test_gps_denied_also_drives_comms_events(self):
        drone = FakeDrone(2, 1000, 0)  # inside gps zone
        self.mgr.update_comms(drone, t=1.0)
        degraded = self.log.of(EventType.COMMS_DEGRADED)
        self.assertEqual(len(degraded), 1)
        self.assertEqual(degraded[0].details["kind"], GPS_DENIED)
        self.assertEqual(degraded[0].details["severity"], 0.9)

    def test_degradation_at_max_of_overlap(self):
        overlapping = [
            Zone(id="a", x=0, y=0, radius=200,
                 kind=COMMS_DEGRADED, severity=0.4),
            Zone(id="b", x=100, y=0, radius=200,
                 kind=GPS_DENIED, severity=0.8),
        ]
        mgr = ZoneManager(overlapping, EventBus())
        self.assertEqual(mgr.degradation_at(50, 0), 0.8)   # in both: max
        self.assertEqual(mgr.degradation_at(-150, 0), 0.4)  # only a
        self.assertEqual(mgr.degradation_at(5000, 0), 0.0)  # none

    def test_degradation_ignores_violation_zones(self):
        mgr = ZoneManager([Zone(id="nf", x=0, y=0, radius=500,
                                kind=NO_FLY)], EventBus())
        self.assertEqual(mgr.degradation_at(0, 0), 0.0)

    def test_reset_clears_comms_state(self):
        drone = FakeDrone(1, 10, 10)
        self.mgr.update_comms(drone, t=1.0)
        self.mgr.reset()
        self.mgr.update_comms(drone, t=2.0)  # re-entry fires again
        self.assertEqual(len(self.log.of(EventType.COMMS_DEGRADED)), 2)


if __name__ == "__main__":
    unittest.main()
