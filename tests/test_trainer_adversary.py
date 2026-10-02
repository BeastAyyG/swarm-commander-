#!/usr/bin/env python3
"""
test_trainer_adversary.py — Unit tests for the adversary drone module
======================================================================
Tests AdversaryDrone profiles/state machine and AdversaryGroup coordination.
Headless; no SITL or pygame required.

Run with:
    pytest tests/test_trainer_adversary.py -v
"""

import os
import sys
import unittest

# ── path setup ────────────────────────────────────────────
_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_SRC_DIR = os.path.join(_REPO_ROOT, "src")
if _SRC_DIR not in sys.path:
    sys.path.insert(0, _SRC_DIR)

from trainer.common import EventBus, EventType, dist2d
from trainer.adversary import (
    ADVERSARY_PROFILES,
    AdversaryDrone,
    AdversaryGroup,
)


def make_bus(*event_types):
    """EventBus plus a list collecting every subscribed event."""
    bus = EventBus()
    events = []
    for et in event_types:
        bus.subscribe(et, events.append)
    return bus, events


ASSET = {"id": "A1", "x": 300.0, "y": 0.0, "radius": 10.0}
SPAWN = {"x": 0.0, "y": 0.0, "alt": 30.0}


def run_until(drone, predicate, max_steps=2000, dt=1.0):
    for _ in range(max_steps):
        drone.step(dt)
        if predicate(drone):
            break
    return drone


class TestAdversaryProfiles(unittest.TestCase):
    def test_profile_table_complete(self):
        self.assertEqual(set(ADVERSARY_PROFILES),
                         {"RECON", "ATTACK", "SWARM", "KAMIKAZE"})
        for name, spec in ADVERSARY_PROFILES.items():
            for key in ("description", "h_speed", "v_speed", "behavior"):
                self.assertIn(key, spec, f"{name} missing {key}")

    def test_profile_speeds_applied(self):
        expected = {"RECON": 12.0, "ATTACK": 15.0,
                    "SWARM": 15.0, "KAMIKAZE": 25.0}
        for profile, speed in expected.items():
            bus, _ = make_bus()
            d = AdversaryDrone(1, 0.0, 0.0, profile, ASSET, bus)
            self.assertEqual(d.h_speed, speed, profile)
            self.assertEqual(d.v_speed, 3.0, profile)
            self.assertTrue(d.hostile)
            self.assertFalse(d.neutralized)
            self.assertFalse(d.spent)

    def test_invalid_profile_raises(self):
        bus, _ = make_bus()
        with self.assertRaises(ValueError):
            AdversaryDrone(1, 0.0, 0.0, "BOGUS", ASSET, bus)
        with self.assertRaises(ValueError):
            AdversaryGroup("BOGUS", 2, SPAWN, ASSET, bus)


class TestReconBehavior(unittest.TestCase):
    def test_recon_completes_loiter_and_egresses(self):
        bus, events = make_bus(EventType.ASSET_HIT)
        d = AdversaryDrone(101, 0.0, 0.0, "RECON", ASSET, bus, loiter_s=3.0)
        d.arm_takeoff(30.0)
        phases = set()
        for _ in range(2000):
            d.step(1.0)
            phases.add(d.phase)
            if d.phase == AdversaryDrone.DONE:
                break
        self.assertEqual(d.phase, AdversaryDrone.DONE)
        self.assertIn(AdversaryDrone.LOITER, phases)
        self.assertIn(AdversaryDrone.EGRESS, phases)
        # RECON never attacks
        self.assertFalse(d.spent)
        self.assertEqual(events, [])
        # egressed far away from the asset
        self.assertGreater(dist2d(d.x, d.y, ASSET["x"], ASSET["y"]), 400.0)

    def test_recon_loiter_respects_loiter_time(self):
        bus, _ = make_bus()
        d = AdversaryDrone(101, 0.0, 0.0, "RECON", ASSET, bus, loiter_s=5.0)
        d.arm_takeoff(30.0)
        run_until(d, lambda d: d.phase == AdversaryDrone.LOITER)
        loiter_steps = 0
        while d.phase == AdversaryDrone.LOITER and loiter_steps < 500:
            d.step(1.0)
            loiter_steps += 1
        # loiter lasts ~loiter_s seconds (plus the step that transitions out)
        self.assertGreaterEqual(loiter_steps, 5)
        self.assertLessEqual(loiter_steps, 8)


class TestAttackBehavior(unittest.TestCase):
    def test_attack_reaches_asset_and_emits_asset_hit(self):
        bus, events = make_bus(EventType.ASSET_HIT)
        d = AdversaryDrone(102, 0.0, 0.0, "ATTACK", ASSET, bus)
        d.arm_takeoff(30.0)
        run_until(d, lambda d: d.spent, max_steps=1000)
        self.assertTrue(d.spent)
        self.assertEqual(d.phase, AdversaryDrone.DONE)
        self.assertEqual(len(events), 1)
        hit = events[0]
        self.assertEqual(hit.type, EventType.ASSET_HIT)
        self.assertEqual(hit.details["asset_id"], "A1")
        self.assertEqual(hit.details["drone_id"], 102)
        self.assertEqual(hit.details["profile"], "ATTACK")
        self.assertLessEqual(
            dist2d(d.x, d.y, ASSET["x"], ASSET["y"]), ASSET["radius"] + 1.0)

    def test_attack_flies_through_ingress_then_attack_run(self):
        bus, _ = make_bus()
        d = AdversaryDrone(102, 0.0, 0.0, "ATTACK", ASSET, bus)
        d.arm_takeoff(30.0)
        phases = []
        for _ in range(1000):
            d.step(1.0)
            phases.append(d.phase)
            if d.spent:
                break
        self.assertIn(AdversaryDrone.INGRESS, phases)
        self.assertIn(AdversaryDrone.ATTACK_RUN, phases)
        self.assertTrue(d.spent)

    def test_neutralized_drone_freezes(self):
        bus, events = make_bus(EventType.ASSET_HIT)
        d = AdversaryDrone(103, 0.0, 0.0, "ATTACK", ASSET, bus)
        d.arm_takeoff(30.0)
        for _ in range(5):
            d.step(1.0)
        px, py, palt = d.x, d.y, d.alt
        d.neutralized = True  # set externally, e.g. by the interceptor
        for _ in range(50):
            d.step(1.0)
        self.assertEqual((d.x, d.y, d.alt), (px, py, palt))
        self.assertFalse(d.spent)
        self.assertEqual(events, [])

    def test_spent_drones_stop(self):
        bus, _ = make_bus()
        d = AdversaryDrone(104, 0.0, 0.0, "ATTACK", ASSET, bus)
        d.arm_takeoff(30.0)
        run_until(d, lambda d: d.spent, max_steps=1000)
        self.assertTrue(d.spent)
        px, py = d.x, d.y
        for _ in range(30):
            d.step(1.0)  # step() must be a safe no-op once spent
        self.assertAlmostEqual(d.x, px)
        self.assertAlmostEqual(d.y, py)

    def test_kamikaze_faster_than_attack_over_same_distance(self):
        def steps_to_hit(profile):
            bus, _ = make_bus()
            d = AdversaryDrone(1, 0.0, 0.0, profile, ASSET, bus)
            d.arm_takeoff(30.0)
            for i in range(2000):
                d.step(1.0)
                if d.spent:
                    return i + 1
            return None

        kamikaze_steps = steps_to_hit("KAMIKAZE")
        attack_steps = steps_to_hit("ATTACK")
        self.assertIsNotNone(kamikaze_steps)
        self.assertIsNotNone(attack_steps)
        self.assertLess(kamikaze_steps, attack_steps)


class TestAdversaryGroup(unittest.TestCase):
    def test_group_launch_emits_per_drone_events(self):
        bus, events = make_bus(EventType.ADVERSARY_SPAWNED)
        g = AdversaryGroup("ATTACK", 3, SPAWN, ASSET, bus, start_id=100)
        self.assertEqual([d.drone_id for d in g.drones], [100, 101, 102])
        g.launch()
        self.assertEqual(len(events), 3)
        seen_ids = set()
        for e in events:
            self.assertEqual(e.type, EventType.ADVERSARY_SPAWNED)
            self.assertEqual(e.details["profile"], "ATTACK")
            seen_ids.add(e.details["drone_id"])
            self.assertIn("target_asset", e.details)
            self.assertEqual(e.details["target_asset"]["id"], "A1")
        self.assertEqual(seen_ids, {100, 101, 102})
        # all airborne after launch
        for d in g.drones:
            self.assertEqual(d.state, d.AIRBORNE)
        self.assertEqual(len(g.active), 3)

    def test_swarm_lateral_offsets_differ(self):
        bus, _ = make_bus()
        g = AdversaryGroup("SWARM", 3, SPAWN, ASSET, bus, start_id=200)
        offsets = [d.lateral_offset for d in g.drones]
        self.assertEqual(len(set(offsets)), 3)  # e.g. -40, 0, +40
        points = [d.attack_point for d in g.drones]
        self.assertEqual(len(set(points)), 3)
        # non-SWARM groups fly straight in with zero offset
        g2 = AdversaryGroup("ATTACK", 3, SPAWN, ASSET, bus)
        self.assertTrue(all(d.lateral_offset == 0.0 for d in g2.drones))

    def test_group_step_skips_neutralized_and_spent(self):
        bus, _ = make_bus()
        g = AdversaryGroup("ATTACK", 2, SPAWN, ASSET, bus, start_id=300)
        g.launch()
        g.drones[0].neutralized = True
        g.drones[1].spent = True
        self.assertEqual(g.active, [])
        before = [(d.x, d.y, d.alt) for d in g.drones]
        for _ in range(10):
            g.step(1.0)
        after = [(d.x, d.y, d.alt) for d in g.drones]
        self.assertEqual(before, after)

    def test_group_attack_reaches_asset(self):
        bus, events = make_bus(EventType.ASSET_HIT)
        g = AdversaryGroup("SWARM", 2, SPAWN, ASSET, bus, start_id=400)
        g.launch()
        for _ in range(2000):
            g.step(1.0)
            if not g.active:
                break
        hits = [e for e in events if e.type == EventType.ASSET_HIT]
        self.assertEqual(len(hits), 2)
        self.assertTrue(all(d.spent for d in g.drones))
        self.assertEqual(g.active, [])


if __name__ == "__main__":
    unittest.main()
