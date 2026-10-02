#!/usr/bin/env python3
"""Unit tests for trainer/interceptor.py — InterceptorController."""

import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

from cli_commander import DroneAgent
from avoidance import APFEngine
from trainer.common import (
    EventBus,
    EventType,
    Track,
    HOSTILE,
    UNKNOWN,
    dist2d,
)
from trainer.interceptor import InterceptorController


def make_airborne(drone_id, x=0.0, y=0.0, alt=25.0):
    d = DroneAgent(drone_id, x, y)
    d.arm_takeoff(alt)
    for _ in range(12):  # climb out at v_speed=3 m/s
        d.step(1.0)
    assert d.state == d.AIRBORNE and abs(d.alt - alt) < 0.5
    return d


class EventLog:
    def __init__(self, bus):
        self.events = []
        for et in (
            EventType.INTERCEPT_ASSIGNED,
            EventType.INTERCEPTOR_LAUNCHED,
            EventType.NEUTRALIZED,
        ):
            bus.subscribe(et, self.events.append)

    def of_type(self, event_type):
        return [e for e in self.events if e.type == event_type]


class InterceptorTest(unittest.TestCase):
    def setUp(self):
        self.bus = EventBus()
        self.log = EventLog(self.bus)
        self.kills = []

    def _ctrl(self, drones, apf=None, kill_cb="default"):
        if kill_cb == "default":
            kill_cb = self._kill_ok
        return InterceptorController(drones, self.bus, apf=apf,
                                     kill_callback=kill_cb)

    def _kill_ok(self, track):
        self.kills.append(track.track_id)
        return 777  # the neutralized adversary's drone id

    def _kill_no(self, track):
        self.kills.append(track.track_id)
        return None  # no kill: keep the assignment

    # ── tasking ──────────────────────────────────────────
    def test_assign_emits_event_and_registers(self):
        c = self._ctrl([make_airborne(1), make_airborne(2)])
        c.assign(1, 42)
        self.assertEqual(c.assignments, {1: 42})
        evs = self.log.of_type(EventType.INTERCEPT_ASSIGNED)
        self.assertEqual(len(evs), 1)
        self.assertEqual(evs[0].actor_id, 1)
        self.assertEqual(evs[0].details, {"interceptor_id": 1, "track_id": 42})

    def test_assign_unknown_drone_raises(self):
        c = self._ctrl([make_airborne(1)])
        with self.assertRaises(ValueError):
            c.assign(99, 1)

    def test_double_assign_raises_until_unassigned(self):
        c = self._ctrl([make_airborne(1)])
        c.assign(1, 10)
        with self.assertRaises(ValueError):
            c.assign(1, 11)  # reassign without unassign -> error
        c.unassign(1)
        self.assertEqual(c.assignments, {})
        c.assign(1, 11)  # now fine
        self.assertEqual(c.assignments, {1: 11})

    def test_unassign_unknown_drone_raises(self):
        c = self._ctrl([make_airborne(1)])
        with self.assertRaises(ValueError):
            c.unassign(77)
        c.unassign(1)  # unassigned-but-known: harmless no-op

    # ── launch ───────────────────────────────────────────
    def test_launch_all_emits_per_drone(self):
        drones = [DroneAgent(1), DroneAgent(2), DroneAgent(3)]
        c = self._ctrl(drones)
        c.launch_all(alt=30.0)
        for d in drones:
            self.assertEqual(d.state, d.AIRBORNE)
            self.assertEqual(d.target_alt, 30.0)
        evs = self.log.of_type(EventType.INTERCEPTOR_LAUNCHED)
        self.assertEqual(len(evs), 3)
        self.assertEqual(sorted(e.details["drone_id"] for e in evs), [1, 2, 3])
        self.assertTrue(all(e.details["alt"] == 30.0 for e in evs))

    # ── pursuit ──────────────────────────────────────────
    def test_pursuit_reduces_distance_to_moving_track(self):
        d = make_airborne(1, 0, 0)
        c = self._ctrl([d], kill_cb=None)
        track = Track(track_id=7, x=120.0, y=0.0, alt=25.0,
                      vx=0.0, vy=6.0, classification=UNKNOWN)
        c.assign(1, 7)
        d0 = dist2d(d.x, d.y, track.x, track.y)
        for _ in range(40):
            track.x += track.vx
            track.y += track.vy
            c.step(1.0, [track])
        d1 = dist2d(d.x, d.y, track.x, track.y)
        self.assertLess(d1, d0 * 0.35, f"pursuit failed: {d0:.1f} -> {d1:.1f}")

    def test_missing_track_holds_last_target(self):
        d = make_airborne(1, 0, 0)
        c = self._ctrl([d], kill_cb=None)
        track = Track(track_id=7, x=50.0, y=30.0, alt=25.0, classification=UNKNOWN)
        c.assign(1, 7)
        c.step(1.0, [track])
        held = (d.target_x, d.target_y, d.target_alt)
        for _ in range(5):
            c.step(1.0, [])  # track dropped from picture
        self.assertEqual((d.target_x, d.target_y, d.target_alt), held)
        self.assertEqual(c.assignments, {1: 7})  # still tasked

    # ── kill logic ───────────────────────────────────────
    def test_kill_hostile_triggers_callback_event_and_release(self):
        d = make_airborne(1, 0, 0)
        c = self._ctrl([d])
        track = Track(track_id=7, x=5.0, y=0.0, alt=25.0, classification=HOSTILE)
        c.assign(1, 7)
        c.step(1.0, [track])
        self.assertEqual(self.kills, [7])
        evs = self.log.of_type(EventType.NEUTRALIZED)
        self.assertEqual(len(evs), 1)
        self.assertEqual(evs[0].actor_id, 777)  # killed adversary's drone id
        self.assertEqual(evs[0].details, {"drone_id": 777,
                                          "interceptor_id": 1,
                                          "track_id": 7})
        self.assertEqual(c.assignments, {})
        self.assertIn(1, c.idle)  # released drone returns to hold/idle pool

    def test_kill_ignored_for_unknown_track(self):
        d = make_airborne(1, 0, 0)
        c = self._ctrl([d])
        track = Track(track_id=7, x=5.0, y=0.0, alt=25.0, classification=UNKNOWN)
        c.assign(1, 7)
        for _ in range(3):
            c.step(1.0, [track])
        self.assertEqual(self.kills, [])
        self.assertEqual(self.log.of_type(EventType.NEUTRALIZED), [])
        self.assertEqual(c.assignments, {1: 7})  # still tasked

    def test_kill_callback_false_keeps_assignment(self):
        d = make_airborne(1, 0, 0)
        c = self._ctrl([d], kill_cb=self._kill_no)
        track = Track(track_id=7, x=5.0, y=0.0, alt=25.0, classification=HOSTILE)
        c.assign(1, 7)
        c.step(1.0, [track])
        self.assertEqual(self.kills, [7])  # callback consulted...
        self.assertEqual(self.log.of_type(EventType.NEUTRALIZED), [])  # ...but no kill
        self.assertEqual(c.assignments, {1: 7})

    # ── APF separation ───────────────────────────────────
    def _two_drone_tail_sep(self, apf):
        # Both interceptors chase the SAME fleeing track from a 4 m lateral
        # offset.  Without avoidance they collapse onto the shared aim point;
        # with APF the lateral repulsion keeps a safe bubble between them.
        # NOTE: uses the same tuned repulsion gain as the orchestrator.
        drones = []
        for did, y in ((1, 0.0), (2, 4.0)):
            drones.append(make_airborne(did, 0.0, y))
        if apf is not None:
            apf = APFEngine(drone_repulse_gain=30.0)
        c = self._ctrl(drones, apf=apf, kill_cb=None)
        track = Track(track_id=7, x=200.0, y=0.0, alt=25.0,
                      vx=9.0, vy=0.0, classification=UNKNOWN)
        c.assign(1, 7)
        c.assign(2, 7)
        seps = []
        for _ in range(120):
            track.x += track.vx * 0.5
            c.step(0.5, [track])
            seps.append(dist2d(drones[0].x, drones[0].y,
                               drones[1].x, drones[1].y))
        return sum(seps[-20:]) / 20  # steady-state separation

    def test_apf_keeps_interceptors_apart(self):
        noapf = self._two_drone_tail_sep(apf=None)
        withapf = self._two_drone_tail_sep(apf=True)
        self.assertLess(noapf, 2.0, f"baseline should converge, got {noapf:.2f}")
        # Safe bubble: comfortably above a collision (<2 m) and clearly
        # better than the no-avoidance baseline.
        self.assertGreater(withapf, 4.5, f"APF should separate, got {withapf:.2f}")
        self.assertGreater(withapf, noapf + 2.5)

    # ── idle pool ────────────────────────────────────────
    def test_idle_lists_unassigned_airborne_only(self):
        d1, d2, d3 = make_airborne(1), make_airborne(2), make_airborne(3)
        d4 = DroneAgent(4)  # grounded
        c = self._ctrl([d1, d2, d3, d4], kill_cb=None)
        self.assertEqual(c.idle, [1, 2, 3])  # grounded d4 excluded
        c.assign(2, 9)
        self.assertEqual(c.idle, [1, 3])
        c.unassign(2)
        self.assertEqual(c.idle, [1, 2, 3])


if __name__ == "__main__":
    unittest.main()
