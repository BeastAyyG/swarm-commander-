#!/usr/bin/env python3
"""Unit tests for trainer/scoring.py — feed Scorer hand-built SimEvents only."""

import os
import sys
import unittest

sys.path.insert(
    0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src")
)

from trainer.common import EventBus, SimEvent, EventType
from trainer.scoring import Scorer


def ev(t, type, actor_id=None, **details):
    return SimEvent(t=t, type=type, actor_id=actor_id, details=details)


def spawn(bus, t, drone_id, profile="recon", target_asset=None):
    bus.emit(ev(t, EventType.ADVERSARY_SPAWNED, actor_id=drone_id,
                profile=profile, drone_id=drone_id, target_asset=target_asset))


def classify(bus, t, track_id, classification, confidence=0.9):
    bus.emit(ev(t, EventType.TRACK_CLASSIFIED, actor_id=track_id,
                classification=classification, confidence=confidence))


def neutralize(bus, t, drone_id, interceptor_id="i1", track_id=None):
    bus.emit(ev(t, EventType.NEUTRALIZED, actor_id=drone_id,
                interceptor_id=interceptor_id, track_id=track_id))


def asset_hit(bus, t, drone_id, asset_id, profile="kamikaze"):
    bus.emit(ev(t, EventType.ASSET_HIT, actor_id=drone_id,
                asset_id=asset_id, profile=profile))


ASSETS = [
    {"id": "radar", "value": 100.0},
    {"id": "depot", "value": 250.0},
]


class TestScoring(unittest.TestCase):
    def setUp(self):
        self.bus = EventBus()
        self.scorer = Scorer(self.bus, assets=ASSETS)

    # ── interception rate ────────────────────────────────
    def test_interception_rate_math(self):
        self.bus.emit(ev(0.0, EventType.SCENARIO_START, name="rate"))
        for i in range(4):
            spawn(self.bus, 1.0 + i, f"adv{i}")
        for i in range(3):
            neutralize(self.bus, 20.0 + i, f"adv{i}")
        self.bus.emit(ev(60.0, EventType.SCENARIO_END))
        r = self.scorer.report()
        self.assertEqual(r["adversaries_spawned"], 4)
        self.assertEqual(r["adversaries_neutralized"], 3)
        self.assertAlmostEqual(r["interception_rate"], 0.75)

    def test_interception_rate_zero_spawn_edge(self):
        self.bus.emit(ev(0.0, EventType.SCENARIO_START, name="empty"))
        self.bus.emit(ev(10.0, EventType.SCENARIO_END))
        r = self.scorer.report()
        self.assertEqual(r["adversaries_spawned"], 0)
        self.assertEqual(r["adversaries_neutralized"], 0)
        self.assertEqual(r["interception_rate"], 0.0)
        # no adversaries, no damage -> passing grade, no crash
        self.assertEqual(self.scorer.grade(), "A")

    # ── detection latency ────────────────────────────────
    def test_initial_detection_latency(self):
        self.bus.emit(ev(0.0, EventType.SCENARIO_START, name="lat"))
        spawn(self.bus, 10.0, "adv1")
        spawn(self.bus, 12.0, "adv2")
        classify(self.bus, 13.0, 99, "FRIENDLY")   # must not count
        classify(self.bus, 14.5, 7, "HOSTILE")
        classify(self.bus, 20.0, 8, "HOSTILE")      # later one ignored
        r = self.scorer.report()
        self.assertAlmostEqual(r["initial_detection_latency_s"], 4.5)

    def test_detection_latency_none_when_never_classified(self):
        self.bus.emit(ev(0.0, EventType.SCENARIO_START, name="nolat"))
        spawn(self.bus, 5.0, "adv1")
        r = self.scorer.report()
        self.assertIsNone(r["initial_detection_latency_s"])

    # ── mean time to neutralize ──────────────────────────
    def test_mean_time_to_neutralize(self):
        self.bus.emit(ev(0.0, EventType.SCENARIO_START, name="ttk"))
        spawn(self.bus, 0.0, "adv1")
        spawn(self.bus, 10.0, "adv2")
        spawn(self.bus, 20.0, "adv3")              # never neutralized
        neutralize(self.bus, 30.0, "adv1")        # ttk 30
        neutralize(self.bus, 40.0, "adv2")        # ttk 30
        r = self.scorer.report()
        self.assertAlmostEqual(r["mean_time_to_neutralize_s"], 30.0)

    def test_mean_time_to_neutralize_none_when_empty(self):
        self.bus.emit(ev(0.0, EventType.SCENARIO_START, name="nottk"))
        spawn(self.bus, 5.0, "adv1")
        r = self.scorer.report()
        self.assertIsNone(r["mean_time_to_neutralize_s"])

    # ── false alarms ─────────────────────────────────────
    def test_false_alarms_with_ground_truth(self):
        self.bus.emit(ev(0.0, EventType.SCENARIO_START, name="fa"))
        self.scorer.set_ground_truth({1: True, 2: False})
        classify(self.bus, 5.0, 1, "HOSTILE")   # real hostile -> not a false alarm
        classify(self.bus, 6.0, 2, "HOSTILE")   # maps to False -> false alarm
        classify(self.bus, 7.0, 3, "HOSTILE")   # unknown track -> ignored
        classify(self.bus, 8.0, 2, "FRIENDLY")  # not HOSTILE -> ignored
        r = self.scorer.report()
        self.assertEqual(r["false_alarms"], 1)

    def test_false_alarms_zero_without_ground_truth(self):
        self.bus.emit(ev(0.0, EventType.SCENARIO_START, name="notruth"))
        classify(self.bus, 5.0, 42, "HOSTILE")
        r = self.scorer.report()
        self.assertEqual(r["false_alarms"], 0)

    # ── assets ───────────────────────────────────────────
    def test_asset_damage_sum(self):
        self.bus.emit(ev(0.0, EventType.SCENARIO_START, name="dmg"))
        spawn(self.bus, 1.0, "adv1")
        asset_hit(self.bus, 30.0, "adv1", "radar")
        asset_hit(self.bus, 40.0, "adv1", "depot")
        asset_hit(self.bus, 50.0, "adv1", "radar")   # duplicate hit: counted once
        asset_hit(self.bus, 55.0, "adv1", "unknown-asset")  # value 0
        r = self.scorer.report()
        self.assertEqual(r["assets_hit"], ["radar", "depot", "unknown-asset"])
        self.assertAlmostEqual(r["asset_damage"], 350.0)

    def test_duration(self):
        self.bus.emit(ev(5.0, EventType.SCENARIO_START, name="dur"))
        self.bus.emit(ev(65.0, EventType.SCENARIO_END))
        self.assertAlmostEqual(self.scorer.report()["duration_s"], 60.0)

    # ── grades ───────────────────────────────────────────
    def _perfect_run(self, name):
        self.bus.emit(ev(0.0, EventType.SCENARIO_START, name=name))
        spawn(self.bus, 0.0, "adv1")
        spawn(self.bus, 0.0, "adv2")
        classify(self.bus, 2.0, 1, "HOSTILE")
        neutralize(self.bus, 20.0, "adv1")
        neutralize(self.bus, 30.0, "adv2")
        self.bus.emit(ev(60.0, EventType.SCENARIO_END))

    def test_grade_S(self):
        self._perfect_run("s-grade")
        self.assertEqual(self.scorer.grade(), "S")

    def test_grade_D(self):
        self.bus.emit(ev(0.0, EventType.SCENARIO_START, name="d-grade"))
        for i in range(5):
            spawn(self.bus, 0.0, f"adv{i}")
        neutralize(self.bus, 50.0, "adv0")      # rate 0.2 -> base D
        asset_hit(self.bus, 55.0, "adv1", "depot")  # P1 penalty
        # no HOSTILE classification -> P2 penalty; stays D (floor)
        self.bus.emit(ev(120.0, EventType.SCENARIO_END))
        self.assertEqual(self.scorer.grade(), "D")

    def test_grade_boundary_rate_0_8_is_A(self):
        self.bus.emit(ev(0.0, EventType.SCENARIO_START, name="b80"))
        for i in range(5):
            spawn(self.bus, 0.0, f"adv{i}")
        for i in range(4):                       # rate exactly 0.8
            neutralize(self.bus, 20.0 + i, f"adv{i}")
        classify(self.bus, 2.0, 1, "HOSTILE")   # fast detection, no penalty
        self.bus.emit(ev(60.0, EventType.SCENARIO_END))
        self.assertEqual(self.scorer.grade(), "A")

    def test_grade_asset_damage_drops_S_to_A(self):
        self._perfect_run("penalty")
        asset_hit(self.bus, 55.0, "adv1", "radar")  # P1: S -> A
        self.assertEqual(self.scorer.grade(), "A")

    def test_grade_slow_detection_drops_grade(self):
        self.bus.emit(ev(0.0, EventType.SCENARIO_START, name="slowdet"))
        for i in range(5):
            spawn(self.bus, 0.0, f"adv{i}")
        for i in range(4):
            neutralize(self.bus, 20.0 + i, f"adv{i}")   # rate 0.8 -> base A
        classify(self.bus, 45.0, 1, "HOSTILE")          # latency 45 > 30 -> P2
        self.bus.emit(ev(90.0, EventType.SCENARIO_END))
        self.assertEqual(self.scorer.grade(), "B")

    # ── report formatting / reset ────────────────────────
    def test_format_report_contains_key_numbers(self):
        self._perfect_run("fmt")
        text = self.scorer.format_report()
        self.assertIn("Grade: S", text)
        self.assertIn("100.0%", text)          # interception rate
        self.assertIn("2.0 s", text)           # detection latency
        self.assertIn("25.0 s", text)          # mean ttk ((20+30)/2)
        self.assertIn("fmt", text)             # scenario name
        self.assertIn("Events recorded:", text)

    def test_reset_clears(self):
        self._perfect_run("before-reset")
        self.assertGreater(self.scorer.report()["events_total"], 0)
        self.scorer.set_ground_truth({1: True})
        self.scorer.reset()
        r = self.scorer.report()
        self.assertEqual(r["events_total"], 0)
        self.assertEqual(r["adversaries_spawned"], 0)
        self.assertEqual(r["interception_rate"], 0.0)
        self.assertIsNone(r["initial_detection_latency_s"])
        self.assertIsNone(r["mean_time_to_neutralize_s"])
        self.assertEqual(r["false_alarms"], 0)
        self.assertEqual(r["assets_hit"], [])
        self.assertEqual(r["asset_damage"], 0.0)
        # scorer still works after reset (subscriptions kept)
        self.bus.emit(ev(0.0, EventType.SCENARIO_START, name="after-reset"))
        spawn(self.bus, 1.0, "adv9")
        self.assertEqual(self.scorer.report()["adversaries_spawned"], 1)

    def test_events_total_counts_all_subscribed(self):
        self.bus.emit(ev(0.0, EventType.SCENARIO_START, name="count"))
        spawn(self.bus, 1.0, "adv1")
        self.bus.emit(ev(2.0, EventType.INTERCEPTOR_LAUNCHED, interceptor_id="i1"))
        self.bus.emit(ev(3.0, EventType.INTERCEPT_ASSIGNED,
                         interceptor_id="i1", track_id=7))
        self.bus.emit(ev(4.0, EventType.SCENARIO_END))
        self.assertEqual(self.scorer.report()["events_total"], 5)


if __name__ == "__main__":
    unittest.main()
