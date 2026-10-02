#!/usr/bin/env python3
"""
test_trainer_demo.py — Unit tests for the trainer demo (headless + visual fallback)
====================================================================================
Run with:
    pytest tests/test_trainer_demo.py -v
"""

import io
import os
import sys
import unittest
from contextlib import redirect_stdout
from unittest import mock

# ── path setup ────────────────────────────────────────────
_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_SRC_DIR = os.path.join(_REPO_ROOT, "src")
if _SRC_DIR not in sys.path:
    sys.path.insert(0, _SRC_DIR)

from trainer.demo import (
    ShowcaseDirector,
    run_headless,
    format_tick,
    format_report,
    parse_args,
    main,
)


# ══════════════════════════════════════════════════════════
#  Fake orchestrator implementing the documented contract
# ══════════════════════════════════════════════════════════

class FakeOrchestrator:
    def __init__(self, scenario=None, bus=None, detector_weights=None,
                 seed=None, difficulty="normal"):
        self.scenario = scenario
        self.seed = seed
        self.difficulty = difficulty
        self.t = 0.0
        self._paused = False
        self.step_calls = 0
        self.auto_assign_calls = 0
        self.injected = []
        self.assignments = []

    def reset(self):
        self.t = 0.0
        self.step_calls = 0

    def step(self, dt=None):
        self.t += dt if dt is not None else 1.0
        self.step_calls += 1

    def run(self, max_steps=None):
        return self.report

    def pause(self):
        self._paused = True

    def resume(self):
        self._paused = False

    @property
    def paused(self):
        return self._paused

    def set_difficulty(self, level):
        self.difficulty = level

    def inject_wave(self, profile, count=1, spawn=None, target_asset=None,
                    speed=None):
        self.injected.append((profile, count))
        return list(range(100, 100 + count))

    def assign_interceptor(self, interceptor_id, track_id):
        self.assignments.append((interceptor_id, track_id))

    def auto_assign(self):
        self.auto_assign_calls += 1
        return 1

    def status(self):
        return {
            "t": self.t,
            "paused": self._paused,
            "defenders": [
                {"id": 1, "x": 0.0, "y": 0.0, "alt": 25.0,
                 "state": "AIRBORNE", "assignment": None},
                {"id": 2, "x": 10.0, "y": 0.0, "alt": 25.0,
                 "state": "GROUNDED", "assignment": None},
            ],
            "adversaries_active": 2,
            "adversaries": [
                {"id": 101, "x": 100.0, "y": 50.0, "alt": 30.0,
                 "profile": "ATTACK"},
                {"id": 102, "x": 110.0, "y": 60.0, "alt": 30.0,
                 "profile": "ATTACK", "neutralized": True},
            ],
            "tracks": [
                {"id": 1, "x": 100.0, "y": 50.0, "alt": 30.0,
                 "classification": "HOSTILE", "confidence": 0.9},
                {"id": 2, "x": -50.0, "y": 20.0, "alt": 25.0,
                 "classification": "UNKNOWN", "confidence": 0.5},
            ],
            "assets": [
                {"id": "hq", "x": 250.0, "y": 0.0, "radius": 20.0,
                 "hit": False},
            ],
        }

    @property
    def tracks(self):
        return self.status()["tracks"]

    @property
    def report(self):
        return {
            "scenario_name": "fake-scenario",
            "grade": "A",
            "adversaries_spawned": 2,
            "adversaries_neutralized": 1,
            "interception_rate": 0.5,
            "initial_detection_latency_s": 8.5,
            "mean_time_to_neutralize_s": 63.2,
            "false_alarms": 0,
            "assets_hit": [],
            "asset_damage": 0,
        }


def _factory(scenario, seed, difficulty):
    return FakeOrchestrator(scenario=scenario, seed=seed, difficulty=difficulty)


# ══════════════════════════════════════════════════════════
#  Tests
# ══════════════════════════════════════════════════════════

class TestRunHeadless(unittest.TestCase):
    def test_returns_report_dict(self):
        buf = io.StringIO()
        with redirect_stdout(buf):
            report = run_headless("scenarios/basic_intrusion.json", steps=10,
                                  orchestrator_factory=_factory)
        self.assertIsInstance(report, dict)
        self.assertEqual(report["grade"], "A")
        self.assertEqual(report["scenario_name"], "fake-scenario")

    def test_steps_all_executed(self):
        seen = {}

        def factory(scenario, seed, difficulty):
            orch = _factory(scenario, seed, difficulty)
            seen["orch"] = orch
            return orch

        with redirect_stdout(io.StringIO()):
            run_headless("x.json", steps=25, tick_every=0,
                         orchestrator_factory=factory)
        self.assertEqual(seen["orch"].step_calls, 25)

    def test_auto_assign_called_every_10_steps(self):
        seen = {}

        def factory(scenario, seed, difficulty):
            orch = _factory(scenario, seed, difficulty)
            seen["orch"] = orch
            return orch

        with redirect_stdout(io.StringIO()):
            run_headless("x.json", steps=50, tick_every=0, auto=True,
                         orchestrator_factory=factory)
        self.assertEqual(seen["orch"].auto_assign_calls, 5)

    def test_auto_assign_disabled(self):
        seen = {}

        def factory(scenario, seed, difficulty):
            orch = _factory(scenario, seed, difficulty)
            seen["orch"] = orch
            return orch

        with redirect_stdout(io.StringIO()):
            run_headless("x.json", steps=50, tick_every=0, auto=False,
                         orchestrator_factory=factory)
        self.assertEqual(seen["orch"].auto_assign_calls, 0)

    def test_tick_every_zero_disables_print(self):
        buf = io.StringIO()
        with redirect_stdout(buf):
            run_headless("x.json", steps=5, tick_every=0,
                         orchestrator_factory=_factory)
        self.assertEqual(buf.getvalue(), "")

    def test_tick_lines_printed(self):
        buf = io.StringIO()
        with redirect_stdout(buf):
            run_headless("x.json", steps=40, tick_every=20,
                         orchestrator_factory=_factory)
        lines = [ln for ln in buf.getvalue().splitlines() if ln.startswith("t=")]
        self.assertEqual(len(lines), 2)


class TestFormatTick(unittest.TestCase):
    def test_minimal_status_dict(self):
        out = format_tick({})
        self.assertIsInstance(out, str)
        self.assertIn("t=", out)

    def test_full_status(self):
        out = format_tick(FakeOrchestrator().status())
        self.assertIn("defenders 1/2 airborne", out)
        self.assertIn("adversaries 2 active (1 neutralized)", out)
        self.assertIn("HOSTILE:1", out)
        self.assertIn("UNKNOWN:1", out)


class TestFormatReport(unittest.TestCase):
    def test_contains_grade(self):
        out = format_report(FakeOrchestrator().report)
        self.assertIn("Grade: A", out)
        self.assertIn("fake-scenario", out)
        self.assertIn("50.0%", out)

    def test_none_values_render_na(self):
        out = format_report({"scenario_name": "s", "grade": "C",
                             "initial_detection_latency_s": None,
                             "mean_time_to_neutralize_s": None})
        self.assertIn("N/A", out)

    def test_empty_report(self):
        out = format_report({})
        self.assertIsInstance(out, str)
        self.assertIn("Grade: ?", out)


class TestParseArgs(unittest.TestCase):
    def test_defaults(self):
        args = parse_args([])
        self.assertTrue(args.scenario.endswith("basic_intrusion.json"))
        self.assertEqual(args.steps, 600)
        self.assertEqual(args.seed, 0)
        self.assertEqual(args.difficulty, "normal")
        self.assertTrue(args.auto)
        self.assertFalse(args.visual)

    def test_flags(self):
        args = parse_args(["--steps", "100", "--seed", "7",
                           "--difficulty", "hard", "--no-auto", "--visual"])
        self.assertEqual(args.steps, 100)
        self.assertEqual(args.seed, 7)
        self.assertEqual(args.difficulty, "hard")
        self.assertFalse(args.auto)
        self.assertTrue(args.visual)


class TestVisualFallback(unittest.TestCase):
    def test_visual_without_pygame_falls_back_to_headless(self):
        # Simulate pygame being uninstallable: `import pygame` -> ImportError
        with mock.patch.dict(sys.modules, {"pygame": None}):
            buf = io.StringIO()
            with redirect_stdout(buf):
                report = main(["--visual", "--steps", "5"],
                              orchestrator_factory=_factory)
        output = buf.getvalue()
        self.assertIn("falling back to headless", output)
        self.assertIsInstance(report, dict)
        self.assertEqual(report["grade"], "A")


class TestMain(unittest.TestCase):
    def test_main_headless_returns_report(self):
        buf = io.StringIO()
        with redirect_stdout(buf):
            report = main(["--steps", "3"], orchestrator_factory=_factory)
        self.assertIsInstance(report, dict)
        self.assertIn("AFTER-ACTION REPORT", buf.getvalue())


# ══════════════════════════════════════════════════════════
#  Showcase guided tour (pure logic, no pygame needed)
# ══════════════════════════════════════════════════════════

class _FakeBus:
    def __init__(self):
        self.subs = {}

    def subscribe(self, etype, fn):
        self.subs.setdefault(etype, []).append(fn)

    def fire(self, etype, t, details=None):
        from trainer.common import EventType, SimEvent  # noqa: F401
        e = SimEvent(t=t, type=etype, details=details or {})
        for fn in self.subs.get(etype, []):
            fn(e)


class _TourOrch:
    def __init__(self):
        from types import SimpleNamespace
        self.bus = _FakeBus()
        self.tracks = []
        self.injected = []
        self.ns = SimpleNamespace(bus=self.bus, tracks=self.tracks)

    def inject_wave(self, profile, count):
        self.injected.append((profile, count))
        return list(range(count))


class TestShowcaseTour(unittest.TestCase):
    def _director(self):
        o = _TourOrch()
        # Director only needs .bus / .tracks; give it the namespace.
        o.ns.inject_wave = o.inject_wave
        o.ns.injected = o.injected
        return ShowcaseDirector(o.ns, steps=300), o

    def test_numbered_tour_fires_in_order(self):
        from trainer.common import EventType
        d, o = self._director()
        o.bus.fire(EventType.SCENARIO_START, 0.0)
        o.bus.fire(EventType.ADVERSARY_SPAWNED, 20.0, {"profile": "RECON"})
        o.bus.fire(EventType.TRACK_CLASSIFIED, 25.0,
                   {"track_id": 7, "classification": "HOSTILE"})
        o.bus.fire(EventType.INTERCEPT_ASSIGNED, 30.0,
                   {"interceptor_id": 0, "track_id": 7})
        o.bus.fire(EventType.NEUTRALIZED, 60.0,
                   {"drone_id": 100, "interceptor_id": 0})
        o.bus.fire(EventType.ZONE_VIOLATION, 70.0,
                   {"drone_id": 101, "zone_id": "no_fly_hq"})
        tour = [b[1] for b in d.banners if b[1].startswith("FEATURE")]
        nums = [t.split("—")[0].strip() for t in tour]
        self.assertEqual(nums, ["FEATURE 1/8", "FEATURE 2/8", "FEATURE 3/8",
                               "FEATURE 4/8", "FEATURE 5/8", "FEATURE 6/8"])

    def test_tour_fires_once_per_feature(self):
        from trainer.common import EventType
        d, o = self._director()
        o.bus.fire(EventType.SCENARIO_START, 0.0)
        o.bus.fire(EventType.SCENARIO_START, 1.0)
        tour = [b[1] for b in d.banners if b[1].startswith("FEATURE")]
        self.assertEqual(len(tour), 1)

    def test_beats_fire_and_inject_threat_library(self):
        d, o = self._director()
        d.update(5, 5.0)
        self.assertEqual(o.injected, [])
        d.update(6, 6.0)      # opening beat, no injection
        self.assertEqual(o.injected, [])
        d.update(102, 102.0)  # SWARM beat
        self.assertEqual(o.injected, [("SWARM", 3)])
        lib = [b[1] for b in d.banners if "THREAT LIBRARY" in b[1]]
        self.assertTrue(any("7/8" in b for b in lib))
        d.update(201, 201.0)  # KAMIKAZE beat
        self.assertEqual(o.injected, [("SWARM", 3), ("KAMIKAZE", 2)])

    def test_tour_progress_states(self):
        from trainer.common import EventType
        d, o = self._director()
        prog = d.tour_progress()
        self.assertEqual([s for _, _, s in prog],
                         ["current"] + ["todo"] * 7)
        o.bus.fire(EventType.SCENARIO_START, 0.0)
        o.bus.fire(EventType.ADVERSARY_SPAWNED, 20.0, {"profile": "RECON"})
        prog = d.tour_progress()
        self.assertEqual([s for _, _, s in prog],
                         ["done", "done", "current"] + ["todo"] * 5)
        d.update(102, 102.0)  # SWARM injection beat marks library done
        prog = dict((k, s) for k, _, s in d.tour_progress())
        self.assertEqual(prog["library"], "done")
        d.update(300, 300.0)  # end of run marks scoring done
        prog = dict((k, s) for k, _, s in d.tour_progress())
        self.assertEqual(prog["scoring"], "done")

    def test_no_bus_still_constructs(self):
        from types import SimpleNamespace
        d = ShowcaseDirector(SimpleNamespace(tracks=[]), steps=100)
        d.update(50, 50.0)  # must not raise
        self.assertEqual(d.next_beat, 2)  # first two beats fired


if __name__ == "__main__":
    unittest.main()
