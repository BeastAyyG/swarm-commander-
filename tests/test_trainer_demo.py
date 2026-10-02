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


if __name__ == "__main__":
    unittest.main()
