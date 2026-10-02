#!/usr/bin/env python3
"""
test_trainer_instructor.py — Unit tests for the instructor console
===================================================================
Drives InstructorConsole with a FakeOrchestrator implementing the
orchestrator contract (the real one is built in the integration pass).

Run with:
    pytest tests/test_trainer_instructor.py -v
"""

import io
import os
import sys
import unittest

# ── path setup ────────────────────────────────────────────
_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_SRC_DIR = os.path.join(_REPO_ROOT, "src")
if _SRC_DIR not in sys.path:
    sys.path.insert(0, _SRC_DIR)

from trainer.instructor import InstructorConsole, format_report  # noqa: E402


# ══════════════════════════════════════════════════════════
#  Fake orchestrator (implements the contract)
# ══════════════════════════════════════════════════════════

class FakeTrack:
    def __init__(self, track_id, x, y, alt, classification, confidence):
        self.track_id = track_id
        self.x = x
        self.y = y
        self.alt = alt
        self.classification = classification
        self.confidence = confidence


class FakeOrchestrator:
    """Minimal duck-typed stand-in for TrainerOrchestrator."""

    def __init__(self, scenario=None, **kwargs):
        self.scenario = scenario
        self.calls = []
        self._paused = False
        self._t = 0.0
        self.difficulty = "normal"
        self.step_dt = 1.0

    # -- clock --
    def reset(self):
        self.calls.append("reset")
        self._t = 0.0

    def step(self, dt=None):
        self.calls.append(("step", dt))
        self._t += self.step_dt if dt is None else dt

    def run(self, max_steps=None):
        self.calls.append(("run", max_steps))
        return {
            "grade": "A",
            "scenario_name": "fake",
            "duration_s": 300.0,
            "adversaries_spawned": 2,
            "adversaries_neutralized": 2,
            "interception_rate": 1.0,
            "initial_detection_latency_s": 12.5,
            "mean_time_to_neutralize_s": 45.0,
            "false_alarms": 0,
            "assets_hit": [],
            "asset_damage": 0,
            "events_total": 42,
        }

    def pause(self):
        self.calls.append("pause")
        self._paused = True

    def resume(self):
        self.calls.append("resume")
        self._paused = False

    @property
    def paused(self):
        return self._paused

    # -- scenario control --
    def set_difficulty(self, level):
        self.calls.append(("set_difficulty", level))
        self.difficulty = level

    def inject_wave(self, profile, count=1, spawn=None,
                    target_asset=None, speed=None):
        self.calls.append(("inject_wave", profile, count))
        return list(range(100, 100 + count))

    # -- tasking --
    def assign_interceptor(self, interceptor_id, track_id):
        self.calls.append(("assign", interceptor_id, track_id))

    def auto_assign(self):
        self.calls.append("auto_assign")
        return 2

    # -- awareness --
    def status(self):
        return {
            "t": self._t,
            "paused": self._paused,
            "defenders": [
                {"id": 1, "x": 0.0, "y": 0.0, "alt": 25.0,
                 "state": "AIRBORNE", "assignment": None},
                {"id": 2, "x": 10.0, "y": -10.0, "alt": 25.0,
                 "state": "AIRBORNE", "assignment": 7},
            ],
            "adversaries_active": 1,
            "tracks": [
                {"id": 7, "x": 200.0, "y": 150.0, "alt": 40.0,
                 "classification": "HOSTILE", "confidence": 0.92},
            ],
            "assets": [
                {"id": "hq", "x": 250.0, "y": 0.0, "hit": False},
            ],
        }

    @property
    def tracks(self):
        return [FakeTrack(7, 200.0, 150.0, 40.0, "HOSTILE", 0.92)]

    @property
    def report(self):
        return self.run()


# ══════════════════════════════════════════════════════════
#  Tests
# ══════════════════════════════════════════════════════════

class TestInstructorConsole(unittest.TestCase):
    """Tests for trainer/instructor.py."""

    def setUp(self):
        self.fake = FakeOrchestrator(scenario="dummy")
        self.buf = io.StringIO()
        self.console = InstructorConsole(self.fake, stdout=self.buf)

    def output(self):
        return self.buf.getvalue()

    # ── scenarios listing ─────────────────────────────────
    def test_scenarios_lists_available_files(self):
        self.console.onecmd("scenarios")
        out = self.output()
        self.assertIn("basic_intrusion.json", out)
        self.assertIn("swarm_attack.json", out)
        self.assertIn("Basic Intrusion", out)

    # ── load ──────────────────────────────────────────────
    def test_load_replaces_orchestrator_and_resets(self):
        self.console.onecmd("load basic_intrusion")
        orch = self.console.orchestrator
        self.assertIsNot(orch, self.fake)
        self.assertTrue(orch.scenario.endswith("basic_intrusion.json"))
        self.assertIn("reset", orch.calls)
        self.assertIn("Loaded scenario", self.output())

    def test_load_with_json_suffix(self):
        self.console.onecmd("load swarm_attack.json")
        orch = self.console.orchestrator
        self.assertTrue(orch.scenario.endswith("swarm_attack.json"))

    def test_load_missing_file_does_not_raise_and_keeps_old(self):
        self.console.onecmd("load does_not_exist")
        self.assertIs(self.console.orchestrator, self.fake)
        self.assertIn("not found", self.output())

    def test_load_no_arg_prints_usage(self):
        self.console.onecmd("load")
        self.assertIs(self.console.orchestrator, self.fake)
        self.assertIn("Usage", self.output())

    # ── start ─────────────────────────────────────────────
    def test_start_runs_and_prints_report(self):
        self.console.onecmd("start")
        self.assertIn("reset", self.fake.calls)
        self.assertTrue(any(c[0] == "run" for c in self.fake.calls
                            if isinstance(c, tuple)))
        out = self.output()
        self.assertIn("AFTER-ACTION REPORT", out)
        self.assertIn("GRADE: A", out)

    # ── difficulty ────────────────────────────────────────
    def test_difficulty_valid(self):
        self.console.onecmd("difficulty hard")
        self.assertEqual(self.fake.difficulty, "hard")
        self.assertIn("hard", self.output())

    def test_difficulty_invalid_does_not_raise(self):
        self.console.onecmd("difficulty insane")
        self.assertEqual(self.fake.difficulty, "normal")
        self.assertNotIn(("set_difficulty", "insane"), self.fake.calls)
        self.assertIn("Usage", self.output())

    # ── pause / resume / step ─────────────────────────────
    def test_pause_and_resume(self):
        self.console.onecmd("pause")
        self.assertTrue(self.fake.paused)
        self.assertIn("Paused", self.output())
        self.console.onecmd("resume")
        self.assertFalse(self.fake.paused)
        self.assertIn("Resumed", self.output())

    def test_step_advances_n_ticks(self):
        self.console.onecmd("pause")
        self.console.onecmd("step 3")
        steps = [c for c in self.fake.calls if isinstance(c, tuple)
                 and c[0] == "step"]
        self.assertEqual(len(steps), 3)
        self.assertIn("Advanced 3 tick(s)", self.output())

    def test_step_defaults_to_one(self):
        self.console.onecmd("pause")
        self.console.onecmd("step")
        steps = [c for c in self.fake.calls if isinstance(c, tuple)
                 and c[0] == "step"]
        self.assertEqual(len(steps), 1)

    def test_step_warns_when_not_paused_but_still_steps(self):
        self.console.onecmd("step")
        out = self.output()
        self.assertIn("not paused", out)
        self.assertTrue(any(isinstance(c, tuple) and c[0] == "step"
                            for c in self.fake.calls))

    def test_step_bad_count_does_not_raise(self):
        self.console.onecmd("step banana")
        self.assertIn("Error", self.output())
        self.console.onecmd("step 0")
        self.assertIn("Error", self.output())

    # ── status / tracks ───────────────────────────────────
    def test_status_contains_section_headers(self):
        self.console.onecmd("status")
        out = self.output()
        self.assertIn("Defenders", out)
        self.assertIn("Adversaries", out)
        self.assertIn("Tracks", out)
        self.assertIn("Assets", out)
        self.assertIn("HOSTILE", out)

    def test_tracks_lists_track_objects(self):
        self.console.onecmd("tracks")
        out = self.output()
        self.assertIn("T7", out)
        self.assertIn("HOSTILE", out)
        self.assertIn("0.92", out)

    # ── inject / assign / auto ────────────────────────────
    def test_inject_forwards_profile_and_count(self):
        self.console.onecmd("inject ATTACK 3")
        self.assertIn(("inject_wave", "ATTACK", 3), self.fake.calls)
        out = self.output()
        self.assertIn("ATTACK", out)
        self.assertIn("100", out)  # returned drone ids

    def test_inject_defaults_to_one(self):
        self.console.onecmd("inject recon")
        self.assertIn(("inject_wave", "RECON", 1), self.fake.calls)

    def test_inject_bad_profile_does_not_raise(self):
        self.console.onecmd("inject BOGUS 2")
        self.assertFalse(any(isinstance(c, tuple) and c[0] == "inject_wave"
                             for c in self.fake.calls))
        self.assertIn("Unknown profile", self.output())

    def test_assign_delegates(self):
        self.console.onecmd("assign 1 7")
        self.assertIn(("assign", 1, 7), self.fake.calls)
        self.assertIn("tasked", self.output())

    def test_assign_bad_args_do_not_raise(self):
        self.console.onecmd("assign 1")
        self.assertIn("Usage", self.output())
        self.console.onecmd("assign x y")
        self.assertIn("Error", self.output())

    def test_auto_delegates(self):
        self.console.onecmd("auto")
        self.assertIn("auto_assign", self.fake.calls)
        self.assertIn("2 interceptor", self.output())

    # ── report ────────────────────────────────────────────
    def test_report_prints_formatted(self):
        self.console.onecmd("report")
        out = self.output()
        self.assertIn("AFTER-ACTION REPORT", out)
        self.assertIn("Interception rate", out)
        self.assertIn("100.0%", out)

    # ── unknown commands / exit ───────────────────────────
    def test_unknown_command_does_not_raise(self):
        self.console.onecmd("frobnicate the moon")
        self.assertIn("Unknown command", self.output())

    def test_quit_and_exit_return_true(self):
        self.assertTrue(self.console.do_quit(""))
        self.assertTrue(self.console.do_exit(""))
        self.assertTrue(self.console.do_EOF(""))

    def test_empty_line_does_nothing(self):
        self.console.onecmd("")
        self.assertEqual(self.output(), "")


class TestFormatReport(unittest.TestCase):
    """Tests for the standalone format_report helper."""

    def test_none_renders_as_na(self):
        out = format_report({"initial_detection_latency_s": None,
                             "grade": "B"})
        self.assertIn("N/A", out)
        self.assertIn("GRADE: B", out)

    def test_empty_assets_hit_renders_none(self):
        out = format_report({"assets_hit": []})
        self.assertIn("none", out)

    def test_non_dict_passthrough(self):
        self.assertEqual(format_report("hello"), "hello")


if __name__ == "__main__":
    unittest.main()
