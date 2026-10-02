#!/usr/bin/env python3
"""
test_trainer_batch.py — Unit tests for the batch scenario runner
=================================================================
Run with:
    pytest tests/test_trainer_batch.py -v
"""

import csv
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

from trainer.batch import BatchRunner, build_parser, main  # noqa: E402


# ══════════════════════════════════════════════════════════
#  Fakes
# ══════════════════════════════════════════════════════════

def _canned_report(seed, grade="A", rate=0.75):
    return {
        "scenario_name": "test",
        "adversaries_spawned": 4,
        "adversaries_neutralized": 3,
        "interception_rate": rate,
        "initial_detection_latency_s": 10.0 + seed,
        "mean_time_to_neutralize_s": 60.0,
        "false_alarms": 1,
        "assets_hit": ["hq"],
        "asset_damage": 100.0,
        "grade": grade,
    }


class FakeOrchestrator:
    """Implements the TrainerOrchestrator contract for tests."""

    seen = []          # class-level log of (scenario, seed, difficulty)
    fail_on_seeds = set()

    def __init__(self, scenario, seed, difficulty):
        self.scenario = scenario
        self.seed = seed
        self.difficulty = difficulty
        self.reset_called = False
        FakeOrchestrator.seen.append((scenario, seed, difficulty))

    def reset(self):
        self.reset_called = True

    def run(self, max_steps=None):
        if self.seed in FakeOrchestrator.fail_on_seeds:
            raise RuntimeError(f"boom on seed {self.seed}")
        assert self.reset_called, "run() called before reset()"
        grades = ["A", "B", "C", "S", "D"]
        return _canned_report(self.seed, grade=grades[self.seed % 5],
                              rate=0.5 + 0.1 * (self.seed % 5))


def fake_factory(scenario, seed, difficulty):
    return FakeOrchestrator(scenario, seed, difficulty)


# ══════════════════════════════════════════════════════════
#  Tests
# ══════════════════════════════════════════════════════════

class TestBatchRunner(unittest.TestCase):
    def setUp(self):
        FakeOrchestrator.seen = []
        FakeOrchestrator.fail_on_seeds = set()
        self.runner = BatchRunner(orchestrator_factory=fake_factory)

    # ── run_episode ──────────────────────────────────────
    def test_run_episode_adds_seed_and_difficulty(self):
        row = self.runner.run_episode("scen.json", seed=7, difficulty="hard")
        self.assertEqual(row["seed"], 7)
        self.assertEqual(row["difficulty"], "hard")
        self.assertEqual(row["scenario_name"], "test")

    def test_run_episode_calls_reset_before_run(self):
        self.runner.run_episode("scen.json", seed=1)
        self.assertEqual(len(FakeOrchestrator.seen), 1)
        scenario, seed, difficulty = FakeOrchestrator.seen[0]
        self.assertEqual((scenario, seed, difficulty), ("scen.json", 1, "normal"))

    def test_run_episode_without_factory_raises(self):
        with self.assertRaises(RuntimeError):
            BatchRunner().run_episode("scen.json", seed=0)

    # ── run ──────────────────────────────────────────────
    def test_run_uses_sequential_seeds_from_base(self):
        results = self.runner.run("scen.json", episodes=3, base_seed=10)
        self.assertEqual([r["seed"] for r in results], [10, 11, 12])

    def test_run_episodes_less_than_one_raises(self):
        with self.assertRaises(ValueError):
            self.runner.run("scen.json", episodes=0)
        with self.assertRaises(ValueError):
            self.runner.run("scen.json", episodes=-3)

    def test_run_progress_callback_called_per_episode(self):
        calls = []
        results = self.runner.run("scen.json", episodes=3,
                                  progress_cb=lambda i, n, r: calls.append((i, n, r["seed"])))
        self.assertEqual(len(calls), 3)
        self.assertEqual(calls[0], (1, 3, 0))
        self.assertEqual(calls[2], (3, 3, 2))
        self.assertEqual(len(results), 3)

    def test_exception_in_one_episode_does_not_stop_batch(self):
        FakeOrchestrator.fail_on_seeds = {1}
        results = self.runner.run("scen.json", episodes=3)
        self.assertEqual(len(results), 3)
        self.assertNotIn("error", results[0])
        self.assertIn("error", results[1])
        self.assertIn("boom on seed 1", results[1]["error"])
        self.assertEqual(results[1]["seed"], 1)
        self.assertNotIn("error", results[2])

    # ── summarize ────────────────────────────────────────
    def test_summarize_math(self):
        results = [
            dict(_canned_report(0, grade="A", rate=0.5), seed=0, difficulty="normal"),
            dict(_canned_report(1, grade="A", rate=1.0), seed=1, difficulty="normal"),
        ]
        s = BatchRunner.summarize(results)
        self.assertEqual(s["n"], 2)
        self.assertEqual(s["errors"], 0)
        self.assertAlmostEqual(s["interception_rate"]["mean"], 0.75)
        self.assertAlmostEqual(s["interception_rate"]["std"], 0.25)  # population std
        self.assertEqual(s["grades"], {"A": 2})
        self.assertAlmostEqual(s["false_alarms"]["mean"], 1.0)
        self.assertAlmostEqual(s["asset_damage"]["total"], 200.0)

    def test_summarize_ignores_error_rows(self):
        results = [
            dict(_canned_report(0, grade="B", rate=0.8), seed=0, difficulty="normal"),
            {"seed": 1, "difficulty": "normal", "error": "kaboom"},
        ]
        s = BatchRunner.summarize(results)
        self.assertEqual(s["n"], 1)
        self.assertEqual(s["errors"], 1)
        self.assertAlmostEqual(s["interception_rate"]["mean"], 0.8)
        self.assertEqual(s["grades"], {"B": 1})

    def test_summarize_skips_none_latencies(self):
        r1 = dict(_canned_report(0), seed=0, difficulty="normal")
        r1["initial_detection_latency_s"] = None
        r1["mean_time_to_neutralize_s"] = None
        r2 = dict(_canned_report(1), seed=1, difficulty="normal")
        r2["initial_detection_latency_s"] = 20.0
        r2["mean_time_to_neutralize_s"] = 40.0
        s = BatchRunner.summarize([r1, r2])
        self.assertAlmostEqual(s["initial_detection_latency_s"]["mean"], 20.0)
        self.assertAlmostEqual(s["mean_time_to_neutralize_s"]["mean"], 40.0)

    def test_summarize_all_none_latency_gives_none(self):
        r = dict(_canned_report(0), seed=0, difficulty="normal")
        r["initial_detection_latency_s"] = None
        s = BatchRunner.summarize([r])
        self.assertIsNone(s["initial_detection_latency_s"]["mean"])

    def test_summarize_empty_results(self):
        s = BatchRunner.summarize([])
        self.assertEqual(s["n"], 0)
        self.assertEqual(s["errors"], 0)
        self.assertIsNone(s["interception_rate"]["mean"])
        self.assertEqual(s["grades"], {})

    def test_summarize_grade_histogram(self):
        results = [dict(_canned_report(i, grade=g), seed=i, difficulty="normal")
                   for i, g in enumerate(["S", "A", "A", "D"])]
        s = BatchRunner.summarize(results)
        self.assertEqual(s["grades"], {"S": 1, "A": 2, "D": 1})

    # ── write_csv ────────────────────────────────────────
    def test_write_csv_roundtrip(self):
        results = [
            dict(_canned_report(0, grade="A"), seed=0, difficulty="normal"),
            {"seed": 1, "difficulty": "hard", "error": "kaboom"},
        ]
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "nested", "dir", "results.csv")
            BatchRunner.write_csv(results, path)
            self.assertTrue(os.path.exists(path))
            with open(path) as fh:
                rows = list(csv.DictReader(fh))
        self.assertEqual(len(rows), 2)
        self.assertEqual(rows[0]["seed"], "0")
        self.assertEqual(rows[0]["grade"], "A")
        self.assertEqual(rows[0]["assets_hit"], "hq")
        self.assertEqual(rows[1]["error"], "kaboom")
        self.assertEqual(rows[1]["grade"], "")

    # ── CLI parser ───────────────────────────────────────
    def test_parser_defaults(self):
        args = build_parser().parse_args(["scen.json"])
        self.assertEqual(args.episodes, 5)
        self.assertEqual(args.difficulty, "normal")
        self.assertEqual(args.base_seed, 0)
        self.assertFalse(args.summary)

    def test_parser_options(self):
        args = build_parser().parse_args(
            ["scen.json", "--episodes", "10", "--difficulty", "hard",
             "--base-seed", "42", "--out", "r.csv", "--summary"])
        self.assertEqual((args.episodes, args.difficulty, args.base_seed),
                         (10, "hard", 42))
        self.assertEqual(args.out, "r.csv")
        self.assertTrue(args.summary)

    def test_main_writes_csv_and_json_and_summary(self):
        # Patch the default factory by monkeypatching module attr.
        import trainer.batch as batch_mod
        orig = batch_mod._default_factory
        batch_mod._default_factory = fake_factory
        try:
            with tempfile.TemporaryDirectory() as tmp:
                csv_path = os.path.join(tmp, "r.csv")
                json_path = os.path.join(tmp, "r.json")
                rc = main(["scen.json", "--episodes", "2", "--out", csv_path,
                           "--json-out", json_path, "--summary"])
                self.assertEqual(rc, 0)
                with open(json_path) as fh:
                    data = json.load(fh)
                self.assertEqual(len(data), 2)
                self.assertTrue(os.path.exists(csv_path))
        finally:
            batch_mod._default_factory = orig


if __name__ == "__main__":
    unittest.main()
