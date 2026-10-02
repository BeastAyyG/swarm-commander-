#!/usr/bin/env python3
"""
test_trainer_analytics.py — Unit tests for trainer/analytics.py
================================================================
Hand-made report dicts; files only in tmp dirs.

Run with:
    pytest tests/test_trainer_analytics.py -v
"""

import json
import os
import sys
import tempfile
import unittest

_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_SRC_DIR = os.path.join(_REPO_ROOT, "src")
if _SRC_DIR not in sys.path:
    sys.path.insert(0, _SRC_DIR)

from trainer.analytics import (
    load_reports,
    collect_reports,
    summarize_reports,
    trend_table,
    write_markdown,
)


def _report(**kw):
    base = {
        "scenario_name": "basic",
        "seed": 0,
        "difficulty": "normal",
        "adversaries_spawned": 3,
        "adversaries_neutralized": 2,
        "interception_rate": 2 / 3,
        "initial_detection_latency_s": 12.0,
        "mean_time_to_neutralize_s": 45.0,
        "false_alarms": 1,
        "assets_hit": [],
        "asset_damage": 0.0,
        "grade": "B",
        "duration_s": 300.0,
    }
    base.update(kw)
    return base


class TestLoadReports(unittest.TestCase):
    def test_single_report_file(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "r.json")
            with open(p, "w") as fh:
                json.dump(_report(), fh)
            reports, skipped = load_reports([p])
        self.assertEqual(len(reports), 1)
        self.assertEqual(skipped, 0)
        self.assertEqual(reports[0]["scenario_name"], "basic")

    def test_batch_json_with_results_key(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "b.json")
            with open(p, "w") as fh:
                json.dump({"results": [_report(seed=1), _report(seed=2)]}, fh)
            reports, skipped = load_reports([p])
        self.assertEqual(len(reports), 2)
        self.assertEqual(skipped, 0)

    def test_corrupt_and_missing_files_are_skipped_and_counted(self):
        with tempfile.TemporaryDirectory() as d:
            bad = os.path.join(d, "bad.json")
            with open(bad, "w") as fh:
                fh.write("{not json")
            empty = os.path.join(d, "empty.json")
            with open(empty, "w") as fh:
                json.dump({"no": "reports"}, fh)
            reports, skipped = load_reports([bad, empty, os.path.join(d, "nope.json")])
        self.assertEqual(reports, [])
        self.assertEqual(skipped, 3)

    def test_list_top_level(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "l.json")
            with open(p, "w") as fh:
                json.dump([_report(), _report()], fh)
            reports, skipped = load_reports([p])
        self.assertEqual(len(reports), 2)
        self.assertEqual(skipped, 0)


class TestCollectReports(unittest.TestCase):
    def test_picks_up_json_files_non_recursive(self):
        with tempfile.TemporaryDirectory() as d:
            sub = os.path.join(d, "sub")
            os.makedirs(sub)
            for name, where in (("a.json", d), ("b.JSON", d), ("c.json", sub), ("d.txt", d)):
                with open(os.path.join(where, name), "w") as fh:
                    fh.write(json.dumps(_report()))
            reports, skipped = collect_reports(d)
        self.assertEqual(len(reports), 2)  # a.json + b.JSON; sub/ not recursed, .txt ignored
        self.assertEqual(skipped, 0)

    def test_missing_directory(self):
        reports, skipped = collect_reports("/tmp/does-not-exist-analytics-xyz")
        self.assertEqual(reports, [])
        self.assertEqual(skipped, 0)


class TestSummarizeReports(unittest.TestCase):
    def test_math_and_none_latency_skipping(self):
        reps = [
            _report(interception_rate=1.0, initial_detection_latency_s=10.0,
                    mean_time_to_neutralize_s=30.0, false_alarms=0,
                    asset_damage=100.0, grade="S"),
            _report(interception_rate=0.5, initial_detection_latency_s=None,
                    mean_time_to_neutralize_s=None, false_alarms=2,
                    asset_damage=50.0, grade="C"),
        ]
        s = summarize_reports(reps)
        self.assertEqual(s["n"], 2)
        self.assertAlmostEqual(s["mean_interception_rate"], 0.75)
        self.assertAlmostEqual(s["std_interception_rate"], 0.25)  # population std
        self.assertAlmostEqual(s["mean_detection_latency_s"], 10.0)  # None skipped
        self.assertAlmostEqual(s["mean_time_to_neutralize_s"], 30.0)
        self.assertEqual(s["total_false_alarms"], 2)
        self.assertAlmostEqual(s["total_asset_damage"], 150.0)
        self.assertEqual(s["grade_histogram"], {"S": 1, "C": 1})

    def test_empty_input(self):
        s = summarize_reports([])
        self.assertEqual(s["n"], 0)
        self.assertIsNone(s["mean_interception_rate"])
        self.assertIsNone(s["std_interception_rate"])
        self.assertIsNone(s["mean_detection_latency_s"])
        self.assertEqual(s["total_false_alarms"], 0)
        self.assertEqual(s["grade_histogram"], {})
        self.assertEqual(s["by_scenario"], {})
        self.assertEqual(s["by_difficulty"], {})

    def test_by_scenario_and_by_difficulty_grouping(self):
        reps = [
            _report(scenario_name="alpha", difficulty="easy", interception_rate=1.0,
                    initial_detection_latency_s=5.0, asset_damage=0.0, grade="S"),
            _report(scenario_name="alpha", difficulty="hard", interception_rate=0.0,
                    initial_detection_latency_s=60.0, asset_damage=200.0, grade="D"),
            _report(scenario_name="beta", difficulty="easy", interception_rate=0.5,
                    initial_detection_latency_s=None, asset_damage=10.0, grade="C"),
        ]
        s = summarize_reports(reps)
        self.assertEqual(set(s["by_scenario"]), {"alpha", "beta"})
        a = s["by_scenario"]["alpha"]
        self.assertEqual(a["n"], 2)
        self.assertAlmostEqual(a["mean_interception_rate"], 0.5)
        self.assertAlmostEqual(a["mean_latency"], 32.5)
        self.assertAlmostEqual(a["total_damage"], 200.0)
        self.assertEqual(a["grades"], {"S": 1, "D": 1})
        b = s["by_scenario"]["beta"]
        self.assertIsNone(b["mean_latency"])  # all-None latencies -> None
        self.assertEqual(set(s["by_difficulty"]), {"easy", "hard"})
        self.assertEqual(s["by_difficulty"]["easy"]["n"], 2)
        self.assertAlmostEqual(s["by_difficulty"]["hard"]["total_damage"], 200.0)


class TestTrendTable(unittest.TestCase):
    def test_empty_input(self):
        self.assertEqual(trend_table([]), "No reports.")

    def test_contains_headers_and_scenario_names(self):
        reps = [
            _report(scenario_name="alpha", interception_rate=1.0, grade="S"),
            _report(scenario_name="beta", interception_rate=0.0, grade="D"),
        ]
        t = trend_table(reps)
        for token in ("scenario", "eps", "intercept%", "latency_s", "damage", "grades",
                      "alpha", "beta"):
            self.assertIn(token, t)
        # grades column format like "S:1"
        self.assertIn("S:1", t)
        self.assertIn("D:1", t)


class TestWriteMarkdown(unittest.TestCase):
    def test_creates_file_with_sections(self):
        reps = [_report(scenario_name="alpha", difficulty="easy", grade="S")]
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "nested", "report.md")
            ret = write_markdown(reps, p, title="Test Analytics")
            self.assertEqual(ret, p)
            self.assertTrue(os.path.isfile(p))
            with open(p) as fh:
                text = fh.read()
        for section in ("# Test Analytics", "## Summary", "## By scenario",
                        "## By difficulty", "## Grade histogram",
                        "alpha", "easy"):
            self.assertIn(section, text)

    def test_empty_reports(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "empty.md")
            write_markdown([], p)
            with open(p) as fh:
                text = fh.read()
        self.assertIn("## Summary", text)
        self.assertIn("_No reports._", text)


if __name__ == "__main__":
    unittest.main()
