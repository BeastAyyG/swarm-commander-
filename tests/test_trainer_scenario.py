#!/usr/bin/env python3
"""
test_trainer_scenario.py — Unit tests for trainer/scenario.py
===============================================================
Tests scenario JSON loading/validation and the ScenarioEngine clock,
wave scheduling, event emission, and asset hit detection.

Run with:
    pytest tests/test_trainer_scenario.py -v
"""

import copy
import json
import os
import sys
import tempfile
import unittest

# ── path setup ────────────────────────────────────────────
# Support running from repo root or from the tests/ directory
_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_SRC_DIR = os.path.join(_REPO_ROOT, "src")
if _SRC_DIR not in sys.path:
    sys.path.insert(0, _SRC_DIR)

from trainer.common import EventBus, EventType
from trainer.scenario import ScenarioEngine, load_scenario

_BASIC = os.path.join(_REPO_ROOT, "scenarios", "basic_intrusion.json")
_SWARM = os.path.join(_REPO_ROOT, "scenarios", "swarm_attack.json")


def _minimal_scenario(**over):
    """Build a minimal valid scenario dict for targeted tests."""
    sc = {
        "name": "Test",
        "description": "unit test scenario",
        "duration_s": 100.0,
        "defenders": {
            "count": 2, "formation": "V", "spacing": 10.0,
            "base": {"x": 0.0, "y": 0.0}, "cruise_alt": 30.0,
        },
        "protected_assets": [
            {"id": "a1", "x": 100.0, "y": 0.0, "radius": 20.0, "value": 50.0},
        ],
        "waves": [
            {"at_s": 10.0, "profile": "RECON", "count": 1,
             "spawn": {"x": -300.0, "y": 0.0, "alt": 40.0},
             "target_asset": "a1", "speed": 10.0},
        ],
    }
    sc.update(over)
    return sc


def _write_tmp(scenario_dict):
    fh = tempfile.NamedTemporaryFile("w", suffix=".json", delete=False)
    json.dump(scenario_dict, fh)
    fh.close()
    return fh.name


class _BusRecorder:
    """Collects every event emitted on the bus, in order."""

    def __init__(self, bus):
        self.events = []
        for et in (EventType.SCENARIO_START, EventType.SCENARIO_END,
                   EventType.ADVERSARY_SPAWNED):
            bus.subscribe(et, self.events.append)


class TestLoadScenario(unittest.TestCase):
    def test_load_basic_intrusion(self):
        sc = load_scenario(_BASIC)
        self.assertEqual(sc["name"], "Basic Intrusion")
        self.assertEqual(sc["duration_s"], 300.0)
        self.assertEqual(sc["dt"], 1.0)
        self.assertEqual(sc["defenders"]["count"], 3)
        self.assertEqual(len(sc["protected_assets"]), 1)
        self.assertEqual(len(sc["waves"]), 2)
        self.assertEqual([w["profile"] for w in sc["waves"]],
                         ["RECON", "ATTACK"])

    def test_load_swarm_attack_sorted(self):
        sc = load_scenario(_SWARM)
        at_s = [w["at_s"] for w in sc["waves"]]
        self.assertEqual(at_s, sorted(at_s))
        self.assertEqual(at_s, [15.0, 60.0, 65.0, 180.0])
        # wave_index matches sorted position
        for i, w in enumerate(sc["waves"]):
            self.assertEqual(w["wave_index"], i)

    def test_load_missing_file(self):
        with self.assertRaises(FileNotFoundError):
            load_scenario(os.path.join(_REPO_ROOT, "scenarios", "nope.json"))

    def test_load_invalid_json(self):
        fh = tempfile.NamedTemporaryFile("w", suffix=".json", delete=False)
        fh.write("{not valid json")
        fh.close()
        with self.assertRaises(ValueError):
            load_scenario(fh.name)

    def test_load_missing_name(self):
        sc = _minimal_scenario()
        del sc["name"]
        with self.assertRaises(ValueError) as cm:
            load_scenario(_write_tmp(sc))
        self.assertIn("name", str(cm.exception))

    def test_load_bad_duration(self):
        sc = _minimal_scenario(duration_s=-5)
        with self.assertRaises(ValueError) as cm:
            load_scenario(_write_tmp(sc))
        self.assertIn("duration_s", str(cm.exception))

    def test_load_unknown_target_asset(self):
        sc = _minimal_scenario()
        sc["waves"][0]["target_asset"] = "does-not-exist"
        with self.assertRaises(ValueError) as cm:
            load_scenario(_write_tmp(sc))
        self.assertIn("target_asset", str(cm.exception))

    def test_load_zero_wave_count(self):
        sc = _minimal_scenario()
        sc["waves"][0]["count"] = 0
        with self.assertRaises(ValueError) as cm:
            load_scenario(_write_tmp(sc))
        self.assertIn("count", str(cm.exception))

    def test_load_duplicate_asset_id(self):
        sc = _minimal_scenario()
        sc["protected_assets"].append(
            {"id": "a1", "x": 0.0, "y": 50.0, "radius": 5.0, "value": 1.0})
        with self.assertRaises(ValueError) as cm:
            load_scenario(_write_tmp(sc))
        self.assertIn("duplicate", str(cm.exception))

    def test_load_dt_default(self):
        sc = _minimal_scenario()  # no "dt" key: optional, defaults to 1.0
        loaded = load_scenario(_write_tmp(sc))
        self.assertEqual(loaded["dt"], 1.0)


class TestScenarioEngine(unittest.TestCase):
    def _engine(self, path=_BASIC):
        bus = EventBus()
        rec = _BusRecorder(bus)
        eng = ScenarioEngine(load_scenario(path), bus)
        return eng, bus, rec

    def test_wave_emission_timing(self):
        eng, _, _ = self._engine()
        self.assertEqual(eng.step(10.0), [])          # t=10, nothing yet
        fired = eng.step(10.0)                        # t=20 -> RECON fires
        self.assertEqual(len(fired), 1)
        self.assertEqual(fired[0]["profile"], "RECON")
        self.assertEqual(fired[0]["wave_index"], 0)
        self.assertEqual(eng.step(50.0), [])          # t=70, quiet
        fired = eng.step(50.0)                        # t=120 -> ATTACK fires
        self.assertEqual(len(fired), 1)
        self.assertEqual(fired[0]["profile"], "ATTACK")

    def test_wave_fires_exactly_once(self):
        eng, _, rec = self._engine()
        total = []
        for _ in range(40):                           # 400 s of 10 s steps
            total.extend(eng.step(10.0))
        self.assertEqual(len(total), 2)
        spawns = [e for e in rec.events
                  if e.type == EventType.ADVERSARY_SPAWNED]
        self.assertEqual(len(spawns), 2)
        self.assertTrue(eng.finished)

    def test_sim_time_property(self):
        eng, _, _ = self._engine()
        self.assertEqual(eng.sim_time, 0.0)
        eng.step(7.5)
        self.assertAlmostEqual(eng.sim_time, 7.5)

    def test_asset_hit_inside(self):
        eng, _, _ = self._engine()
        hit = eng.check_asset_hit(250.0, 0.0)         # asset centre
        self.assertIsNotNone(hit)
        self.assertEqual(hit["id"], "hq")
        hit = eng.check_asset_hit(260.0, 10.0)        # inside radius 30
        self.assertIsNotNone(hit)

    def test_asset_hit_outside(self):
        eng, _, _ = self._engine()
        self.assertIsNone(eng.check_asset_hit(0.0, 0.0))
        self.assertIsNone(eng.check_asset_hit(500.0, 500.0))

    def test_asset_hit_on_edge(self):
        eng, _, _ = self._engine()
        # exactly radius 30 from (250, 0): boundary counts as a hit
        self.assertIsNotNone(eng.check_asset_hit(280.0, 0.0))
        self.assertIsNone(eng.check_asset_hit(280.1, 0.0))

    def test_reset(self):
        eng, _, rec = self._engine()
        eng.step(25.0)                                # fires RECON wave
        self.assertAlmostEqual(eng.sim_time, 25.0)
        eng.reset()
        self.assertEqual(eng.sim_time, 0.0)
        self.assertFalse(eng.finished)
        self.assertEqual(eng.waves_remaining, 2)
        n_events = len(rec.events)
        fired = eng.step(20.0)                        # RECON fires again
        self.assertEqual(len(fired), 1)
        self.assertEqual(fired[0]["profile"], "RECON")
        # a fresh SCENARIO_START was emitted after reset
        starts = [e for e in rec.events[n_events:]
                  if e.type == EventType.SCENARIO_START]
        self.assertEqual(len(starts), 1)
        self.assertEqual(starts[0].t, 0.0)

    def test_start_and_end_events(self):
        eng, _, rec = self._engine()
        eng.step(1.0)
        starts = [e for e in rec.events
                  if e.type == EventType.SCENARIO_START]
        self.assertEqual(len(starts), 1)
        self.assertEqual(starts[0].t, 0.0)
        self.assertEqual(starts[0].details["name"], "Basic Intrusion")
        # run to the end (duration 300 s)
        while not eng.finished:
            eng.step(25.0)
        ends = [e for e in rec.events if e.type == EventType.SCENARIO_END]
        self.assertEqual(len(ends), 1)
        self.assertEqual(ends[0].details["waves_fired"], 2)
        # further steps are silent no-ops
        n = len(rec.events)
        self.assertEqual(eng.step(10.0), [])
        self.assertEqual(len(rec.events), n)

    def test_spawn_event_details(self):
        eng, _, rec = self._engine()
        eng.step(20.0)
        spawns = [e for e in rec.events
                  if e.type == EventType.ADVERSARY_SPAWNED]
        self.assertEqual(len(spawns), 1)
        d = spawns[0].details
        self.assertEqual(d["wave_index"], 0)
        self.assertEqual(d["profile"], "RECON")
        self.assertEqual(d["count"], 1)
        self.assertEqual(d["target_asset"], "hq")
        self.assertEqual(d["speed"], 12.0)
        self.assertEqual(spawns[0].t, 20.0)

    def test_assets_property(self):
        eng, _, _ = self._engine()
        assets = eng.assets
        self.assertEqual(len(assets), 1)
        self.assertEqual(assets[0]["id"], "hq")
        # mutating the returned copy must not corrupt the engine
        assets[0]["id"] = "hacked"
        self.assertEqual(eng.assets[0]["id"], "hq")

    def test_overlapping_waves_same_step(self):
        sc = _minimal_scenario(duration_s=200.0)
        sc["waves"] = [
            {"at_s": 30.0, "profile": "A", "count": 1,
             "spawn": {"x": -100.0, "y": 0.0, "alt": 40.0},
             "target_asset": "a1", "speed": 10.0},
            {"at_s": 30.0, "profile": "B", "count": 2,
             "spawn": {"x": -100.0, "y": 50.0, "alt": 40.0},
             "target_asset": "a1", "speed": 12.0},
        ]
        bus = EventBus()
        eng = ScenarioEngine(load_scenario(_write_tmp(sc)), bus)
        fired = eng.step(30.0)
        self.assertEqual(len(fired), 2)
        # stable sort keeps file order for ties
        self.assertEqual([w["profile"] for w in fired], ["A", "B"])
        self.assertEqual(eng.waves_remaining, 0)

    def test_step_rejects_bad_dt(self):
        eng, _, _ = self._engine()
        with self.assertRaises(ValueError):
            eng.step(0)
        with self.assertRaises(ValueError):
            eng.step(-1.0)

    def test_engine_rejects_unvalidated_dict(self):
        bus = EventBus()
        with self.assertRaises(ValueError):
            ScenarioEngine({"name": "raw"}, bus)


if __name__ == "__main__":
    unittest.main()
