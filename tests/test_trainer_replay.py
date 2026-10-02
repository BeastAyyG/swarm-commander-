#!/usr/bin/env python3
"""
test_trainer_replay.py — Unit tests for the session recording/replay module.

Run with:
    python3 -m pytest tests/test_trainer_replay.py -v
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

from trainer.common import EventBus, SimEvent, EventType
from trainer.replay import Recorder, ReplayPlayer


class _FakeDrone:
    """Minimal stand-in for cli_commander.DroneAgent (plain defender)."""

    def __init__(self, drone_id, x, y, alt, state="AIRBORNE"):
        self.drone_id = drone_id
        self.x = x
        self.y = y
        self.alt = alt
        self.state = state


class _FakeAdversary(_FakeDrone):
    """Adds the adversary-only flags."""

    def __init__(self, drone_id, x, y, alt):
        super().__init__(drone_id, x, y, alt)
        self.hostile = True
        self.neutralized = False
        self.spent = False


def _recording(bus_events=(), frames=()):
    """Build a Recorder pre-loaded with events + frames (no files)."""
    bus = EventBus()
    rec = Recorder(bus)
    for ev in bus_events:
        bus.emit(ev)
    for t, drones in frames:
        rec.record_frame(t, drones)
    return rec


class TestRecorder(unittest.TestCase):

    def test_record_frame_captures_position_and_state(self):
        rec = _recording(frames=[(1.5, [_FakeDrone(1, 10.12345, 20.9, 25.0)])])
        snap = rec.frames[0]["drones"][0]
        self.assertEqual(snap["id"], 1)
        self.assertEqual(snap["x"], 10.123)   # rounded to 3 decimals
        self.assertEqual(snap["y"], 20.9)
        self.assertEqual(snap["alt"], 25.0)
        self.assertEqual(snap["state"], "AIRBORNE")

    def test_record_frame_flag_defaults_for_plain_drones(self):
        rec = _recording(frames=[(0.0, [_FakeDrone(1, 0, 0, 10)])])
        snap = rec.frames[0]["drones"][0]
        self.assertFalse(snap["hostile"])
        self.assertFalse(snap["neutralized"])
        self.assertFalse(snap["spent"])

    def test_record_frame_captures_adversary_flags(self):
        adv = _FakeAdversary(101, 5, 6, 30)
        adv.neutralized = True
        rec = _recording(frames=[(2.0, [adv])])
        snap = rec.frames[0]["drones"][0]
        self.assertTrue(snap["hostile"])
        self.assertTrue(snap["neutralized"])
        self.assertFalse(snap["spent"])

    def test_subscribes_to_all_event_types(self):
        bus = EventBus()
        rec = Recorder(bus)
        bus.emit(SimEvent(t=1.0, type=EventType.ADVERSARY_SPAWNED,
                          actor_id=7, details={"profile": "ATTACK"}))
        bus.emit(SimEvent(t=2.0, type=EventType.NEUTRALIZED, actor_id=7))
        bus.emit(SimEvent(t=3.0, type=EventType.ZONE_VIOLATION, actor_id=1))
        self.assertEqual(len(rec.events), 3)
        self.assertEqual(rec.events[0].type, EventType.ADVERSARY_SPAWNED)
        self.assertEqual(rec.events[0].actor_id, 7)
        self.assertEqual(rec.events[0].details["profile"], "ATTACK")

    def test_events_are_copies_not_references(self):
        bus = EventBus()
        rec = Recorder(bus)
        details = {"profile": "ATTACK"}
        bus.emit(SimEvent(t=1.0, type=EventType.ADVERSARY_SPAWNED, details=details))
        details["profile"] = "MUTATED"
        self.assertEqual(rec.events[0].details["profile"], "ATTACK")

    def test_reset_clears_but_keeps_subscription(self):
        bus = EventBus()
        rec = Recorder(bus)
        bus.emit(SimEvent(t=1.0, type=EventType.SCENARIO_START))
        rec.record_frame(1.0, [_FakeDrone(1, 0, 0, 10)])
        rec.reset()
        self.assertEqual(rec.events, [])
        self.assertEqual(rec.frames, [])
        # Subscription survives the reset.
        bus.emit(SimEvent(t=2.0, type=EventType.SCENARIO_END))
        self.assertEqual(len(rec.events), 1)


class TestSaveLoad(unittest.TestCase):

    def _filled(self):
        bus = EventBus()
        rec = Recorder(bus)
        bus.emit(SimEvent(t=0.0, type=EventType.SCENARIO_START,
                          details={"name": "demo"}))
        bus.emit(SimEvent(t=5.0, type=EventType.NEUTRALIZED, actor_id=101))
        rec.record_frame(0.0, [_FakeDrone(1, 0.0, 0.0, 25.0),
                               _FakeAdversary(101, 100.0, 50.0, 30.0)])
        rec.record_frame(5.0, [_FakeDrone(1, 20.0, 0.0, 25.0),
                               _FakeAdversary(101, 90.0, 45.0, 30.0)])
        return rec

    def test_save_load_roundtrip_preserves_data(self):
        rec = self._filled()
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "rec.json")
            rec.save(path)
            player = ReplayPlayer(path)
        self.assertEqual(len(player), 2)
        self.assertEqual(player.duration, 5.0)
        frame = player.frame_at(5.0)
        self.assertEqual(len(frame["drones"]), 2)
        adv = [d for d in frame["drones"] if d["id"] == 101][0]
        self.assertTrue(adv["hostile"])
        evs = player.events_between(0.0, 5.0)
        self.assertEqual(len(evs), 2)
        self.assertEqual(evs[0]["type"], EventType.SCENARIO_START)
        self.assertEqual(evs[1]["actor_id"], 101)

    def test_save_meta_counts(self):
        rec = self._filled()
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "rec.json")
            rec.save(path)
            with open(path, encoding="utf-8") as fh:
                payload = json.load(fh)
        self.assertEqual(payload["meta"]["frames"], 2)
        self.assertEqual(payload["meta"]["events"], 2)

    def test_save_creates_parent_dirs(self):
        rec = self._filled()
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "deep", "nested", "rec.json")
            rec.save(path)  # must not raise
            self.assertTrue(os.path.isfile(path))

    def test_load_corrupt_file_raises_value_error(self):
        with tempfile.TemporaryDirectory() as tmp:
            bad = os.path.join(tmp, "bad.json")
            with open(bad, "w", encoding="utf-8") as fh:
                fh.write("{ this is not json")
            with self.assertRaises(ValueError):
                ReplayPlayer(bad)
            missing_schema = os.path.join(tmp, "wrong.json")
            with open(missing_schema, "w", encoding="utf-8") as fh:
                json.dump({"hello": "world"}, fh)
            with self.assertRaises(ValueError):
                ReplayPlayer(missing_schema)

    def test_load_missing_file_raises_value_error(self):
        with self.assertRaises(ValueError):
            ReplayPlayer("/nonexistent/path/rec.json")


class TestReplayPlayer(unittest.TestCase):

    def _player(self):
        rec = _recording(
            bus_events=[
                SimEvent(t=1.0, type=EventType.ADVERSARY_SPAWNED, actor_id=101),
                SimEvent(t=4.0, type=EventType.NEUTRALIZED, actor_id=101),
                SimEvent(t=9.0, type=EventType.SCENARIO_END),
            ],
            frames=[
                (0.0, [_FakeDrone(1, 0.0, 0.0, 25.0)]),
                (2.0, [_FakeDrone(1, 10.0, 0.0, 25.0)]),
                (4.0, [_FakeDrone(1, 20.0, 5.0, 25.0)]),
                (6.0, [_FakeDrone(1, 30.0, 5.0, 25.0)]),
                (8.0, [_FakeDrone(1, 40.0, 5.0, 25.0)]),
            ],
        )
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "rec.json")
            rec.save(path)
            # Load while the temp dir still exists.
            player = ReplayPlayer(path)
            player._tmp = tmp  # keep reference; data already in memory
        return player

    def test_len_and_duration(self):
        player = self._player()
        self.assertEqual(len(player), 5)
        self.assertEqual(player.duration, 8.0)

    def test_empty_recording(self):
        player = ReplayPlayer()
        self.assertEqual(len(player), 0)
        self.assertEqual(player.duration, 0.0)

    def test_frame_at_exact_and_between(self):
        player = self._player()
        self.assertEqual(player.frame_at(4.0)["t"], 4.0)
        # Between frames -> greatest frame_t <= t (binary search).
        self.assertEqual(player.frame_at(5.9)["t"], 4.0)
        self.assertEqual(player.frame_at(6.0)["t"], 6.0)

    def test_frame_at_before_first_returns_first(self):
        player = self._player()
        self.assertEqual(player.frame_at(-100.0)["t"], 0.0)

    def test_frame_at_after_last_returns_last(self):
        player = self._player()
        self.assertEqual(player.frame_at(1e6)["t"], 8.0)

    def test_events_between_windowing(self):
        player = self._player()
        evs = player.events_between(1.0, 4.0)
        self.assertEqual([e["type"] for e in evs],
                         [EventType.ADVERSARY_SPAWNED, EventType.NEUTRALIZED])
        self.assertEqual(player.events_between(5.0, 8.0), [])
        # Endpoints inclusive.
        self.assertEqual(len(player.events_between(9.0, 9.0)), 1)

    def test_iter_frames_in_order(self):
        player = self._player()
        times = [f["t"] for f in player.iter_frames()]
        self.assertEqual(times, [0.0, 2.0, 4.0, 6.0, 8.0])

    def test_drone_trail_extraction(self):
        player = self._player()
        trail = player.drone_trail(1)
        self.assertEqual(trail[0], (0.0, 0.0, 25.0))
        self.assertEqual(trail[-1], (40.0, 5.0, 25.0))
        self.assertEqual(len(trail), 5)
        # Windowed trail.
        windowed = player.drone_trail(1, t0=2.0, t1=6.0)
        self.assertEqual(len(windowed), 3)
        # Unknown drone -> empty trail.
        self.assertEqual(player.drone_trail(999), [])


if __name__ == "__main__":
    unittest.main()
