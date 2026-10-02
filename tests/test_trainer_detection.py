#!/usr/bin/env python3
"""tests/test_trainer_detection.py — unittest suite for trainer/detection.py."""

import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src"))

from trainer.detection import SensorModel, TrackCorrelator, ThreatClassifier
from trainer.common import Track, FRIENDLY, HOSTILE, UNKNOWN


class FakeAircraft:
    """Minimal stand-in for cli_commander.DroneAgent (x, y, alt)."""

    def __init__(self, drone_id, x, y, alt):
        self.drone_id = drone_id
        self.x = x
        self.y = y
        self.alt = alt


def track_signature(tr):
    return (tr.track_id, round(tr.x, 9), round(tr.y, 9), round(tr.alt, 9),
            round(tr.vx, 9), round(tr.vy, 9), tr.classification,
            round(tr.confidence, 9), tr.last_update, tr.source)


class TestSensorModel(unittest.TestCase):

    def test_scan_seeded_determinism(self):
        ac = [FakeAircraft(1, 100.0, 50.0, 30.0),
              FakeAircraft(2, -200.0, 300.0, 45.0)]
        s1 = SensorModel(seed=42)
        s2 = SensorModel(seed=42)
        r1 = [track_signature(t) for t in s1.scan(0.0, ac, {1})]
        r2 = [track_signature(t) for t in s2.scan(0.0, ac, {1})]
        self.assertEqual(r1, r2)
        self.assertTrue(len(r1) > 0)

    def test_range_gating(self):
        # pd_base=1.0 and zero noise: in-range aircraft always detected,
        # out-of-range aircraft never detected.
        sensor = SensorModel(detection_range=800.0, pos_noise_m=0.0,
                             false_alarm_rate=0.0, pd_base=1.0, seed=3)
        inside = FakeAircraft(1, 700.0, 0.0, 30.0)
        outside = FakeAircraft(2, 900.0, 0.0, 30.0)
        tracks = sensor.scan(0.0, [inside, outside], set())
        self.assertEqual(len(tracks), 1)
        self.assertAlmostEqual(tracks[0].x, 700.0)
        self.assertAlmostEqual(tracks[0].y, 0.0)

    def test_detections_are_unknown_single_scan(self):
        sensor = SensorModel(detection_range=800.0, pos_noise_m=0.0,
                             false_alarm_rate=0.0, pd_base=1.0, seed=5)
        ac = [FakeAircraft(1, 100.0, 100.0, 25.0)]
        tracks = sensor.scan(1.5, ac, {1})
        self.assertEqual(len(tracks), 1)
        t = tracks[0]
        self.assertEqual(t.classification, UNKNOWN)
        self.assertEqual(t.vx, 0.0)
        self.assertEqual(t.vy, 0.0)
        self.assertEqual(t.source, "radar")
        self.assertEqual(t.last_update, 1.5)

    def test_false_alarms_have_unknown_classification(self):
        sensor = SensorModel(detection_range=800.0, false_alarm_rate=2.0,
                             seed=7)
        tracks = sensor.scan(0.0, [], set())  # no aircraft: all false alarms
        self.assertTrue(len(tracks) > 0)
        for t in tracks:
            self.assertEqual(t.classification, UNKNOWN)
            self.assertEqual(t.source, "radar")
            self.assertTrue(10.0 <= t.alt <= 60.0)


class TestTrackCorrelator(unittest.TestCase):

    def _sensor(self):
        return SensorModel(detection_range=800.0, pos_noise_m=0.0,
                           false_alarm_rate=0.0, pd_base=1.0, seed=11)

    def test_track_id_stability(self):
        sensor, corr = self._sensor(), TrackCorrelator()
        ac = FakeAircraft(1, 0.0, 0.0, 30.0)
        t1 = corr.update(sensor.scan(0.0, [ac], set()), 0.0)
        ac.x, ac.y = 10.0, 5.0
        t2 = corr.update(sensor.scan(1.0, [ac], set()), 1.0)
        self.assertEqual(len(t1), 1)
        self.assertEqual(len(t2), 1)
        self.assertEqual(t1[0].track_id, t2[0].track_id)

    def test_velocity_estimation_over_two_scans(self):
        sensor, corr = self._sensor(), TrackCorrelator()
        ac = FakeAircraft(1, 0.0, 0.0, 30.0)
        corr.update(sensor.scan(0.0, [ac], set()), 0.0)
        ac.x, ac.y = 20.0, -10.0
        tracks = corr.update(sensor.scan(2.0, [ac], set()), 2.0)
        self.assertEqual(len(tracks), 1)
        self.assertAlmostEqual(tracks[0].vx, 10.0, places=6)
        self.assertAlmostEqual(tracks[0].vy, -5.0, places=6)

    def test_coast_and_drop(self):
        sensor, corr = self._sensor(), TrackCorrelator(max_coast_s=5.0)
        ac = FakeAircraft(1, 0.0, 0.0, 30.0)
        corr.update(sensor.scan(0.0, [ac], set()), 0.0)
        # aircraft gone: coast keeps the track alive ...
        coasted = corr.update([], 3.0)
        self.assertEqual(len(coasted), 1)
        # ... but it is dropped once older than max_coast_s
        dropped = corr.update([], 10.0)
        self.assertEqual(len(dropped), 0)


class TestThreatClassifier(unittest.TestCase):

    def _separable(self, n=400, seed=21):
        import random
        rng = random.Random(seed)
        samples = []
        for _ in range(n):
            if rng.random() < 0.5:
                samples.append(([rng.uniform(15, 30), rng.uniform(15, 80),
                                 rng.uniform(50, 400), -rng.uniform(5, 30)], 1))
            else:
                samples.append(([rng.uniform(5, 14), rng.uniform(30, 120),
                                 rng.uniform(200, 800), rng.uniform(-2, 12)], 0))
        return samples

    def test_trains_above_80_percent(self):
        samples = self._separable()
        cut = int(0.8 * len(samples))
        clf = ThreatClassifier().train(samples[:cut], lr=0.1, epochs=200)
        correct = sum((1 if clf.predict_proba(f) >= 0.5 else 0) == y
                      for f, y in samples[cut:])
        acc = correct / len(samples[cut:])
        self.assertGreater(acc, 0.80, f"accuracy {acc:.3f} below 0.80")

    def test_save_load_roundtrip(self):
        samples = self._separable(n=200)
        clf = ThreatClassifier().train(samples, lr=0.1, epochs=100)
        probe = [20.0, 40.0, 150.0, -12.0]
        before = clf.predict_proba(probe)
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "w.json")
            clf.save_weights(path)
            clf2 = ThreatClassifier().load_weights(path)
        self.assertAlmostEqual(clf2.predict_proba(probe), before, places=9)

    def test_unknown_band_behavior(self):
        # hand-set zero weights -> proba exactly 0.5 -> UNKNOWN
        clf = ThreatClassifier()
        clf._mean = [0.0] * 4
        clf._std = [1.0] * 4
        clf._weights = [0.0] * 4
        clf._bias = 0.0
        clf._trained = True
        label, conf = clf.classify(
            Track(track_id=0, x=0.0, y=0.0, alt=50.0, vx=5.0, vy=0.0),
            [(1000.0, 0.0)], 0.0)
        self.assertEqual(label, UNKNOWN)
        self.assertEqual(conf, 0.5)

    def test_decisive_classification_labels(self):
        samples = self._separable(n=300)
        clf = ThreatClassifier().train(samples, lr=0.1, epochs=200)
        assets = [(0.0, 0.0)]
        hostile_tr = Track(track_id=1, x=100.0, y=0.0, alt=40.0,
                           vx=-25.0, vy=0.0)   # fast, inbound
        friendly_tr = Track(track_id=2, x=600.0, y=0.0, alt=80.0,
                            vx=0.0, vy=8.0)    # slow, tangential, far
        lh, _ = clf.classify(hostile_tr, assets, 0.0)
        lf, _ = clf.classify(friendly_tr, assets, 0.0)
        self.assertEqual(lh, HOSTILE)
        self.assertEqual(lf, FRIENDLY)

    def test_untrained_raises(self):
        with self.assertRaises(ValueError):
            ThreatClassifier().predict_proba([1.0, 2.0, 3.0, 4.0])


if __name__ == "__main__":
    unittest.main()
