#!/usr/bin/env python3
"""
train_detector.py — Train the ThreatClassifier on synthetic simulator data
===========================================================================
Generates labeled tracks by flying REAL sim aircraft (AdversaryDrone for
hostiles, patrolling DroneAgent for friendlies) through the REAL
SensorModel + TrackCorrelator pipeline, then trains the pure-python
logistic regression in trainer.detection.

This keeps the training distribution faithful to the scenarios the
classifier will actually face (ranges, speeds, geometries).

Usage:
    python3 src/trainer/train_detector.py [--samples 2000] [--seed 0]
                                           [--out src/trainer/detector_weights.json]
"""

import argparse
import math
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from trainer.common import EventBus
from trainer.adversary import AdversaryDrone
from trainer.detection import SensorModel, TrackCorrelator, ThreatClassifier
from cli_commander import DroneAgent

ASSET = {"id": "hq", "x": 250.0, "y": 0.0, "radius": 20.0, "value": 100.0}
ASSETS_XY = [(ASSET["x"], ASSET["y"])]
HOSTILE_PROFILES = ["RECON", "ATTACK", "SWARM", "KAMIKAZE"]


def _nearest_track(tracks, x, y):
    tracks = sorted(tracks, key=lambda tr: (tr.x - x) ** 2 + (tr.y - y) ** 2)
    return tracks[0] if tracks else None


def _fly_hostile(rng, profile):
    """Fly one hostile; return (features, 1) or None if no track formed."""
    bearing = rng.uniform(0, 2 * math.pi)
    radius = rng.uniform(400.0, 700.0)
    sx, sy = radius * math.cos(bearing), radius * math.sin(bearing)
    bus = EventBus()
    drone = AdversaryDrone(9000, sx, sy, profile, ASSET, bus,
                           loiter_s=rng.uniform(10.0, 30.0))
    drone.arm_takeoff(40.0)
    sensor = SensorModel(seed=rng.randint(0, 10 ** 9))
    corr = TrackCorrelator()
    ticks = rng.randint(4, 14)
    track = None
    for t in range(1, ticks + 1):
        drone.step(1.0)
        dets = sensor.scan(float(t), [drone], friendly_ids=set())
        track = _nearest_track(corr.update(dets, float(t)), drone.x, drone.y) \
            or track
    if track is None:
        return None
    feats = ThreatClassifier.extract_features(track, ASSETS_XY, float(ticks))
    return feats, 1


def _fly_friendly(rng):
    """Fly one patrolling friendly near base; return (features, 0)."""
    drone = DroneAgent(9001, rng.uniform(-60, 60), rng.uniform(-60, 60))
    drone.arm_takeoff(25.0)
    sensor = SensorModel(seed=rng.randint(0, 10 ** 9))
    corr = TrackCorrelator()
    ticks = rng.randint(4, 14)
    track = None
    for t in range(1, ticks + 1):
        if drone.at_target or t == 1:
            drone.goto(rng.uniform(-200.0, 200.0),
                       rng.uniform(-200.0, 200.0), 25.0)
        drone.step(1.0)
        dets = sensor.scan(float(t), [drone], friendly_ids={drone.drone_id})
        track = _nearest_track(corr.update(dets, float(t)), drone.x, drone.y) \
            or track
    if track is None:
        return None
    feats = ThreatClassifier.extract_features(track, ASSETS_XY, float(ticks))
    return feats, 0


def generate(n_samples, seed):
    rng = random.Random(seed)
    samples = []
    n_each = n_samples // 2
    for _ in range(n_each):
        s = _fly_hostile(rng, rng.choice(HOSTILE_PROFILES))
        if s:
            samples.append(s)
    for _ in range(n_samples - n_each):
        s = _fly_friendly(rng)
        if s:
            samples.append(s)
    rng.shuffle(samples)
    return samples


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--samples", type=int, default=2000)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", default=os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "detector_weights.json"))
    args = ap.parse_args()

    print(f"generating {args.samples} labeled tracks from the simulator ...")
    samples = generate(args.samples, args.seed)
    print(f"kept {len(samples)} samples "
          f"({sum(1 for _, y in samples if y == 1)} hostile)")

    cut = int(0.8 * len(samples))
    train, held = samples[:cut], samples[cut:]

    clf = ThreatClassifier()
    clf.train(train, lr=0.1, epochs=300)

    def acc(data):
        ok = 0
        for feats, y in data:
            p = clf.predict_proba(feats)
            ok += int((p > 0.5) == bool(y))
        return ok / max(1, len(data))

    print(f"train accuracy:     {acc(train):.3f}")
    print(f"held-out accuracy:  {acc(held):.3f}  (n={len(held)})")
    clf.save_weights(args.out)
    print(f"weights saved to {args.out}")


if __name__ == "__main__":
    main()
