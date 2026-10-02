#!/usr/bin/env python3
"""
trainer/detection.py — AI detection layer for the counter-drone trainer
========================================================================
Three stages, stdlib only:

1. ``SensorModel``      — synthetic single-scan radar. Range-gated detection
   with a linearly falling probability of detection, Gaussian position
   noise, and Poisson false alarms.
2. ``TrackCorrelator``  — multi-scan nearest-neighbour association. Keeps
   stable track ids, estimates velocity from displacement, coasts and drops.
3. ``ThreatClassifier`` — tiny pure-python logistic regression
   (no numpy/sklearn/scipy). Features per track: speed, altitude, distance
   to nearest protected asset, and closing speed toward that asset
   (negative = approaching).

Coordinate frame: metres, East = +x, North = +y (same as
cli_commander.DroneAgent). Assets are ``(x, y)`` pairs in the same frame.
"""

import os
import sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import json
import math
import random
from typing import Dict, List, Sequence, Tuple

from trainer.common import (
    Track, EventBus, SimEvent, EventType,
    FRIENDLY, HOSTILE, UNKNOWN, dist2d,
)


# ── sensor ─────────────────────────────────────────────────
class SensorModel:
    """Synthetic radar producing one scan of detections per call.

    The sensor sits at the origin (0, 0). An aircraft is detectable only
    inside ``detection_range``; the probability of detection falls linearly
    from ``pd_base`` at 0 m to 0.3 at max range. All randomness flows through
    an internal ``random.Random`` instance, so a fixed ``seed`` makes scans
    fully deterministic.
    """

    def __init__(self, detection_range: float = 800.0,
                 pos_noise_m: float = 5.0,
                 false_alarm_rate: float = 0.03,
                 pd_base: float = 0.95,
                 iff_reliability: float = 0.97,
                 seed=None):
        self.detection_range = float(detection_range)
        self.pos_noise_m = float(pos_noise_m)
        self.false_alarm_rate = float(false_alarm_rate)
        self.pd_base = float(pd_base)
        self.iff_reliability = float(iff_reliability)
        self._rng = random.Random(seed)
        self._next_id = 0

    # -- internals ------------------------------------------
    def _new_id(self) -> int:
        tid = self._next_id
        self._next_id += 1
        return tid

    def _detection_probability(self, range_m: float) -> float:
        frac = min(max(range_m / self.detection_range, 0.0), 1.0)
        return self.pd_base - (self.pd_base - 0.3) * frac

    def _poisson(self, lam: float) -> int:
        """Knuth's algorithm; 'Poisson-ish' false-alarm count."""
        if lam <= 0.0:
            return 0
        threshold = math.exp(-lam)
        k = 0
        p = 1.0
        while True:
            k += 1
            p *= self._rng.random()
            if p <= threshold:
                return k - 1

    # -- public API -----------------------------------------
    def scan(self, t: float, aircraft: list,
             friendly_ids: set) -> List[Track]:
        """One radar scan at sim time ``t``.

        ``aircraft``: objects with ``.x``, ``.y``, ``.alt``
        (e.g. cli_commander.DroneAgent). ``friendly_ids`` is accepted for
        API compatibility; every detection is emitted as UNKNOWN — identity
        is decided later by ThreatClassifier.
        """
        tracks: List[Track] = []

        for ac in aircraft:
            range_m = math.hypot(ac.x, ac.y)
            if range_m > self.detection_range:
                continue  # range gate
            if self._rng.random() >= self._detection_probability(range_m):
                continue  # missed detection
            # Cooperative IFF: friendly aircraft squawk; the transponder
            # reply is occasionally garbled (iff_reliability < 1).
            squawks = getattr(ac, "drone_id", None) in friendly_ids
            iff = bool(squawks and self._rng.random() < self.iff_reliability)
            tracks.append(Track(
                track_id=self._new_id(),
                x=ac.x + self._rng.gauss(0.0, self.pos_noise_m),
                y=ac.y + self._rng.gauss(0.0, self.pos_noise_m),
                alt=ac.alt,
                vx=0.0,
                vy=0.0,
                classification=UNKNOWN,
                confidence=0.0,
                last_update=t,
                source="radar",
                iff=iff,
            ))

        n_fa = self._poisson(self.false_alarm_rate * 3.0)
        for _ in range(n_fa):
            ang = self._rng.random() * 2.0 * math.pi
            rad = self.detection_range * math.sqrt(self._rng.random())
            tracks.append(Track(
                track_id=self._new_id(),
                x=rad * math.cos(ang),
                y=rad * math.sin(ang),
                alt=10.0 + self._rng.random() * 50.0,  # 10–60 m
                vx=0.0,
                vy=0.0,
                classification=UNKNOWN,
                confidence=0.0,
                last_update=t,
                source="radar",
            ))

        return tracks


# ── track correlation ──────────────────────────────────────
class TrackCorrelator:
    """Greedy nearest-neighbour multi-scan association.

    Detections (fresh ids every scan) are matched to persistent tracks.
    Matched tracks update position and estimate velocity from
    displacement/dt. Unmatched tracks are coasted (position propagated with
    last known velocity) and dropped after ``max_coast_s`` without update.
    """

    def __init__(self, max_assoc_dist: float = 40.0,
                 max_coast_s: float = 5.0):
        self.max_assoc_dist = float(max_assoc_dist)
        self.max_coast_s = float(max_coast_s)
        self._tracks: Dict[int, Track] = {}
        self._next_id = 0

    @property
    def tracks(self) -> List[Track]:
        return list(self._tracks.values())

    def update(self, detections: List[Track], t: float) -> List[Track]:
        dets = list(detections)

        # 1. predict existing tracks to time t for association
        predicted: Dict[int, Tuple[float, float]] = {}
        for tid, tr in self._tracks.items():
            dt = max(0.0, t - tr.last_update)
            predicted[tid] = (tr.x + tr.vx * dt, tr.y + tr.vy * dt)

        # 2. greedy nearest-neighbour assignment, with an IFF consistency
        # veto: a squawking detection never associates to a non-squawking
        # track and vice versa. Without this, an interceptor closing to the
        # kill on its target merges the two tracks and the hostile contact
        # "disappears" into the friendly track (track seduction).
        candidates = []
        for di, det in enumerate(dets):
            for tid, (px, py) in predicted.items():
                if det.iff != self._tracks[tid].iff:
                    continue  # IFF mismatch: different aircraft
                d = dist2d(det.x, det.y, px, py)
                if d <= self.max_assoc_dist:
                    candidates.append((d, di, tid))
        candidates.sort(key=lambda c: c[0])

        det_matched: Dict[int, int] = {}  # det idx -> track id
        trk_matched: Dict[int, int] = {}  # track id -> det idx
        for _, di, tid in candidates:
            if di in det_matched or tid in trk_matched:
                continue
            det_matched[di] = tid
            trk_matched[tid] = di

        # 3a. update matched tracks (position snap + velocity estimate)
        for di, tid in det_matched.items():
            det = dets[di]
            tr = self._tracks[tid]
            dt = t - tr.last_update
            if dt > 1e-9:
                tr.vx = (det.x - tr.x) / dt
                tr.vy = (det.y - tr.y) / dt
            tr.x, tr.y, tr.alt = det.x, det.y, det.alt
            tr.last_update = t
            tr.source = det.source
            tr.iff = det.iff  # per-scan transponder state, not latched

        # 3b. coast unmatched tracks, drop stale ones
        for tid in list(self._tracks.keys()):
            if tid in trk_matched:
                continue
            tr = self._tracks[tid]
            if t - tr.last_update > self.max_coast_s:
                del self._tracks[tid]
            else:
                px, py = predicted[tid]
                tr.x, tr.y = px, py
                # last_update intentionally untouched: age keeps growing

        # 3c. spawn new tracks for unassociated detections
        for di, det in enumerate(dets):
            if di in det_matched:
                continue
            tid = self._next_id
            self._next_id += 1
            self._tracks[tid] = Track(
                track_id=tid,
                x=det.x, y=det.y, alt=det.alt,
                vx=0.0, vy=0.0,
                classification=det.classification,
                confidence=det.confidence,
                last_update=t,
                source=det.source,
                iff=det.iff,
            )

        return list(self._tracks.values())


# ── threat classifier ──────────────────────────────────────
class ThreatClassifier:
    """Logistic regression on 4 track features (stdlib only).

    Features: [speed m/s, altitude m, distance to nearest asset m,
    closing speed toward nearest asset m/s (negative = approaching)].
    Features are standardized internally; mean/std are stored with the
    weights so inference matches training.
    """

    N_FEATURES = 4
    UNKNOWN_LO = 0.4
    UNKNOWN_HI = 0.6

    def __init__(self):
        self._mean = None
        self._std = None
        self._weights = None
        self._bias = 0.0
        self._trained = False

    # -- features -------------------------------------------
    @staticmethod
    def extract_features(track: Track,
                         assets: Sequence[Sequence[float]],
                         t: float) -> List[float]:
        speed = track.speed()
        alt = track.alt
        if assets:
            best = None
            dmin = float("inf")
            for a in assets:
                d = dist2d(track.x, track.y, a[0], a[1])
                if d < dmin:
                    dmin = d
                    best = a
            if dmin > 1e-9:
                closing = ((track.x - best[0]) * track.vx +
                           (track.y - best[1]) * track.vy) / dmin
            else:
                closing = 0.0
        else:
            dmin = 1e6
            closing = 0.0
        return [speed, alt, dmin, closing]

    @staticmethod
    def _sigmoid(z: float) -> float:
        if z >= 0.0:
            return 1.0 / (1.0 + math.exp(-z))
        e = math.exp(z)
        return e / (1.0 + e)

    # -- training -------------------------------------------
    def train(self, samples: List[Tuple[List[float], int]],
              lr: float = 0.1, epochs: int = 200):
        """Train on ``[(features, label)]``; label 1 = hostile, 0 = friendly."""
        if not samples:
            raise ValueError("ThreatClassifier.train: no samples")
        xs = [list(f) for f, _ in samples]
        ys = [float(y) for _, y in samples]
        n = len(xs)
        m = self.N_FEATURES

        cols = list(zip(*xs))
        mean = [sum(c) / n for c in cols]
        std = []
        for c, mu in zip(cols, mean):
            var = sum((v - mu) ** 2 for v in c) / n
            std.append(math.sqrt(var) if var > 1e-12 else 1.0)

        xsn = [[(v - mu) / s for v, mu, s in zip(row, mean, std)]
               for row in xs]

        w = [0.0] * m
        b = 0.0
        for _ in range(epochs):
            for row, y in zip(xsn, ys):
                z = sum(wi * xi for wi, xi in zip(w, row)) + b
                err = self._sigmoid(z) - y
                for j in range(m):
                    w[j] -= lr * err * row[j]
                b -= lr * err

        self._mean = mean
        self._std = std
        self._weights = w
        self._bias = b
        self._trained = True
        return self

    # -- inference ------------------------------------------
    def _standardize(self, features: Sequence[float]) -> List[float]:
        return [(v - mu) / s
                for v, mu, s in zip(features, self._mean, self._std)]

    def predict_proba(self, features: Sequence[float]) -> float:
        """P(hostile) for a raw (unstandardized) feature vector."""
        if not self._trained:
            raise ValueError("ThreatClassifier not trained")
        xs = self._standardize(features)
        z = sum(w * x for w, x in zip(self._weights, xs)) + self._bias
        return self._sigmoid(z)

    def classify(self, track: Track,
                 assets: Sequence[Sequence[float]],
                 t: float) -> Tuple[str, float]:
        """(label, confidence). Ambiguous proba -> UNKNOWN."""
        p = self.predict_proba(self.extract_features(track, assets, t))
        if p < self.UNKNOWN_LO:
            return (FRIENDLY, 1.0 - p)
        if p > self.UNKNOWN_HI:
            return (HOSTILE, p)
        return (UNKNOWN, 0.5)

    # -- persistence ----------------------------------------
    def save_weights(self, path: str):
        with open(path, "w") as f:
            json.dump({
                "n_features": self.N_FEATURES,
                "mean": self._mean,
                "std": self._std,
                "weights": self._weights,
                "bias": self._bias,
            }, f)

    def load_weights(self, path: str):
        with open(path) as f:
            d = json.load(f)
        if d.get("n_features") != self.N_FEATURES:
            raise ValueError("weight file feature count mismatch")
        self._mean = d["mean"]
        self._std = d["std"]
        self._weights = d["weights"]
        self._bias = d["bias"]
        self._trained = True
        return self
