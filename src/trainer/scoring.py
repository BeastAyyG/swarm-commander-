#!/usr/bin/env python3
"""
trainer/scoring.py — Scoring and after-action debrief for the Swarm Commander
counter-drone trainer.

The Scorer is a passive observer: it subscribes to trainer.common.EventBus
events emitted by the scenario / adversary / interceptor / detection modules
and derives trainee performance metrics from the event history. It never
imports those modules — the EventBus is the only coupling.

Consumed event shapes (see trainer/common.py):
    SCENARIO_START      details={name}
    SCENARIO_END        details={}
    ADVERSARY_SPAWNED   actor_id=drone_id, details={profile, drone_id, target_asset}
    TRACK_CLASSIFIED    actor_id=track_id, details={classification, confidence}
    INTERCEPTOR_LAUNCHED details={interceptor_id}
    INTERCEPT_ASSIGNED  details={interceptor_id, track_id}
    NEUTRALIZED         actor_id=drone_id, details={interceptor_id, track_id}
    ASSET_HIT           actor_id=drone_id, details={asset_id, profile}
Assets are passed to the Scorer directly as a list of {id, value} dicts.
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from trainer.common import EventBus, SimEvent, EventType, HOSTILE


class Scorer:
    """Derives trainer scores and after-action reports from bus events.

    Grading rule (exact, as implemented in grade()):
        1. Base grade from interception_rate r = neutralized / spawned:
               r == 1.0        -> "S"
               0.8 <= r < 1.0  -> "A"
               0.6 <= r < 0.8  -> "B"
               0.4 <= r < 0.6  -> "C"
               r < 0.4         -> "D"
        2. Penalties — each lowers the grade by one step, never below "D":
               P1: asset_damage > 0                       (an asset was hit)
               P3: initial_detection_latency_s is None
                   or > 30.0 s                           (threat never classified
                                                         HOSTILE, or detected
                                                         too slowly)
        3. Edge case: no adversaries spawned -> "A" if asset_damage == 0
           else "C" (nothing to intercept, but damage still counts).
    """

    #: event types this scorer listens to
    SUBSCRIBED = (
        EventType.SCENARIO_START,
        EventType.SCENARIO_END,
        EventType.ADVERSARY_SPAWNED,
        EventType.TRACK_DETECTED,
        EventType.TRACK_CLASSIFIED,
        EventType.INTERCEPTOR_LAUNCHED,
        EventType.INTERCEPT_ASSIGNED,
        EventType.NEUTRALIZED,
        EventType.ASSET_HIT,
    )

    #: grade ladder, best -> worst
    GRADE_ORDER = ("S", "A", "B", "C", "D")

    #: detection slower than this (or never) triggers penalty P2
    DETECTION_LATENCY_LIMIT_S = 30.0

    def __init__(self, bus: EventBus, assets: list[dict] | None = None):
        self._bus = bus
        # asset id -> value (configuration; survives reset())
        self._assets = {a["id"]: float(a.get("value", 0.0)) for a in (assets or [])}
        self._truth: dict | None = None
        self._history: list[SimEvent] = []
        self._reset_run_state()
        for event_type in self.SUBSCRIBED:
            bus.subscribe(event_type, self._record)

    # ── internal state ──────────────────────────────────────
    def _reset_run_state(self):
        self._scenario_name = None
        self._start_t: float | None = None
        self._end_t: float | None = None
        self._spawn_t: dict = {}          # drone_id -> spawn t
        self._neutralize_t: dict = {}     # drone_id -> neutralize t
        self._hostile_classified: list = []  # (t, track_id) for HOSTILE classifications
        self._assets_hit: list = []       # asset ids, unique, in hit order

    def _record(self, event: SimEvent):
        self._history.append(event)
        etype = event.type
        details = event.details or {}
        if etype == EventType.SCENARIO_START:
            self._scenario_name = details.get("name")
            self._start_t = event.t
        elif etype == EventType.SCENARIO_END:
            self._end_t = event.t
        elif etype == EventType.ADVERSARY_SPAWNED:
            # Wave-level announcements carry actor_id=None; only per-drone
            # spawns (actor_id=drone_id, emitted by AdversaryGroup.launch)
            # count toward the score.
            if event.actor_id is not None:
                self._spawn_t.setdefault(event.actor_id, event.t)
        elif etype == EventType.NEUTRALIZED:
            self._neutralize_t.setdefault(event.actor_id, event.t)
        elif etype == EventType.TRACK_CLASSIFIED:
            if details.get("classification") == HOSTILE:
                self._hostile_classified.append((event.t, event.actor_id))
        elif etype == EventType.ASSET_HIT:
            asset_id = details.get("asset_id")
            if asset_id is not None and asset_id not in self._assets_hit:
                self._assets_hit.append(asset_id)

    # ── public API ──────────────────────────────────────────
    def set_ground_truth(self, truth: dict):
        """Map track_id -> True if the track was a real hostile.

        Used to count false alarms: a HOSTILE classification of a track
        that maps to False is a false alarm. Tracks absent from the map
        are ignored (neither hit nor false alarm).
        """
        self._truth = dict(truth)

    def reset(self):
        """Clear event history and all per-run state.

        Subscriptions stay registered and the asset configuration is kept,
        so the scorer is immediately ready for the next scenario run.
        Ground truth is cleared (it belongs to the finished run).
        """
        self._history = []
        self._truth = None
        self._reset_run_state()

    def report(self) -> dict:
        """Compute the full metric dict for the recorded run."""
        spawned = len(self._spawn_t)
        neutralized_ids = [d for d in self._neutralize_t if d in self._spawn_t]
        neutralized = len(neutralized_ids)
        interception_rate = (neutralized / spawned) if spawned else 0.0

        if self._spawn_t:
            first_spawn = min(self._spawn_t.values())
            # Only classifications at/after the first spawn can be detections
            # of a real threat (phantoms classified earlier don't count).
            cands = [(t, tid) for t, tid in self._hostile_classified
                     if t >= first_spawn - 1e-9]
            if self._truth is not None:
                # Prefer firm true-hostile tracks; fall back to unknowns.
                true = [(t, tid) for t, tid in cands
                        if self._truth.get(tid) is True]
                cands = true or [(t, tid) for t, tid in cands
                                 if self._truth.get(tid) is not False]
            if cands:
                detection_latency = min(t for t, _ in cands) - first_spawn
            else:
                detection_latency = None
        else:
            detection_latency = None

        ttk = [self._neutralize_t[d] - self._spawn_t[d] for d in neutralized_ids]
        mean_ttk = (sum(ttk) / len(ttk)) if ttk else None

        if self._truth is None:
            false_alarms = 0
        else:
            false_alarms = sum(
                1 for _, track_id in self._hostile_classified
                if self._truth.get(track_id) is False
            )

        asset_damage = sum(self._assets.get(aid, 0.0) for aid in self._assets_hit)

        if self._start_t is None:
            duration = 0.0
        else:
            if self._end_t is not None:
                end_t = self._end_t
            elif self._history:
                end_t = self._history[-1].t
            else:
                end_t = self._start_t
            duration = max(0.0, end_t - self._start_t)

        return {
            "scenario_name": self._scenario_name,
            "duration_s": duration,
            "adversaries_spawned": spawned,
            "adversaries_neutralized": neutralized,
            "interception_rate": interception_rate,
            "initial_detection_latency_s": detection_latency,
            "mean_time_to_neutralize_s": mean_ttk,
            "false_alarms": false_alarms,
            "assets_hit": list(self._assets_hit),
            "asset_damage": asset_damage,
            "events_total": len(self._history),
        }

    def grade(self) -> str:
        """Return "S"/"A"/"B"/"C"/"D" per the rule in the class docstring."""
        r = self.report()
        if r["adversaries_spawned"] == 0:
            return "A" if r["asset_damage"] <= 0 else "C"

        rate = r["interception_rate"]
        if rate >= 1.0:
            base = "S"
        elif rate >= 0.8:
            base = "A"
        elif rate >= 0.6:
            base = "B"
        elif rate >= 0.4:
            base = "C"
        else:
            base = "D"

        idx = self.GRADE_ORDER.index(base)
        if r["asset_damage"] > 0:                      # P1: asset hit
            idx += 1
        latency = r["initial_detection_latency_s"]     # P2: slow/missing detection
        if latency is None or latency > self.DETECTION_LATENCY_LIMIT_S:
            idx += 1
        return self.GRADE_ORDER[min(idx, len(self.GRADE_ORDER) - 1)]

    def format_report(self) -> str:
        """Human-readable multi-line after-action report."""
        r = self.report()

        def fmt_seconds(v):
            return f"{v:.1f} s" if v is not None else "N/A"

        lines = [
            "=" * 52,
            f"AFTER-ACTION REPORT: {r['scenario_name'] or 'unnamed scenario'}",
            "=" * 52,
            f"Grade: {self.grade()}",
            f"Duration: {r['duration_s']:.1f} s",
            f"Adversaries spawned: {r['adversaries_spawned']}",
            f"Adversaries neutralized: {r['adversaries_neutralized']}",
            f"Interception rate: {r['interception_rate'] * 100:.1f}%",
            f"Initial detection latency: {fmt_seconds(r['initial_detection_latency_s'])}",
            f"Mean time to neutralize: {fmt_seconds(r['mean_time_to_neutralize_s'])}",
            f"False alarms: {r['false_alarms']}",
            f"Assets hit: {', '.join(r['assets_hit']) if r['assets_hit'] else 'none'}",
            f"Asset damage: {r['asset_damage']:.1f}",
            f"Events recorded: {r['events_total']}",
            "=" * 52,
        ]
        return "\n".join(lines)
