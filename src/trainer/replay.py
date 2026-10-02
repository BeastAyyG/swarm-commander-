#!/usr/bin/env python3
"""
trainer/replay.py — Session recording and replay
=================================================
Records EventBus events plus periodic drone-state snapshots into a
JSON recording file; ReplayPlayer reads the file back for after-action
review, the replay UI, and analytics.

The Recorder/Player are intentionally decoupled from every other
trainer module: the orchestrator calls ``record_frame`` once per sim
step and the bus subscription captures everything else.
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import bisect
import json
import time

from trainer.common import EventBus, SimEvent, EventType


def _event_types():
    """All event-type constants declared on EventType, in stable order."""
    names = [n for n in dir(EventType)
             if n.isupper() and not n.startswith("_")]
    return sorted(names)


class Recorder:
    """Passive observer: captures bus events and periodic state frames."""

    def __init__(self, bus: EventBus):
        self.events = []
        self.frames = []
        for name in _event_types():
            etype = getattr(EventType, name)
            # Default-arg bind so every subscription keeps its own type.
            bus.subscribe(etype, lambda ev, _t=etype: self._on_event(ev))

    def _on_event(self, event: SimEvent):
        # Store a copy so later mutation of the original can't corrupt history.
        self.events.append(SimEvent(
            t=event.t,
            type=event.type,
            actor_id=event.actor_id,
            details=dict(event.details or {}),
        ))

    @staticmethod
    def _drone_snapshot(drone) -> dict:
        return {
            "id": getattr(drone, "drone_id", None),
            "x": round(float(drone.x), 3),
            "y": round(float(drone.y), 3),
            "alt": round(float(drone.alt), 3),
            "state": getattr(drone, "state", "UNKNOWN"),
            "hostile": bool(getattr(drone, "hostile", False)),
            "neutralized": bool(getattr(drone, "neutralized", False)),
            "spent": bool(getattr(drone, "spent", False)),
        }

    def record_frame(self, t: float, aircraft: list):
        """Append a snapshot of every aircraft at sim time ``t``."""
        self.frames.append({
            "t": round(float(t), 3),
            "drones": [self._drone_snapshot(d) for d in aircraft],
        })

    def reset(self):
        """Clear captured data (bus subscriptions are kept)."""
        self.events = []
        self.frames = []

    def save(self, path: str):
        """Write the recording as JSON; parent directories are created."""
        parent = os.path.dirname(os.path.abspath(path))
        os.makedirs(parent, exist_ok=True)
        payload = {
            "meta": {
                "saved_at": time.strftime("%Y-%m-%dT%H:%M:%S"),
                "frames": len(self.frames),
                "events": len(self.events),
            },
            "frames": self.frames,
            "events": [
                {"t": e.t, "type": e.type,
                 "actor_id": e.actor_id, "details": e.details}
                for e in self.events
            ],
        }
        with open(path, "w", encoding="utf-8") as fh:
            json.dump(payload, fh, indent=1)


class ReplayPlayer:
    """Read-only accessor over a saved recording."""

    def __init__(self, path: str | None = None):
        self._frames = []
        self._events = []
        self._frame_times = []
        self.path = None
        if path is not None:
            self.load(path)

    def load(self, path: str):
        try:
            with open(path, "r", encoding="utf-8") as fh:
                payload = json.load(fh)
            frames = payload["frames"]
            events = payload["events"]
        except (OSError, ValueError, KeyError, TypeError) as exc:
            raise ValueError(f"Not a valid trainer recording: {path}") from exc
        self._frames = frames
        self._events = events
        self._frame_times = [float(f["t"]) for f in frames]
        self.path = path

    def __len__(self) -> int:
        return len(self._frames)

    @property
    def duration(self) -> float:
        return float(self._frame_times[-1]) if self._frame_times else 0.0

    def frame_at(self, t: float) -> dict:
        """Frame with the greatest frame_t <= t (binary search).

        Returns the first frame when ``t`` precedes the recording.
        Raises IndexError on an empty recording.
        """
        idx = bisect.bisect_right(self._frame_times, float(t)) - 1
        if idx < 0:
            idx = 0
        return self._frames[idx]

    def events_between(self, t0: float, t1: float) -> list:
        """Events with t0 <= t <= t1, in recording order."""
        return [e for e in self._events
                if float(t0) <= float(e["t"]) <= float(t1)]

    def iter_frames(self):
        """Yield frames in time order."""
        for frame in self._frames:
            yield frame

    def drone_trail(self, drone_id, t0: float = 0.0,
                    t1: float | None = None) -> list:
        """[(x, y, alt)] trail of one drone over frames in [t0, t1]."""
        t1 = float("inf") if t1 is None else float(t1)
        trail = []
        for frame in self._frames:
            ft = float(frame["t"])
            if ft < float(t0) or ft > t1:
                continue
            for d in frame["drones"]:
                if d.get("id") == drone_id:
                    trail.append((d["x"], d["y"], d["alt"]))
                    break
        return trail
