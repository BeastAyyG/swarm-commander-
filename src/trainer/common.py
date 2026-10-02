#!/usr/bin/env python3
"""
trainer/common.py — Shared types for the Swarm Commander counter-drone trainer
================================================================================
Every trainer module builds on these contracts:

* Coordinate frame: local 2-D + altitude, metres. East = +x, North = +y.
  (Same frame as cli_commander.DroneAgent.)
* Aircraft are cli_commander.DroneAgent instances (or subclasses).
  Adversary drones carry two extra attributes:
      drone.neutralized : bool   # set True by the interceptor on kill
      drone.hostile     : bool   # True for adversary aircraft
* Modules communicate through EventBus, never by importing each other
  (except for this module).  The orchestrator wires them together.
"""

import math
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List


# ── track classifications ──────────────────────────────────
FRIENDLY = "FRIENDLY"
HOSTILE  = "HOSTILE"
UNKNOWN  = "UNKNOWN"
NEUTRAL  = "NEUTRAL"

CLASSIFICATIONS = (FRIENDLY, HOSTILE, UNKNOWN, NEUTRAL)


# ── event types ────────────────────────────────────────────
class EventType:
    SCENARIO_START      = "SCENARIO_START"
    SCENARIO_END        = "SCENARIO_END"
    ADVERSARY_SPAWNED   = "ADVERSARY_SPAWNED"
    TRACK_DETECTED      = "TRACK_DETECTED"
    TRACK_CLASSIFIED    = "TRACK_CLASSIFIED"
    INTERCEPTOR_LAUNCHED = "INTERCEPTOR_LAUNCHED"
    INTERCEPT_ASSIGNED  = "INTERCEPT_ASSIGNED"
    NEUTRALIZED         = "NEUTRALIZED"
    ASSET_HIT           = "ASSET_HIT"
    ZONE_VIOLATION      = "ZONE_VIOLATION"
    COMMS_DEGRADED      = "COMMS_DEGRADED"
    COMMS_RESTORED      = "COMMS_RESTORED"


# ── data types ─────────────────────────────────────────────
@dataclass
class Track:
    """A single radar/sensor track."""
    track_id: int
    x: float
    y: float
    alt: float
    vx: float = 0.0
    vy: float = 0.0
    classification: str = UNKNOWN
    confidence: float = 0.0          # 0.0 – 1.0
    last_update: float = 0.0         # sim time of last update
    source: str = "sim"
    iff: bool = False                # cooperative IFF: True = squawking friendly

    def speed(self) -> float:
        return math.hypot(self.vx, self.vy)


@dataclass
class SimEvent:
    """One timestamped event on the bus."""
    t: float
    type: str
    actor_id: Any = None
    details: Dict[str, Any] = field(default_factory=dict)


class EventBus:
    """Minimal synchronous publish/subscribe bus."""

    def __init__(self):
        self._subs: Dict[str, List[Callable[[SimEvent], None]]] = {}

    def subscribe(self, event_type: str, callback: Callable[[SimEvent], None]):
        self._subs.setdefault(event_type, []).append(callback)

    def emit(self, event: SimEvent):
        for cb in self._subs.get(event.type, []):
            cb(event)


def dist2d(ax: float, ay: float, bx: float, by: float) -> float:
    return math.hypot(ax - bx, ay - by)
