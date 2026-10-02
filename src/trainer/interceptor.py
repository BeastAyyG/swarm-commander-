#!/usr/bin/env python3
"""
trainer/interceptor.py — Interceptor controller for the counter-drone trainer
==============================================================================
Tasks defender drones (cli_commander.DroneAgent) to pursue sensor tracks
(trainer.common.Track) using predicted-intercept pursuit, with optional APF
collision avoidance between defenders.

Contracts (from trainer/common.py):
* Coordinate frame: metres, East = +x, North = +y, altitude in metres.
* Tracks arrive each step from the orchestrator (detection/classification).
* Killing is owned by the orchestrator: this controller calls
  ``kill_callback(track) -> int | None`` when a defender closes within
  kill_radius of a HOSTILE track.  Return the neutralized adversary's drone
  id, or None if no kill happened.  On a non-None return the controller
  emits NEUTRALIZED (actor_id = the killed drone's id, matching the scoring
  contract) and releases the drone back to hold.

The controller never imports other trainer modules; all coordination flows
through the shared EventBus.
"""

import math
import os
import sys
from typing import Callable, Dict, List, Optional

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from cli_commander import DroneAgent
from avoidance import APFEngine
from trainer.common import (
    EventBus,
    SimEvent,
    EventType,
    Track,
    HOSTILE,
    dist2d,
)

# Cap on the look-ahead used for predicted-intercept pursuit (seconds).
# Large enough to allow far-ahead ambush solutions against fast threats.
_MAX_T_GO = 30.0


class InterceptorController:
    """Pursuit controller for defender interceptor drones.

    Args:
        drones: defender DroneAgent instances (ids must be unique).
        bus: shared EventBus for INTERCEPT_* / NEUTRALIZED events.
        apf: optional APFEngine; when given, pursuit targets are adjusted
            for separation from the other defenders each step.
        kill_callback: ``Callable[[Track], int | None]`` invoked when a
            defender closes within kill_radius of a HOSTILE track.  Return
            the neutralized adversary's drone id, or None if no kill.
        kill_radius: 3-D kill distance in metres.
    """

    def __init__(
        self,
        drones: List[DroneAgent],
        bus: EventBus,
        apf: Optional[APFEngine] = None,
        kill_callback: Optional[Callable[[Track], bool]] = None,
        kill_radius: float = 8.0,
    ):
        self._drones: Dict[int, DroneAgent] = {}
        for d in drones:
            if d.drone_id in self._drones:
                raise ValueError(f"duplicate drone id {d.drone_id}")
            self._drones[d.drone_id] = d
        self._bus = bus
        self._apf = apf
        self._kill_callback = kill_callback
        self._kill_radius = float(kill_radius)
        self._assignments: Dict[int, int] = {}  # interceptor_id -> track_id
        self._t = 0.0  # internal sim clock, advanced by step()

    # ── tasking ──────────────────────────────────────────────
    def assign(self, interceptor_id: int, track_id: int) -> None:
        """Task a defender drone to pursue a track.

        Raises:
            ValueError: unknown interceptor id, or drone already assigned
                (unassign first, then reassign).
        """
        if interceptor_id not in self._drones:
            raise ValueError(f"unknown interceptor id {interceptor_id}")
        if interceptor_id in self._assignments:
            raise ValueError(
                f"interceptor {interceptor_id} already assigned to track "
                f"{self._assignments[interceptor_id]}; unassign first"
            )
        self._assignments[interceptor_id] = track_id
        self._bus.emit(
            SimEvent(
                t=self._t,
                type=EventType.INTERCEPT_ASSIGNED,
                actor_id=interceptor_id,
                details={"interceptor_id": interceptor_id, "track_id": track_id},
            )
        )

    def unassign(self, interceptor_id: int) -> None:
        """Release a drone from its tasking (it holds its last target)."""
        if interceptor_id not in self._drones:
            raise ValueError(f"unknown interceptor id {interceptor_id}")
        self._assignments.pop(interceptor_id, None)

    @property
    def assignments(self) -> Dict[int, int]:
        """Current tasking as {interceptor_id: track_id}."""
        return dict(self._assignments)

    @property
    def idle(self) -> List[int]:
        """Ids of unassigned, airborne drones (available for tasking)."""
        return sorted(
            did
            for did, d in self._drones.items()
            if did not in self._assignments and d.state == d.AIRBORNE
        )

    # ── launch ───────────────────────────────────────────────
    def launch_all(self, alt: float = 25.0) -> None:
        """Arm and take off every defender drone."""
        for did, d in self._drones.items():
            d.arm_takeoff(alt)
            self._bus.emit(
                SimEvent(
                    t=self._t,
                    type=EventType.INTERCEPTOR_LAUNCHED,
                    actor_id=did,
                    details={"drone_id": did, "alt": alt},
                )
            )

    # ── pursuit step ─────────────────────────────────────────
    def step(self, dt: float, tracks: List[Track]) -> None:
        """Advance pursuit for all assigned drones, then step every drone."""
        self._t += dt
        by_id = {t.track_id: t for t in tracks}

        for interceptor_id, track_id in list(self._assignments.items()):
            d = self._drones[interceptor_id]
            if d.state != d.AIRBORNE:
                continue  # grounded/landing drones hold until airborne

            track = by_id.get(track_id)
            if track is None:
                continue  # stale track: hold last target

            aim_x, aim_y = self._intercept_point(d, track)

            if self._apf is not None:
                # Separation only: add the inter-drone repulsion vector to
                # the aim point. (Using compute_total_force here would cap
                # the pursuit step at the APF's 10 m attractive force and
                # throttle the drone to ~10 m/s.)
                neighbors = [
                    (o.x, o.y)
                    for oid, o in self._drones.items()
                    if oid != interceptor_id
                ]
                rx, ry, _avoid = self._apf.compute_drone_repulsion(
                    d.x, d.y, neighbors)
                d.goto(aim_x + rx, aim_y + ry, alt=track.alt)
            else:
                d.goto(aim_x, aim_y, alt=track.alt)

            # Kill check on current (pre-step) positions.
            dist3d = math.sqrt(
                dist2d(d.x, d.y, track.x, track.y) ** 2 + (d.alt - track.alt) ** 2
            )
            if (
                dist3d < self._kill_radius
                and track.classification == HOSTILE
                and self._kill_callback is not None
            ):
                killed_id = self._kill_callback(track)
                if killed_id is not None:
                    self._bus.emit(
                        SimEvent(
                            t=self._t,
                            type=EventType.NEUTRALIZED,
                            actor_id=killed_id,
                            details={
                                "drone_id": killed_id,
                                "interceptor_id": interceptor_id,
                                "track_id": track_id,
                            },
                        )
                    )
                    self.unassign(interceptor_id)  # drone returns to hold

        for d in self._drones.values():
            d.step(dt)

    # ── helpers ──────────────────────────────────────────────
    @staticmethod
    def _intercept_point(d: DroneAgent, track: Track):
        """Predicted intercept point for a constant-velocity track.

        t_go is the interceptor's own time-to-travel (dist / drone speed),
        so the aim point is where the target will be when the drone gets
        there — a proper lead-pursuit/ambush solution. Re-aimed every step,
        it converges even against faster targets on crossing courses. The
        old closing-speed formulation aimed too close and degenerated into
        a tail chase the drone could never win.
        """
        dist = dist2d(d.x, d.y, track.x, track.y)
        t_go = min(dist / max(d.h_speed, 1.0), _MAX_T_GO)
        return track.x + track.vx * t_go, track.y + track.vy * t_go
