#!/usr/bin/env python3
"""
trainer/adversary.py — Adversary (hostile) drones for the counter-drone trainer
================================================================================
Hostile aircraft flown by AdversaryDrone, a DroneAgent subclass that reuses the
cli_commander flight model (no physics reimplemented here).  Each drone runs a
small state machine driven by its profile:

    INGRESS -> LOITER -> EGRESS -> DONE        (RECON: ISR pass, never attacks)
    INGRESS -> ATTACK_RUN -> DONE              (ATTACK / SWARM / KAMIKAZE)

Attack profiles are "spent" when they enter the target asset's radius, emitting
ASSET_HIT on the EventBus.  A drone flagged neutralized=True (by the interceptor
module) freezes in place and takes no further action.

AdversaryGroup launches a coordinated set of drones on one profile against one
asset; SWARM groups spread each drone laterally for a multi-axis attack.

Coordinate frame: metres, East = +x, North = +y (same as cli_commander).
"""

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from cli_commander import DroneAgent
from trainer.common import EventBus, SimEvent, EventType, HOSTILE, dist2d  # noqa: F401


# ── adversary profiles ───────────────────────────────────────
ADVERSARY_PROFILES = {
    "RECON": {
        "description": (
            "Slow ISR pass: ingresses to a 60 m standoff from the target asset, "
            "orbits the standoff point collecting imagery for loiter_s seconds, "
            "then egresses. Never attacks."
        ),
        "h_speed": 12.0,
        "v_speed": 3.0,
        "behavior": "loiter",
    },
    "ATTACK": {
        "description": (
            "Medium-speed direct attack run at the target asset. "
            "The drone is spent when it enters the asset radius."
        ),
        "h_speed": 15.0,
        "v_speed": 3.0,
        "behavior": "attack",
    },
    "SWARM": {
        "description": (
            "Coordinated multi-axis attack: like ATTACK, but each drone is "
            "assigned a lateral offset so the group converges on the asset "
            "from several axes at once. Spent on entering the asset radius."
        ),
        "h_speed": 15.0,
        "v_speed": 3.0,
        "behavior": "attack",
    },
    "KAMIKAZE": {
        "description": (
            "Fast (25 m/s) high-speed direct dive at the target asset. "
            "Spent on entering the asset radius."
        ),
        "h_speed": 25.0,
        "v_speed": 3.0,
        "behavior": "attack",
    },
}


class AdversaryDrone(DroneAgent):
    """A hostile drone flying an adversary profile against a target asset."""

    # state-machine phases
    INGRESS = "INGRESS"
    LOITER = "LOITER"
    ATTACK_RUN = "ATTACK_RUN"
    EGRESS = "EGRESS"
    DONE = "DONE"

    # geometry / mission constants (metres, seconds)
    CRUISE_ALT = 30.0
    ATTACK_ALT = 10.0
    STANDOFF_DIST = 60.0      # RECON holds this far short of the asset
    EGRESS_DIST = 500.0       # how far past standoff the RECON egress point is
    LOITER_RADIUS = 25.0      # RECON orbit radius around the standoff point
    LOITER_WAYPOINTS = 8      # orbit discretisation
    ATTACK_COMMIT_DIST = 100.0  # INGRESS -> ATTACK_RUN inside this range

    def __init__(self, drone_id: int, x: float, y: float, profile: str,
                 target_asset: dict, bus: EventBus, loiter_s: float = 20.0,
                 lateral_offset: float = 0.0, t: float = 0.0):
        if profile not in ADVERSARY_PROFILES:
            raise ValueError(
                f"Unknown adversary profile {profile!r}; "
                f"expected one of {sorted(ADVERSARY_PROFILES)}"
            )
        super().__init__(drone_id, x, y)
        spec = ADVERSARY_PROFILES[profile]
        self.profile = profile
        self.behavior = spec["behavior"]
        self.h_speed = spec["h_speed"]
        self.v_speed = spec["v_speed"]

        self.target_asset = dict(target_asset)
        self.asset_id = self.target_asset.get("id", "asset")
        self.asset_x = float(self.target_asset.get("x", 0.0))
        self.asset_y = float(self.target_asset.get("y", 0.0))
        self.asset_radius = float(self.target_asset.get("radius", 10.0))

        self.bus = bus
        self.loiter_s = float(loiter_s)
        self.lateral_offset = float(lateral_offset)

        # trainer contract (see trainer/common.py)
        self.hostile = True
        self.neutralized = False
        self.spent = False

        # state-machine bookkeeping
        self.phase = self.INGRESS
        self._t = float(t)  # sim time at creation; events use scenario clock
        self._loiter_elapsed = 0.0
        self._loiter_idx = 0

        # mission geometry, derived once from spawn -> asset axis
        dx = self.asset_x - x
        dy = self.asset_y - y
        d = math.hypot(dx, dy)
        if d < 1e-6:          # degenerate: spawned on top of the asset
            ux, uy = 1.0, 0.0
        else:
            ux, uy = dx / d, dy / d
        # standoff point: 60 m short of the asset along the approach axis
        self.standoff_point = (self.asset_x - self.STANDOFF_DIST * ux,
                               self.asset_y - self.STANDOFF_DIST * uy)
        # egress point: 500 m beyond standoff, away from the asset
        self.egress_point = (self.standoff_point[0] - self.EGRESS_DIST * ux,
                             self.standoff_point[1] - self.EGRESS_DIST * uy)
        # attack point: asset centre, shifted laterally (SWARM multi-axis)
        px, py = -uy, ux  # perpendicular to approach axis
        self.attack_point = (self.asset_x + px * self.lateral_offset,
                             self.asset_y + py * self.lateral_offset)

    # ── state machine ────────────────────────────────────────
    def step(self, dt: float = 1.0):
        """Advance the state machine one tick, then fly the parent model."""
        self._t += dt
        if self.neutralized or self.spent:
            return  # frozen: hold position, take no further action

        if self.phase == self.INGRESS:
            self._do_ingress()
        elif self.phase == self.LOITER:
            self._do_loiter(dt)
        elif self.phase == self.ATTACK_RUN:
            self._do_attack_run()
        elif self.phase == self.EGRESS:
            if self.at_target:
                self.phase = self.DONE
        # DONE: hold current target (already set); nothing to do.

        super().step(dt)
        self._check_asset_hit()

    def _do_ingress(self):
        if self.behavior == "loiter":
            self.goto(self.standoff_point[0], self.standoff_point[1],
                      self.CRUISE_ALT)
            if self.at_target:
                self._begin_loiter()
        else:
            self.goto(self.attack_point[0], self.attack_point[1],
                      self.CRUISE_ALT)
            if dist2d(self.x, self.y,
                       self.attack_point[0], self.attack_point[1]) \
                    < self.ATTACK_COMMIT_DIST:
                self.phase = self.ATTACK_RUN

    def _begin_loiter(self):
        self.phase = self.LOITER
        self._loiter_elapsed = 0.0
        self._loiter_idx = 0
        self._goto_loiter_waypoint()

    def _goto_loiter_waypoint(self):
        ang = 2.0 * math.pi * self._loiter_idx / self.LOITER_WAYPOINTS
        wx = self.standoff_point[0] + self.LOITER_RADIUS * math.cos(ang)
        wy = self.standoff_point[1] + self.LOITER_RADIUS * math.sin(ang)
        self.goto(wx, wy, self.CRUISE_ALT)

    def _do_loiter(self, dt: float):
        self._loiter_elapsed += dt
        if self._loiter_elapsed >= self.loiter_s:
            self.phase = self.EGRESS
            self.goto(self.egress_point[0], self.egress_point[1],
                      self.CRUISE_ALT)
        elif self.at_target:
            self._loiter_idx = (self._loiter_idx + 1) % self.LOITER_WAYPOINTS
            self._goto_loiter_waypoint()

    def _do_attack_run(self):
        # terminal dive converges on the asset centre itself; the lateral
        # offset only shaped the multi-axis approach during INGRESS
        self.goto(self.asset_x, self.asset_y, self.ATTACK_ALT)

    def _check_asset_hit(self):
        """Attack profiles are spent when they enter the asset radius."""
        if self.behavior != "attack":
            return  # RECON never attacks
        if self.neutralized or self.spent:
            return
        if dist2d(self.x, self.y, self.asset_x, self.asset_y) \
                <= self.asset_radius:
            self.spent = True
            self.phase = self.DONE
            self.goto(self.x, self.y, self.alt)  # stop dead
            self.bus.emit(SimEvent(
                t=self._t,
                type=EventType.ASSET_HIT,
                actor_id=self.drone_id,
                details={
                    "asset_id": self.asset_id,
                    "drone_id": self.drone_id,
                    "profile": self.profile,
                },
            ))

    def __repr__(self):
        return (f"Adversary {self.drone_id:3d} | {self.profile:8s} | "
                f"phase={self.phase:10s} | "
                f"pos=({self.x:7.1f}, {self.y:7.1f}, {self.alt:5.1f} m)")


class AdversaryGroup:
    """A coordinated set of adversary drones on one profile vs one asset."""

    SWARM_LATERAL_SPACING = 40.0  # metres between adjacent SWARM axes

    def __init__(self, profile: str, count: int, spawn: dict,
                 target_asset: dict, bus: EventBus, start_id: int = 100,
                 t: float = 0.0):
        """Args:
            t: scenario sim time at creation; group/drone event timestamps
               are anchored to the scenario clock from here.
        """
        if profile not in ADVERSARY_PROFILES:
            raise ValueError(
                f"Unknown adversary profile {profile!r}; "
                f"expected one of {sorted(ADVERSARY_PROFILES)}"
            )
        if count < 1:
            raise ValueError("AdversaryGroup needs at least one drone")
        self.profile = profile
        self.bus = bus
        self.spawn = dict(spawn)
        self.target_asset = dict(target_asset)
        self._t = float(t)
        self._drones = []
        for i in range(count):
            if profile == "SWARM":
                lateral = (i - (count - 1) / 2.0) * self.SWARM_LATERAL_SPACING
            else:
                lateral = 0.0
            self._drones.append(AdversaryDrone(
                start_id + i,
                float(self.spawn.get("x", 0.0)),
                float(self.spawn.get("y", 0.0)),
                profile,
                self.target_asset,
                bus,
                lateral_offset=lateral,
                t=self._t,
            ))

    @property
    def drones(self):
        """All drones in the group."""
        return list(self._drones)

    @property
    def active(self):
        """Drones still in play: neither neutralized nor spent."""
        return [d for d in self._drones
                if not d.neutralized and not d.spent]

    def launch(self):
        """Arm/takeoff every drone and announce each on the bus."""
        alt = float(self.spawn.get("alt", AdversaryDrone.CRUISE_ALT))
        for d in self._drones:
            d.arm_takeoff(alt)
            self.bus.emit(SimEvent(
                t=self._t,
                type=EventType.ADVERSARY_SPAWNED,
                actor_id=d.drone_id,
                details={
                    "profile": self.profile,
                    "drone_id": d.drone_id,
                    "target_asset": dict(self.target_asset),
                },
            ))

    def step(self, dt: float = 1.0):
        """Step every drone that is still in play."""
        self._t += dt
        for d in self._drones:
            if not d.neutralized and not d.spent:
                d.step(dt)
