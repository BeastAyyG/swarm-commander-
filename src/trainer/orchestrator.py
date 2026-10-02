#!/usr/bin/env python3
"""
trainer/orchestrator.py — Central wiring for the counter-drone trainer
========================================================================
Builds every module (scenario, adversary, interceptor, detection, scoring,
zones, replay) and advances them together one tick at a time.

Public contract (also used by instructor / demo / batch, which duck-type it):

    TrainerOrchestrator(scenario, bus=None, detector_weights=None,
                        seed=None, difficulty="normal", zones=None)
    .reset() -> None
    .step(dt=None) -> None
    .run(max_steps=None) -> dict        # scenario report
    .pause() / .resume() / .paused
    .set_difficulty(level)             # "easy" | "normal" | "hard"
    .inject_wave(profile, count=1, spawn=None, target_asset=None,
                 speed=None) -> list[int]
    .assign_interceptor(iid, tid) -> None
    .auto_assign() -> int
    .status() -> dict
    .tracks -> list[Track]
    .report -> dict

Interception here is abstract: detect, pursue, and neutralize hostile drones
in simulation. No weapon-effects modeling.
"""

import math
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from cli_commander import DroneAgent
from avoidance import APFEngine
from formations import get_formation_slots

from trainer.common import EventBus, SimEvent, EventType, HOSTILE, FRIENDLY, dist2d
from trainer.scenario import ScenarioEngine, load_scenario
from trainer.adversary import AdversaryGroup, ADVERSARY_PROFILES
from trainer.interceptor import InterceptorController
from trainer.detection import SensorModel, TrackCorrelator, ThreatClassifier
from trainer.scoring import Scorer
from trainer.zones import ZoneManager, Zone
from trainer.replay import Recorder
from trainer.threats import (get_profile as get_threat_profile,
                             list_profiles as list_threat_profiles)

_HERE = os.path.dirname(os.path.abspath(__file__))
_DEFAULT_WEIGHTS = os.path.join(_HERE, "detector_weights.json")

DIFFICULTY = {
    "easy":   {"speed_mult": 0.8,  "pd_base": 0.98},
    "normal": {"speed_mult": 1.0,  "pd_base": 0.95},
    "hard":   {"speed_mult": 1.25, "pd_base": 0.90},
}


class TrainerOrchestrator:
    """Owns and steps the full trainer simulation."""

    # ── construction ──────────────────────────────────────
    def __init__(self, scenario, bus=None, detector_weights=None,
                 seed=None, difficulty="normal", zones=None):
        self._ctor = dict(scenario=scenario, bus=bus,
                          detector_weights=detector_weights, seed=seed,
                          difficulty=difficulty, zones=zones)
        self._paused = False
        self._build()

    def _build(self):
        c = self._ctor
        sc = c["scenario"]
        self.scenario_dict = load_scenario(sc) if isinstance(sc, str) else dict(sc)
        self.dt_default = float(self.scenario_dict.get("dt", 1.0))

        self.bus = c["bus"] or EventBus()
        self.engine = ScenarioEngine(self.scenario_dict, self.bus)
        self._rng = random.Random(c["seed"])

        # defenders
        dcfg = self.scenario_dict["defenders"]
        base, n = dcfg["base"], int(dcfg["count"])
        slots = get_formation_slots(dcfg.get("formation", "V"), n)
        spacing = float(dcfg.get("spacing", 15.0))
        self.defenders = [
            DroneAgent(i,
                       base["x"] + s[1] * spacing,
                       base["y"] + s[0] * spacing)
            for i, s in enumerate(slots)
        ]
        self.cruise_alt = float(dcfg.get("cruise_alt", 25.0))

        # modules
        # Stronger-than-default inter-drone repulsion: interceptors often
        # converge on the same threat, so keep a safe bubble between them.
        self.apf = APFEngine(drone_repulse_gain=30.0)
        self.controllers = InterceptorController(
            self.defenders, self.bus, apf=self.apf,
            kill_callback=self._kill_callback, kill_radius=8.0)
        # defenders are purpose-built interceptors: faster than the threats
        for d in self.defenders:
            d.h_speed = 22.0
            d.v_speed = 5.0
        self.sensor = SensorModel(seed=c["seed"])
        self.correlator = TrackCorrelator()
        self.classifier = ThreatClassifier()
        wpath = c["detector_weights"] or _DEFAULT_WEIGHTS
        self._classifier_ok = False
        if wpath and os.path.exists(wpath):
            try:
                self.classifier.load_weights(wpath)
                self._classifier_ok = True
            except Exception:
                self._classifier_ok = False
        self.scorer = Scorer(self.bus, assets=self.engine.assets)
        zlist = c["zones"] or self.scenario_dict.get("zones") or []
        self.zone_manager = ZoneManager(
            [z if isinstance(z, Zone) else Zone(**z) for z in zlist], self.bus)
        self.recorder = Recorder(self.bus)

        # adversary state
        self.groups = []
        self._next_adv_id = 100
        self._known_tracks = set()
        self._last_labels = {}  # track_id -> (label, confidence), change-only
        self._pending = {}      # track_id -> (raw_label, consecutive_count)
        self._ground_truth = {}
        self._tracks = []

        self.set_difficulty(c["difficulty"], _quiet=True)
        self.controllers.launch_all(self.cruise_alt)

    # ── control ───────────────────────────────────────────
    def reset(self):
        """Rebuild the whole simulation from the constructor arguments."""
        self._paused = False
        self._build()
        self.engine.reset()

    def pause(self):
        self._paused = True

    def resume(self):
        self._paused = False

    @property
    def paused(self):
        return self._paused

    def set_difficulty(self, level, _quiet=False):
        if level not in DIFFICULTY:
            raise ValueError(f"unknown difficulty {level!r}; "
                             f"expected one of {sorted(DIFFICULTY)}")
        self.difficulty = level
        d = DIFFICULTY[level]
        self._speed_mult = d["speed_mult"]
        self.sensor.pd_base = d["pd_base"]

    # ── wave spawning ─────────────────────────────────────
    def _spawn_wave(self, profile, count, spawn, asset, speed=None):
        group = AdversaryGroup(profile, count, spawn, asset, self.bus,
                               start_id=self._next_adv_id,
                               t=self.engine.sim_time)
        self._next_adv_id += count
        for d in group.drones:
            d.h_speed *= self._speed_mult
            if speed is not None:
                d.h_speed = float(speed)
        group.launch()
        self.groups.append(group)
        return group

    def _spawn_wave_dict(self, wave):
        asset = next(a for a in self.engine.assets
                     if a["id"] == wave["target_asset"])
        return self._spawn_wave(wave["profile"], int(wave["count"]),
                                wave["spawn"], asset,
                                speed=wave.get("speed"))

    def inject_wave(self, profile, count=1, spawn=None, target_asset=None,
                    speed=None):
        """Instructor threat injection. Accepts a base profile (RECON/ATTACK/
        SWARM/KAMIKAZE) or a threat-library name (matched forgivingly:
        case/space/underscore-insensitive). Returns drone ids."""
        norm = profile.lower().replace(" ", "").replace("_",
                                                        "").replace("-", "")
        spec = None
        for name in list_threat_profiles():
            if name.lower().replace(" ", "").replace("_",
                                                     "").replace("-", "") == norm:
                spec = get_threat_profile(name)
                break
        if spec is not None:
            base, spd, alt = (spec["base_profile"], spec["speed"],
                              spec["altitude"])
        else:
            if profile not in ADVERSARY_PROFILES:
                raise ValueError(
                    f"unknown profile {profile!r}; expected a base profile "
                    f"{sorted(ADVERSARY_PROFILES)} or a threat-library name")
            base, spd, alt = profile, speed, None
        assets = self.engine.assets
        if not assets:
            raise ValueError("scenario has no protected assets to target")
        asset = next((a for a in assets if a["id"] == target_asset), assets[0])
        spawn = dict(spawn) if spawn else {"x": -500.0, "y": 0.0,
                                           "alt": alt or 40.0}
        group = self._spawn_wave(base, int(count), spawn, asset,
                                 speed=spd if speed is None else speed)
        return [d.drone_id for d in group.drones]

    # ── kill resolution ───────────────────────────────────
    def _kill_callback(self, track):
        """Resolve a track to a live adversary; neutralize it.

        Returns the adversary drone id, or None (matches the interceptor's
        kill_callback contract)."""
        best, best_d = None, 25.0
        for g in self.groups:
            for d in g.active:
                dist = dist2d(d.x, d.y, track.x, track.y)
                if dist < best_d:
                    best, best_d = d, dist
        if best is not None:
            best.neutralized = True
            return best.drone_id
        return None

    # ── tasking ───────────────────────────────────────────
    def assign_interceptor(self, interceptor_id, track_id):
        self.controllers.assign(int(interceptor_id), int(track_id))

    def auto_assign(self):
        """Greedily task idle interceptors to unassigned HOSTILE tracks.

        Doctrine: never target an IFF-positive (squawking friendly) track,
        even if the behavior model mislabels it — that is what the false
        alarm metric in the debrief is for."""
        assigned_tracks = set(self.controllers.assignments.values())
        hostile = [t for t in self._tracks
                   if t.classification == HOSTILE
                   and not t.iff
                   and t.track_id not in assigned_tracks]
        n = 0
        for iid in self.controllers.idle:
            if not hostile:
                break
            d = self.controllers._drones[iid]
            hostile.sort(key=lambda t: dist2d(d.x, d.y, t.x, t.y))
            pick = hostile.pop(0)
            try:
                self.controllers.assign(iid, pick.track_id)
                n += 1
            except ValueError:
                continue
        return n

    def _reap_stale_assignments(self):
        """Release interceptors whose track vanished or was firmly exonerated
        (FRIENDLY). Assignments persist through UNKNOWN flicker so pursuit
        isn't stuttered by single-scan ambiguity."""
        by_id = {t.track_id: t for t in self._tracks}
        for iid, tid in list(self.controllers.assignments.items()):
            tr = by_id.get(tid)
            if tr is None or tr.classification == FRIENDLY:
                self.controllers.unassign(iid)

    def _raw_label(self, tr, assets_xy, t):
        """Single-scan label: IFF override, else the behavior classifier."""
        # IFF is authoritative: a squawking-friendly track is FRIENDLY no
        # matter what the behavior model says. The ML classifier only
        # judges non-squawking tracks; its mistakes on those are the
        # genuine AI false alarms the debrief measures.
        if tr.iff:
            return FRIENDLY, 0.97
        if self._classifier_ok:
            try:
                return self.classifier.classify(tr, assets_xy, t)
            except ValueError:
                pass
        return "UNKNOWN", 0.5

    def _update_labels(self, t, assets_xy):
        """Classify tracks with 2-scan confirmation hysteresis.

        A raw label takes effect only after two consecutive scans agree,
        suppressing single-scan flicker across the classifier's UNKNOWN
        band. Coasted tracks (no fresh detection) hold their last firm
        label. Emits TRACK_DETECTED once per track and TRACK_CLASSIFIED
        only on firm-label change.
        """
        for tr in self._tracks:
            tid = tr.track_id
            if tid not in self._known_tracks:
                self._known_tracks.add(tid)
                self.bus.emit(SimEvent(t=t, type=EventType.TRACK_DETECTED,
                                       actor_id=tid,
                                       details={"track_id": tid, "x": tr.x,
                                                "y": tr.y, "alt": tr.alt}))
            if tr.last_update < t - 1e-9:
                continue  # coasted: hold last firm label
            raw_label, raw_conf = self._raw_label(tr, assets_xy, t)
            prev_raw, cnt = self._pending.get(tid, (None, 0))
            cnt = cnt + 1 if raw_label == prev_raw else 1
            self._pending[tid] = (raw_label, cnt)
            if cnt >= 2:
                label, conf = raw_label, raw_conf
            else:
                label, conf = self._last_labels.get(tid, ("UNKNOWN", 0.5))
            tr.classification, tr.confidence = label, conf
            if self._last_labels.get(tid, (None,))[0] != label:
                self._last_labels[tid] = (label, conf)
                self.bus.emit(SimEvent(
                    t=t, type=EventType.TRACK_CLASSIFIED, actor_id=tid,
                    details={"track_id": tid, "classification": label,
                             "confidence": conf}))

    def _terminal_seeker(self, t):
        """Terminal-phase kill: if an ENGAGED interceptor is physically
        within kill range of a live adversary, the adversary is neutralized
        regardless of track state. This models terminal homing — the track
        may flicker or merge in the endgame, but a drone that flies into
        its target still kills it. Only real adversaries can be killed here
        (never defenders), so there is no fratricide path."""
        by_def = {d.drone_id: d for d in self.defenders}
        for iid, tid in list(self.controllers.assignments.items()):
            d = by_def.get(iid)
            if d is None:
                continue
            killed = None
            for g in self.groups:
                for a in g.active:
                    dist3 = math.sqrt(
                        dist2d(d.x, d.y, a.x, a.y) ** 2 + (d.alt - a.alt) ** 2)
                    if dist3 < 8.0:
                        killed = a
                        break
                if killed is not None:
                    break
            if killed is not None:
                killed.neutralized = True
                self.bus.emit(SimEvent(
                    t=t, type=EventType.NEUTRALIZED, actor_id=killed.drone_id,
                    details={"drone_id": killed.drone_id,
                             "interceptor_id": iid, "track_id": tid,
                             "terminal": True}))
                self.controllers.unassign(iid)

    # ── main tick ─────────────────────────────────────────
    def step(self, dt=None):
        if self._paused:
            return
        dt = float(dt) if dt else self.dt_default

        # 1. scenario clock + wave spawns
        for wave in self.engine.step(dt):
            self._spawn_wave_dict(wave)
        t = self.engine.sim_time

        # 2. adversary motion
        for g in self.groups:
            g.step(dt)
        active_adv = [d for g in self.groups for d in g.active]
        all_aircraft = list(self.defenders) + [d for g in self.groups
                                               for d in g.drones]

        # 3. sense -> correlate -> classify
        detections = self.sensor.scan(
            t, active_adv + list(self.defenders),
            friendly_ids={d.drone_id for d in self.defenders})
        kept = []
        for det in detections:
            deg = self.zone_manager.degradation_at(det.x, det.y)
            if self._rng.random() < deg * 0.7:
                continue  # jammed: detection lost
            kept.append(det)
        self._tracks = self.correlator.update(kept, t)
        assets_xy = [(a["x"], a["y"]) for a in self.engine.assets]
        self._update_labels(t, assets_xy)
        truth_update = {}
        for tr in self._tracks:
            # ground truth by proximity (30 m gate)
            best_hostile = min(
                (dist2d(tr.x, tr.y, d.x, d.y) for d in active_adv),
                default=float("inf"))
            best_friend = min(
                (dist2d(tr.x, tr.y, d.x, d.y) for d in self.defenders),
                default=float("inf"))
            if best_hostile < 30.0:
                truth_update[tr.track_id] = True
            elif best_friend < 30.0:
                truth_update[tr.track_id] = False
        if truth_update:
            self._ground_truth.update(truth_update)
            self.scorer.set_ground_truth(dict(self._ground_truth))

        # 4. interceptor pursuit (drop assignments to vanished tracks first)
        self._reap_stale_assignments()
        self.controllers.step(dt, self._tracks)
        self._terminal_seeker(t)

        # 5. zones
        self.zone_manager.check_all(all_aircraft, t)
        for d in all_aircraft:
            self.zone_manager.update_comms(d, t)

        # 6. record frame
        self.recorder.record_frame(t, all_aircraft)

    def run(self, max_steps=None, auto=True):
        """Run to scenario end. With auto=True (default), idle interceptors
        are periodically tasked to hostile tracks, like an alert crew."""
        self.resume()
        steps = 0
        while not self.engine.finished:
            if max_steps is not None and steps >= max_steps:
                break
            self.step()
            steps += 1
            if auto and steps % 10 == 0:
                self.auto_assign()
        return self.report

    # ── inspection ────────────────────────────────────────
    @property
    def tracks(self):
        return list(self._tracks)

    @property
    def report(self):
        r = dict(self.scorer.report())
        r["grade"] = self.scorer.grade()
        return r

    def status(self):
        adv_all = [d for g in self.groups for d in g.drones]
        return {
            "t": self.engine.sim_time,
            "paused": self._paused,
            "defenders": [
                {"id": d.drone_id, "x": d.x, "y": d.y, "alt": d.alt,
                 "state": d.state,
                 "assignment": self.controllers.assignments.get(d.drone_id)}
                for d in self.defenders
            ],
            "adversaries_active": sum(1 for d in adv_all
                                      if not d.neutralized and not d.spent),
            "neutralized": sum(1 for d in adv_all if d.neutralized),
            "adversaries": [
                {"id": d.drone_id, "x": d.x, "y": d.y, "alt": d.alt,
                 "profile": getattr(d, "profile", "?"),
                 "neutralized": d.neutralized, "spent": d.spent}
                for d in adv_all
            ],
            "tracks": [
                {"id": t.track_id, "x": t.x, "y": t.y, "alt": t.alt,
                 "classification": t.classification,
                 "confidence": t.confidence}
                for t in self._tracks
            ],
            "assets": [
                {"id": a["id"], "x": a["x"], "y": a["y"],
                 "radius": a["radius"], "hit": a["id"] in
                 (self.scorer.report().get("assets_hit") or [])}
                for a in self.engine.assets
            ],
        }
