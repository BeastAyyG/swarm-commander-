#!/usr/bin/env python3
"""
trainer/scenario.py — Scenario definition loading + ScenarioEngine
===================================================================
A *scenario* describes one counter-drone training exercise: where the
defenders start, which assets must be protected, and what threat waves
arrive when. Scenarios are plain JSON files (see the ``scenarios/``
directory at the repo root).

Coordinate frame: local 2-D + altitude in metres, East = +x, North = +y
(same frame as ``cli_commander.DroneAgent`` and ``trainer.common``).

Scenario JSON schema
--------------------
Top-level object::

    {
      "name": "Basic Intrusion",            # str, required, non-empty
      "description": "...",                 # str, required
      "duration_s": 300.0,                  # number > 0, required
      "dt": 1.0,                            # number > 0, optional, default 1.0
                                            # (recommended sim step; informational)
      "defenders": {                        # object, required
        "count": 3,                         # int >= 1
        "formation": "V",                   # str, non-empty
        "spacing": 15.0,                    # number > 0 (metres)
        "base": {"x": 0.0, "y": 0.0},       # numbers
        "cruise_alt": 40.0                  # number > 0 (metres)
      },
      "protected_assets": [                 # list, required (may be empty)
        {
          "id": "hq",                       # str, unique within the scenario
          "x": 250.0, "y": 0.0,             # numbers (metres)
          "radius": 30.0,                   # number > 0 (metres)
          "value": 100.0                    # number >= 0 (mission value)
        }
      ],
      "waves": [                            # list, required (may be empty)
        {
          "at_s": 20.0,                     # number >= 0, sim time of launch
          "profile": "RECON",               # str, adversary behaviour profile
          "count": 1,                       # int >= 1
          "spawn": {"x": -500.0,            # numbers (metres)
                    "y": 200.0,
                    "alt": 60.0},
          "target_asset": "hq",             # str, must match a protected_asset id
          "speed": 12.0                     # number > 0 (m/s cruise)
        }
      ]
    }

Notes
-----
* ``load_scenario`` sorts ``waves`` by ``at_s`` (stable sort, so waves with
  equal ``at_s`` keep their file order) and assigns each wave a
  ``wave_index`` equal to its position in the sorted list.
* Extra keys on any object are preserved untouched (forward compatibility).
* The engine never touches the file system; it works purely on the dict
  returned by ``load_scenario``.

Events emitted on the bus (all ``SimEvent(t=sim_time, ...)``)
-------------------------------------------------------------
* ``SCENARIO_START`` — first ``step()`` after construction/reset.
  details: ``{"name", "duration_s"}``
* ``ADVERSARY_SPAWNED`` — once per wave, when its ``at_s`` is reached.
  details: ``{"wave_index", "profile", "count", "target_asset",
  "spawn", "speed", "at_s"}``
* ``SCENARIO_END`` — once, when ``sim_time >= duration_s``.
  details: ``{"name", "waves_fired"}``
"""

import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from trainer.common import EventBus, SimEvent, EventType, dist2d


# ── validation helpers ──────────────────────────────────────

def _is_num(v) -> bool:
    """True for real numbers (bool is not a number here)."""
    return isinstance(v, (int, float)) and not isinstance(v, bool)


def _req(obj: dict, key: str, ctx: str):
    if not isinstance(obj, dict) or key not in obj:
        raise ValueError(f"{ctx}: missing required field '{key}'")
    return obj[key]


def _req_num(obj: dict, key: str, ctx: str, lo=None, hi=None,
             integer: bool = False, allow_zero: bool = True) -> float:
    v = _req(obj, key, ctx)
    if not _is_num(v) or (integer and not isinstance(v, int)):
        raise ValueError(
            f"{ctx}: field '{key}' must be "
            f"{'an integer' if integer else 'a number'}, got {v!r}")
    if lo is not None and (v < lo or (not allow_zero and v == lo and lo == 0)):
        raise ValueError(f"{ctx}: field '{key}' must be > {lo}, got {v!r}")
    if hi is not None and v > hi:
        raise ValueError(f"{ctx}: field '{key}' must be <= {hi}, got {v!r}")
    return v


def _req_str(obj: dict, key: str, ctx: str, non_empty: bool = True) -> str:
    v = _req(obj, key, ctx)
    if not isinstance(v, str) or (non_empty and not v.strip()):
        raise ValueError(f"{ctx}: field '{key}' must be a non-empty string, got {v!r}")
    return v


def _req_point(obj: dict, key: str, ctx: str, with_alt: bool = False) -> dict:
    p = _req(obj, key, ctx)
    pctx = f"{ctx}.{key}"
    if not isinstance(p, dict):
        raise ValueError(f"{pctx}: must be an object with x/y coordinates")
    out = {"x": _req_num(p, "x", pctx), "y": _req_num(p, "y", pctx)}
    if with_alt:
        out["alt"] = _req_num(p, "alt", pctx)
    # preserve any extra keys (e.g. future extensions)
    for k, v in p.items():
        if k not in out:
            out[k] = v
    return out


def _validate_wave(raw: dict, idx: int, asset_ids: set) -> dict:
    ctx = f"waves[{idx}]"
    if not isinstance(raw, dict):
        raise ValueError(f"{ctx}: wave must be an object, got {raw!r}")
    wave = {
        "at_s": _req_num(raw, "at_s", ctx, lo=0),
        "profile": _req_str(raw, "profile", ctx),
        "count": _req_num(raw, "count", ctx, lo=1, integer=True),
        "spawn": _req_point(raw, "spawn", ctx, with_alt=True),
        "target_asset": _req_str(raw, "target_asset", ctx),
        "speed": _req_num(raw, "speed", ctx, lo=0, allow_zero=False),
    }
    if wave["target_asset"] not in asset_ids:
        raise ValueError(
            f"{ctx}: target_asset {wave['target_asset']!r} does not match any "
            f"protected_asset id (known: {sorted(asset_ids)})")
    for k, v in raw.items():  # forward-compatible extras
        if k not in wave:
            wave[k] = v
    return wave


def _validate_asset(raw: dict, idx: int, seen_ids: set) -> dict:
    ctx = f"protected_assets[{idx}]"
    if not isinstance(raw, dict):
        raise ValueError(f"{ctx}: asset must be an object, got {raw!r}")
    asset = {
        "id": _req_str(raw, "id", ctx),
        "x": _req_num(raw, "x", ctx),
        "y": _req_num(raw, "y", ctx),
        "radius": _req_num(raw, "radius", ctx, lo=0, allow_zero=False),
        "value": _req_num(raw, "value", ctx, lo=0),
    }
    if asset["id"] in seen_ids:
        raise ValueError(f"{ctx}: duplicate asset id {asset['id']!r}")
    seen_ids.add(asset["id"])
    for k, v in raw.items():
        if k not in asset:
            asset[k] = v
    return asset


# ── public API ──────────────────────────────────────────────

def load_scenario(path: str) -> dict:
    """Load and validate a scenario JSON file.

    Returns a normalized dict (defaults applied, waves sorted by ``at_s``).
    Raises:
        FileNotFoundError: if ``path`` does not exist.
        ValueError: if the file is not valid JSON or any field is
            missing/invalid (message names the offending field).
    """
    with open(path, "r", encoding="utf-8") as fh:
        raw = json.load(fh)  # JSONDecodeError subclasses ValueError
    if not isinstance(raw, dict):
        raise ValueError(f"{path}: scenario root must be a JSON object")

    scenario = {
        "name": _req_str(raw, "name", "scenario"),
        "description": _req_str(raw, "description", "scenario"),
        "duration_s": _req_num(raw, "duration_s", "scenario",
                               lo=0, allow_zero=False),
        "dt": _req_num(raw, "dt", "scenario", lo=0, allow_zero=False)
              if "dt" in raw else 1.0,
    }

    defenders = _req(raw, "defenders", "scenario")
    if not isinstance(defenders, dict):
        raise ValueError("scenario: 'defenders' must be an object")
    scenario["defenders"] = {
        "count": _req_num(defenders, "count", "defenders", lo=1, integer=True),
        "formation": _req_str(defenders, "formation", "defenders"),
        "spacing": _req_num(defenders, "spacing", "defenders",
                            lo=0, allow_zero=False),
        "base": _req_point(defenders, "base", "defenders"),
        "cruise_alt": _req_num(defenders, "cruise_alt", "defenders",
                               lo=0, allow_zero=False),
    }
    for k, v in defenders.items():
        if k not in scenario["defenders"]:
            scenario["defenders"][k] = v

    assets_raw = _req(raw, "protected_assets", "scenario")
    if not isinstance(assets_raw, list):
        raise ValueError("scenario: 'protected_assets' must be a list")
    seen_ids: set = set()
    scenario["protected_assets"] = [
        _validate_asset(a, i, seen_ids) for i, a in enumerate(assets_raw)
    ]

    waves_raw = _req(raw, "waves", "scenario")
    if not isinstance(waves_raw, list):
        raise ValueError("scenario: 'waves' must be a list")
    asset_ids = seen_ids
    waves = [_validate_wave(w, i, asset_ids) for i, w in enumerate(waves_raw)]
    waves.sort(key=lambda w: w["at_s"])  # stable: ties keep file order
    for i, w in enumerate(waves):
        w["wave_index"] = i
    scenario["waves"] = waves

    for k, v in raw.items():  # forward-compatible extras
        if k not in scenario:
            scenario[k] = v
    scenario["_source"] = path
    return scenario


class ScenarioEngine:
    """Steps a validated scenario through sim time, emitting bus events.

    The engine owns the clock and the wave schedule. Other modules
    (spawner, adversary AI, scoring) react to the events and to the wave
    dicts returned by :meth:`step`.
    """

    def __init__(self, scenario: dict, bus: EventBus):
        if not isinstance(scenario, dict) or "waves" not in scenario:
            raise ValueError(
                "ScenarioEngine needs a validated scenario dict "
                "(use load_scenario()); got keys "
                f"{sorted(scenario.keys()) if isinstance(scenario, dict) else scenario!r}")
        if not isinstance(bus, EventBus):
            raise ValueError("ScenarioEngine needs a trainer.common.EventBus")
        self._scenario = scenario
        self._bus = bus
        self.reset()

    # ── lifecycle ──
    def reset(self) -> None:
        """Restart the clock: sim_time=0, wave cursor reset, not finished."""
        self._sim_time = 0.0
        self._cursor = 0
        self._emitted: set = set()
        self._finished = False
        self._started = False

    def step(self, dt: float) -> "list[dict]":
        """Advance the clock by ``dt`` seconds.

        Returns the list of wave dicts whose ``at_s`` has been reached and
        which have not been returned before (each wave fires exactly once).
        Emits SCENARIO_START on the first step after reset, ADVERSARY_SPAWNED
        per fired wave, and SCENARIO_END once when the duration elapses.
        After ``finished`` is True, further steps return [] and emit nothing.
        """
        if not _is_num(dt) or dt <= 0:
            raise ValueError(f"step() dt must be a positive number, got {dt!r}")
        fired: "list[dict]" = []
        if self._finished:
            return fired
        if not self._started:
            self._started = True
            self._bus.emit(SimEvent(
                t=self._sim_time,
                type=EventType.SCENARIO_START,
                details={"name": self._scenario["name"],
                         "duration_s": self._scenario["duration_s"]}))
        self._sim_time += dt
        waves = self._scenario["waves"]
        while (self._cursor < len(waves)
               and waves[self._cursor]["at_s"] <= self._sim_time):
            w = waves[self._cursor]
            self._emitted.add(self._cursor)
            fired.append(dict(w))  # copy: caller must not mutate schedule
            self._bus.emit(SimEvent(
                t=self._sim_time,
                type=EventType.ADVERSARY_SPAWNED,
                details={"wave_index": self._cursor,
                         "profile": w["profile"],
                         "count": w["count"],
                         "target_asset": w["target_asset"],
                         "spawn": dict(w["spawn"]),
                         "speed": w["speed"],
                         "at_s": w["at_s"]}))
            self._cursor += 1
        if self._sim_time >= self._scenario["duration_s"]:
            self._finished = True
            self._bus.emit(SimEvent(
                t=self._sim_time,
                type=EventType.SCENARIO_END,
                details={"name": self._scenario["name"],
                         "waves_fired": len(self._emitted)}))
        return fired

    # ── queries ──
    def check_asset_hit(self, x: float, y: float) -> "dict | None":
        """Return the asset dict whose radius contains (x, y), else None.

        The boundary counts as a hit (distance <= radius). If assets
        overlap, the first one in scenario order wins.
        """
        for asset in self._scenario["protected_assets"]:
            if dist2d(x, y, asset["x"], asset["y"]) <= asset["radius"]:
                return dict(asset)
        return None

    # ── read-only state ──
    @property
    def sim_time(self) -> float:
        return self._sim_time

    @property
    def finished(self) -> bool:
        return self._finished

    @property
    def assets(self) -> "list[dict]":
        return [dict(a) for a in self._scenario["protected_assets"]]

    @property
    def name(self) -> str:
        return self._scenario["name"]

    @property
    def waves_remaining(self) -> int:
        """Number of waves not yet fired."""
        return len(self._scenario["waves"]) - self._cursor
