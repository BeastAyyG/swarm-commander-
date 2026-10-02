#!/usr/bin/env python3
"""
trainer/threats.py — Threat-profile library for the counter-drone trainer
===========================================================================
Expandable catalog of named threat types.  Each profile maps onto one of the
adversary behavior engines (RECON / ATTACK / SWARM / KAMIKAZE in
trainer/adversary.py) but this module is a pure data/registry layer: it does
NOT import adversary.  The orchestrator maps ``base_profile`` to the actual
behavior.

Profile spec schema — a plain dict with:
    name         : str    unique profile name (registry key)
    description  : str    human-readable description
    base_profile : str    one of RECON, ATTACK, SWARM, KAMIKAZE
    speed        : float  cruise speed in m/s (plausible range 5..30)
    altitude     : float  operating altitude in m (> 0)
    rcs          : float  relative radar detectability, 0..1
                   (the orchestrator scales detection probability by this)
    loiter_s     : float  RECON only — seconds spent orbiting the target (>= 0)
    count_hint   : int    typical group size (>= 1)
    tags         : list[str]  free-form tags, e.g. ["low-altitude", "night"]
"""

import copy
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

# ── validation limits ─────────────────────────────────────
BASE_PROFILES = ("RECON", "ATTACK", "SWARM", "KAMIKAZE")
MIN_SPEED, MAX_SPEED = 5.0, 30.0

_REQUIRED_FIELDS = {
    "name": str,
    "description": str,
    "base_profile": str,
    "speed": (int, float),
    "altitude": (int, float),
    "rcs": (int, float),
    "loiter_s": (int, float),
    "count_hint": int,
    "tags": list,
}


def _validate_spec(spec):
    """Validate a profile spec dict.  Raises ValueError on any problem."""
    if not isinstance(spec, dict):
        raise ValueError(f"profile spec must be a dict, got {type(spec).__name__}")
    for field_name, field_type in _REQUIRED_FIELDS.items():
        if field_name not in spec:
            raise ValueError(f"profile spec missing required field '{field_name}'")
        if not isinstance(spec[field_name], field_type):
            raise ValueError(
                f"profile '{spec.get('name', '?')}': field '{field_name}' must be "
                f"{field_type}, got {type(spec[field_name]).__name__}"
            )
    name = spec["name"]
    if not name.strip():
        raise ValueError("profile 'name' must be a non-empty string")
    if spec["base_profile"] not in BASE_PROFILES:
        raise ValueError(
            f"profile '{name}': base_profile must be one of {BASE_PROFILES}, "
            f"got '{spec['base_profile']}'"
        )
    if not (MIN_SPEED <= spec["speed"] <= MAX_SPEED):
        raise ValueError(
            f"profile '{name}': speed must be {MIN_SPEED}..{MAX_SPEED} m/s, "
            f"got {spec['speed']}"
        )
    if spec["altitude"] <= 0:
        raise ValueError(f"profile '{name}': altitude must be > 0, got {spec['altitude']}")
    if not (0.0 <= spec["rcs"] <= 1.0):
        raise ValueError(
            f"profile '{name}': rcs must be 0..1, got {spec['rcs']}"
        )
    if spec["loiter_s"] < 0:
        raise ValueError(f"profile '{name}': loiter_s must be >= 0, got {spec['loiter_s']}")
    if spec["count_hint"] < 1:
        raise ValueError(
            f"profile '{name}': count_hint must be >= 1, got {spec['count_hint']}"
        )
    if not all(isinstance(t, str) for t in spec["tags"]):
        raise ValueError(f"profile '{name}': all tags must be strings")
    return True


# ── built-in registry ─────────────────────────────────────
THREAT_PROFILES = {}


def _builtin(name, description, base_profile, speed, altitude, rcs,
             loiter_s=0.0, count_hint=1, tags=()):
    spec = {
        "name": name,
        "description": description,
        "base_profile": base_profile,
        "speed": float(speed),
        "altitude": float(altitude),
        "rcs": float(rcs),
        "loiter_s": float(loiter_s),
        "count_hint": int(count_hint),
        "tags": list(tags),
    }
    _validate_spec(spec)
    THREAT_PROFILES[name] = spec


# — RECON —
_builtin(
    "ISR Quadcopter",
    "Slow commercial quad loitering at medium altitude to map defences and "
    "relay imagery. High detectability, no attack intent.",
    "RECON", speed=8.0, altitude=60.0, rcs=0.75,
    loiter_s=45.0, count_hint=1, tags=["isr", "slow", "commercial"],
)
_builtin(
    "High-Altitude Scout",
    "Fixed-wing scout at high altitude on a wide recon sweep. Fast for a "
    "recon asset; small RCS at range.",
    "RECON", speed=18.0, altitude=120.0, rcs=0.45,
    loiter_s=30.0, count_hint=1, tags=["isr", "fixed-wing", "high-altitude"],
)

# — ATTACK —
_builtin(
    "Loitering Munition",
    "Single loitering munition on a direct attack run against the asset. "
    "Moderate speed, medium RCS.",
    "ATTACK", speed=22.0, altitude=40.0, rcs=0.55,
    count_hint=1, tags=["munition", "single"],
)
_builtin(
    "Heavy Strike Drone",
    "Large strike UAV on a deliberate attack run. Slow but easy to detect.",
    "ATTACK", speed=14.0, altitude=50.0, rcs=0.95,
    count_hint=2, tags=["strike", "large", "slow"],
)

# — SWARM —
_builtin(
    "Swarm Raid Group",
    "Coordinated group of small attack drones converging on the asset from "
    "multiple axes.",
    "SWARM", speed=16.0, altitude=35.0, rcs=0.5,
    count_hint=6, tags=["swarm", "multi-axis"],
)
_builtin(
    "Decoy Swarm",
    "Cheap decoy drones meant to saturate defences. Very small RCS, fast, "
    "no real warhead.",
    "SWARM", speed=20.0, altitude=30.0, rcs=0.25,
    count_hint=8, tags=["swarm", "decoy", "saturation"],
)

# — KAMIKAZE —
_builtin(
    "FPV Kamikaze",
    "Fast low-altitude FPV drone on a terminal dive. Very small RCS and "
    "high speed leave little reaction time.",
    "KAMIKAZE", speed=28.0, altitude=15.0, rcs=0.2,
    count_hint=2, tags=["kamikaze", "fpv", "low-altitude", "fast"],
)
_builtin(
    "Low-Slow Infiltrator",
    "Quiet low-and-slow infiltrator hugging the terrain to slip under the "
    "radar floor before a terminal sprint.",
    "KAMIKAZE", speed=10.0, altitude=8.0, rcs=0.3,
    count_hint=1, tags=["kamikaze", "low-altitude", "stealthy"],
)


# ── public API ────────────────────────────────────────────
def get_profile(name: str) -> dict:
    """Return a deep copy of the named profile.  Raises KeyError if unknown."""
    if name not in THREAT_PROFILES:
        raise KeyError(f"unknown threat profile: '{name}'")
    return copy.deepcopy(THREAT_PROFILES[name])


def register_profile(spec: dict):
    """Validate and register a profile spec (overwrites same-named entries)."""
    _validate_spec(spec)
    THREAT_PROFILES[spec["name"]] = copy.deepcopy(spec)


def list_profiles(tag: str | None = None) -> list:
    """Sorted profile names, optionally filtered by tag."""
    names = sorted(THREAT_PROFILES)
    if tag is None:
        return names
    return [n for n in names if tag in THREAT_PROFILES[n]["tags"]]


def profiles_for_base(base: str) -> list:
    """Sorted profile names whose base_profile equals ``base``."""
    if base not in BASE_PROFILES:
        raise ValueError(f"base must be one of {BASE_PROFILES}, got '{base}'")
    return sorted(n for n, s in THREAT_PROFILES.items() if s["base_profile"] == base)


def load_threats(path: str) -> int:
    """Load profiles from JSON file {profiles: [spec, ...]}.  Returns count."""
    with open(path, "r", encoding="utf-8") as fh:
        data = json.load(fh)
    if not isinstance(data, dict) or not isinstance(data.get("profiles"), list):
        raise ValueError(f"{path}: expected JSON object with a 'profiles' list")
    count = 0
    for spec in data["profiles"]:
        register_profile(spec)
        count += 1
    return count


def save_threats(path: str):
    """Write the current registry to a JSON file."""
    parent = os.path.dirname(os.path.abspath(path))
    if parent:
        os.makedirs(parent, exist_ok=True)
    with open(path, "w", encoding="utf-8") as fh:
        json.dump({"profiles": [THREAT_PROFILES[n] for n in sorted(THREAT_PROFILES)]},
                  fh, indent=2)
