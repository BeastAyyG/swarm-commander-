# Swarm Commander — Counter-Drone Threat Simulation Trainer

An AI-enabled drone & counter-drone threat simulation trainer built on the
Swarm Commander codebase (ArduPilot SITL / MAVLink swarm simulation).
It reuses the existing `DroneAgent` flight model, formation system, and APF
collision-avoidance engine, and adds a full training loop:

**detect → classify → task interceptors → pursue → neutralize → debrief.**

All simulation modules are pure Python with no extra dependencies beyond
what Swarm Commander already needs. Interception is abstract (detection,
pursuit, containment, neutralization) — there is no weapon-effects modeling.

## Quick start

```bash
# 1. Headless demo run (no display needed)
python3 src/trainer/demo.py --steps 300 --seed 7

# 2. Interactive instructor console
python3 src/trainer/instructor.py
#   (trainer) scenarios | load swarm_attack | start | pause | inject ATTACK 2 |
#             assign 0 12 | auto | status | report | quit

# 3. Headless batch runner (many episodes → CSV + summary)
python3 src/trainer/batch.py scenarios/basic_intrusion.json \
    --episodes 5 --difficulty normal --out results.csv --summary

# 4. Cross-session analytics over saved batch JSON reports
python3 src/trainer/analytics.py results_dir/ --out analytics.md

# 5. (Re)train the threat classifier on synthetic simulator data
python3 src/trainer/train_detector.py --samples 2000
```

Run the test suite from the repo root:

```bash
python3 -m pytest tests/ -q --ignore=tests/test_sitl_connection.py
```

(`test_sitl_connection.py` needs a live ArduPilot SITL environment and is
expected to fail on machines without one — it is unrelated to the trainer.)

## Architecture

```
                        ┌──────────────────┐
   scenarios/*.json ──▶ │ ScenarioEngine    │  timeline, waves, assets, events
                        └────────┬─────────┘
                                 │ wave dicts
                        ┌────────▼─────────┐
                        │ AdversaryGroup    │  RECON / ATTACK / SWARM / KAMIKAZE
                        │ (AdversaryDrone)  │  state-machine behaviors
                        └────────┬─────────┘
                                 │ true positions
               ┌─────────────────▼──────────────────┐
               │ SensorModel → TrackCorrelator       │  synthetic radar + IFF
               │       → ThreatClassifier           │  nearest-neighbour tracks
               └─────────────────┬──────────────────┘  logistic regression
                                 │ Tracks (HOSTILE/FRIENDLY/UNKNOWN)
               ┌─────────────────▼──────────────────┐
               │ InterceptorController              │  lead-pursuit + APF
               │  (defender DroneAgents)            │  separation + kill resolve
               └─────────────────┬──────────────────┘
                                 │ NEUTRALIZED / ASSET_HIT
               ┌─────────────────▼──────────────────┐
               │ Scorer → grade + after-action      │  S/A/B/C/D debrief
               └────────────────────────────────────┘
```

All modules talk through `trainer/common.py` (`EventBus`, `Track`,
`SimEvent`, classifications). `trainer/orchestrator.py` (`TrainerOrchestrator`)
wires them together and is the single entry point used by the instructor
console, demo, and batch runner.

Supporting modules:

| Module | Purpose |
|---|---|
| `trainer/scenario.py` | Scenario loading/validation (`ScenarioEngine`), JSON schema |
| `trainer/adversary.py` | `AdversaryDrone` / `AdversaryGroup`, 4 behavior profiles |
| `trainer/interceptor.py` | `InterceptorController`: predictive pursuit, APF separation |
| `trainer/detection.py` | `SensorModel`, `TrackCorrelator`, `ThreatClassifier` |
| `trainer/scoring.py` | `Scorer`: metrics, S–D grades, text debrief |
| `trainer/zones.py` | `ZoneManager`: no-fly / restricted / comms-degraded / GPS-denied |
| `trainer/replay.py` | `Recorder` / `ReplayPlayer`: save & step through sessions |
| `trainer/threats.py` | Named threat-profile library (8 built-ins, JSON-extensible) |
| `trainer/instructor.py` | `cmd`-based instructor console |
| `trainer/batch.py` | Headless multi-episode runner → CSV/JSON summaries |
| `trainer/analytics.py` | Cross-session trends, markdown analytics reports |
| `trainer/demo.py` | Runnable demo: headless ticks + optional pygame 2-D view |

## The AI detection layer (honest framing)

This is a **working baseline**, not a production defence classifier:

- `SensorModel` is a synthetic radar: range-gated detection probability,
  Gaussian position noise, Poisson false alarms, and cooperative IFF
  transponder replies (97% reliable, occasionally garbled).
- `TrackCorrelator` does greedy nearest-neighbour association with an IFF
  consistency veto (a squawking detection never merges into a non-squawking
  track — this prevents track seduction in the endgame).
- `ThreatClassifier` is a pure-Python logistic regression over
  `[speed, altitude, distance-to-asset, closing-speed]`, trained by
  `train_detector.py` on ~2000 labeled tracks flown through the **real**
  simulator pipeline (real `AdversaryDrone` vs patrolling `DroneAgent`,
  real sensor + correlator). Held-out accuracy ≈ 85% — the classes genuinely
  overlap (a slow recon far from the asset looks like a patrol), which is
  realistic for a behavior-only baseline.
- IFF is authoritative for friendlies; the ML model only judges
  non-squawking tracks. Firm labels require 2-scan confirmation to suppress
  flicker. False alarms in the debrief are genuine model mistakes the
  trainee can inspect.

## Scoring

`Scorer` subscribes to the event bus and reports: adversaries
spawned/neutralized, interception rate, initial detection latency, mean
time-to-neutralize, false alarms (HOSTILE labels on true friendlies),
assets hit, asset damage, and a grade:

- Base grade from interception rate: 1.0 → S, ≥0.8 → A, ≥0.6 → B,
  ≥0.4 → C, else D.
- −1 grade step each for: any asset damage; detection latency missing or
  > 30 s (floor D).

## Scenario format

```json
{
  "name": "Basic Intrusion",
  "description": "...",
  "duration_s": 300, "dt": 1.0,
  "defenders": {"count": 3, "formation": "V", "spacing": 15.0,
                "base": {"x": 0, "y": 0}, "cruise_alt": 25.0},
  "protected_assets": [
    {"id": "hq", "x": 250, "y": 0, "radius": 20.0, "value": 100}
  ],
  "waves": [
    {"at_s": 20, "profile": "RECON", "count": 1,
     "spawn": {"x": -400, "y": 300, "alt": 40}, "target_asset": "hq",
     "speed": 12.0}
  ]
}
```

Adversary profiles: `RECON` (sweep, loiter, egress), `ATTACK` (direct run),
`SWARM` (multi-axis group), `KAMIKAZE` (fast, low). The instructor can also
inject any profile — or any named threat from `trainer/threats.py`
(e.g. `inject "FPV Kamikaze" 2`) — mid-scenario.

## Difficulty

`easy` / `normal` / `hard` scales adversary speed (0.8× / 1.0× / 1.25×) and
sensor base detection probability (0.98 / 0.95 / 0.90).

## Verification status

- 262 unit tests pass (`tests/test_trainer_*.py` + the original 53 core
  tests), all pure-simulation and headless.
- End-to-end runs verified: `basic_intrusion` (3 threats vs 3 interceptors —
  outcomes vary by seed, up to 100% interception / grade S) and
  `swarm_attack` (14 threats vs 4 interceptors — a deliberately hard
  scenario).
- SITL-backed flight (real ArduPilot) is **not** verified on this machine;
  the trainer uses the kinematic `DroneAgent` model. Bridging it to
  `src/sitl_integration/` is future work.
- The pygame visual demo (`--visual`) is code-complete but was only
  smoke-tested against a stub (no display/pygame in this environment);
  the headless path is fully verified.

## Auto-showcase mode (for demos and recordings)

`python src/trainer/demo.py --showcase` runs a self-playing guided tour:
numbered on-screen banners announce each feature as it happens (scenario
engine, adversary AI, AI detection, auto tasking, interception, zones,
threat library via scripted SWARM/KAMIKAZE injections, scoring), with a
live instrument panel and the graded debrief held on screen at the end.

Pacing is recording-friendly: 4 sim steps/second (~85 s for the default
300-step run); banner lifetimes are wall-clock so they stay readable.
Override with `--speed N` (steps/second).
