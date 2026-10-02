#!/usr/bin/env python3
"""
trainer/demo.py — Runnable counter-drone trainer demo
======================================================
Headless by default; optional pygame 2-D top-down visualisation.

Usage:
    python3 src/trainer/demo.py [--scenario scenarios/basic_intrusion.json]
                                [--steps 600] [--seed 0] [--difficulty normal]
                                [--no-auto] [--visual] [--showcase]

    python3 -m trainer.demo [same flags]

Modes:
    headless   Print tick lines + final after-action report (default).
    --visual   Interactive pygame view (SPACE pause, A auto-assign,
               I inject ATTACK wave, Q quit).
    --showcase   Auto mode: self-running guided tour of every feature.
               Plays the scenario at a recording-friendly pace (4 sim
               steps/second, ~85 s for the default 300-step run), announces
               each feature with numbered on-screen banners (scenario
               engine, adversary AI, AI detection, auto tasking,
               interception, zones, threat library, scoring), injects
               scripted threat profiles, enables demo zones, and holds the
               graded debrief on screen at the end. Needs no input; ideal
               for booths and recordings. Use --speed N to change pacing.

The orchestrator (src/trainer/orchestrator.py) is imported lazily so this
module stays importable and unit-testable without it; tests inject a fake
via orchestrator_factory.
"""

import argparse
import math
import os
import sys
import time
from collections import deque

# ── path setup: allow `python3 src/trainer/demo.py` from anywhere ──
# NOTE: this file lives at <repo>/src/trainer/demo.py, so the src/ tree root
# is one level up and the true repo root is two levels up.
_SRC_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _SRC_ROOT not in sys.path:
    sys.path.insert(0, _SRC_ROOT)
_REPO_ROOT = os.path.dirname(_SRC_ROOT)
_TRAINER_DIR = os.path.dirname(os.path.abspath(__file__))
_DETECTOR_WEIGHTS = os.path.join(_TRAINER_DIR, "detector_weights.json")

DEFAULT_SCENARIO = os.path.join("scenarios", "basic_intrusion.json")


# ══════════════════════════════════════════════════════════
#  Orchestrator construction (duck-typed, lazy import)
# ══════════════════════════════════════════════════════════

def _build_orchestrator(scenario, seed, difficulty, orchestrator_factory=None,
                        zones=None):
    """Build the orchestrator via factory, else lazy-import the real one."""
    if orchestrator_factory is not None:
        # Test factories take exactly (scenario, seed, difficulty).
        return orchestrator_factory(scenario, seed, difficulty)
    from trainer.orchestrator import TrainerOrchestrator  # lazy: may not exist in tests
    return TrainerOrchestrator(
        scenario=scenario,
        seed=seed,
        difficulty=difficulty,
        zones=zones,
        detector_weights=_DETECTOR_WEIGHTS,
    )


def _resolve_scenario(scenario):
    """Resolve a scenario path relative to cwd, else src root, else repo root."""
    for base in (os.getcwd(), _SRC_ROOT, _REPO_ROOT):
        candidate = os.path.join(base, scenario)
        if os.path.exists(candidate):
            return candidate
    return scenario  # let the orchestrator raise a clear error


# ══════════════════════════════════════════════════════════
#  Headless run
# ══════════════════════════════════════════════════════════

def run_headless(scenario, steps=600, seed=0, difficulty="normal",
                 tick_every=20, auto=True, orchestrator_factory=None):
    """
    Run a scenario headlessly, printing a tick line every `tick_every` steps.

    Returns the final scorer report dict.
    """
    scenario = _resolve_scenario(scenario)
    orch = _build_orchestrator(scenario, seed, difficulty, orchestrator_factory)
    orch.reset()
    for i in range(1, steps + 1):
        orch.step()
        if auto and i % 10 == 0:
            orch.auto_assign()
        if tick_every and i % tick_every == 0:
            print(format_tick(orch.status()), flush=True)
    return orch.report


# ══════════════════════════════════════════════════════════
#  Formatting helpers
# ══════════════════════════════════════════════════════════

def _fmt_seconds(value):
    return "N/A" if value is None else f"{value:.1f} s"


def format_tick(status):
    """One-line tick summary; defensive against missing keys."""
    status = status or {}
    t = status.get("t", 0.0)

    defenders = status.get("defenders") or []
    airborne = sum(1 for d in defenders if d.get("state") == "AIRBORNE")

    adv_list = status.get("adversaries") or []
    active = status.get("adversaries_active", len(adv_list))
    neutralized = status.get(
        "neutralized", sum(1 for a in adv_list if a.get("neutralized")))

    tracks = status.get("tracks") or []
    by_cls = {}
    for tr in tracks:
        cls = tr.get("classification", "?")
        by_cls[cls] = by_cls.get(cls, 0) + 1
    track_str = " ".join(f"{k}:{v}" for k, v in sorted(by_cls.items())) or "none"

    return (f"t={t:6.0f}s | defenders {airborne}/{len(defenders)} airborne | "
            f"adversaries {active} active ({neutralized} neutralized) | "
            f"tracks [{track_str}]")


def format_report(report):
    """Readable multi-line after-action summary; defensive against missing keys."""
    report = report or {}
    name = report.get("scenario_name", "?")
    grade = report.get("grade", "?")
    spawned = report.get("adversaries_spawned", 0)
    neut = report.get("adversaries_neutralized", 0)
    rate = report.get("interception_rate")
    rate_str = "N/A" if rate is None else f"{rate * 100:.1f}%"
    latency = _fmt_seconds(report.get("initial_detection_latency_s"))
    ttk = _fmt_seconds(report.get("mean_time_to_neutralize_s"))
    false_alarms = report.get("false_alarms", 0)
    assets_hit = report.get("assets_hit") or []
    damage = report.get("asset_damage", 0)

    lines = [
        f"AFTER-ACTION REPORT — {name}",
        f"  Grade: {grade}",
        f"  Adversaries: {spawned} spawned, {neut} neutralized "
        f"(interception {rate_str})",
        f"  Initial detection latency: {latency}",
        f"  Mean time to neutralize: {ttk}",
        f"  False alarms: {false_alarms}",
        f"  Assets hit: {', '.join(map(str, assets_hit)) or 'none'} "
        f"(damage {damage})",
    ]
    return "\n".join(lines)


# ══════════════════════════════════════════════════════════
#  Visual design system
# ──────────────────────────────────────────────────────────
#  Dark instrument-panel (tactical C2) language:
#  deep navy base, hairline structure, mono numerals, one locked
#  accent (cyan) for UI chrome; semantic colors reserved for data
#  (red = hostile, amber = unknown/asset, green = friendly).
# ══════════════════════════════════════════════════════════

PAL = {
    "bg":      (7, 11, 17),
    "panel":   (11, 16, 24),
    "grid":    (22, 36, 50),
    "hairline": (32, 48, 64),
    "text":    (224, 232, 240),
    "dim":     (130, 142, 154),
    "faint":   (78, 90, 102),
    "accent":  (56, 189, 248),
    "hostile": (255, 77, 79),
    "unknown": (251, 191, 36),
    "friendly": (52, 211, 153),
    "dead":    (107, 114, 128),
    "asset":   (251, 191, 36),
    "hit":     (255, 77, 79),
    "nofly":   (255, 77, 79),
    "jam":     (167, 139, 250),
}

CLS_COLOR = {
    "HOSTILE": PAL["hostile"],
    "UNKNOWN": PAL["unknown"],
    "FRIENDLY": PAL["friendly"],
}

# Demo zones enabled automatically in showcase mode.
SHOWCASE_ZONES = [
    {"id": "no_fly_hq", "x": 250.0, "y": 0.0, "radius": 80.0,
     "kind": "no_fly"},
    {"id": "jam_corridor", "x": -250.0, "y": -150.0, "radius": 160.0,
     "kind": "comms_degraded", "severity": 0.7},
]


# ══════════════════════════════════════════════════════════
#  Auto-showcase director
# ══════════════════════════════════════════════════════════

class ShowcaseDirector:
    """Scripted auto-demo driver: a numbered guided tour of every feature.

    Fires timed beats (threat-profile injections from the threat library)
    and converts bus events into numbered FEATURE announcements, banner
    alerts, an event ticker, and map pulse rings. Pure logic — unit-testable
    without pygame.
    """

    # (fraction of total steps, banner text, inject (profile, count) | None)
    BEATS = [
        (0.02, "AUTO SHOWCASE — guided tour of every feature", None),
        (0.34, "FEATURE 7/8 — THREAT LIBRARY: live SWARM injection",
         ("SWARM", 3)),
        (0.67, "FEATURE 7/8 — THREAT LIBRARY: live KAMIKAZE injection",
         ("KAMIKAZE", 2)),
    ]

    # Tour program: the small on-screen guide. States: done / current / todo.
    TOUR_ORDER = [
        ("scenario", "SCENARIO"),
        ("adversary", "ADVERSARY AI"),
        ("detection", "AI DETECTION"),
        ("tasking", "AUTO TASKING"),
        ("interception", "INTERCEPT"),
        ("zones", "ZONES"),
        ("library", "THREAT LIB"),
        ("scoring", "SCORING"),
    ]

    def __init__(self, orch, steps):
        self.orch = orch
        self.total_steps = steps
        self.beats = [(int(f * steps), text, inj)
                      for f, text, inj in self.BEATS]
        self.next_beat = 0
        self.banners = []   # (expire_sim_t, text, color)
        self.ticker = []    # (sim_t, text, color), newest last, capped
        self.pulses = []    # (x, y, t0) expanding rings on the map
        self._tour_done = set()
        self._last_hostile_banner = -1e9
        bus = getattr(orch, "bus", None)
        if bus is not None:
            from trainer.common import EventType
            bus.subscribe(EventType.SCENARIO_START, self._on_scenario_start)
            bus.subscribe(EventType.ADVERSARY_SPAWNED, self._on_spawned)
            bus.subscribe(EventType.TRACK_CLASSIFIED, self._on_classified)
            bus.subscribe(EventType.NEUTRALIZED, self._on_neutralized)
            bus.subscribe(EventType.ASSET_HIT, self._on_asset_hit)
            bus.subscribe(EventType.ZONE_VIOLATION, self._on_zone)
            bus.subscribe(EventType.COMMS_DEGRADED, self._on_zone)
            bus.subscribe(EventType.INTERCEPT_ASSIGNED, self._on_assigned)

    # ── helpers ───────────────────────────────────────────
    # Banner/pulse lifetimes are WALL-CLOCK so they stay readable at any
    # sim speed (critical for recording: sim-time expiry would flash by).
    def _announce(self, text, color, ttl=4.0):
        self.banners.append((time.time() + ttl, text, color))

    def _log(self, sim_t, text, color):
        self.ticker.append((sim_t, text, color))
        del self.ticker[:-9]

    def _tour(self, key, num, title, sim_t):
        """Numbered guided-tour announcement, fired once per feature."""
        if key in self._tour_done:
            return
        self._tour_done.add(key)
        self._announce(f"FEATURE {num}/8 — {title}", PAL["accent"], ttl=7.0)
        self._log(sim_t, f"T+{sim_t:05.0f}s FEATURE {num}/8: {title}",
                  PAL["accent"])

    def _pulse_at_track(self, track_id):
        for tr in getattr(self.orch, "tracks", []) or []:
            if getattr(tr, "track_id", None) == track_id:
                self.pulses.append((tr.x, tr.y, time.time()))
                break

    # ── bus event handlers (defensive: details may be sparse) ──
    def _on_scenario_start(self, e):
        self._tour("scenario", 1, "SCENARIO ENGINE — scripted threat waves",
                   e.t)

    def _on_spawned(self, e):
        d = e.details or {}
        self._tour("adversary", 2,
                   f"ADVERSARY AI — {d.get('profile', 'hostile')} airborne",
                   e.t)

    def _on_classified(self, e):
        d = e.details or {}
        if d.get("classification") == "HOSTILE":
            self._tour("detection", 3,
                       "AI DETECTION — radar + tracker + classifier", e.t)
            self._log(e.t, f"T+{e.t:05.0f}s HOSTILE track {d.get('track_id')}",
                      PAL["hostile"])
            if e.t - self._last_hostile_banner > 8.0:
                self._last_hostile_banner = e.t
                self._announce(
                    f"HOSTILE TRACK {d.get('track_id')} CONFIRMED",
                    PAL["hostile"])
                self._pulse_at_track(d.get("track_id"))

    def _on_neutralized(self, e):
        d = e.details or {}
        self._tour("interception", 5,
                   "INTERCEPTION — predictive pursuit, threat neutralized",
                   e.t)
        self._announce(
            f"THREAT NEUTRALIZED — drone {d.get('drone_id')}", PAL["friendly"],
            ttl=6.0)
        self._log(e.t,
                  f"T+{e.t:05.0f}s kill: interceptor {d.get('interceptor_id')}"
                  f" -> drone {d.get('drone_id')}", PAL["friendly"])
        self._pulse_at_track(d.get("track_id"))

    def _on_asset_hit(self, e):
        d = e.details or {}
        self._announce(f"ASSET HIT — {d.get('asset_id')}", PAL["hit"],
                       ttl=6.0)
        self._log(e.t, f"T+{e.t:05.0f}s ASSET HIT {d.get('asset_id')}",
                  PAL["hit"])

    def _on_zone(self, e):
        d = e.details or {}
        self._tour("zones", 6, "ZONES — no-fly and jammed regions live", e.t)
        self._log(e.t,
                  f"T+{e.t:05.0f}s zone event: drone {d.get('drone_id')}"
                  f" in {d.get('zone_id')}", PAL["unknown"])

    def _on_assigned(self, e):
        d = e.details or {}
        self._tour("tasking", 4, "AUTO TASKING — interceptor on the hunt",
                   e.t)
        self._log(e.t,
                  f"T+{e.t:05.0f}s interceptor {d.get('interceptor_id')}"
                  f" -> track {d.get('track_id')}", PAL["accent"])

    def tour_progress(self):
        """Ordered (key, label, state); state in done/current/todo."""
        states = []
        current_seen = False
        for key, label in self.TOUR_ORDER:
            if key in self._tour_done:
                states.append((key, label, "done"))
            elif not current_seen:
                states.append((key, label, "current"))
                current_seen = True
            else:
                states.append((key, label, "todo"))
        return states

    # ── script ────────────────────────────────────────────
    def update(self, step_i, sim_t):
        """Fire due beats; expire old banners."""
        while (self.next_beat < len(self.beats)
               and step_i >= self.beats[self.next_beat][0]):
            _, text, inj = self.beats[self.next_beat]
            self.next_beat += 1
            self._announce(text, PAL["accent"], ttl=6.0)
            self._log(sim_t, f"T+{sim_t:05.0f}s {text}", PAL["accent"])
            if inj:
                self._tour_done.add("library")
                profile, count = inj
                try:
                    ids = self.orch.inject_wave(profile, count)
                    self._log(sim_t, f"  {count}x {profile} airborne: {ids}",
                              PAL["dim"])
                except Exception as exc:  # never break the show
                    self._log(sim_t, f"  injection failed: {exc}", PAL["hit"])
        if step_i >= self.total_steps:
            self._tour_done.add("scoring")
        now = time.time()
        self.banners = [b for b in self.banners if b[0] > now]
        self.pulses = [p for p in self.pulses if now - p[2] < 1.8]


# ══════════════════════════════════════════════════════════
#  Visual run (pygame, fully optional)
# ══════════════════════════════════════════════════════════

def _view_transform(status, width, height, margin=120.0, rect=None):
    """World (metres, East=+x, North=+y) -> screen transform.

    Fits all entities into the given pixel rect (default: whole surface).
    """
    xs, ys = [0.0], [0.0]
    for key in ("defenders", "adversaries", "tracks"):
        for e in status.get(key) or []:
            xs.append(e.get("x", 0.0))
            ys.append(e.get("y", 0.0))
    for a in status.get("assets") or []:
        r = a.get("radius", 0.0) or 0.0
        ax, ay = a.get("x", 0.0), a.get("y", 0.0)
        xs += [ax - r, ax + r]
        ys += [ay - r, ay + r]
    x0, x1 = min(xs) - margin, max(xs) + margin
    y0, y1 = min(ys) - margin, max(ys) + margin
    w = max(x1 - x0, 1.0)
    h = max(y1 - y0, 1.0)
    if rect is None:
        rx, ry, rw, rh = 0.0, 0.0, float(width), float(height)
    else:
        rx, ry, rw, rh = rect
    scale = min(rw, rh) * 0.92 / max(w, h)
    cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0
    ox = rx + rw / 2.0 - cx * scale
    oy = ry + rh / 2.0 + cy * scale

    def to_screen(x, y):
        return (ox + x * scale, oy - y * scale)

    return to_screen, scale


def _draw_triangle(surface, pygame, to_screen, x, y, heading, size, color):
    """Draw a filled triangle pointing along heading (radians, math convention).

    Uses anti-aliased gfxdraw when available; falls back to plain polygon.
    """
    nose = (x + size * math.cos(heading), y + size * math.sin(heading))
    left = (x + size * 0.7 * math.cos(heading + 2.5),
            y + size * 0.7 * math.sin(heading + 2.5))
    right = (x + size * 0.7 * math.cos(heading - 2.5),
             y + size * 0.7 * math.sin(heading - 2.5))
    ipts = [(int(p[0]), int(p[1])) for p in
            (to_screen(*nose), to_screen(*left), to_screen(*right))]
    gfx = getattr(pygame, "gfxdraw", None)
    if gfx is not None:
        gfx.filled_polygon(surface, ipts, color)
        gfx.aapolygon(surface, ipts, color)
    else:
        pygame.draw.polygon(surface, color, ipts)


def _aa_line(surface, pygame, color, p1, p2, width=1):
    """Anti-aliased line with fallback."""
    gfx = getattr(pygame, "gfxdraw", None)
    x1, y1, x2, y2 = int(p1[0]), int(p1[1]), int(p2[0]), int(p2[1])
    if gfx is not None and width <= 1:
        gfx.aaline(surface, x1, y1, x2, y2, color)
    else:
        pygame.draw.line(surface, color, (x1, y1), (x2, y2), width)


def _aa_dot(surface, pygame, color, center, radius):
    """Anti-aliased filled dot with fallback."""
    gfx = getattr(pygame, "gfxdraw", None)
    cx, cy = int(center[0]), int(center[1])
    if gfx is not None:
        gfx.filled_circle(surface, cx, cy, radius, color)
        gfx.aacircle(surface, cx, cy, radius, color)
    else:
        pygame.draw.circle(surface, color, (cx, cy), radius)


def _make_fonts(pygame):
    """Mono-first font stack for the instrument read-out."""
    # Windows laptops: Consolas first (crisp ClearType mono); elsewhere
    # DejaVu Sans Mono. A bad fallback font is the classic "ugly" cause.
    stack = ("consolas,dejavusansmono,menlo,monospace"
             if sys.platform == "win32"
             else "dejavusansmono,consolas,menlo,monospace")
    try:
        return {
            "title": pygame.font.SysFont(stack, 20, bold=True),
            "big": pygame.font.SysFont(stack, 17, bold=True),
            "font": pygame.font.SysFont(stack, 13),
            "small": pygame.font.SysFont(stack, 11),
            "huge": pygame.font.SysFont(stack, 34, bold=True),
        }
    except Exception:  # very old pygame builds
        return {
            "title": pygame.font.Font(None, 22),
            "big": pygame.font.Font(None, 20),
            "font": pygame.font.Font(None, 15),
            "small": pygame.font.Font(None, 13),
            "huge": pygame.font.Font(None, 40),
        }


def _blit(fonts, surface, key, text, color, pos):
    surface.blit(fonts[key].render(text, True, color), pos)


def _dashed_circle(surface, pygame, color, center, radius, segments=28,
                   width=1):
    cx, cy = int(center[0]), int(center[1])
    r = int(radius)
    if r < 2:
        return
    for i in range(segments):
        if i % 2:
            continue
        a0 = 2 * math.pi * i / segments
        a1 = 2 * math.pi * (i + 1) / segments
        pygame.draw.arc(surface, color, (cx - r, cy - r, 2 * r, 2 * r),
                        a0, a1, width)


def _draw_map(screen, pygame, fonts, status, to_screen, scale, map_rect,
              trails, pulses, sim_t, zones, assignments):
    """Tactical canvas: grid, zones, assets, tracks, aircraft, trails."""
    mx, my, mw, mh = (int(v) for v in map_rect)
    screen.set_clip(pygame.Rect(mx, my, mw, mh))
    screen.fill(PAL["bg"], pygame.Rect(mx, my, mw, mh))

    # grid every 100 m
    for i in range(-20, 21):
        sx, _ = to_screen(i * 100, 0)
        _, sy = to_screen(0, i * 100)
        pygame.draw.line(screen, PAL["grid"], (sx, my), (sx, my + mh))
        pygame.draw.line(screen, PAL["grid"], (mx, sy), (mx + mw, sy))

    # sensor detection-range ring (800 m)
    ox, oy = to_screen(0, 0)
    _dashed_circle(screen, pygame, PAL["faint"], (ox, oy), 800 * scale)
    _blit(fonts, screen, "small", "SENSOR 800m", PAL["faint"], (ox + 6, oy + 4))

    # zones
    for z in zones or []:
        cx, cy = to_screen(z.get("x", 0.0), z.get("y", 0.0))
        r = (z.get("radius", 0.0) or 0.0) * scale
        kind = z.get("kind", "")
        col = PAL["nofly"] if kind == "no_fly" else PAL["jam"]
        surf = pygame.Surface((int(r * 2) + 4, int(r * 2) + 4),
                              pygame.SRCALPHA)
        pygame.draw.circle(surf, col + (28,), (int(r) + 2, int(r) + 2),
                           int(r))
        screen.blit(surf, (cx - r - 2, cy - r - 2))
        _dashed_circle(screen, pygame, col, (cx, cy), r)
        tag = {"no_fly": "NO-FLY", "restricted": "RESTRICTED",
               "comms_degraded": "JAMMED",
               "gps_denied": "GPS-DENIED"}.get(kind, kind.upper())
        _blit(fonts, screen, "small", f"{tag} {z.get('id', '')}", col,
              (cx + 6, cy - r - 14))

    # assets
    for a in status.get("assets") or []:
        cx, cy = to_screen(a.get("x", 0.0), a.get("y", 0.0))
        r = max((a.get("radius", 0.0) or 0.0) * scale, 4)
        hit = a.get("hit")
        col = PAL["hit"] if hit else PAL["asset"]
        _dashed_circle(screen, pygame, col, (cx, cy), r, width=2)
        if hit and int(sim_t * 2) % 2 == 0:  # hit flash
            pygame.draw.circle(screen, col, (int(cx), int(cy)), int(r), 1)
        _blit(fonts, screen, "small", str(a.get("id", "")).upper(), col,
              (cx + 8, cy - 20))

    # assignment links: defender -> its tasked track
    track_pos = {t.get("id"): (t.get("x", 0.0), t.get("y", 0.0))
                 for t in status.get("tracks") or []}
    for d in status.get("defenders") or []:
        tid = (assignments or {}).get(d.get("id"))
        if tid in track_pos:
            x1, y1 = to_screen(d.get("x", 0.0), d.get("y", 0.0))
            x2, y2 = to_screen(*track_pos[tid])
            _aa_line(screen, pygame, PAL["faint"], (x1, y1), (x2, y2))

    # tracks: dots colored by classification
    for tr in status.get("tracks") or []:
        sx, sy = to_screen(tr.get("x", 0.0), tr.get("y", 0.0))
        col = CLS_COLOR.get(tr.get("classification"), PAL["dim"])
        _aa_dot(screen, pygame, col, (sx, sy), 3)
        _blit(fonts, screen, "small", f"T{tr.get('id', '?')}", col,
              (int(sx) + 6, int(sy) - 18))

    # trails (fading motion history)
    for pts in trails.values():
        if len(pts) < 2:
            continue
        scr = [to_screen(x, y) for x, y, _rgb in pts]
        n = len(scr)
        for i in range(1, n):
            rgb = pts[i][2]
            _aa_line(screen, pygame, rgb, scr[i - 1], scr[i])

    # defenders
    for d in status.get("defenders") or []:
        x, y = d.get("x", 0.0), d.get("y", 0.0)
        _draw_triangle(screen, pygame, to_screen, x, y, d.get("_h", 0.0),
                       11.0, PAL["friendly"])
        _blit(fonts, screen, "small", f"D{d.get('id', '?')}", PAL["friendly"],
              (to_screen(x, y)[0] + 8, to_screen(x, y)[1] + 4))

    # adversaries
    for a in status.get("adversaries") or []:
        x, y = a.get("x", 0.0), a.get("y", 0.0)
        sx, sy = to_screen(x, y)
        if a.get("neutralized"):
            col = PAL["dead"]
            _aa_line(screen, pygame, col, (sx - 7, sy - 7), (sx + 7, sy + 7),
                     width=2)
            _aa_line(screen, pygame, col, (sx - 7, sy + 7), (sx + 7, sy - 7),
                     width=2)
        else:
            col = PAL["hostile"] if not a.get("spent") else PAL["dead"]
            _draw_triangle(screen, pygame, to_screen, x, y,
                           a.get("_h", 0.0), 11.0, col)
        _blit(fonts, screen, "small", f"A{a.get('id', '?')}", col,
              (sx + 8, sy + 4))

    # pulse rings (recent events, wall-clock timing)
    _now = time.time()
    for px, py, t0 in pulses:
        age = _now - t0
        if 0 <= age < 1.8:
            sx, sy = to_screen(px, py)
            r = (10 + 60 * age) * max(scale, 0.2)
            alpha = int(200 * (1 - age / 1.8))
            surf = pygame.Surface((int(r * 2) + 4, int(r * 2) + 4),
                                  pygame.SRCALPHA)
            pygame.draw.circle(surf, PAL["hostile"] + (alpha,),
                               (int(r) + 2, int(r) + 2), int(r), 2)
            screen.blit(surf, (sx - r - 2, sy - r - 2))

    # scale bar
    bar_m, bx = 200, mx + 16
    by = my + mh - 24
    blen = bar_m * scale
    pygame.draw.line(screen, PAL["dim"], (bx, by), (bx + blen, by), 2)
    pygame.draw.line(screen, PAL["dim"], (bx, by - 5), (bx, by + 5), 2)
    pygame.draw.line(screen, PAL["dim"], (bx + blen, by - 5),
                     (bx + blen, by + 5), 2)
    _blit(fonts, screen, "small", f"{bar_m} m", PAL["dim"], (bx, by - 20))

    # legend
    lx, ly = mx + 16, my + 14
    for label, col in (("DEFENDER", PAL["friendly"]),
                       ("HOSTILE", PAL["hostile"]),
                       ("UNKNOWN", PAL["unknown"]),
                       ("ASSET", PAL["asset"])):
        pygame.draw.rect(screen, col, (lx, ly, 10, 10))
        _blit(fonts, screen, "small", label, PAL["dim"], (lx + 15, ly - 3))
        lx += 105

    screen.set_clip(None)


def _panel_row(fonts, screen, key, y, label, value, color, px, pw):
    _blit(fonts, screen, "small", label, PAL["dim"], (px + 14, y))
    _blit(fonts, screen, key, value, color, (px + pw - 14 -
          fonts[key].size(value)[0], y))


def _draw_panel(screen, pygame, fonts, orch, status, report, ticker,
                panel_rect, mode_label):
    """Instrument side panel: mission, defense, threats, tracks, score, log."""
    px, py, pw, ph = (int(v) for v in panel_rect)
    screen.fill(PAL["panel"], pygame.Rect(px, py, pw, ph))
    pygame.draw.line(screen, PAL["hairline"], (px, py), (px, py + ph), 1)
    y = py + 16

    _blit(fonts, screen, "title", "COUNTER-DRONE", PAL["text"], (px + 14, y))
    y += 26
    _blit(fonts, screen, "title", "TRAINER", PAL["accent"], (px + 14, y))
    y += 30
    _blit(fonts, screen, "small",
          str((report or {}).get("scenario_name", "—")).upper()[:32],
          PAL["dim"], (px + 14, y))
    y += 22
    pygame.draw.line(screen, PAL["hairline"], (px + 14, y), (px + pw - 14, y))
    y += 12

    # mission clock
    _blit(fonts, screen, "huge", f"T+{status.get('t', 0.0):05.0f}s",
          PAL["text"], (px + 14, y))
    y += 44
    _panel_row(fonts, screen, "small", y, "MODE", mode_label, PAL["accent"],
               px, pw)
    y += 18
    _panel_row(fonts, screen, "small", y, "DIFFICULTY",
               str(getattr(orch, "difficulty", "—")).upper(), PAL["text"],
               px, pw)
    y += 26
    pygame.draw.line(screen, PAL["hairline"], (px + 14, y), (px + pw - 14, y))
    y += 12

    # defense
    _blit(fonts, screen, "big", "DEFENSE", PAL["text"], (px + 14, y))
    y += 22
    defenders = status.get("defenders") or []
    assignments = getattr(getattr(orch, "controllers", None), "assignments",
                          {}) or {}
    for d in defenders[:6]:
        state = "AIR" if d.get("state") == "AIRBORNE" else "GND"
        task = assignments.get(d.get("id"))
        task_s = f"->T{task}" if task is not None else "--"
        _blit(fonts, screen, "small",
              f"D{d.get('id', '?')} {state} {task_s}", PAL["friendly"],
              (px + 14, y))
        y += 16
    y += 8
    pygame.draw.line(screen, PAL["hairline"], (px + 14, y), (px + pw - 14, y))
    y += 12

    # threats
    _blit(fonts, screen, "big", "THREATS", PAL["text"], (px + 14, y))
    y += 22
    active = status.get("adversaries_active", 0)
    neut = status.get("neutralized", 0)
    _panel_row(fonts, screen, "small", y, "ACTIVE", str(active),
               PAL["hostile"], px, pw)
    y += 18
    _panel_row(fonts, screen, "small", y, "NEUTRALIZED", str(neut),
               PAL["friendly"], px, pw)
    y += 26
    pygame.draw.line(screen, PAL["hairline"], (px + 14, y), (px + pw - 14, y))
    y += 12

    # tracks by classification
    _blit(fonts, screen, "big", "TRACKS", PAL["text"], (px + 14, y))
    y += 22
    counts = {}
    for tr in status.get("tracks") or []:
        c = tr.get("classification", "?")
        counts[c] = counts.get(c, 0) + 1
    for cls in ("HOSTILE", "UNKNOWN", "FRIENDLY"):
        _panel_row(fonts, screen, "small", y, cls, str(counts.get(cls, 0)),
                   CLS_COLOR[cls], px, pw)
        y += 18
    y += 8
    pygame.draw.line(screen, PAL["hairline"], (px + 14, y), (px + pw - 14, y))
    y += 12

    # score
    _blit(fonts, screen, "big", "SCORE", PAL["text"], (px + 14, y))
    y += 30
    grade = (report or {}).get("grade", "-")
    _blit(fonts, screen, "huge", f"GRADE {grade}", PAL["accent"],
          (px + 14, y))
    y += 40
    rate = (report or {}).get("interception_rate")
    rate_s = "—" if rate is None else f"{rate * 100:.0f}%"
    _panel_row(fonts, screen, "small", y, "INTERCEPT", rate_s, PAL["text"],
               px, pw)
    y += 18
    lat = (report or {}).get("initial_detection_latency_s")
    _panel_row(fonts, screen, "small", y, "DETECT LAT",
               "—" if lat is None else f"{lat:.0f}s", PAL["text"], px, pw)
    y += 18
    _panel_row(fonts, screen, "small", y, "FALSE ALARMS",
               str((report or {}).get("false_alarms", 0)), PAL["text"], px, pw)
    y += 26
    pygame.draw.line(screen, PAL["hairline"], (px + 14, y), (px + pw - 14, y))
    y += 12

    # event log
    _blit(fonts, screen, "big", "EVENT LOG", PAL["text"], (px + 14, y))
    y += 20
    for _, text, color in (ticker or [])[-8:]:
        if y + 14 > py + ph - 10:
            break
        _blit(fonts, screen, "small", text[:44], color, (px + 14, y))
        y += 15


def _draw_tour(screen, pygame, fonts, director, map_rect):
    """Small tour program: current feature highlighted, upcoming dimmed.

    Top-right of the map: done = faint check, current = accent, todo = dim.
    """
    mx, my, mw, _ = (int(v) for v in map_rect)
    rows = director.tour_progress()
    bw, bh = 176, 26 + 17 * len(rows)
    bx, by = mx + mw - bw - 14, my + 44
    back = pygame.Surface((bw, bh), pygame.SRCALPHA)
    back.fill((7, 11, 17, 190))
    screen.blit(back, (bx, by))
    pygame.draw.rect(screen, PAL["hairline"], (bx, by, bw, bh), 1)
    _blit(fonts, screen, "small", "TOUR", PAL["dim"], (bx + 10, by + 7))
    y = by + 26
    for _key, label, state in rows:
        if state == "done":
            mark, col = "x", PAL["faint"]
        elif state == "current":
            mark, col = ">", PAL["accent"]
        else:
            mark, col = "-", PAL["dim"]
        _blit(fonts, screen, "small", f"{mark} {label}", col, (bx + 10, y))
        y += 17


def _draw_banners(screen, pygame, fonts, banners, now, map_rect):
    """Center-top announcements with fade-out (wall-clock timing)."""
    mx, my, mw, _ = (int(v) for v in map_rect)
    y = my + 44
    for expire, text, color in banners[-2:]:  # show at most two
        remain = expire - now
        alpha = 255 if remain > 1.0 else int(255 * max(remain, 0.0))
        surf = fonts["big"].render(text, True, color)
        surf.set_alpha(alpha)
        w, h = surf.get_size()
        back = pygame.Surface((w + 36, h + 18), pygame.SRCALPHA)
        back.fill((7, 11, 17, int(200 * alpha / 255)))
        pygame.draw.rect(back, color + (alpha,), (0, 0, w + 36, h + 18), 1,
                         border_radius=6)
        back.blit(surf, (18, 9))
        screen.blit(back, (mx + mw / 2 - (w + 36) / 2, y))
        y += h + 28


def _draw_report_overlay(screen, pygame, fonts, report, width, height):
    """End-of-showcase after-action debrief, held on screen."""
    overlay = pygame.Surface((width, height), pygame.SRCALPHA)
    overlay.fill((4, 7, 12, 235))
    screen.blit(overlay, (0, 0))
    cx = width / 2
    _blit(fonts, screen, "title", "AFTER-ACTION REPORT", PAL["text"],
          (cx - 150, 120))
    _blit(fonts, screen, "small", "FEATURE 8/8 — SCORING: graded debrief",
          PAL["accent"], (cx - 150, 152))
    grade = (report or {}).get("grade", "-")
    _blit(fonts, screen, "huge", f"GRADE {grade}", PAL["accent"],
          (cx - 150, 200))
    lines = format_report(report).splitlines()[2:]  # skip title + grade lines
    y = 280
    for line in lines:
        _blit(fonts, screen, "big", line.strip(), PAL["text"], (cx - 320, y))
        y += 34
    _blit(fonts, screen, "small", "Q quit", PAL["faint"], (cx - 320, y + 30))


def run_visual(scenario, steps=600, seed=0, difficulty="normal", auto=True,
               orchestrator_factory=None, max_seconds=None, showcase=False,
               zones=None, steps_per_second=None):
    """
    Pygame 2-D top-down visualisation.

    Raises ImportError if pygame is not installed (caller falls back to
    headless). Controls: SPACE pause/resume, A auto-assign, I inject an
    ATTACK wave, Q/Esc quit. max_seconds is a test hook (None = run fully).

    showcase=True enables the auto-showcase director: a numbered guided
    tour of every feature with scripted threat injections, demo zones,
    announcements and the instrument panel; needs no input.
    steps_per_second defaults to 4 in showcase mode (recording-friendly
    pacing, ~85 s for the 300-step scenario) and 30 otherwise.
    Returns the final scorer report dict.
    """
    import pygame  # noqa: F401  (guarded: ImportError -> headless fallback)

    if sys.platform == "win32":
        # Stop Windows display scaling from upscaling (blurring) the window
        # on high-DPI laptop screens. Must run before the window is created.
        try:
            import ctypes
            ctypes.windll.shcore.SetProcessDpiAwareness(2)  # per-monitor V2
        except Exception:
            try:
                ctypes.windll.user32.SetProcessDPIAware()
            except Exception:
                pass

    scenario = _resolve_scenario(scenario)
    if showcase and zones is None:
        zones = [dict(z) for z in SHOWCASE_ZONES]
    orch = _build_orchestrator(scenario, seed, difficulty,
                               orchestrator_factory, zones=zones)
    orch.reset()

    director = ShowcaseDirector(orch, steps) if showcase else None
    if steps_per_second is None:
        steps_per_second = 4 if showcase else 30

    pygame.init()
    width, height = 1280, 800
    panel_w = 330
    map_rect = (0, 0, width - panel_w, height)
    panel_rect = (width - panel_w, 0, panel_w, height)
    screen = pygame.display.set_mode((width, height))
    pygame.display.set_caption("Counter-Drone Threat Simulation Trainer"
                               + (" — AUTO SHOWCASE" if showcase else ""))
    fonts = _make_fonts(pygame)

    to_screen, scale = _view_transform(orch.status(), width, height,
                                       rect=map_rect)
    trails = {}    # eid -> deque[(x, y, rgb)]
    prev_xy = {}   # eid -> (x, y) for heading estimation

    def heading_for(eid, x, y):
        last = prev_xy.get(eid)
        prev_xy[eid] = (x, y)
        if last is None:
            return math.pi / 2
        dx, dy = x - last[0], y - last[1]
        if abs(dx) + abs(dy) < 1e-9:
            return prev_xy.get(eid + "_h", math.pi / 2)
        h = math.atan2(dy, dx)
        prev_xy[eid + "_h"] = h
        return h

    def trail_push(eid, x, y, rgb):
        dq = trails.setdefault(eid, deque(maxlen=36))
        dq.append((x, y, rgb))

    clock = pygame.time.Clock()
    running = True
    step_i = 0
    step_acc = 0.0
    start = time.time()
    paused_hint_t = 0.0

    while running and step_i < steps:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_SPACE:
                    orch.resume() if orch.paused else orch.pause()
                elif event.key == pygame.K_a:
                    orch.auto_assign()
                elif event.key == pygame.K_i:
                    orch.inject_wave("ATTACK", 1)
                elif event.key in (pygame.K_q, pygame.K_ESCAPE):
                    running = False
        if max_seconds is not None and (time.time() - start) > max_seconds:
            break

        dt_frame = clock.tick(30) / 1000.0
        if not orch.paused:
            step_acc += dt_frame * steps_per_second
            while step_acc >= 1.0 and step_i < steps:
                orch.step()
                step_i += 1
                step_acc -= 1.0
                if auto and step_i % 10 == 0:
                    orch.auto_assign()
                if director:
                    director.update(step_i,
                                    orch.status().get("t", 0.0))

        status = orch.status()
        sim_t = status.get("t", 0.0)

        # headings + trails
        for d in status.get("defenders") or []:
            d["_h"] = heading_for(f"d{d.get('id')}", d.get("x", 0.0),
                                  d.get("y", 0.0))
            trail_push(f"d{d.get('id')}", d.get("x", 0.0), d.get("y", 0.0),
                       PAL["friendly"])
        for a in status.get("adversaries") or []:
            a["_h"] = heading_for(f"a{a.get('id')}", a.get("x", 0.0),
                                  a.get("y", 0.0))
            col = PAL["dead"] if a.get("neutralized") else PAL["hostile"]
            trail_push(f"a{a.get('id')}", a.get("x", 0.0), a.get("y", 0.0),
                       col)

        screen.fill(PAL["bg"])
        _draw_map(screen, pygame, fonts, status, to_screen, scale, map_rect,
                  trails, director.pulses if director else [], sim_t,
                  zones,
                  getattr(getattr(orch, "controllers", None), "assignments",
                          None))
        _draw_panel(screen, pygame, fonts, orch, status, orch.report,
                    director.ticker if director else [],
                    panel_rect, "AUTO SHOWCASE" if showcase else "LIVE")
        if director:
            _draw_banners(screen, pygame, fonts, director.banners,
                          time.time(), map_rect)
            _draw_tour(screen, pygame, fonts, director, map_rect)

        if orch.paused:
            _blit(fonts, screen, "big", "PAUSED", PAL["unknown"],
                  (map_rect[2] / 2 - 40, 16))
        elif not showcase:
            _blit(fonts, screen, "small",
                  "SPACE pause | A auto-assign | I inject ATTACK | Q quit",
                  PAL["faint"], (16, map_rect[3] - 44))
        else:
            _blit(fonts, screen, "small", "AUTO SHOWCASE — Q quit",
                  PAL["faint"], (16, map_rect[3] - 44))
        paused_hint_t = sim_t

        pygame.display.flip()

    if showcase and step_i >= steps:
        # FEATURE 8/8 — hold the graded debrief on screen before exiting.
        _draw_report_overlay(screen, pygame, fonts, orch.report, width,
                             height)
        pygame.display.flip()
        hold_until = time.time() + 8.0
        holding = True
        while holding and time.time() < hold_until:
            for event in pygame.event.get():
                if event.type == pygame.QUIT or (
                        event.type == pygame.KEYDOWN and event.key in
                        (pygame.K_q, pygame.K_ESCAPE)):
                    holding = False
            pygame.time.wait(50)

    pygame.quit()
    return orch.report


# ══════════════════════════════════════════════════════════
#  CLI
# ══════════════════════════════════════════════════════════

def parse_args(argv=None):
    p = argparse.ArgumentParser(
        description="Counter-drone threat simulation trainer demo")
    p.add_argument("--scenario", default=DEFAULT_SCENARIO,
                   help="scenario JSON path (default: scenarios/basic_intrusion.json)")
    p.add_argument("--steps", type=int, default=600,
                   help="simulation steps (default: 600)")
    p.add_argument("--seed", type=int, default=0, help="random seed (default: 0)")
    p.add_argument("--difficulty", default="normal",
                   choices=["easy", "normal", "hard"],
                   help="difficulty level (default: normal)")
    p.add_argument("--no-auto", dest="auto", action="store_false",
                   help="disable automatic interceptor tasking")
    p.add_argument("--visual", action="store_true",
                   help="pygame 2-D visualisation (falls back to headless if pygame is missing)")
    p.add_argument("--showcase", action="store_true",
                   help="auto mode: self-running guided tour of every feature "
                        "with scripted threat injections, demo zones and "
                        "announcements (implies --visual)")
    p.add_argument("--speed", type=float, default=None,
                   help="visual sim speed in steps/second (default: 4 in "
                        "showcase mode, 30 otherwise)")
    return p.parse_args(argv)


def main(argv=None, orchestrator_factory=None):
    """CLI entry point. Returns the final report dict."""
    args = parse_args(argv)
    if args.showcase:
        args.visual = True
    if args.visual:
        sps = args.speed if args.speed else (4 if args.showcase else 30)
        try:
            report = run_visual(
                args.scenario, steps=args.steps, seed=args.seed,
                difficulty=args.difficulty, auto=args.auto,
                orchestrator_factory=orchestrator_factory,
                showcase=args.showcase, steps_per_second=sps)
        except ImportError:
            print("pygame not installed; run: pip install pygame "
                  "— falling back to headless.")
            report = run_headless(
                args.scenario, steps=args.steps, seed=args.seed,
                difficulty=args.difficulty, auto=args.auto,
                orchestrator_factory=orchestrator_factory)
    else:
        report = run_headless(
            args.scenario, steps=args.steps, seed=args.seed,
            difficulty=args.difficulty, auto=args.auto,
            orchestrator_factory=orchestrator_factory)
    print(format_report(report))
    return report


if __name__ == "__main__":
    main()
