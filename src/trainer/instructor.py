#!/usr/bin/env python3
"""
trainer/instructor.py — Instructor console for the counter-drone trainer
=========================================================================
Interactive command-line console for running training scenarios:

    python3 -m trainer.instructor [scenario.json]
    python3 src/trainer/instructor.py [scenarios/swarm_attack.json]

The console drives a TrainerOrchestrator (src/trainer/orchestrator.py,
built in the integration pass) through a duck-typed contract — this module
never imports it directly, so the console also works with any object that
implements the same methods.

Commands:
    scenarios                      list available scenario files
    load <name>                    load scenarios/<name>.json
    start                          run the loaded scenario to completion
    difficulty <easy|normal|hard>  set scenario difficulty
    pause / resume                 pause or resume the simulation clock
    step [n]                       advance n ticks (default 1)
    status                         show defenders / adversaries / tracks / assets
    tracks                         list current sensor tracks
    inject <profile> [count]       inject a threat wave (RECON/ATTACK/SWARM/KAMIKAZE)
    assign <interceptor> <track>   task an interceptor to a track
    auto                           auto-assign idle interceptors to hostile tracks
    report                         print the after-action report
    quit / exit                    leave the console
"""

import cmd
import functools
import json
import os
import sys

# ── path setup: src/ on sys.path so `trainer.*` imports work whether ──
# ── invoked as `python3 -m trainer.instructor` or `python3 src/trainer/instructor.py`
_SRC_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _SRC_DIR not in sys.path:
    sys.path.insert(0, _SRC_DIR)

_REPO_ROOT = os.path.dirname(_SRC_DIR)
_SCENARIOS_DIR = os.path.join(_REPO_ROOT, "scenarios")
_DEFAULT_SCENARIO = os.path.join(_SCENARIOS_DIR, "basic_intrusion.json")

VALID_PROFILES = ("RECON", "ATTACK", "SWARM", "KAMIKAZE")
VALID_DIFFICULTIES = ("easy", "normal", "hard")


def _safe(fn):
    """Decorator: a failing command prints an error instead of raising."""
    @functools.wraps(fn)
    def wrapper(self, arg):
        try:
            return fn(self, arg)
        except Exception as exc:  # noqa: BLE001 — console must never die
            self._err("Error: %s" % exc)
            return None
    return wrapper


def format_report(report):
    """Render a scorer report dict as a human-readable after-action report.

    Local implementation on purpose: the console must not import the
    scoring module (keeps the console usable even if scoring changes).
    """
    if not isinstance(report, dict):
        return str(report)

    def fmt(v):
        return "N/A" if v is None else v

    lines = ["===== AFTER-ACTION REPORT ====="]
    if "grade" in report:
        lines.append("GRADE: %s" % report["grade"])

    labels = [
        ("scenario_name", "Scenario"),
        ("duration_s", "Duration (s)"),
        ("adversaries_spawned", "Adversaries spawned"),
        ("adversaries_neutralized", "Adversaries neutralized"),
        ("interception_rate", "Interception rate"),
        ("initial_detection_latency_s", "Detection latency (s)"),
        ("mean_time_to_neutralize_s", "Mean time to neutralize (s)"),
        ("false_alarms", "False alarms"),
        ("assets_hit", "Assets hit"),
        ("asset_damage", "Asset damage"),
        ("events_total", "Events recorded"),
    ]
    for key, label in labels:
        if key not in report:
            continue
        v = report[key]
        if key == "interception_rate" and isinstance(v, (int, float)):
            v = "%.1f%%" % (100.0 * v)
        elif isinstance(v, float):
            v = "%.1f" % v
        elif isinstance(v, list):
            v = ", ".join(str(i) for i in v) if v else "none"
        lines.append("%s: %s" % (label, fmt(v)))

    known = {k for k, _ in labels} | {"grade"}
    for key in report:
        if key not in known:
            lines.append("%s: %s" % (key, fmt(report[key])))
    return "\n".join(lines)


class InstructorConsole(cmd.Cmd):
    """Interactive console driving a TrainerOrchestrator (duck-typed)."""

    prompt = "(trainer) "
    intro = (
        "Swarm Commander counter-drone trainer — instructor console.\n"
        "Type 'help' for commands, 'scenarios' to list scenarios, 'quit' to exit."
    )

    def __init__(self, orchestrator, **kwargs):
        super().__init__(**kwargs)
        self.orchestrator = orchestrator

    # ── output helpers ──────────────────────────────────────
    def _out(self, msg):
        print(msg, file=self.stdout)

    def _err(self, msg):
        print(msg, file=self.stdout)

    def emptyline(self):
        """Don't repeat the last command on a blank line."""

    def default(self, line):
        self._err("Unknown command: %r. Type 'help' for the command list."
                  % line.strip())

    # ── scenario management ─────────────────────────────────
    def _scenario_files(self):
        try:
            names = sorted(f for f in os.listdir(_SCENARIOS_DIR)
                           if f.endswith(".json"))
        except OSError:
            return []
        return [os.path.join(_SCENARIOS_DIR, f) for f in names]

    @_safe
    def do_scenarios(self, arg):
        """List available scenario files."""
        files = self._scenario_files()
        if not files:
            self._out("No scenarios found in %s" % _SCENARIOS_DIR)
            return
        for path in files:
            try:
                with open(path, "r", encoding="utf-8") as fh:
                    name = json.load(fh).get("name", "?")
            except (OSError, ValueError):
                name = "?"
            self._out("  %-24s %s" % (os.path.basename(path), name))

    @_safe
    def do_load(self, arg):
        """Load a scenario: load <name>  (looks in scenarios/ for <name>.json)."""
        name = arg.strip()
        if not name:
            self._err("Usage: load <scenario-name>   (see 'scenarios')")
            return
        candidates = []
        if name.endswith(".json"):
            candidates.append(name)
            candidates.append(os.path.join(_SCENARIOS_DIR,
                                           os.path.basename(name)))
        else:
            candidates.append(os.path.join(_SCENARIOS_DIR, name + ".json"))
        path = next((c for c in candidates if os.path.isfile(c)), None)
        if path is None:
            self._err("Scenario not found: %r  (see 'scenarios')" % name)
            return
        try:
            with open(path, "r", encoding="utf-8") as fh:
                json.load(fh)
        except (OSError, ValueError) as exc:
            self._err("Could not read scenario %r: %s" % (path, exc))
            return
        # Fresh orchestrator of the same class, bound to the new scenario.
        self.orchestrator = type(self.orchestrator)(scenario=path)
        self.orchestrator.reset()
        self._out("Loaded scenario: %s" % path)

    @_safe
    def do_start(self, arg):
        """Run the loaded scenario to completion and print the report."""
        self.orchestrator.reset()
        self._out("Running scenario to completion...")
        report = self.orchestrator.run()
        self._out(format_report(report))

    @_safe
    def do_difficulty(self, arg):
        """Set scenario difficulty: difficulty <easy|normal|hard>."""
        level = arg.strip().lower()
        if level not in VALID_DIFFICULTIES:
            self._err("Usage: difficulty <%s>" % "|".join(VALID_DIFFICULTIES))
            return
        self.orchestrator.set_difficulty(level)
        self._out("Difficulty set to '%s'." % level)

    # ── clock control ───────────────────────────────────────
    @_safe
    def do_pause(self, arg):
        """Pause the simulation clock."""
        self.orchestrator.pause()
        self._out("Paused.")

    @_safe
    def do_resume(self, arg):
        """Resume the simulation clock."""
        self.orchestrator.resume()
        self._out("Resumed.")

    @_safe
    def do_step(self, arg):
        """Advance the clock: step [n]  (default 1 tick)."""
        n = 1
        if arg.strip():
            try:
                n = int(arg.strip())
            except ValueError:
                raise ValueError("step count must be an integer")
            if n < 1:
                raise ValueError("step count must be >= 1")
        if not self.orchestrator.paused:
            self._out("Note: not paused — stepping anyway.")
        for _ in range(n):
            self.orchestrator.step()
        self._out("Advanced %d tick(s)." % n)

    # ── situational awareness ───────────────────────────────
    @_safe
    def do_status(self, arg):
        """Show defenders, adversaries, tracks and assets."""
        s = self.orchestrator.status()
        lines = ["=== STATUS  t=%.1fs  paused=%s ==="
                 % (s.get("t", 0.0), s.get("paused", False))]
        lines.append("--- Defenders ---")
        defenders = s.get("defenders", [])
        if not defenders:
            lines.append("  (none)")
        for d in defenders:
            lines.append("  #%s pos=(%.0f,%.0f) alt=%.0fm state=%s task=%s"
                         % (d.get("id"), d.get("x", 0.0), d.get("y", 0.0),
                            d.get("alt", 0.0), d.get("state"),
                            d.get("assignment")))
        lines.append("--- Adversaries active: %d ---"
                     % s.get("adversaries_active", 0))
        lines.append("--- Tracks ---")
        tracks = s.get("tracks", [])
        if not tracks:
            lines.append("  (none)")
        for t in tracks:
            lines.append("  T%s: (%.0f,%.0f) alt=%.0fm %s conf=%.2f"
                         % (t.get("id"), t.get("x", 0.0), t.get("y", 0.0),
                            t.get("alt", 0.0), t.get("classification"),
                            t.get("confidence", 0.0)))
        lines.append("--- Assets ---")
        assets = s.get("assets", [])
        if not assets:
            lines.append("  (none)")
        for a in assets:
            lines.append("  %s: %s" % (a.get("id"),
                                       "HIT" if a.get("hit") else "ok"))
        self._out("\n".join(lines))

    @_safe
    def do_tracks(self, arg):
        """List current sensor tracks with classification and confidence."""
        tracks = None
        try:
            tracks = self.orchestrator.tracks
        except Exception:  # noqa: BLE001 — fall back to status()
            tracks = None
        if tracks is None:
            tracks = self.orchestrator.status().get("tracks", [])
        if not tracks:
            self._out("No tracks.")
            return
        for t in tracks:
            if isinstance(t, dict):
                tid = t.get("id")
                x, y, alt = t.get("x"), t.get("y"), t.get("alt")
                cls, conf = t.get("classification"), t.get("confidence", 0.0)
            else:
                tid = getattr(t, "track_id", "?")
                x, y, alt = t.x, t.y, t.alt
                cls = getattr(t, "classification", "?")
                conf = getattr(t, "confidence", 0.0)
            self._out("  T%s: (%.0f,%.0f) alt=%.0fm  %s  conf=%.2f"
                      % (tid, x, y, alt, cls, conf))

    # ── threat injection & tasking ──────────────────────────
    @_safe
    def do_inject(self, arg):
        """Inject a threat wave: inject <RECON|ATTACK|SWARM|KAMIKAZE> [count]."""
        parts = arg.split()
        if not parts:
            self._err("Usage: inject <%s> [count]"
                      % "|".join(VALID_PROFILES))
            return
        profile = parts[0].upper()
        if profile not in VALID_PROFILES:
            self._err("Unknown profile %r. Valid: %s"
                      % (parts[0], ", ".join(VALID_PROFILES)))
            return
        count = 1
        if len(parts) > 1:
            try:
                count = int(parts[1])
            except ValueError:
                raise ValueError("count must be an integer")
            if count < 1:
                raise ValueError("count must be >= 1")
        ids = self.orchestrator.inject_wave(profile, count=count)
        self._out("Injected %dx %s: drone ids %s" % (count, profile, ids))

    @_safe
    def do_assign(self, arg):
        """Task an interceptor: assign <interceptor_id> <track_id>."""
        parts = arg.split()
        if len(parts) != 2:
            self._err("Usage: assign <interceptor_id> <track_id>")
            return
        try:
            interceptor_id = int(parts[0])
            track_id = int(parts[1])
        except ValueError:
            raise ValueError("interceptor_id and track_id must be integers")
        self.orchestrator.assign_interceptor(interceptor_id, track_id)
        self._out("Interceptor %d tasked to track %d."
                  % (interceptor_id, track_id))

    @_safe
    def do_auto(self, arg):
        """Auto-assign idle interceptors to hostile tracks."""
        n = self.orchestrator.auto_assign()
        self._out("Auto-assigned %d interceptor(s)." % n)

    # ── debrief ─────────────────────────────────────────────
    @_safe
    def do_report(self, arg):
        """Print the after-action report for the current run."""
        self._out(format_report(self.orchestrator.report))

    # ── exit ────────────────────────────────────────────────
    def do_quit(self, arg):
        """Leave the console."""
        return True

    def do_exit(self, arg):
        """Leave the console."""
        return True

    def do_EOF(self, arg):
        """Leave the console (Ctrl-D)."""
        self._out("")
        return True


def main(argv=None):
    """Entry point: python3 -m trainer.instructor [scenario.json]."""
    argv = list(sys.argv[1:] if argv is None else argv)
    try:
        from trainer.orchestrator import TrainerOrchestrator
    except ImportError:
        print("The trainer orchestrator (src/trainer/orchestrator.py) is not "
              "built yet.", file=sys.stderr)
        print("Run this console after the integration pass.", file=sys.stderr)
        return 2
    scenario = argv[0] if argv else _DEFAULT_SCENARIO
    console = InstructorConsole(TrainerOrchestrator(scenario=scenario))
    try:
        console.cmdloop()
    except KeyboardInterrupt:
        print()
    return 0


if __name__ == "__main__":
    sys.exit(main())
