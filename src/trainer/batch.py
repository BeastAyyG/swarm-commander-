#!/usr/bin/env python3
"""
trainer/batch.py — Headless batch scenario runner
==================================================
Runs a counter-drone training scenario many times with different seeds and
aggregates the after-action reports into batch statistics.

Designed against the TrainerOrchestrator contract (src/trainer/orchestrator.py):

    TrainerOrchestrator(scenario: str | dict, bus=None,
                        detector_weights=None, seed=None, difficulty="normal")
    .reset() -> None
    .run(max_steps=None) -> dict      # scorer report dict

The orchestrator is injected via a factory callable so batch.py never imports
it directly (keeps the module duck-typed and unit-testable without the
integration layer present).

CLI:
    python3 src/trainer/batch.py scenarios/basic_intrusion.json --episodes 5
    python3 src/trainer/batch.py scenarios/basic_intrusion.json --episodes 20 \\
        --difficulty hard --base-seed 100 --out results.csv --summary

Summary schema (returned by summarize()):
    {
        "n": int,                    # successful episodes
        "errors": int,               # episodes that raised
        "interception_rate": {"mean": float, "std": float},
        "initial_detection_latency_s": {"mean": float | None},
        "mean_time_to_neutralize_s":   {"mean": float | None},
        "false_alarms": {"mean": float},
        "asset_damage": {"total": float},
        "grades": {"S": int, "A": int, ...},
    }
"""

import argparse
import csv
import json
import math
import os
import sys

# ── path setup ────────────────────────────────────────────
# Allow running as `python3 src/trainer/batch.py ...` from the repo root
# or as `python3 -m trainer.batch` with src/ on sys.path.
_HERE = os.path.dirname(os.path.abspath(__file__))
_SRC_DIR = os.path.dirname(_HERE)
if _SRC_DIR not in sys.path:
    sys.path.insert(0, _SRC_DIR)


class BatchRunner:
    """Runs batches of scenario episodes and aggregates their reports.

    Args:
        orchestrator_factory: Callable[[scenario, seed, difficulty], orchestrator]
            where the orchestrator exposes .reset() and .run(max_steps=None).
            May be None only if the caller overrides run_episode (e.g. tests).
    """

    def __init__(self, orchestrator_factory=None):
        self.factory = orchestrator_factory

    # ── single episode ─────────────────────────────────────
    def run_episode(self, scenario, seed: int, difficulty: str = "normal") -> dict:
        """Run one episode; return the scorer report dict + seed/difficulty."""
        if self.factory is None:
            raise RuntimeError(
                "BatchRunner has no orchestrator_factory; pass one to __init__ "
                "or override run_episode."
            )
        orch = self.factory(scenario, seed, difficulty)
        orch.reset()
        report = orch.run()
        result = dict(report)
        result["seed"] = seed
        result["difficulty"] = difficulty
        return result

    # ── batch ──────────────────────────────────────────────
    def run(self, scenario, episodes: int, difficulty: str = "normal",
            base_seed: int = 0, progress_cb=None) -> list:
        """Run `episodes` episodes with seeds base_seed..base_seed+episodes-1.

        A failing episode never stops the batch: it is recorded as
        {"seed": s, "difficulty": difficulty, "error": str(exc)}.
        progress_cb(i, n, report_or_error_row) is called after each episode.
        """
        if episodes < 1:
            raise ValueError(f"episodes must be >= 1, got {episodes}")
        results = []
        for i in range(episodes):
            seed = base_seed + i
            try:
                row = self.run_episode(scenario, seed, difficulty)
            except Exception as exc:  # noqa: BLE001 — batch must survive
                row = {"seed": seed, "difficulty": difficulty,
                       "error": str(exc)}
            results.append(row)
            if progress_cb is not None:
                progress_cb(i + 1, episodes, row)
        return results

    # ── aggregation ────────────────────────────────────────
    @staticmethod
    def summarize(results: list) -> dict:
        """Aggregate successful episode reports into batch statistics.

        Error rows (dicts with an "error" key) are excluded from the
        aggregates; their count is reported as "errors".  None latencies
        are skipped (mean is None when no episode reported a value).
        """
        ok = [r for r in results if "error" not in r]
        errors = len(results) - len(ok)

        def _mean(vals):
            return sum(vals) / len(vals) if vals else None

        def _pstd(vals):
            if not vals:
                return None
            m = sum(vals) / len(vals)
            return math.sqrt(sum((v - m) ** 2 for v in vals) / len(vals))

        rates = [r["interception_rate"] for r in ok
                 if r.get("interception_rate") is not None]
        latencies = [r["initial_detection_latency_s"] for r in ok
                     if r.get("initial_detection_latency_s") is not None]
        ttks = [r["mean_time_to_neutralize_s"] for r in ok
                if r.get("mean_time_to_neutralize_s") is not None]
        false_alarms = [r.get("false_alarms", 0) for r in ok]
        damage = sum(r.get("asset_damage", 0) or 0 for r in ok)

        grades = {}
        for r in ok:
            g = r.get("grade", "?")
            grades[g] = grades.get(g, 0) + 1

        return {
            "n": len(ok),
            "errors": errors,
            "interception_rate": {"mean": _mean(rates), "std": _pstd(rates)},
            "initial_detection_latency_s": {"mean": _mean(latencies)},
            "mean_time_to_neutralize_s": {"mean": _mean(ttks)},
            "false_alarms": {"mean": _mean(false_alarms)},
            "asset_damage": {"total": damage},
            "grades": grades,
        }

    # ── CSV export ─────────────────────────────────────────
    @staticmethod
    def write_csv(results: list, path: str):
        """Write one row per episode (error rows included) to a CSV file."""
        parent = os.path.dirname(os.path.abspath(path))
        os.makedirs(parent, exist_ok=True)
        columns = [
            "seed", "difficulty", "scenario_name",
            "adversaries_spawned", "adversaries_neutralized",
            "interception_rate", "initial_detection_latency_s",
            "mean_time_to_neutralize_s", "false_alarms",
            "assets_hit", "asset_damage", "grade", "error",
        ]
        with open(path, "w", newline="") as fh:
            writer = csv.DictWriter(fh, fieldnames=columns, extrasaction="ignore")
            writer.writeheader()
            for r in results:
                row = dict(r)
                if isinstance(row.get("assets_hit"), (list, tuple)):
                    row["assets_hit"] = ";".join(map(str, row["assets_hit"]))
                writer.writerow(row)


# ── CLI ────────────────────────────────────────────────────
def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Run a trainer scenario in batch and aggregate reports.")
    p.add_argument("scenario", help="Scenario JSON path (or name for factory)")
    p.add_argument("--episodes", type=int, default=5,
                   help="Number of episodes to run")
    p.add_argument("--difficulty", default="normal",
                   help="Difficulty passed to the orchestrator")
    p.add_argument("--base-seed", type=int, default=0,
                   help="First random seed")
    p.add_argument("--out", default=None,
                   help="CSV path for per-episode results")
    p.add_argument("--summary", action="store_true",
                   help="Print JSON batch summary")
    p.add_argument("--json-out", default=None,
                   help="Write per-episode results as JSON to this path")
    return p


def _default_factory(scenario, seed, difficulty):
    """Import the real orchestrator lazily (only needed for real runs)."""
    from trainer.orchestrator import TrainerOrchestrator  # noqa: E402
    return TrainerOrchestrator(scenario=scenario, seed=seed,
                               difficulty=difficulty)


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    runner = BatchRunner(orchestrator_factory=_default_factory)

    def _progress(i, n, row):
        err = row.get("error")
        status = f"ERROR: {err}" if err else f"grade={row.get('grade')}"
        print(f"[{i}/{n}] seed={row['seed']} {status}", flush=True)

    results = runner.run(args.scenario, episodes=args.episodes,
                         difficulty=args.difficulty,
                         base_seed=args.base_seed, progress_cb=_progress)

    if args.out:
        runner.write_csv(results, args.out)
        print(f"Wrote {len(results)} rows to {args.out}")
    if args.json_out:
        parent = os.path.dirname(os.path.abspath(args.json_out))
        os.makedirs(parent, exist_ok=True)
        with open(args.json_out, "w") as fh:
            json.dump(results, fh, indent=2, default=str)
        print(f"Wrote results to {args.json_out}")
    if args.summary:
        print(json.dumps(runner.summarize(results), indent=2, default=str))

    n_err = sum(1 for r in results if "error" in r)
    return 1 if n_err == len(results) and results else 0


if __name__ == "__main__":
    sys.exit(main())
