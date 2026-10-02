#!/usr/bin/env python3
"""
trainer/analytics.py — Cross-session analytics for the counter-drone trainer
===========================================================================

Pure data-processing module. Aggregates per-episode report dicts produced by
``src/trainer/batch.py`` (--json-out) into summary statistics, trend tables,
and a markdown analytics report.

Report dict schema (consumed, not produced here):
    scenario_name, seed, difficulty, adversaries_spawned, adversaries_neutralized,
    interception_rate, initial_detection_latency_s (may be None),
    mean_time_to_neutralize_s (may be None), false_alarms, assets_hit (list),
    asset_damage, grade, duration_s

``summarize_reports`` schema (returned dict):
    {
      "n": int,                              # successful reports
      "mean_interception_rate": float|None,
      "std_interception_rate": float|None,   # population std
      "mean_detection_latency_s": float|None,      # None values skipped
      "mean_time_to_neutralize_s": float|None,     # None values skipped
      "total_false_alarms": int,
      "total_asset_damage": float,
      "grade_histogram": {"S": n, "A": n, ...},
      "by_scenario": {
          name: {"n": int, "mean_interception_rate": float|None,
                 "mean_latency": float|None, "total_damage": float,
                 "grades": {"S": n, ...}},
          ...
      },
      "by_difficulty": {
          level: {"n": int, "mean_interception_rate": float|None,
                  "total_damage": float},
          ...
      },
    }
"""

import json
import os
import statistics
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


# ── loading ────────────────────────────────────────────────

# Keys that identify a dict as a per-episode trainer report. Used to avoid
# treating stray JSON files (e.g. detector weights) as reports.
_REPORT_KEYS = frozenset({
    "scenario_name", "interception_rate", "adversaries_spawned",
    "initial_detection_latency_s", "grade", "asset_damage",
})


def _looks_like_report(obj):
    return isinstance(obj, dict) and bool(_REPORT_KEYS & set(obj))


def _extract_reports(obj):
    """Pull a list of report dicts out of a loaded JSON object."""
    if isinstance(obj, dict):
        if isinstance(obj.get("results"), list):
            return [r for r in obj["results"] if _looks_like_report(r)]
        return [obj] if _looks_like_report(obj) else []
    if isinstance(obj, list):
        return [r for r in obj if _looks_like_report(r)]
    return []


def load_reports(paths):
    """
    Load per-episode report JSON files.

    Each file holds one report dict, a list of report dicts, or a batch
    JSON of the form {"results": [...]} (as written by batch.py --json-out).

    Returns:
        (reports, skipped) — list of report dicts, and the count of files
        that were missing, corrupt, or yielded no reports.
    """
    reports = []
    skipped = 0
    for path in paths:
        try:
            with open(path, "r", encoding="utf-8") as fh:
                obj = json.load(fh)
        except (OSError, ValueError):
            skipped += 1
            continue
        found = _extract_reports(obj)
        if not found:
            skipped += 1
            continue
        reports.extend(found)
    return reports, skipped


def collect_reports(directory):
    """
    Load every *.json file directly under `directory` (non-recursive).

    Returns:
        (reports, skipped) — same contract as load_reports.
    """
    try:
        names = sorted(os.listdir(directory))
    except OSError:
        return [], 0
    paths = [os.path.join(directory, n) for n in names
             if n.lower().endswith(".json")]
    return load_reports(paths)


# ── summarising ────────────────────────────────────────────

def _mean(values):
    return statistics.fmean(values) if values else None


def _pstdev(values):
    return statistics.pstdev(values) if len(values) >= 2 else (0.0 if values else None)


def _grade_hist(reports):
    hist = {}
    for r in reports:
        g = r.get("grade", "?")
        hist[g] = hist.get(g, 0) + 1
    return hist


def summarize_reports(reports):
    """
    Aggregate a list of report dicts into summary statistics.

    See module docstring for the returned schema.  Missing numeric fields are
    treated as 0 (rates) or skipped (latencies); an empty input yields n=0
    with None means and empty groups.
    """
    reports = [r for r in reports if isinstance(r, dict)]
    n = len(reports)

    rates = [float(r.get("interception_rate") or 0.0) for r in reports]
    lat = [float(r["initial_detection_latency_s"]) for r in reports
           if r.get("initial_detection_latency_s") is not None]
    ttk = [float(r["mean_time_to_neutralize_s"]) for r in reports
           if r.get("mean_time_to_neutralize_s") is not None]

    by_scenario = {}
    by_difficulty = {}
    for r in reports:
        name = str(r.get("scenario_name", "unknown"))
        grp = by_scenario.setdefault(name, {"reports": []})
        grp["reports"].append(r)
        lvl = str(r.get("difficulty", "unknown"))
        dgrp = by_difficulty.setdefault(lvl, {"reports": []})
        dgrp["reports"].append(r)

    def _scenario_summary(rs):
        srates = [float(r.get("interception_rate") or 0.0) for r in rs]
        slat = [float(r["initial_detection_latency_s"]) for r in rs
                if r.get("initial_detection_latency_s") is not None]
        return {
            "n": len(rs),
            "mean_interception_rate": _mean(srates),
            "mean_latency": _mean(slat),
            "total_damage": sum(float(r.get("asset_damage") or 0.0) for r in rs),
            "grades": _grade_hist(rs),
        }

    def _difficulty_summary(rs):
        srates = [float(r.get("interception_rate") or 0.0) for r in rs]
        return {
            "n": len(rs),
            "mean_interception_rate": _mean(srates),
            "total_damage": sum(float(r.get("asset_damage") or 0.0) for r in rs),
        }

    return {
        "n": n,
        "mean_interception_rate": _mean(rates),
        "std_interception_rate": _pstdev(rates),
        "mean_detection_latency_s": _mean(lat),
        "mean_time_to_neutralize_s": _mean(ttk),
        "total_false_alarms": sum(int(r.get("false_alarms") or 0) for r in reports),
        "total_asset_damage": sum(float(r.get("asset_damage") or 0.0) for r in reports),
        "grade_histogram": _grade_hist(reports),
        "by_scenario": {k: _scenario_summary(v["reports"])
                        for k, v in by_scenario.items()},
        "by_difficulty": {k: _difficulty_summary(v["reports"])
                          for k, v in by_difficulty.items()},
    }


# ── presentation ───────────────────────────────────────────

def _fmt(x, fmt="{:.2f}"):
    return "n/a" if x is None else fmt.format(x)


def _grade_str(hist):
    if not hist:
        return "-"
    return " ".join(f"{g}:{hist[g]}" for g in sorted(hist))


def trend_table(reports):
    """
    Aligned plain-text table, one row per scenario.

    Columns: scenario | eps | intercept% | latency_s | damage | grades
    """
    reports = [r for r in reports if isinstance(r, dict)]
    if not reports:
        return "No reports."
    summary = summarize_reports(reports)
    rows = [("scenario", "eps", "intercept%", "latency_s", "damage", "grades")]
    for name in sorted(summary["by_scenario"]):
        s = summary["by_scenario"][name]
        rows.append((
            name[:28],
            str(s["n"]),
            _fmt(s["mean_interception_rate"] * 100 if s["mean_interception_rate"] is not None else None, "{:.1f}"),
            _fmt(s["mean_latency"], "{:.1f}"),
            _fmt(s["total_damage"], "{:.0f}"),
            _grade_str(s["grades"]),
        ))
    widths = [max(len(r[i]) for r in rows) for i in range(len(rows[0]))]
    lines = []
    for i, r in enumerate(rows):
        lines.append("  ".join(r[j].ljust(widths[j]) for j in range(len(r))).rstrip())
        if i == 0:
            lines.append("  ".join("-" * widths[j] for j in range(len(r))))
    return "\n".join(lines)


def write_markdown(reports, path, title="Trainer Analytics"):
    """
    Write a full markdown analytics report and return the path.

    Sections: overall summary, by-scenario table, by-difficulty table,
    grade histogram.  Parent directories are created as needed.
    """
    reports = [r for r in reports if isinstance(r, dict)]
    summary = summarize_reports(reports)

    def md_table(headers, rows):
        out = ["| " + " | ".join(headers) + " |",
               "| " + " | ".join("---" for _ in headers) + " |"]
        for r in rows:
            out.append("| " + " | ".join(str(c) for c in r) + " |")
        return "\n".join(out)

    parts = [f"# {title}", ""]
    parts.append("## Summary")
    parts.append("")
    parts.append(md_table(
        ["Metric", "Value"],
        [
            ("Episodes", summary["n"]),
            ("Mean interception rate", _fmt(summary["mean_interception_rate"], "{:.1%}")),
            ("Std interception rate", _fmt(summary["std_interception_rate"], "{:.1%}")),
            ("Mean detection latency (s)", _fmt(summary["mean_detection_latency_s"], "{:.1f}")),
            ("Mean time to neutralize (s)", _fmt(summary["mean_time_to_neutralize_s"], "{:.1f}")),
            ("Total false alarms", summary["total_false_alarms"]),
            ("Total asset damage", _fmt(summary["total_asset_damage"], "{:.0f}")),
        ],
    ))
    parts += ["", "## By scenario", ""]
    scen_rows = [
        (name,
         s["n"],
         _fmt(s["mean_interception_rate"], "{:.1%}"),
         _fmt(s["mean_latency"], "{:.1f}"),
         _fmt(s["total_damage"], "{:.0f}"),
         _grade_str(s["grades"]))
        for name, s in sorted(summary["by_scenario"].items())
    ]
    parts.append(md_table(
        ["Scenario", "Episodes", "Intercept", "Latency (s)", "Damage", "Grades"],
        scen_rows) if scen_rows else "_No reports._")
    parts += ["", "## By difficulty", ""]
    diff_rows = [
        (lvl,
         d["n"],
         _fmt(d["mean_interception_rate"], "{:.1%}"),
         _fmt(d["total_damage"], "{:.0f}"))
        for lvl, d in sorted(summary["by_difficulty"].items())
    ]
    parts.append(md_table(
        ["Difficulty", "Episodes", "Intercept", "Damage"],
        diff_rows) if diff_rows else "_No reports._")
    parts += ["", "## Grade histogram", ""]
    hist = summary["grade_histogram"]
    if hist:
        parts.append(md_table(
            ["Grade", "Count"],
            [(g, hist[g]) for g in sorted(hist)],
        ))
    else:
        parts.append("_No reports._")
    parts.append("")

    parent = os.path.dirname(os.path.abspath(path))
    if parent:
        os.makedirs(parent, exist_ok=True)
    with open(path, "w", encoding="utf-8") as fh:
        fh.write("\n".join(parts))
    return path


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(description="Cross-session trainer analytics")
    ap.add_argument("inputs", nargs="+", help="Report JSON files or directories")
    ap.add_argument("--out", default=None, help="Markdown output path")
    ap.add_argument("--title", default="Trainer Analytics")
    args = ap.parse_args()

    all_paths = []
    for inp in args.inputs:
        if os.path.isdir(inp):
            reps, _ = collect_reports(inp)
            all_paths.extend(reps)
        else:
            reps, _ = load_reports([inp])
            all_paths.extend(reps)

    print(trend_table(all_paths))
    print()
    if args.out:
        write_markdown(all_paths, args.out, title=args.title)
        print(f"Wrote {args.out}")
