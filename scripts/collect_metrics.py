#!/usr/bin/env python3
"""
IE4060 Assignment 02 - Benchmark Post-Processing & Efficiency Calculator.

Reads measured trial rows written by `ros2 run goal_interface viva_demo`
and computes for each trial:
  - Ref_Length_m:   theoretical minimum collision-free path length from recorded start pose
                    to the goal tolerance boundary (r = 0.12 m) through the 6x6 maze
  - Efficiency_pct: (Ref_Length_m / measured Path_Length_m) * 100.0

Outputs:
  - docs/test_results.csv (per-trial table)
  - docs/test_summary.csv (aggregated summary per method & goal)
"""

import csv
import math
from pathlib import Path
import statistics
import sys

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "src" / "maze_navigation" / "scripts"))
from custom_astar_navigator import CustomAStarPlanner  # noqa: E402

DOCS = REPO_ROOT / "docs"
GOAL_TOLERANCE = 0.12


def shortest_collision_free_length(planner, start, goal):
    pts = planner.plan(start, goal)
    if not pts:
        return float("nan")
    raw_len = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts[:-1], pts[1:]))
    return max(0.10, raw_len - GOAL_TOLERANCE)


def fmt_mean_std(vals, digits=2):
    if not vals:
        return "n/a"
    if len(vals) == 1:
        return f"{vals[0]:.{digits}f}"
    return f"{statistics.mean(vals):.{digits}f} ± {statistics.stdev(vals):.{digits}f}"


def main():
    inputs = [Path(p) for p in sys.argv[1:]] or [DOCS / "raw_trials.csv"]
    rows = []
    for p in inputs:
        if not p.exists():
            print(f"Input file not found: {p}")
            sys.exit(1)
        with open(p, newline="") as f:
            rows.extend(csv.DictReader(f))
    if not rows:
        print("No trial rows found.")
        sys.exit(1)

    planner = CustomAStarPlanner(resolution=0.02, robot_radius=0.09, prefer_radius=0.11)
    out_rows = []
    for r in rows:
        start = (float(r["Start_x"]), float(r["Start_y"]))
        goal = (float(r["Goal_x"]), float(r["Goal_y"]))
        ref = (
            shortest_collision_free_length(planner, start, goal)
            if all(map(math.isfinite, start))
            else float("nan")
        )
        measured = float(r["Path_Length_m"])
        success = int(r["Success"])
        eff = (
            min(100.0, ref / measured * 100.0)
            if success and measured > 0 and math.isfinite(ref)
            else float("nan")
        )
        out = dict(r)
        out["Ref_Length_m"] = f"{ref:.3f}"
        out["Efficiency_pct"] = f"{eff:.1f}" if math.isfinite(eff) else ""
        out_rows.append(out)

    DOCS.mkdir(parents=True, exist_ok=True)
    fields = list(rows[0].keys()) + ["Ref_Length_m", "Efficiency_pct"]
    with open(DOCS / "test_results.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(out_rows)

    groups = {}
    for r in out_rows:
        groups.setdefault((r["Method"], r["Goal"]), []).append(r)

    summary = []
    for (method, goal), rs in groups.items():
        ok = [r for r in rs if int(r["Success"])]
        summary.append({
            "Method": method,
            "Goal": goal,
            "Trials": len(rs),
            "Success_Rate": f"{len(ok)}/{len(rs)}",
            "Time_s": fmt_mean_std([float(r["Time_s"]) for r in ok]),
            "Path_Length_m": fmt_mean_std([float(r["Path_Length_m"]) for r in ok]),
            "Ref_Length_m": fmt_mean_std([float(r["Ref_Length_m"]) for r in rs]),
            "Efficiency_pct": fmt_mean_std([float(r["Efficiency_pct"]) for r in ok], 1),
            "Collisions": sum(int(r["Collisions"]) for r in rs),
            "Min_Clearance_m": f"{min(float(r['Min_Clearance_m']) for r in rs):.3f}",
        })

    with open(DOCS / "test_summary.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(summary[0].keys()))
        w.writeheader()
        w.writerows(summary)

    print("=" * 120)
    print(
        f"{'Method':<22} | {'Goal':<30} | {'Succ':<5} | {'Time (s)':<10} | "
        f"{'Path (m)':<10} | {'Ref (m)':<10} | {'Eff (%)':<9} | Coll"
    )
    print("-" * 120)
    for s in summary:
        print(
            f"{s['Method']:<22} | {s['Goal']:<30} | {s['Success_Rate']:<5} | "
            f"{s['Time_s']:<10} | {s['Path_Length_m']:<10} | {s['Ref_Length_m']:<10} | "
            f"{s['Efficiency_pct']:<9} | {s['Collisions']}"
        )
    print("=" * 120)


if __name__ == "__main__":
    main()
