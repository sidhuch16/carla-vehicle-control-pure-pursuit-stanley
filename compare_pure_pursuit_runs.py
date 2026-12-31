"""Compare fixed-lookahead Pure Pursuit experiments on the same CARLA route.

Run this after the first three experiments (or after repeats):
    python compare_pure_pursuit_runs.py

It reads results/pure_pursuit_L*_r*_metrics.csv and writes
results/pure_pursuit_lookahead_comparison.csv.
"""
from __future__ import annotations

import argparse
import csv
from collections import defaultdict
from pathlib import Path
from statistics import mean, stdev


def read_summary(path: Path) -> dict:
    with path.open(newline="", encoding="utf-8") as handle:
        data = list(csv.DictReader(handle))
    if len(data) != 1:
        raise ValueError(f"Expected exactly one metrics row in {path}")
    row = data[0]
    row["file"] = path.name
    return row


def get_float(row: dict, key: str) -> float | None:
    value = row.get(key, "")
    return float(value) if value not in (None, "", "None") else None


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results", type=Path,
                        default=Path(__file__).resolve().parent / "results")
    parser.add_argument("--pattern", default="pure_pursuit_L*_r*_metrics.csv")
    args = parser.parse_args()
    files = sorted(args.results.glob(args.pattern))
    if not files:
        raise SystemExit(f"No runs found matching {args.results / args.pattern}")
    rows = [read_summary(p) for p in files]

    # A fair comparison requires the same reference route and same speed.
    controls = [(r["route_id"], r["spawn_index"], r["target_speed_kmh"],
                 r["requested_duration_s"], r["junctions_allowed"])
                for r in rows]
    if len(set(controls)) != 1:
        raise SystemExit("Cannot compare: route ID, spawn, speed, duration, or "
                         "junction mode differed. Check the metrics files.")
    window = "cte_mae_first_50m_m"
    if not all(get_float(r, window) is not None for r in rows):
        window = "cte_mae_first_35m_m"
    if not all(get_float(r, window) is not None for r in rows):
        raise SystemExit("Runs did not all cover the same first 35 m; "
                         "no fair distance-window comparison is available.")

    print(f"Route ID: {rows[0]['route_id']}  |  Speed: {rows[0]['target_speed_kmh']} km/h")
    print(f"Primary comparison: {window} (time-sampled absolute CTE, meters)")
    print("\nRun          Lookahead  Distance  CTE MAE  Peak CTE  Speed MAE  Stop reason")
    print("-" * 91)
    groups: dict[float, list[dict]] = defaultdict(list)
    for r in sorted(rows, key=lambda r: (float(r["lookahead_setting_m"]), r["file"])):
        la = float(r["lookahead_setting_m"])
        groups[la].append(r)
        print(f"{r['file'].replace('pure_pursuit_', '').replace('_metrics.csv',''):<12} "
              f"{la:>5.1f} m     "
              f"{float(r['route_progress_m']):>6.1f} m "
              f"{get_float(r, window) * 100:>7.2f} cm "
              f"{float(r['max_abs_cte_m']) * 100:>8.2f} cm "
              f"{float(r['speed_mae_kmh']):>8.3f}    "
              f"{r['stop_reason']}")
        if r.get("collision") == "1":
            print("  WARNING: This run had a collision.")
    print("\nLookahead   Runs   Mean common-distance MAE    Std dev   Completion")
    print("-" * 75)
    output = []
    for la, runs in sorted(groups.items()):
        errors_cm = [get_float(r, window) * 100 for r in runs]
        completed = sum(r["stop_reason"] == "Completed requested duration" for r in runs)
        average = mean(errors_cm)
        sd = stdev(errors_cm) if len(errors_cm) > 1 else None
        print(f"{la:>5.1f} m     {len(runs):>3}       {average:>8.3f} cm        "
              f"{sd if sd is not None else 'N/A':>7}      {completed}/{len(runs)}")
        output.append({
            "lookahead_m": la,
            "n_runs": len(runs),
            "common_distance_window_m": 50 if window.endswith("50m_m") else 35,
            "mean_cte_mae_cm": average,
            "stdev_cte_mae_cm": sd if sd is not None else "",
            "completed_runs": completed,
            "collision_runs": sum(r["collision"] == "1" for r in runs),
            "route_id": runs[0]["route_id"],
        })
    out = args.results / "pure_pursuit_lookahead_comparison.csv"
    with out.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=output[0].keys())
        writer.writeheader()
        writer.writerows(output)
    print(f"\nSaved comparison: {out}")
    if any(r["stop_reason"] != "Completed requested duration" for r in rows):
        print("Note: Some runs ended early. Prioritize the shared-distance MAE "
              "and investigate the stopping reason before comparing full-run metrics.")
    if any(r["collision"] == "1" for r in rows):
        print("Note: Collision runs should not be treated as normal tracking tests.")


if __name__ == "__main__":
    main()
