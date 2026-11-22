#!/usr/bin/env python3
"""Summarize committed CSVs and enforce the offline smoke latency limit."""

import argparse
import csv
import json
import math
import statistics
import sys
from collections import defaultdict
from pathlib import Path


METRICS = Path(__file__).resolve().parents[1]
START = "<!-- BENCHMARK_RESULTS_BEGIN -->"
END = "<!-- BENCHMARK_RESULTS_END -->"


def percentile(values, fraction):
    return sorted(values)[math.ceil(fraction * len(values)) - 1]


def read_csv(path):
    with path.open(newline="", encoding="utf-8") as source:
        rows = list(csv.DictReader(source))
    if not rows or any(None in row or None in row.values() for row in rows):
        raise ValueError(f"Empty or malformed benchmark file: {path}")
    for field in ("commit", "ros_distro", "hardware", "map_hash"):
        if len({row[field] for row in rows}) != 1 or not rows[0][field]:
            raise ValueError(f"Inconsistent benchmark {field} in {path}")
    return rows


def finite(rows, field):
    values = [float(row[field]) for row in rows if row[field]]
    if any(not math.isfinite(value) for value in values):
        raise ValueError(f"Non-finite value in {field}")
    return values


def average(rows, field):
    values = finite(rows, field)
    return f"{statistics.mean(values):.3f}" if values else "TBD"


def maximum(rows, field):
    values = finite(rows, field)
    return f"{max(values):.3f}" if values else "TBD"


def rows_by(rows, *fields):
    groups = defaultdict(list)
    for row in rows:
        groups[tuple(row[field] for field in fields)].append(row)
    return groups


def validate_pairing(groups, fields):
    keys = []
    for rows in groups.values():
        observed = {tuple(row[field] for field in fields) for row in rows}
        if len(observed) != len(rows):
            raise ValueError("Duplicate benchmark condition")
        keys.append(observed)
    if any(key != keys[0] for key in keys[1:]):
        raise ValueError("Benchmark conditions do not have identical trial inputs")


def planner_table(rows):
    groups = rows_by(rows, "planner")
    validate_pairing(groups, ("seed", "pair_id", "repeat", "start_x_m", "start_y_m",
                              "goal_x_m", "goal_y_m"))
    lines = [
        f"#### {rows[0]['map']}",
        "",
        "| Planner | Success | Median ms | p95 ms | Max ms | SD ms | Mean length m | "
        "Mean heading change rad | Max curvature 1/m | Min clearance m | Mean clearance m |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    latency = {}
    for (planner,), group in groups.items():
        wins = [row for row in group if row["success"] == "1"]
        times = finite(group, "latency_ms")
        if len(times) != len(group):
            raise ValueError("Missing planner latency")
        latency[planner] = percentile(times, 0.95)
        minima = finite(wins, "min_clearance_m")
        minimum = f"{min(minima):.3f}" if minima else "TBD"
        lines.append(
            f"| {planner} | {len(wins)}/{len(group)} | {statistics.median(times):.3f} | "
            f"{latency[planner]:.3f} | {max(times):.3f} | {statistics.pstdev(times):.3f} | "
            f"{average(wins, 'length_m')} | {average(wins, 'heading_change_rad')} | "
            f"{maximum(wins, 'max_curvature_inv_m')} | {minimum} | "
            f"{average(wins, 'mean_clearance_m')} |"
        )
    if "Warehouse" in latency:
        slower = [name for name in ("NavFn", "Smac2D")
                  if name in latency and latency["Warehouse"] > latency[name]]
        if slower:
            lines.extend(["", f"Warehouse p95 latency was higher than {', '.join(slower)}."])
    return "\n".join(lines)


def navigation_table(rows):
    groups = rows_by(rows, "profile", "dynamic")
    validate_pairing(groups, ("route_id", "seed", "start_x_m", "start_y_m", "start_yaw_rad",
                              "goal_x_m", "goal_y_m", "goal_yaw_rad",
                              "map_x_offset_m", "map_y_offset_m", "map_yaw_rad", "timeout_s"))
    lines = [
        "### Gazebo navigation",
        "",
        "| Profile | Dynamic props | Reached goal | Runs with overlap | Mean time to goal s | "
        "Mean distance m | Mean RMS cross-track cm | Max cross-track cm | Mean replans | "
        "Min footprint clearance m |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for (profile, dynamic), group in groups.items():
        wins = [row for row in group if row["success"] == "1" and row["goal_observed"] == "1"]
        overlap = sum(int(row["collisions"]) > 0 for row in group)
        minima = finite(group, "min_clearance_m")
        minimum = f"{min(minima):.3f}" if minima else "TBD"
        mode = "On" if dynamic == "1" else "Off"
        lines.append(
            f"| {profile} | {mode} | {len(wins)}/{len(group)} | {overlap}/{len(group)} | "
            f"{average(wins, 'elapsed_sim_s')} | {average(group, 'distance_m')} | "
            f"{average(group, 'rms_cross_track_cm')} | {maximum(group, 'max_cross_track_cm')} | "
            f"{average(group, 'replans')} | {minimum} |"
        )
    return "\n".join(lines)


def check(path):
    limit = json.loads((METRICS / "analysis" / "ci_limits.json").read_text(encoding="utf-8"))
    group = [row for row in read_csv(path) if row["planner"] == "Warehouse"]
    if not group or any(row["success"] != "1" for row in group):
        raise ValueError("Warehouse failed at least one smoke planner request or provided no rows")
    elapsed = percentile(finite(group, "latency_ms"), 0.95)
    threshold = limit["planner_smoke_p95_ms"]
    print(f"Warehouse p95 = {elapsed:.3f} ms, limit = {threshold:.3f} ms ({len(group)} requests)")
    return 0 if elapsed <= threshold else 1


def render(report, files):
    text = report.read_text(encoding="utf-8")
    if text.count(START) != 1 or text.count(END) != 1:
        raise ValueError(f"Expected one pair of report markers in {report}")
    sections = []
    for path in files:
        rows = read_csv(path)
        table = planner_table(rows) if "planner" in rows[0] else navigation_table(rows)
        sections.append(table)
    content = "\n\n".join(sections) if sections else "TBD"
    prefix, rest = text.split(START)
    _, suffix = rest.split(END)
    report.write_text(f"{prefix}{START}\n\n{content}\n\n{END}{suffix}", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", type=Path, help="Run the CI gate on one offline CSV")
    parser.add_argument("--report", type=Path, help="Update the benchmark results section")
    parser.add_argument("csvs", type=Path, nargs="*")
    args = parser.parse_args()
    if args.check:
        return check(args.check)
    if not args.report:
        parser.error("choose --check or --report")
    render(args.report, args.csvs)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ValueError, OSError, KeyError) as error:
        sys.exit(str(error))
