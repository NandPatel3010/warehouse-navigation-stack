#!/usr/bin/env python3
"""Plot planner trade-offs and Gazebo outcomes from raw benchmark rows."""

import argparse
from pathlib import Path
from statistics import mean

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from summarize import finite, read_csv, rows_by


def planner_plot(rows, target):
    groups = rows_by(rows, "planner")
    _, axes = plt.subplots(1, 2, figsize=(12, 5), layout="constrained")
    for (identifier,), group in groups.items():
        wins = [row for row in group if row["success"] == "1"]
        if not wins:
            continue
        length = finite(wins, "length_m")
        clearance = finite(wins, "min_clearance_m")
        turning = finite(wins, "heading_change_rad")
        axes[0].scatter(length, clearance, alpha=0.15, s=8, label=identifier)
        axes[1].scatter(clearance, turning, alpha=0.15, s=8, label=identifier)
    axes[0].set(xlabel="Length (m)", ylabel="Minimum clearance (m)")
    axes[1].set(xlabel="Minimum clearance (m)", ylabel="Total heading change (rad)")
    for axis in axes:
        if axis.has_data():
            axis.legend(markerscale=2, fontsize="small")
    plt.savefig(target, dpi=160)
    plt.close()
    sweeps = {
        "Clearance weight": ("ClearanceZero", "Warehouse", "ClearanceHigh"),
        "Smoothing": ("SmoothingOff", "SmoothingLight", "Warehouse"),
    }
    if all((identifier,) in groups for series in sweeps.values() for identifier in series):
        _, axes = plt.subplots(1, 2, figsize=(11, 5), layout="constrained")
        for axis, (label, series) in zip(axes, sweeps.items()):
            success = [
                {(r["pair_id"], r["repeat"]): r for r in groups[(identifier,)]
                 if r["success"] == "1"}
                for identifier in series
            ]
            shared = sorted(set.intersection(*(set(trials) for trials in success)))
            axis.set_title(label)
            axis.set(xlabel="Mean length (m)", ylabel="Mean minimum clearance (m)")
            if not shared:
                continue
            length = [mean(float(trials[key]["length_m"]) for key in shared) for trials in success]
            clearance = [mean(float(trials[key]["min_clearance_m"]) for key in shared)
                         for trials in success]
            axis.plot(length, clearance, marker="o")
            for index, identifier in enumerate(series):
                turning = mean(float(success[index][key]["heading_change_rad"]) for key in shared)
                axis.annotate(f"{identifier} ({turning:.2f} rad)", (length[index], clearance[index]))
        plt.savefig(target.with_name(f"{target.stem}-sweep.png"), dpi=160)
        plt.close()


def navigation_plot(rows, target):
    labels, success, overlap = [], [], []
    for (profile, dynamic), group in rows_by(rows, "profile", "dynamic").items():
        labels.append(f"{profile}\n{'dynamic' if dynamic == '1' else 'static'}")
        success.append(sum(row["success"] == "1" and row["goal_observed"] == "1" for row in group)
                       / len(group))
        overlap.append(sum(int(row["collisions"]) > 0 for row in group) / len(group))
    _, axis = plt.subplots(figsize=(13, 5), layout="constrained")
    axis.bar([x - 0.18 for x in range(len(labels))], success, width=0.36, label="Goal reached")
    axis.bar([x + 0.18 for x in range(len(labels))], overlap, width=0.36, label="Footprint overlap")
    axis.set_xticks(range(len(labels)), labels)
    axis.set(ylabel="Fraction of routes", ylim=(0, 1))
    axis.legend()
    plt.savefig(target, dpi=160)
    plt.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output_directory", type=Path)
    parser.add_argument("csv", type=Path, nargs="+")
    args = parser.parse_args()
    args.output_directory.mkdir(parents=True, exist_ok=True)
    for path in args.csv:
        rows = read_csv(path)
        plot = planner_plot if "planner" in rows[0] else navigation_plot
        plot(rows, args.output_directory / f"{path.stem}.png")


if __name__ == "__main__":
    main()
