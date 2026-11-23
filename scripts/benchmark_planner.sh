#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname -- "${BASH_SOURCE[0]}")/.."
source scripts/benchmark_common.sh

maps="$workspace_dir/src/nav_benchmarks/maps"
fixtures="$workspace_dir/build/bench-fixtures/maps"
results="$workspace_dir/src/nav_benchmarks/results"
seed=1729
pairs=200
repeats=3
sweep=true
if [[ "${1:-}" == "--smoke" ]]; then
  output_dir="$workspace_dir/build/benchmark-ci"
  maps_to_run=("$fixtures/synthetic_scattered.yaml")
  pairs=12
  repeats=2
  sweep=false
elif [[ "${1:-}" == "--synthetic" && $# == 1 ]]; then
  output_dir="$results"
  maps_to_run=("$fixtures/synthetic_narrow.yaml" "$fixtures/synthetic_scattered.yaml"
    "$fixtures/synthetic_maze.yaml" "$fixtures/warehouse_geometry.yaml")
  pairs=60
elif [[ $# == 0 ]]; then
  output_dir="$results"
  maps_to_run=("$maps/warehouse_slam.yaml" "$maps/maze_slam.yaml"
    "$fixtures/synthetic_narrow.yaml" "$fixtures/synthetic_scattered.yaml"
    "$fixtures/synthetic_maze.yaml")
else
  printf '%s\n' 'usage: bash scripts/benchmark_planner.sh [--smoke | --synthetic]' >&2
  exit 1
fi
generate_fixtures
mkdir -p "$output_dir"
for map_yaml in "${maps_to_run[@]}"; do
  if [[ ! -s "$map_yaml" ]]; then
    printf 'Capture and commit the SLAM map first: %s\n' "$map_yaml" >&2
    exit 1
  fi
done
domain_id="$ROS_DOMAIN_ID"
for map_yaml in "${maps_to_run[@]}"; do
  export ROS_DOMAIN_ID="$domain_id"
  # Keep each new stack separate from discovery traffic from the previous map.
  if [[ -z "${WAREHOUSE_BENCH_DOMAIN_ID:-}" ]]; then
    domain_id=$((domain_id + 1))
  fi
  map_id="$(basename "$map_yaml" .yaml)"
  set_map_hash "$map_yaml"
  start_launch "log/benchmark/planner-$map_id.log" nav_bringup offline_planner.launch.xml \
    "map:=$map_yaml"
  partial="$(mktemp "$output_dir/.planner-$map_id.XXXXXX")"
  if ! ros2 run nav_benchmarks planner_bench "$map_id" "$partial" "$seed" "$pairs" "$repeats" "$sweep"; then
    printf 'Partial data is at %s. Inspect log/benchmark/planner-%s.log.\n' "$partial" "$map_id" >&2
    exit 1
  fi
  stop_launch
  mv -- "$partial" "$output_dir/planner-$map_id.csv"
done
if [[ "$sweep" == "false" ]]; then
  python3 src/nav_benchmarks/analysis/summarize.py --check \
    "$output_dir/planner-synthetic_scattered.csv"
fi
