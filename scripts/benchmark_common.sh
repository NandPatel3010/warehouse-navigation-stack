#!/usr/bin/env bash
# Sourced by benchmark entry points from the workspace root.
workspace_dir="$(pwd)"
if [[ ! -r install/setup.bash ]]; then
  printf '%s\n' 'Build the Jazzy workspace first with bash scripts/check.sh.' >&2
  exit 1
fi
source install/setup.bash

workspace_changes="$(git status --porcelain --untracked-files=normal -- src scripts docker .github \
    ':(exclude)src/nav_benchmarks/results')"
if [[ -n "$workspace_changes" ]]; then
  printf '%s\n' 'Commit source and map changes before collecting benchmark results.' >&2
  exit 1
fi
WAREHOUSE_GIT_COMMIT="$(git rev-parse HEAD)"
export WAREHOUSE_GIT_COMMIT
export LC_ALL=C
cpu="$(lscpu | awk -F: '/^Model name:/ {sub(/^[[:space:]]+/, "", $2); model=$2} END {print model}')"
export WAREHOUSE_HARDWARE="$cpu | $(uname -srmo) | $(nproc) available CPUs | $(free -m | awk '/^Mem:/{print $2}') MiB memory"
export ROS_DOMAIN_ID="${WAREHOUSE_BENCH_DOMAIN_ID:-$((30 + $$ % 70))}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="warehouse-bench-$$"

launch_pid=
stop_launch() {
  if [[ -z "$launch_pid" ]]; then
    return
  fi
  kill -INT "$launch_pid" 2>/dev/null || true
  for attempt in {1..20}; do
    if ! kill -0 "$launch_pid" 2>/dev/null; then
      break
    fi
    sleep 0.25
  done
  kill -TERM -- "-$launch_pid" 2>/dev/null || true
  wait "$launch_pid" 2>/dev/null || true
  launch_pid=
}
trap stop_launch EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

start_launch() {
  local log_path="$1"
  shift
  mkdir -p "$(dirname "$log_path")"
  setsid ros2 launch "$@" >"$log_path" 2>&1 &
  launch_pid=$!
}

set_map_hash() {
  local map_yaml="$1" image
  image="$(awk '$1 == "image:" { sub(/^[^:]*:[[:space:]]*/, ""); print; exit }' "$map_yaml")"
  image="${image#\"}"
  image="${image%\"}"
  image="${image#\'}"
  image="${image%\'}"
  if [[ "$image" != /* ]]; then
    image="$(dirname "$map_yaml")/$image"
  fi
  [[ -s "$image" ]] || { printf 'Missing map image %s\n' "$image" >&2; exit 1; }
  export WAREHOUSE_BENCH_MAP_HASH="$( { sha256sum < "$map_yaml"; sha256sum < "$image"; } |
    sha256sum | cut -d ' ' -f 1 )"
}

generate_fixtures() {
  ros2 run nav_benchmarks generate_fixtures "$workspace_dir/build/bench-fixtures/maps" \
    "$workspace_dir/build/bench-fixtures/routes.csv"
}
