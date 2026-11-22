#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname -- "${BASH_SOURCE[0]}")/.."
source scripts/benchmark_common.sh

if [[ $# != 3 ]]; then
  printf '%s\n' 'usage: bash scripts/benchmark_navigation.sh MAP_WORLD_X_M MAP_WORLD_Y_M MAP_WORLD_YAW_RAD' >&2
  exit 1
fi
map_x="$1"
map_y="$2"
map_yaw="$3"
map_yaml="$workspace_dir/src/nav_benchmarks/maps/warehouse_slam.yaml"
[[ -s "$map_yaml" ]] || { printf 'Capture and commit %s first.\n' "$map_yaml" >&2; exit 1; }
set_map_hash "$map_yaml"
generate_fixtures
results="$workspace_dir/src/nav_benchmarks/results"
mkdir -p "$results"
partial="$(mktemp "$results/.navigation-warehouse.XXXXXX")"
trees="$(ros2 pkg prefix --share nav_bringup)/behavior_trees"

while IFS=, read -r route seed sx sy syaw gx gy gyaw; do
  [[ "$route" != "route_id" ]] || continue
  read -r mx my myaw < <(awk -v x="$sx" -v y="$sy" -v a="$syaw" \
    -v ox="$map_x" -v oy="$map_y" -v r="$map_yaw" 'BEGIN {
      printf "%.12f %.12f %.12f\n", ox+cos(r)*x-sin(r)*y, oy+sin(r)*x+cos(r)*y, a+r
    }')
  # Rotate condition order by route so thermal drift is not always assigned to one profile.
  profiles=(navfn_dwb warehouse_dwb warehouse_pp warehouse_rpp)
  modes=(false true)
  for ((offset = 0; offset < 8; ++offset)); do
    combination=$(((offset + route) % 8))
    profile="${profiles[combination / 2]}"
    dynamic="${modes[combination % 2]}"
    export GZ_PARTITION="warehouse-bench-$$-$route-$combination"
    start_launch "log/benchmark/nav-$route-$profile-$dynamic.log" nav_bringup navigation.launch.xml \
      "map:=$map_yaml" world:=warehouse headless:=true rviz:=false \
      "dynamic:=$dynamic" dynamic_autostart:=false "seed:=$seed" \
      "spawn_x_m:=$sx" "spawn_y_m:=$sy" "spawn_yaw_rad:=$syaw" \
      "map_x_m:=$mx" "map_y_m:=$my" "map_yaw_rad:=$myaw" "profile:=$profile"
    if ! ros2 run nav_benchmarks route_runner "$partial" "$route" "$profile" "$dynamic" "$seed" \
      "$sx" "$sy" "$syaw" "$gx" "$gy" "$gyaw" "$map_x" "$map_y" "$map_yaw" \
      "$trees/$profile.xml" 150; then
      printf 'Partial data is at %s. Inspect the route log under log/benchmark.\n' "$partial" >&2
      exit 1
    fi
    stop_launch
  done
done < "$workspace_dir/build/bench-fixtures/routes.csv"
mv -- "$partial" "$results/navigation-warehouse.csv"
