#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname -- "${BASH_SOURCE[0]}")/.."
source install/setup.bash
fixture_dir="$PWD/build/demo-fixtures"
ros2 run nav_benchmarks generate_fixtures "$fixture_dir" "$fixture_dir/routes.csv"
exec ros2 launch nav_bringup navigation.launch.xml "map:=$fixture_dir/warehouse_geometry.yaml" \
  map_x_m:=-4.9 map_y_m:=-3.2 profile:=warehouse_pp "$@"
