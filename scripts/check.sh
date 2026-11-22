#!/usr/bin/env bash
set -eo pipefail

cd "$(dirname -- "${BASH_SOURCE[0]}")/.."
if [[ ! -r /opt/ros/jazzy/setup.bash ]]; then
  printf '%s\n' 'Install ROS 2 Jazzy before running the workspace checks.' >&2
  exit 1
fi
source /opt/ros/jazzy/setup.bash

find src -type f \( -name '*.cpp' -o -name '*.hpp' -o -name '*.h' \) -print0 \
  | xargs -0 -r clang-format-18 --dry-run --Werror

colcon build --event-handlers console_direct+ --cmake-args \
  -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_CXX_CLANG_TIDY=clang-tidy-18

test_status=0
colcon test --event-handlers console_direct+ --return-code-on-test-failure || test_status=$?
colcon test-result --verbose
exit "$test_status"
