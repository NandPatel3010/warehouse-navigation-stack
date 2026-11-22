#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname -- "${BASH_SOURCE[0]}")/.."
source /opt/ros/jazzy/setup.bash
sudo apt-get update
sudo apt-get install -y build-essential cmake clang-format-18 clang-tidy-18 git \
  python3-colcon-common-extensions python3-rosdep python3-matplotlib
if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  sudo rosdep init
fi
rosdep update --rosdistro jazzy
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
