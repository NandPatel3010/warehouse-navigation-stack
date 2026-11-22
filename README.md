# Warehouse Navigation Workspace

A ROS 2 Jazzy workspace for warehouse robot navigation in Gazebo. The initial package registers a gtest smoke test so the same check can exercise CMake, ament, colcon, and test reporting locally and in CI. Benchmark results are `TBD`.

## Native checks in WSL

From the workspace root in Ubuntu 24.04 with ROS 2 Jazzy installed, run the following. Initialize rosdep once with `sudo rosdep init` if its default source list is absent.

```bash
sudo apt update
sudo apt install build-essential cmake clang-format-18 clang-tidy-18 \
  python3-colcon-common-extensions python3-rosdep
rosdep update --rosdistro jazzy
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
bash scripts/check.sh
```

## Development container

Run the native check first. Then from the workspace root, build the image and test the copy of the workspace it contains. The image excludes native build outputs.

```bash
docker build -f docker/Dockerfile -t warehouse-nav-dev .
docker run --rm warehouse-nav-dev bash scripts/check.sh
```
