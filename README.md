# Warehouse Navigation

A simulated TurtleBot3 Burger navigates a Gazebo warehouse with a clearance-weighted A* global planner and a Pure Pursuit controller. Both algorithms are C++17 libraries with Nav2 plugin adapters. The workspace includes mapping and localization configuration, generated scenes, and paired benchmark runners for comparison against NavFn, Smac 2D, DWB, and Regulated Pure Pursuit.

## Offline planner results

On a GitHub Actions Ubuntu 24.04 runner, the Warehouse planner returned a path for all **720**
requests across four generated maps. Each map used 60 seeded start–goal pairs and three repeats.
This table reports end-to-end `ComputePathToPose` latency for the three main planner plugins.

| Generated map | Warehouse success | Warehouse p95 | NavFn p95 | Smac 2D p95 |
|---|---:|---:|---:|---:|
| Narrow aisles | 180/180 | 3.467 ms | 1.462 ms | 4.907 ms |
| Scattered obstacles | 180/180 | 3.160 ms | 1.951 ms | 4.512 ms |
| Maze | 180/180 | 11.027 ms | 2.035 ms | 12.019 ms |
| Warehouse geometry | 180/180 | 3.982 ms | 1.754 ms | 4.821 ms |

NavFn succeeded on 141 of 180 maze requests. Latency includes completed failures. The
[benchmark report](docs/BENCHMARKS.md) includes path quality, the clearance and smoothing sweeps,
and the [raw measurements](src/nav_benchmarks/results/). [Source workflow run](https://github.com/NandPatel3010/warehouse-navigation-stack/actions/runs/45102209698)

![Warehouse-geometry path length, clearance, and turning by planner](docs/plots/planner-warehouse_geometry.png)

## Gazebo navigation results

Four Nav2 planner/controller profiles ran the same central-aisle route with the props parked
and active. A trial counted as reached when Nav2 reported success and Gazebo measured the
robot within 0.30 m of the goal.

| Nav2 profile | Props parked | Props active | Active-prop goal error | Active-prop overlaps |
|---|---|---|---:|---:|
| NavFn / DWB | Reached | Missed | 3.610 m | 0 |
| Warehouse / DWB | Reached | Reached | 0.123 m | 1 |
| Warehouse / Pure Pursuit | Reached | Transform failure | 7.673 m | 0 |
| Warehouse / Regulated Pure Pursuit | Transform failure | Reached | 0.127 m | 0 |

These eight trials used commit `0827fa8`. The workflow artifact includes the raw CSV, benchmark
plot, and per-trial logs. [Workflow and artifacts](https://github.com/NandPatel3010/warehouse-navigation-stack/actions/runs/45221157130#artifacts)

The plot below shows the original benchmark at commit `0e26345`, when all four active-prop trials
missed their goals. [Original CSV](src/nav_benchmarks/results/navigation-warehouse_geometry.csv)

![Original Gazebo benchmark showing goal completion and footprint overlap by profile](docs/plots/navigation-warehouse_geometry.png)

## Automated verification

- Jazzy formatting, build, 17 tests, and the planner smoke benchmark passed in the recorded baseline. [CI run](https://github.com/NandPatel3010/warehouse-navigation-stack/actions/runs/45104542668)
- With LiDAR obstacle marking enabled in both costmaps, the static navigation and sensor tests passed.
  The Pure Pursuit detour stopped short after rejecting an arc that intersected an obstacle. [Gazebo run](https://github.com/NandPatel3010/warehouse-navigation-stack/actions/runs/45221157130)
- An experiment with a larger planning footprint also passed the static and sensor tests. The detour
  timed out 4.355 m from the goal, and all four active-prop benchmark trials missed their goals. [Wider-footprint run](https://github.com/NandPatel3010/warehouse-navigation-stack/actions/runs/45223492976)

```mermaid
flowchart TD
  Sim["Gazebo Harmonic and stock TurtleBot3"] -->|clock, scan, IMU, wheel odometry| Bridge["ros_gz"]
  Bridge --> Estimate["SLAM Toolbox or AMCL and the EKF"]
  Estimate -->|map to odom to base_footprint| Nav["Nav2 behavior tree and costmaps"]
  Bridge -->|scan| Nav
  Nav --> Custom["Custom C++ A* and Pure Pursuit plugins"]
  Custom -->|velocity via the ROS bridge| Sim
  Sim -->|evaluation poses| Bench["Benchmark runners"]
```

## Native quick start

Use Ubuntu 24.04 in WSL with ROS 2 Jazzy desktop installed. From the workspace root:

```bash
bash scripts/install_dependencies.sh && bash scripts/check.sh && bash scripts/demo.sh
```

The source archive includes a Git bundle. Use `git clone warehouse_nav_ws.bundle warehouse_nav_ws`
in an empty parent directory to retain the commit history for benchmarks.

Click **Nav2 Goal** in RViz2 to set a goal on the geometry fixture. The demo defaults to
the two custom plugins. Use `bash scripts/demo.sh profile:=navfn_dwb` for the baseline,
or `bash scripts/demo.sh dynamic:=true` to enable the moving props. Scene presets also include
`warehouse_dwb` and `warehouse_rpp`.

For simulator-only teleoperation and sensor checks:

```bash
source install/setup.bash
ros2 launch nav_bringup simulation.launch.xml dynamic:=true
# In a separate sourced terminal:
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p use_sim_time:=true
```

The RViz2 configuration displays LiDAR, IMU, occupancy, costmaps, the global path, and the
custom controller's projected arc. `/ground_truth/odom` is available to evaluation tools.

## Survey and save a map

Launch mapping with the software freshly started, then teleoperate both sides of each aisle from
the same known spawn pose. Return near the start for loop closure. Repeat separately for the maze.

```bash
source install/setup.bash
ros2 launch nav_bringup mapping.launch.xml world:=warehouse
# In a separate sourced terminal, after inspecting the map:
ros2 run nav2_map_server map_saver_cli -f "$PWD/src/nav_benchmarks/maps/warehouse_slam"
```

Use `world:=maze` and save with the `maze_slam` stem for the second survey. Inspect both
maps in RViz2 and commit the map saver output. To navigate on a surveyed map, run:

```bash
ros2 launch nav_bringup navigation.launch.xml \
  map:="$PWD/src/nav_benchmarks/maps/warehouse_slam.yaml" profile:=navfn_dwb
```

The initial pose defaults to the map origin for the survey's starting pose. Use **2D Pose
Estimate** to correct it as needed. The full Gazebo benchmark requires the measured world-to-map
registration. See [benchmark methodology](docs/BENCHMARKS.md).

## Development container and WSLg

After the native check, build the development image and run a fresh lint, build, and test:

```bash
docker build -f docker/Dockerfile -t warehouse-nav-dev . && \
  docker run --rm warehouse-nav-dev bash scripts/check.sh
```

For the WSLg GUI, use a WSL shell with Docker integration and a visible `/mnt/wslg`. This
example uses software rendering and the WSLg X11 socket:

```bash
docker run --rm -it -e DISPLAY -e LIBGL_ALWAYS_SOFTWARE=1 \
  --mount type=bind,source=/mnt/wslg/.X11-unix,target=/tmp/.X11-unix,readonly \
  warehouse-nav-dev bash -c 'bash scripts/check.sh && bash scripts/demo.sh'
```

Run headless integration locally with a fresh build, or use the separate GitHub Actions workflow:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --cmake-args -DBUILD_TESTING=ON -DWAREHOUSE_HEADLESS_TEST=ON
source install/setup.bash
colcon test --packages-select nav_benchmarks --return-code-on-test-failure
colcon test-result --verbose
```

## Implementation ownership

- This repository implements the two C++ cores and plugins, scene generation and dynamic
  obstacles, launch and configuration, test probes, and benchmark tooling.
- Upstream components provide TurtleBot3, Gazebo, ROS bridging, Nav2 servers and baselines,
  SLAM Toolbox, AMCL, and robot_localization.

[Design decisions and equations](docs/DESIGN.md) · [Interview notes](docs/INTERVIEW_NOTES.md)
