# Benchmarks

Results are TBD. Begin with the benchmark scripts after capturing and committing the warehouse and
maze maps. The script-produced CSV files in `src/nav_benchmarks/results/` are the raw source for
all reported metrics. Commit them with the generated report and plots. The scripts fail rather
than publish a complete CSV if setup, dependency startup, or action transport fails. Review the
partial data and launch log before retrying an interrupted run.

## Offline planners

`bash scripts/benchmark_planner.sh` loads the same map and inflated costmap for every planner.
The set includes surveyed warehouse and maze maps and seeded narrow, scattered, and maze-like
fixtures. Each map uses the same seeded pairs sampled from zero-cost cells with a minimum
separation. Unreachable pairs are retained to measure failure behavior. Within a pair and repeat,
the call order rotates. Warm-ups run before collection.

NavFn runs in its default Dijkstra mode. Smac Planner 2D uses the full-resolution costmap,
its built-in smoother and its configured travel penalty. All comparison plugins run through
`ComputePathToPose`. `WarehouseCore` uses the same snapshot and Warehouse parameters without ROS
transport, server processing, or the adapter copy. The end-to-end comparison uses wall time from
action submission through the result. Core timing spans only the core call. Timeouts returned by
planners are measurements; action transport failure aborts the batch.

A secondary sweep changes clearance weight with smoothing held fixed, then changes smoothing
with clearance weight held fixed. It uses the same pairs, repetitions and fixture inputs.
Length is computed along the returned polyline. Heading changes are wrapped and summed;
curvature is the discrete turn divided by mean adjacent segment length. Clearance uses sampled
distance from the path centre to lethal grid-cell squares. The mean is integrated along path
distance. Aggregate geometry uses successful paths. Latency includes completed requests that
failed. The tables retain failure counts and higher latency when those occur.

## Gazebo navigation

`bash scripts/benchmark_navigation.sh MAP_WORLD_X_M MAP_WORLD_Y_M MAP_WORLD_YAW_RAD` runs the
seeded routes with NavFn/DWB, Warehouse/DWB, Warehouse/WarehousePP, and Warehouse/Regulated Pure
Pursuit. Each combination runs with the same world, saved map, costmaps, spawn pose, goal,
action deadline and obstacle seed. Profiles share a BT template. Each launch starts a fresh
simulator, wheel odometry, EKF, AMCL and costmaps. Dynamic timing starts after action acceptance,
and follows simulation time. Static trials keep the props parked. Comparison order rotates
by route. Host, commit ID and the map hash are included on every row.

The registration arguments describe the rigid transform from the simulator world to the saved
map frame. Verify it against stationary landmarks before collection. Navigation uses the
estimated ROS transforms. Ground truth evaluates final position, distance traveled, and
cross-track error against the latest published global path. Replans count successful global path
publications after the initial plan, including periodic updates. Collision count uses transitions
into overlap between the benchmark disk and measured or known obstacle rectangles. That
geometric proxy can differ from a physics contact sensor, particularly at grazing contacts.
Ground-truth sampling and the maximum allowed observation skew for tracked props limit event
resolution. The report counts achieved goals only when both Nav2 and ground truth agree.

## CI smoke threshold

CI runs the offline planner on a smaller shared synthetic map. Its p95 ceiling is an initial
acceptance budget recorded in `analysis/ci_limits.json`. A measured runner baseline is TBD.
Headless simulation probes use a geometry-derived test map; that map is a deterministic fixture
and is excluded from the full surveyed-map benchmark.

## Results

<!-- BENCHMARK_RESULTS_BEGIN -->

TBD

<!-- BENCHMARK_RESULTS_END -->

To update this section from collected data:

```bash
python3 src/nav_benchmarks/analysis/summarize.py --report docs/BENCHMARKS.md src/nav_benchmarks/results/*.csv
python3 src/nav_benchmarks/analysis/plot.py docs/plots src/nav_benchmarks/results/*.csv
```

Plots: TBD.
