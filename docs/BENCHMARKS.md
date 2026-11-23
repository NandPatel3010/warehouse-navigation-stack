# Benchmarks

The script-produced CSV files in `src/nav_benchmarks/results/` are the raw source for the tables
and plots. Each file records the source commit, runner, ROS distribution, and map hash. The scripts
retain a partial file and launch logs if setup, dependency startup, or action transport fails.

The benchmark commands run on Ubuntu 24.04 with ROS 2 Jazzy after building the workspace:

```bash
bash scripts/benchmark_planner.sh --synthetic
bash scripts/benchmark_navigation.sh --geometry
```

These commands can also run through the `benchmark` input in the Jazzy and Headless Gazebo
workflows. `--synthetic` collects 60 seeded start-goal pairs with three repetitions on each of
four generated maps, including the warehouse geometry fixture. `--geometry` compares four Nav2
profiles on one central-aisle route with the props parked and active. This single route is a
scenario comparison. The surveyed-map experiments below need the SLAM maps and registration.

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

CI runs 24 offline requests per planner on a shared synthetic map. The Warehouse p95 ceiling is
an acceptance budget recorded in `analysis/ci_limits.json`.
Headless simulation probes use a geometry-derived test map; that map is a deterministic fixture
and is excluded from the full surveyed-map benchmark.

## Results

The [planner run](https://github.com/NandPatel3010/warehouse-navigation-stack/actions/runs/45102209698)
and [Gazebo comparison](https://github.com/NandPatel3010/warehouse-navigation-stack/actions/runs/45102178197)
used commit `0e26345`. The Gazebo profile comparison completed even though the separate
moving-obstacle integration test failed. Each of the eight conditions has one trial, so the
table describes this route only. An overlap is a simulated footprint intersecting obstacle
geometry.

<!-- BENCHMARK_RESULTS_BEGIN -->

#### synthetic_maze

| Planner | Success | Median ms | p95 ms | Max ms | SD ms | Mean length m | Mean heading change rad | Max curvature 1/m | Min clearance m | Mean clearance m |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| NavFn | 141/180 | 1.318 | 2.035 | 2.663 | 0.419 | 11.732 | 11.719 | 51.798 | 0.412 | 0.675 |
| Smac2D | 180/180 | 6.909 | 12.019 | 13.235 | 3.883 | 15.587 | 6.733 | 2.811 | 0.367 | 0.593 |
| Warehouse | 180/180 | 5.271 | 11.027 | 12.612 | 3.679 | 15.444 | 4.962 | 7.135 | 0.396 | 0.641 |
| WarehouseCore | 180/180 | 4.037 | 9.010 | 9.787 | 3.081 | 15.444 | 4.962 | 7.135 | 0.396 | 0.641 |
| ClearanceZero | 180/180 | 4.943 | 10.622 | 11.552 | 3.502 | 13.979 | 4.800 | 14.623 | 0.106 | 0.538 |
| ClearanceHigh | 180/180 | 5.795 | 11.814 | 13.937 | 3.980 | 15.444 | 4.962 | 7.135 | 0.396 | 0.641 |
| SmoothingOff | 180/180 | 4.334 | 8.823 | 9.698 | 2.909 | 15.896 | 12.514 | 10.195 | 0.424 | 0.618 |
| SmoothingLight | 180/180 | 4.928 | 10.440 | 12.262 | 3.508 | 15.475 | 4.964 | 6.854 | 0.399 | 0.641 |

Warehouse p95 latency was higher than NavFn.

#### synthetic_narrow

| Planner | Success | Median ms | p95 ms | Max ms | SD ms | Mean length m | Mean heading change rad | Max curvature 1/m | Min clearance m | Mean clearance m |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| NavFn | 180/180 | 1.024 | 1.462 | 1.803 | 0.254 | 8.405 | 8.006 | 66.861 | 0.298 | 0.520 |
| Smac2D | 180/180 | 2.413 | 4.907 | 6.446 | 1.299 | 8.172 | 2.502 | 3.160 | 0.294 | 0.495 |
| Warehouse | 180/180 | 1.681 | 3.467 | 4.481 | 0.963 | 8.170 | 1.433 | 6.043 | 0.309 | 0.501 |
| WarehouseCore | 180/180 | 0.992 | 2.384 | 3.384 | 0.802 | 8.170 | 1.433 | 6.043 | 0.309 | 0.501 |
| ClearanceZero | 180/180 | 1.285 | 3.949 | 5.321 | 1.125 | 7.658 | 1.273 | 14.373 | 0.104 | 0.392 |
| ClearanceHigh | 180/180 | 1.650 | 3.759 | 4.825 | 1.059 | 8.350 | 1.439 | 6.615 | 0.309 | 0.503 |
| SmoothingOff | 180/180 | 1.295 | 2.754 | 3.618 | 0.773 | 8.280 | 4.715 | 7.854 | 0.325 | 0.503 |
| SmoothingLight | 180/180 | 1.474 | 3.182 | 4.481 | 0.957 | 8.180 | 1.436 | 5.917 | 0.309 | 0.502 |

Warehouse p95 latency was higher than NavFn.

#### synthetic_scattered

| Planner | Success | Median ms | p95 ms | Max ms | SD ms | Mean length m | Mean heading change rad | Max curvature 1/m | Min clearance m | Mean clearance m |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| NavFn | 180/180 | 1.265 | 1.951 | 2.121 | 0.383 | 5.967 | 9.961 | 78.448 | 0.349 | 0.562 |
| Smac2D | 180/180 | 1.848 | 4.512 | 7.363 | 1.248 | 5.797 | 3.422 | 2.868 | 0.345 | 0.534 |
| Warehouse | 180/180 | 1.239 | 3.160 | 4.537 | 0.895 | 5.779 | 2.275 | 6.776 | 0.367 | 0.537 |
| WarehouseCore | 180/180 | 0.627 | 2.243 | 3.719 | 0.764 | 5.779 | 2.275 | 6.776 | 0.367 | 0.537 |
| ClearanceZero | 180/180 | 0.907 | 1.444 | 3.086 | 0.429 | 5.462 | 0.763 | 7.130 | 0.108 | 0.449 |
| ClearanceHigh | 180/180 | 1.363 | 3.491 | 4.955 | 0.947 | 5.831 | 2.198 | 6.776 | 0.367 | 0.540 |
| SmoothingOff | 180/180 | 0.996 | 2.639 | 3.874 | 0.741 | 5.946 | 6.893 | 9.425 | 0.375 | 0.537 |
| SmoothingLight | 180/180 | 1.113 | 2.887 | 4.503 | 0.861 | 5.795 | 2.326 | 6.321 | 0.367 | 0.538 |

Warehouse p95 latency was higher than NavFn.

#### warehouse_geometry

| Planner | Success | Median ms | p95 ms | Max ms | SD ms | Mean length m | Mean heading change rad | Max curvature 1/m | Min clearance m | Mean clearance m |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| NavFn | 180/180 | 1.259 | 1.754 | 2.790 | 0.355 | 6.362 | 6.864 | 52.350 | 0.298 | 0.671 |
| Smac2D | 180/180 | 2.182 | 4.821 | 6.996 | 1.288 | 6.275 | 2.487 | 2.868 | 0.294 | 0.633 |
| Warehouse | 180/180 | 1.190 | 3.982 | 5.748 | 1.027 | 6.226 | 1.142 | 7.316 | 0.305 | 0.654 |
| WarehouseCore | 180/180 | 0.526 | 2.676 | 4.058 | 0.845 | 6.226 | 1.142 | 7.316 | 0.305 | 0.654 |
| ClearanceZero | 180/180 | 1.114 | 3.050 | 4.166 | 0.718 | 5.987 | 0.671 | 12.952 | 0.107 | 0.577 |
| ClearanceHigh | 180/180 | 1.173 | 3.703 | 6.497 | 1.172 | 6.327 | 1.197 | 5.822 | 0.308 | 0.651 |
| SmoothingOff | 180/180 | 0.864 | 3.114 | 4.941 | 0.915 | 6.417 | 5.087 | 7.854 | 0.325 | 0.640 |
| SmoothingLight | 180/180 | 1.053 | 3.241 | 5.186 | 0.962 | 6.233 | 1.146 | 6.644 | 0.305 | 0.654 |

Warehouse p95 latency was higher than NavFn.

### Gazebo navigation

| Profile | Dynamic props | Reached goal | Runs with overlap | Mean time to goal s | Mean distance m | Mean RMS cross-track cm | Max cross-track cm | Mean replans | Min footprint clearance m |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| navfn_dwb | Off | 1/1 | 0/1 | 37.175 | 7.899 | 3.237 | 4.514 | 37.000 | 0.394 |
| navfn_dwb | On | 0/1 | 1/1 | TBD | 6.018 | 184.729 | 345.079 | 51.000 | -0.087 |
| warehouse_dwb | Off | 1/1 | 0/1 | 39.407 | 7.895 | 1.541 | 2.749 | 39.000 | 0.394 |
| warehouse_dwb | On | 0/1 | 1/1 | TBD | 5.018 | 167.431 | 321.819 | 49.000 | -0.087 |
| warehouse_pp | Off | 1/1 | 0/1 | 38.176 | 7.885 | 1.521 | 2.440 | 38.000 | 0.394 |
| warehouse_pp | On | 0/1 | 1/1 | TBD | 6.655 | 233.468 | 326.704 | 96.000 | -0.087 |
| warehouse_rpp | Off | 1/1 | 0/1 | 37.622 | 7.890 | 1.853 | 2.746 | 37.000 | 0.394 |
| warehouse_rpp | On | 0/1 | 1/1 | TBD | 6.649 | 234.657 | 332.171 | 81.000 | -0.087 |

<!-- BENCHMARK_RESULTS_END -->

To update this section from collected data:

```bash
python3 src/nav_benchmarks/analysis/summarize.py --report docs/BENCHMARKS.md src/nav_benchmarks/results/*.csv
python3 src/nav_benchmarks/analysis/plot.py docs/plots src/nav_benchmarks/results/*.csv
```

## Planner plots

| Map | Path quality | Clearance and smoothing sweeps |
|---|---|---|
| Narrow aisles | [Plot](plots/planner-synthetic_narrow.png) | [Sweep](plots/planner-synthetic_narrow-sweep.png) |
| Scattered obstacles | [Plot](plots/planner-synthetic_scattered.png) | [Sweep](plots/planner-synthetic_scattered-sweep.png) |
| Maze | [Plot](plots/planner-synthetic_maze.png) | [Sweep](plots/planner-synthetic_maze-sweep.png) |
| Warehouse geometry | [Plot](plots/planner-warehouse_geometry.png) | [Sweep](plots/planner-warehouse_geometry-sweep.png) |

## Gazebo comparison plot

![Goal completion and footprint overlap in the central-aisle Gazebo trials](plots/navigation-warehouse_geometry.png)
