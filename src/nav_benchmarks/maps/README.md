# Map inputs

Save the SLAM Toolbox surveys as `warehouse_slam.yaml` plus `warehouse_slam.pgm` and
`maze_slam.yaml` plus `maze_slam.pgm`. Commit the original map saver output after a visual
inspection in RViz2. Record the map-to-world registration used for navigation in the benchmark
notes. Both surveyed maps are currently TBD.

`generate_fixtures` generates the seeded narrow, scattered, and maze-like synthetic maps.
It also builds a map directly from the warehouse geometry for integration tests. Benchmark A
uses the synthetic maps and the surveyed maps. The geometry fixture is for CI bringup.
