# Interview notes

| Question | Answer |
|---|---|
| What did you write? | The C++ planner and controller cores, their Nav2 plugins, the Gazebo scene system, fixture generators, tests, and experiment runners. Nav2, Gazebo, TurtleBot3, SLAM Toolbox, AMCL, and robot_localization are upstream. |
| Why is the planner heuristic admissible? | Octile distance is the cheapest obstacle-free lattice traversal. The heuristic adds only the positive distance term, while obstacle constraints and nonnegative inflation penalties can only raise that bound. |
| Is the heuristic consistent? | Yes. Octile distance obeys the triangle inequality on every valid edge, and the corresponding edge cost is at least its length term. |
| Why A* over Dijkstra? | Dijkstra expands by cost-to-come. A* can avoid expanding states that have a low cost-to-come but are far from the goal. The tests use Dijkstra as an independent shortest-path reference. |
| Why separate shortcutting from A*? | A small fixed-neighbour search keeps costs simple to reason about. A collision-checked post-pass gives longer direct segments without changing the discrete search guarantee. |
| What if you added a penalty for steering? | The future cost would depend on incoming direction. I would include heading in the search state and would expect more states, memory, and compute. |
| What does inflation do to optimality? | It changes the graph objective. A route with more travel distance can have lower weighted cost if it traverses cells with lower inflation penalties. |
| Why use the octile heuristic over Manhattan? | Diagonals cost less than two orthogonal moves. Manhattan can overestimate on this eight-connected grid. |
| Can the planner squeeze through corner contacts? | It rejects a diagonal when either orthogonal neighbour is blocked. The segment checks also examine cells touched at simultaneous grid crossings. |
| How do you keep a smoother from cutting a corner? | Each shortcut or moved vertex must pass continuous grid-segment checks. The final resampled segments are checked again, and the fallback preserves the corner vertices. |
| Is the smoothed path globally optimal? | The proof covers the discrete path before post-processing. The smoother and resampler deliberately change the geometry after that calculation. |
| How does the planner behave on unknown cells? | Defaults reject them. Allowing unknown treats those cells as traversable with a high penalty. Out-of-map cells are blocked. |
| What is copied under the costmap lock? | The map dimensions, origin, resolution, and byte grid. Search runs after the lock is released so costmap updates can continue. |
| How do timeouts and cancellation differ? | The core checks a steady-clock budget and a Nav2-supplied cancellation predicate. The wrapper maps each outcome to its corresponding Nav2 exception. |
| Why Pure Pursuit for a differential-drive robot? | The robot can command linear and angular velocity. The controller derives curvature from a target in the body frame, then uses angular velocity equal to speed times curvature. |
| How do you pick the target? | Project onto the nearest eligible polyline segment within a forward search window, then interpolate a point ahead along the path by a speed-dependent distance. |
| What happens on a sharp turn at higher speed? | Curvature bounds lower linear speed. High heading error triggers rotation. Acceleration limiting can delay the transition and is a reason to inspect tight-turn plots. |
| How do you check for a forward collision? | Integrate the unicycle arc, then test the predicted disk against lethal or unknown cell squares. If both nominal and slower candidates overlap, Nav2 receives a no-valid-control signal. |
| How do you go around a box? | LiDAR marks the obstacle in both costmaps. The local controller follows its plan safely or stops, and the behavior tree requests an updated global path through available space. |
| Why benchmark against Regulated Pure Pursuit? | It shares the same basic geometry, with established velocity regulation and collision heuristics. With the same global planner, the comparison isolates controller behavior more closely. |
| Why use AMCL after mapping? | It works directly from the fixed occupancy grid used for repeat runs. SLAM Toolbox builds that grid during a separate survey. |
| Which nodes own the transforms? | SLAM or AMCL owns map to odom. The EKF owns odom to base_footprint. Robot State Publisher serves the upstream robot's base and sensor transforms. |
| What is your collision metric? | Entry into geometric overlap between a robot disk and the warehouse or tracked dynamic rectangles. Grazing physics contacts can differ. |
| How do you compare latency fairly? | The three Nav2 plugins see identical seeded pairs and static inflation settings through the same action interface. Order rotates, warm-ups are excluded, and core-only timing is kept as a separate diagnostic. |
| Is your planner faster than NavFn? | TBD. The benchmark collects median, p95, max and spread. The core timer can help isolate overhead from snapshotting and the action path. |
| Which results can you put on a resume? | Only results supported by committed CSVs, runner code and enough provenance to reproduce the comparison. Metrics are TBD until those runs exist. |
