# Design

## Runtime data flow

Gazebo simulates the TurtleBot3 Burger and the box geometry. The bridge publishes simulated time,
the planar scan, the IMU, the wheel odometry, and joint states. Robot State Publisher supplies the
robot's joint and sensor transforms. The stock Burger publishes its own odometry TF on Gazebo
transport. The bridge omits that topic, so only the EKF publishes the corresponding ROS transform.

```mermaid
flowchart TD
  G["Gazebo and TurtleBot3"] -->|scan and IMU| B["ros_gz bridge"]
  G -->|wheel odometry| B
  B -->|odometry and gyro| E["robot_localization EKF"]
  B -->|LaserScan| M["SLAM Toolbox or AMCL"]
  M -->|map to odom| N["Nav2 servers"]
  E -->|odom to base_footprint| N
  B -->|LaserScan| N
  N --> P["A* planner plugin"]
  N --> C["Pure Pursuit plugin"]
  C -->|velocity via Nav2 and bridge| G
```

The planar TF chain is `map → odom → base_footprint → base_link → sensor frames`. The upstream
fixed base joint puts the footprint frame on the planar odometry chain and preserves the supplied
sensor geometry. The wheel speed constrains longitudinal velocity, the nonholonomic lateral
velocity measurement constrains lateral drift, and IMU angular velocity contributes yaw rate.
Planar integration can still drift. The EKF does not use the Gazebo pose. SLAM Toolbox builds the
map during teleoperation. AMCL uses a saved occupancy grid during navigation, so repeat runs can
start on the same fixed map with a deliberate initial-pose estimate. SLAM Toolbox localization
would require preserving and loading the pose graph and adds machinery for a fixed-map experiment.

The world plugin publishes robot position and prop positions on the `/ground_truth/*` topics.
Benchmark subscribers use those poses to evaluate behavior after localization and planning.
The simulator dynamics run on simulation time, seeded independently of route condition. The
moving box oscillates across the southern aisle and the blocker enters a central cross aisle.
The props move from parked positions. Their Gazebo geometry supplies visual and collision
surfaces.

## Global planner

`planner_core` receives a flat grid encoding the current **inflated** costmap. The wrapper copies
it under the Nav2 costmap lock, releases the lock, converts start and goal into grid-relative
metres, and calls the core. A snapshot simplifies consistency and lets costmap updates resume
while planning, at the cost of a copy and the possibility that live obstacles have since moved.

For an edge from cell (u) to (v), the discrete search minimizes

```math
c(u,v) = d(u,v) \left(w_{\mathrm{length}} + w_{\mathrm{clearance}}\,
\frac{C(v)}{252}\right).
```

Here (d) is the neighbour displacement in metres, and (C) is the inflation cost of the
destination. The heuristic is the shortest possible obstacle-free octile distance times the
positive length weight. For horizontal and vertical differences (d_x,d_y) in cells and
resolution (r),

```math
h = w_{\mathrm{length}} r
\left[\max(d_x,d_y)+(\sqrt{2}-1)\min(d_x,d_y)\right].
```

Removing obstacles and nonnegative penalties can only reduce route cost. Octile distance is a
metric on the obstacle-free eight-connected lattice, so its triangle inequality also gives
consistency on every permitted edge. A popped cell can therefore be closed while preserving the
optimal **discrete** path cost under the configured weights. Dijkstra exercises this property
independently in tests. A heading penalty would need a different state for each incoming heading.
A* was chosen to exploit a goal-directed lower bound with this simple state. Theta* would make
visibility checks and continuous edge costs part of the search. This implementation performs
visibility checks after the discrete shortest-path calculation.

The core rejects inscribed or lethal cells, applies the configured unknown-cell policy, and
forbids diagonal steps between blocked side neighbours. It can snap invalid in-bounds endpoints
within a configured radius. Failed searches distinguish unreachable, invalid endpoints,
cancellation, and timeouts. It uses flat arrays for (g), parents and closed states, with a binary
heap and lazy stale entries. Allocation can still occur if the heap grows beyond its reservation.
A monotonic wall-clock budget and the cancellation predicate are checked throughout the core.
The wrapper's costmap snapshot and ROS serialization are outside the core budget.

Shortcutting uses a grid traversal that rejects collisions and caps the maximum inflated-cell
cost at the maximum on the replaced section. Smoothing pulls interior vertices toward their
neighbours and their positions before smoothing. A candidate must clear both adjoining segments
and must respect their previous maximum cost. Arc-length resampling prefers fixed spacing, with
a corner-preserving fallback when a chord would intersect an obstacle. The fallback bounds the
step size. A final collision check covers the returned segments. The wrapper stamps the path,
aligns intermediate headings to the next segment, and preserves the requested terminal heading.
The resulting continuous path can differ in length, curvature and objective value from the
discrete optimum.

## Local controller

`controller_core` projects the robot onto a forward window of the existing path. It advances
along that path by a lookahead distance proportional to speed, clamped between the configured
bounds. If the target has lateral offset (y_r) and squared distance (L^2=x_r^2+y_r^2) in the
robot frame, the pursuit circle has curvature `2*y_r/L^2`, and the angular command is
`linear_velocity * curvature`. Linear speed is bounded by the speed filter, curvature-derived
lateral acceleration and angular velocity constraints, and the slowdown as the robot approaches
the goal. Separate nominal acceleration limits apply to each command component. Large heading
error switches to rotation, including at the terminal pose. A hard speed limit or blocked command
can override nominal ramping.

The wrapper transforms the path into the rolling costmap frame. The core integrates constant
twist along an arc and asks the wrapper to test a disk against lethal and unknown cell squares.
It tests the nominal command and a slower acceleration-limited candidate. The sampling interval
is tightened for the costmap resolution and the disk includes a margin for the distance advanced
between samples. A blocked command is zero in the core; the adapter throws `NoValidControl` so
Nav2 can publish zero during controller patience and signal failure when patience expires.
This is a finite-horizon prediction over the currently observed map. It does not model future
obstacle motion, actuator response delay, or tire slip.

Pure Pursuit is easy to inspect and supports direct math tests for differential drive. DWB
samples velocity commands and scores local trajectories, and MPPI samples simulated control
sequences. Those approaches add tunables and can choose alternative local trajectories.
WarehousePP follows the supplied global path. The BT runs global replanning while following
and retries after a transient failure. Both global and local obstacle layers get the scan, so
the global planner can route via another aisle as the local controller slows or stops.

## Scope and limits

Unknown map treatment, footprint and inflation, and pose estimates all affect whether a route
is traversable. The disk approximation and finite scan height are less expressive than full
robot geometry. Tight turns can expose controller lag or resampling artifacts. The setup uses
stock TurtleBot3 physics and sensor models. A* and Pure Pursuit are standard algorithms; the
cores, Nav2 adapters, scene logic, and benchmark harnesses are this project's implementation.
ROS, Nav2, the simulator, robot model, EKF, and mapping/localization come from existing packages.
