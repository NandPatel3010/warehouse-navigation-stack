#pragma once

#include <cstddef>
#include <functional>
#include <vector>

namespace warehouse::controller {

struct Point {
  double x;
  double y;
};

struct Pose {
  Point position;
  double yaw_rad;
};

struct Velocity {
  double linear_m_s;
  double angular_rad_s;
};

struct Options {
  double min_lookahead_m = 0.25;
  double max_lookahead_m = 0.8;
  double lookahead_time_s = 1.5;
  double max_linear_m_s = 0.22;
  double max_angular_rad_s = 1.8;
  double max_linear_accel_m_s2 = 0.6;
  double max_angular_accel_rad_s2 = 2.5;
  double max_lateral_accel_m_s2 = 0.30;
  double goal_slowdown_m = 0.65;
  double goal_position_tolerance_m = 0.12;
  double goal_yaw_tolerance_rad = 0.20;
  double rotate_threshold_rad = 0.85;
  double heading_gain_per_s = 2.0;
  double collision_horizon_s = 1.0;
  double collision_step_s = 0.05;
  double collision_slowdown_factor = 0.5;
  double max_path_search_m = 2.0;
};

struct Target {
  Point point;
  std::size_t segment;
  double remaining_m;
};

struct Command {
  Velocity velocity;
  std::size_t segment;
  bool blocked;
};

/** Project onto the nearest eligible path segment, then walk lookahead metres along the polyline.
 */
[[nodiscard]] Target selectLookahead(const std::vector<Point> &path, Point position,
                                     std::size_t first_segment, double lookahead_m,
                                     double max_search_m);

/** Constant-twist unicycle integration, in the same frame as start. */
[[nodiscard]] Pose advance(Pose start, Velocity velocity, double dt_s);

/** Compute one Pure Pursuit update. The footprint predicate receives poses in the path frame.
 *  A blocked command is zero even when an emergency stop exceeds nominal acceleration limits.
 */
[[nodiscard]] Command compute(const std::vector<Point> &path, double goal_yaw_rad, Pose robot,
                              Velocity measured, std::size_t first_segment, double dt_s,
                              const Options &options,
                              const std::function<bool(const Pose &)> &in_collision);

/** Validate controller parameter ranges before starting the control loop. */
void validate(const Options &options);

} // namespace warehouse::controller
