#include "nav_controller/controller_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace warehouse::controller {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kEpsilon = 1e-9;

double distance(Point a, Point b) { return std::hypot(a.x - b.x, a.y - b.y); }

Point interpolate(Point a, Point b, double t) {
  return {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t};
}

double angle(double a) { return std::remainder(a, 2.0 * kPi); }

Velocity limit(Velocity target, Velocity measured, double dt_s, const Options &o) {
  const auto axis = [dt_s](double desired, double current, double rate, double lower,
                           double upper) {
    const double change = rate * dt_s;
    return std::clamp(std::clamp(desired, current - change, current + change), lower, upper);
  };
  return {
      axis(target.linear_m_s, measured.linear_m_s, o.max_linear_accel_m_s2, 0.0, o.max_linear_m_s),
      axis(target.angular_rad_s, measured.angular_rad_s, o.max_angular_accel_rad_s2,
           -o.max_angular_rad_s, o.max_angular_rad_s)};
}

bool arcIsClear(Pose robot, Velocity command, const Options &o,
                const std::function<bool(const Pose &)> &in_collision) {
  const double horizon =
      std::max(o.collision_horizon_s, std::abs(command.linear_m_s) / o.max_linear_accel_m_s2);
  const double required = std::ceil(horizon / o.collision_step_s);
  if (!std::isfinite(required) || required >= std::numeric_limits<int>::max()) {
    return false;
  }
  const int steps = static_cast<int>(required);
  for (int i = 0; i < steps; ++i) {
    const double t = i * o.collision_step_s;
    if (in_collision(advance(robot, command, t))) {
      return false;
    }
  }
  return !in_collision(advance(robot, command, horizon));
}

} // namespace

Target selectLookahead(const std::vector<Point> &path, Point position, std::size_t first_segment,
                       double lookahead_m, double max_search_m) {
  if (path.empty()) {
    throw std::invalid_argument("Pure Pursuit requires at least one point");
  }
  if (path.size() == 1) {
    return {path.front(), 0, 0.0};
  }
  first_segment = std::min(first_segment, path.size() - 2);
  std::size_t segment = first_segment;
  Point nearest = path[first_segment];
  double best_distance = std::numeric_limits<double>::infinity();
  double searched = 0.0;
  for (std::size_t i = first_segment; i + 1 < path.size() && searched <= max_search_m; ++i) {
    const Point a = path[i];
    const Point b = path[i + 1];
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double length_squared = dx * dx + dy * dy;
    const double projection =
        length_squared > kEpsilon
            ? ((position.x - a.x) * dx + (position.y - a.y) * dy) / length_squared
            : 0.0;
    const Point candidate = interpolate(a, b, std::clamp(projection, 0.0, 1.0));
    const double offset = distance(position, candidate);
    if (offset < best_distance) {
      nearest = candidate;
      segment = i;
      best_distance = offset;
    }
    searched += std::sqrt(length_squared);
  }
  Point target = path.back();
  bool found_target = false;
  double remaining_m = 0.0;
  Point previous = nearest;
  for (std::size_t i = segment + 1; i < path.size(); ++i) {
    const double length = distance(previous, path[i]);
    if (!found_target && length > kEpsilon && remaining_m + length >= lookahead_m) {
      target = interpolate(previous, path[i], (lookahead_m - remaining_m) / length);
      found_target = true;
    }
    remaining_m += length;
    previous = path[i];
  }
  return {target, segment, remaining_m};
}

Pose advance(Pose start, Velocity velocity, double dt_s) {
  const double rotation = velocity.angular_rad_s * dt_s;
  const double heading = start.yaw_rad + rotation / 2.0;
  const double half = rotation / 2.0;
  const double sinc = std::abs(half) < kEpsilon ? 1.0 : std::sin(half) / half;
  const double length = velocity.linear_m_s * dt_s * sinc;
  return {{start.position.x + length * std::cos(heading),
           start.position.y + length * std::sin(heading)},
          angle(start.yaw_rad + rotation)};
}

void validate(const Options &o) {
  for (const double value :
       {o.min_lookahead_m, o.max_lookahead_m, o.lookahead_time_s, o.max_linear_m_s,
        o.max_angular_rad_s, o.max_linear_accel_m_s2, o.max_angular_accel_rad_s2,
        o.max_lateral_accel_m_s2, o.goal_slowdown_m, o.goal_position_tolerance_m,
        o.goal_yaw_tolerance_rad, o.rotate_threshold_rad, o.heading_gain_per_s,
        o.collision_horizon_s, o.collision_step_s, o.collision_slowdown_factor,
        o.max_path_search_m}) {
    if (!(value > 0) || !std::isfinite(value)) {
      throw std::invalid_argument("Pure Pursuit options must be finite and positive");
    }
  }
  if (o.min_lookahead_m > o.max_lookahead_m || o.collision_slowdown_factor >= 1 ||
      o.collision_step_s > o.collision_horizon_s || o.rotate_threshold_rad >= kPi ||
      o.goal_yaw_tolerance_rad >= kPi / 2.0) {
    throw std::invalid_argument("Inconsistent Pure Pursuit parameter bounds");
  }
}

Command compute(const std::vector<Point> &path, double goal_yaw_rad, Pose robot, Velocity measured,
                std::size_t first_segment, double dt_s, const Options &o,
                const std::function<bool(const Pose &)> &in_collision) {
  if (!(dt_s > 0.0) || !std::isfinite(dt_s) || !std::isfinite(measured.linear_m_s) ||
      !std::isfinite(measured.angular_rad_s)) {
    return {{}, first_segment, true};
  }
  const double lookahead_m = std::clamp(std::abs(measured.linear_m_s) * o.lookahead_time_s,
                                        o.min_lookahead_m, o.max_lookahead_m);
  const auto target =
      selectLookahead(path, robot.position, first_segment, lookahead_m, o.max_path_search_m);
  const double goal_distance_m = distance(path.back(), robot.position);
  const auto pursue = [&](const Target &carrot) -> Velocity {
    if (goal_distance_m <= o.goal_position_tolerance_m) {
      const double error = angle(goal_yaw_rad - robot.yaw_rad);
      if (std::abs(error) > o.goal_yaw_tolerance_rad) {
        return {0.0, o.heading_gain_per_s * error};
      }
      return {};
    }
    const double dx = carrot.point.x - robot.position.x;
    const double dy = carrot.point.y - robot.position.y;
    const double heading_error = angle(std::atan2(dy, dx) - robot.yaw_rad);
    if (std::abs(heading_error) >= o.rotate_threshold_rad) {
      return {0.0, o.heading_gain_per_s * heading_error};
    }
    const double length_squared = dx * dx + dy * dy;
    const double lateral = -std::sin(robot.yaw_rad) * dx + std::cos(robot.yaw_rad) * dy;
    const double curvature = length_squared > kEpsilon ? 2.0 * lateral / length_squared : 0.0;
    const double curvature_speed =
        std::sqrt(o.max_lateral_accel_m_s2 / std::max(kEpsilon, std::abs(curvature)));
    const double angular_speed = o.max_angular_rad_s / std::max(kEpsilon, std::abs(curvature));
    const double goal_scale =
        std::min(1.0, std::max(goal_distance_m, carrot.remaining_m) / o.goal_slowdown_m);
    const double speed = std::min({o.max_linear_m_s * goal_scale, curvature_speed, angular_speed});
    return {speed, speed * curvature};
  };
  const auto command = limit(pursue(target), measured, dt_s, o);
  if (arcIsClear(robot, command, o, in_collision)) {
    return {command, target.segment, false};
  }
  const double factor = o.collision_slowdown_factor;
  const auto slow =
      limit({command.linear_m_s * factor, command.angular_rad_s * factor}, measured, dt_s, o);
  if (arcIsClear(robot, slow, o, in_collision)) {
    return {slow, target.segment, false};
  }

  // Follow the near leg of a bend when the usual pursuit arc cuts across it.
  if (goal_distance_m > o.goal_position_tolerance_m) {
    const auto near = selectLookahead(path, robot.position, target.segment, lookahead_m * 0.5,
                                      o.max_path_search_m);
    const auto desired = pursue(near);
    const auto tight =
        limit({desired.linear_m_s * factor, desired.angular_rad_s * factor}, measured, dt_s, o);
    if (arcIsClear(robot, tight, o, in_collision)) {
      return {tight, near.segment, false};
    }

    // Align with the near leg before translating into a tight turn.
    const double dx = near.point.x - robot.position.x;
    const double dy = near.point.y - robot.position.y;
    const double error = angle(std::atan2(dy, dx) - robot.yaw_rad);
    constexpr double alignment_tolerance_rad = 0.10;
    if (std::hypot(dx, dy) > kEpsilon && std::abs(error) > alignment_tolerance_rad) {
      const auto pivot = limit({0.0, o.heading_gain_per_s * error}, measured, dt_s, o);
      if (arcIsClear(robot, pivot, o, in_collision)) {
        return {pivot, near.segment, false};
      }
    }
  }
  return {{0.0, 0.0}, target.segment, true};
}

} // namespace warehouse::controller
