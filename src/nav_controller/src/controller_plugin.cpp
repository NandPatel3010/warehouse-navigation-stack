#include "nav_controller/controller_core.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <mutex>
#include <utility>

#include "nav2_core/controller.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_filters/filter_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "std_msgs/msg/header.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace warehouse::controller {

/** Transform Nav2 paths into the rolling costmap frame and check a circular footprint. */
class ControllerPlugin final : public nav2_core::Controller {
public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent, std::string name,
                 std::shared_ptr<tf2_ros::Buffer> tf,
                 std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override {
    tf_ = std::move(tf);
    costmap_ = std::move(costmap);
    const auto node = parent.lock();
    const auto parameter = [&](const auto &key, double value) {
      const auto full_key = name + "." + key;
      if (!node->has_parameter(full_key)) {
        node->declare_parameter(full_key, value);
      }
      return node->get_parameter(full_key).as_double();
    };
    options_.min_lookahead_m = parameter("min_lookahead_m", options_.min_lookahead_m);
    options_.max_lookahead_m = parameter("max_lookahead_m", options_.max_lookahead_m);
    options_.lookahead_time_s = parameter("lookahead_time_s", options_.lookahead_time_s);
    options_.max_linear_m_s = parameter("max_linear_m_s", options_.max_linear_m_s);
    options_.max_angular_rad_s = parameter("max_angular_rad_s", options_.max_angular_rad_s);
    options_.max_linear_accel_m_s2 =
        parameter("max_linear_accel_m_s2", options_.max_linear_accel_m_s2);
    options_.max_angular_accel_rad_s2 =
        parameter("max_angular_accel_rad_s2", options_.max_angular_accel_rad_s2);
    options_.max_lateral_accel_m_s2 =
        parameter("max_lateral_accel_m_s2", options_.max_lateral_accel_m_s2);
    options_.goal_slowdown_m = parameter("goal_slowdown_m", options_.goal_slowdown_m);
    options_.goal_position_tolerance_m =
        parameter("goal_position_tolerance_m", options_.goal_position_tolerance_m);
    options_.goal_yaw_tolerance_rad =
        parameter("goal_yaw_tolerance_rad", options_.goal_yaw_tolerance_rad);
    options_.rotate_threshold_rad =
        parameter("rotate_threshold_rad", options_.rotate_threshold_rad);
    options_.heading_gain_per_s = parameter("heading_gain_per_s", options_.heading_gain_per_s);
    options_.collision_horizon_s = parameter("collision_horizon_s", options_.collision_horizon_s);
    options_.collision_step_s = parameter("collision_step_s", options_.collision_step_s);
    options_.collision_slowdown_factor =
        parameter("collision_slowdown_factor", options_.collision_slowdown_factor);
    options_.max_path_search_m = parameter("max_path_search_m", options_.max_path_search_m);
    footprint_radius_m_ = parameter("footprint_radius_m", 0.105);
    transform_timeout_s_ = parameter("transform_timeout_s", 0.10);
    control_period_s_ = 1.0 / node->get_parameter("controller_frequency").as_double();
    if (!(footprint_radius_m_ > 0) || !std::isfinite(footprint_radius_m_) ||
        !(transform_timeout_s_ > 0) || !std::isfinite(transform_timeout_s_) ||
        !(control_period_s_ > 0) || !std::isfinite(control_period_s_)) {
      throw nav2_core::ControllerException("Invalid footprint, transform timeout, or frequency");
    }
    validate(options_);
    speed_limit_m_s_.store(options_.max_linear_m_s);
    rclcpp::QoS qos(1);
    local_path_ = node->create_publisher<nav_msgs::msg::Path>("warehouse_local_path", qos);
  }

  void cleanup() override {
    reset();
    tf_.reset();
    costmap_.reset();
    local_path_.reset();
  }
  void activate() override { local_path_->on_activate(); }
  void deactivate() override { local_path_->on_deactivate(); }

  void setPlan(const nav_msgs::msg::Path &path) override {
    path_ = path;
    segment_ = 0;
  }

  void reset() override {
    path_ = nav_msgs::msg::Path{};
    segment_ = 0;
  }

  void setSpeedLimit(const double &limit, const bool &percentage) override {
    if (limit == nav2_costmap_2d::NO_SPEED_LIMIT) {
      speed_limit_m_s_.store(options_.max_linear_m_s);
    } else {
      const double maximum = percentage ? options_.max_linear_m_s * limit / 100.0 : limit;
      speed_limit_m_s_.store(std::clamp(maximum, 0.0, options_.max_linear_m_s));
    }
  }

  geometry_msgs::msg::TwistStamped
  computeVelocityCommands(const geometry_msgs::msg::PoseStamped &pose,
                          const geometry_msgs::msg::Twist &velocity,
                          nav2_core::GoalChecker *) override {
    if (path_.poses.empty()) {
      throw nav2_core::InvalidPath("Warehouse controller received an empty path");
    }
    auto *map = costmap_->getCostmap();
    const auto frame = costmap_->getGlobalFrameID();
    geometry_msgs::msg::PoseStamped robot_pose = pose;
    geometry_msgs::msg::TransformStamped transform;
    const bool transform_path = path_.header.frame_id != frame;
    try {
      if (pose.header.frame_id != frame) {
        robot_pose = tf_->transform(pose, frame, tf2::durationFromSec(transform_timeout_s_));
      }
      if (transform_path) {
        transform = tf_->lookupTransform(frame, path_.header.frame_id, tf2::TimePointZero,
                                         tf2::durationFromSec(transform_timeout_s_));
      }
    } catch (const tf2::TransformException &error) {
      throw nav2_core::ControllerTFError(error.what());
    }

    std::vector<Point> path;
    path.reserve(path_.poses.size());
    double goal_yaw = 0.0;
    for (const auto &source : path_.poses) {
      auto target = source;
      if (transform_path) {
        tf2::doTransform(source, target, transform);
      }
      path.push_back({target.pose.position.x, target.pose.position.y});
      goal_yaw = tf2::getYaw(target.pose.orientation);
    }
    const Pose robot{{robot_pose.pose.position.x, robot_pose.pose.position.y},
                     tf2::getYaw(robot_pose.pose.orientation)};
    auto options = options_;
    options.max_linear_m_s = speed_limit_m_s_.load();
    geometry_msgs::msg::TwistStamped message;
    message.header = pose.header;
    message.header.frame_id = costmap_->getBaseFrameID();
    if (options.max_linear_m_s == 0.0) {
      return message;
    }

    Command result{};
    {
      const std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map->getMutex());
      const double res = map->getResolution();
      options.collision_step_s = std::min(options.collision_step_s, res / options.max_linear_m_s);
      const double radius =
          footprint_radius_m_ + options.max_linear_m_s * options.collision_step_s * 0.5;
      result = compute(path, goal_yaw, robot, {velocity.linear.x, velocity.angular.z}, segment_,
                       control_period_s_, options, [&](const Pose &future) {
                         return footprintBlocked(*map, future.position, radius);
                       });
    }
    segment_ = result.segment;
    if (result.blocked) {
      // Nav2 publishes zero and reports failure when its controller patience expires.
      throw nav2_core::NoValidControl("Predicted footprint collision on the pursuit arc");
    }
    message.twist.linear.x = result.velocity.linear_m_s;
    message.twist.angular.z = result.velocity.angular_rad_s;
    publishArc(robot_pose.header, robot, result.velocity, options);
    return message;
  }

private:
  /** Exact circle-to-cell-square overlap, using lethal and unknown cells. */
  static bool footprintBlocked(const nav2_costmap_2d::Costmap2D &map, Point point, double radius) {
    unsigned int first_x, first_y, last_x, last_y;
    if (!map.worldToMap(point.x - radius, point.y - radius, first_x, first_y) ||
        !map.worldToMap(point.x + radius, point.y + radius, last_x, last_y)) {
      return true;
    }
    const double res = map.getResolution();
    for (unsigned int y = first_y; y <= last_y; ++y) {
      for (unsigned int x = first_x; x <= last_x; ++x) {
        if (map.getCost(x, y) < nav2_costmap_2d::LETHAL_OBSTACLE) {
          continue;
        }
        double cx, cy;
        map.mapToWorld(x, y, cx, cy);
        const double dx = std::max(std::abs(point.x - cx) - res * 0.5, 0.0);
        const double dy = std::max(std::abs(point.y - cy) - res * 0.5, 0.0);
        if (dx * dx + dy * dy <= radius * radius) {
          return true;
        }
      }
    }
    return false;
  }

  void publishArc(const std_msgs::msg::Header &header, Pose start, Velocity command,
                  const Options &options) {
    nav_msgs::msg::Path arc;
    arc.header = header;
    const double required = std::ceil(options.collision_horizon_s / options.collision_step_s);
    if (!std::isfinite(required) || required >= std::numeric_limits<int>::max()) {
      return;
    }
    const int steps = static_cast<int>(required);
    for (int i = 0; i <= steps; ++i) {
      const double t = std::min(i * options.collision_step_s, options.collision_horizon_s);
      const auto state = advance(start, command, t);
      geometry_msgs::msg::PoseStamped pose;
      pose.header = header;
      pose.pose.position.x = state.position.x;
      pose.pose.position.y = state.position.y;
      tf2::Quaternion rotation;
      rotation.setRPY(0.0, 0.0, state.yaw_rad);
      pose.pose.orientation = tf2::toMsg(rotation);
      arc.poses.push_back(pose);
    }
    local_path_->publish(arc);
  }

  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr local_path_;
  nav_msgs::msg::Path path_;
  std::size_t segment_ = 0;
  Options options_;
  double footprint_radius_m_ = 0.0;
  double transform_timeout_s_ = 0.0;
  double control_period_s_ = 0.0;
  std::atomic<double> speed_limit_m_s_{0.0};
};

} // namespace warehouse::controller

PLUGINLIB_EXPORT_CLASS(warehouse::controller::ControllerPlugin, nav2_core::Controller)
