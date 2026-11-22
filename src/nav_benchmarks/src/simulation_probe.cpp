#include "benchmark_common.hpp"
#include "nav_sim_tools/scene.hpp"

#include <functional>
#include <limits>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>

namespace warehouse::bench {
namespace {

using Odom = nav_msgs::msg::Odometry;
using Scan = sensor_msgs::msg::LaserScan;

Point point(const Odom &odom) { return {odom.pose.pose.position.x, odom.pose.pose.position.y}; }

double yaw(const Odom &odom) {
  const auto q = odom.pose.pose.orientation;
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

double rayBox(Point origin, Point direction, Point center) {
  double entry = 0.0;
  double exit = std::numeric_limits<double>::infinity();
  const auto clip = [&](double p, double d, double c, double half) {
    if (std::abs(d) < 1e-12) {
      return std::abs(p - c) <= half;
    }
    const double a = (c - half - p) / d;
    const double b = (c + half - p) / d;
    entry = std::max(entry, std::min(a, b));
    exit = std::min(exit, std::max(a, b));
    return entry <= exit;
  };
  if (clip(origin.x, direction.x, center.x, scene::kMovingBox.width_m * 0.5) &&
      clip(origin.y, direction.y, center.y, scene::kMovingBox.depth_m * 0.5)) {
    return entry;
  }
  return std::numeric_limits<double>::infinity();
}

void waitFor(const rclcpp::Node::SharedPtr &node, std::chrono::seconds wait,
             const std::function<bool()> &finished, const char *error) {
  const auto deadline = SteadyClock::now() + wait;
  while (rclcpp::ok() && SteadyClock::now() < deadline) {
    rclcpp::spin_some(node);
    if (finished()) {
      return;
    }
    std::this_thread::sleep_for(25ms);
  }
  throw std::runtime_error(error);
}

void run() {
  auto node = rclcpp::Node::make_shared(
      "warehouse_simulation_probe",
      rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time", true)}));
  const auto qos = rclcpp::SensorDataQoS();
  Odom::ConstSharedPtr robot, box;
  Scan::ConstSharedPtr scan;
  bool imu_seen = false;
  const auto robot_sub = node->create_subscription<Odom>(
      "/ground_truth/odom", qos, [&](Odom::ConstSharedPtr message) { robot = message; });
  const auto box_sub = node->create_subscription<Odom>(
      "/ground_truth/moving_box", qos, [&](Odom::ConstSharedPtr message) { box = message; });
  const auto scan_sub = node->create_subscription<Scan>(
      "/scan", qos, [&](Scan::ConstSharedPtr message) { scan = message; });
  const auto imu_sub = node->create_subscription<sensor_msgs::msg::Imu>(
      "/imu", qos, [&](sensor_msgs::msg::Imu::ConstSharedPtr message) {
        imu_seen = message->header.frame_id == "imu_link" &&
                   rclcpp::Time(message->header.stamp).nanoseconds() > 0 &&
                   std::isfinite(message->angular_velocity.z) &&
                   std::isfinite(message->linear_acceleration.z);
      });
  const auto trigger = node->create_publisher<std_msgs::msg::Bool>("/warehouse/start_dynamics", 1);
  const auto command = node->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 1);
  waitFor(
      node, 65s,
      [&] {
        return robot && box && scan && imu_seen && scan->header.frame_id == "base_scan" &&
               !scan->ranges.empty() && trigger->get_subscription_count() > 0 &&
               command->get_subscription_count() > 0;
      },
      "Missing simulation clock, LiDAR, IMU, ground truth, or bridge connection");
  const auto baseline = scan;
  if (point(*box).x < 10.0) {
    throw std::runtime_error("Moving obstacle was already active before the baseline scan");
  }

  std_msgs::msg::Bool start;
  start.data = true;
  trigger->publish(start);
  waitFor(
      node, 35s,
      [&] {
        const double age = std::abs(
            (rclcpp::Time(scan->header.stamp) - rclcpp::Time(box->header.stamp)).seconds());
        if (age > 0.18 || point(*box).x > 10.0 || scan->ranges.size() != baseline->ranges.size()) {
          return false;
        }
        const double heading = yaw(*robot);
        const auto center = point(*robot);
        const Point sensor{center.x - 0.032 * std::cos(heading),
                           center.y - 0.032 * std::sin(heading)};
        for (std::size_t i = 0; i < scan->ranges.size(); ++i) {
          const double angle =
              heading + scan->angle_min + static_cast<double>(i) * scan->angle_increment;
          const double expected = rayBox(sensor, {std::cos(angle), std::sin(angle)}, point(*box));
          const double measured = scan->ranges[i];
          if (std::isfinite(expected) && std::isfinite(measured) &&
              std::abs(expected - measured) < 0.14 && baseline->ranges[i] > measured + 0.20) {
            return true;
          }
        }
        return false;
      },
      "No LiDAR return matched the published moving-box geometry");
  const auto initial = point(*robot);
  const auto began = node->now();
  waitFor(
      node, 12s,
      [&] {
        geometry_msgs::msg::Twist message;
        const bool elapsed = (node->now() - began).seconds() >= 1.3;
        message.linear.x = elapsed ? 0.0 : 0.12;
        command->publish(message);
        return elapsed && distance(initial, point(*robot)) > 0.08;
      },
      "The robot did not move in response to the teleop velocity command");
  RCLCPP_INFO(node->get_logger(), "LiDAR saw the moving box, IMU updated, and the robot moved");
}

} // namespace
} // namespace warehouse::bench

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    warehouse::bench::run();
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("simulation_probe"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
}
