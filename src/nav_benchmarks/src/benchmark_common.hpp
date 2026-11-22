#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <lifecycle_msgs/srv/get_state.hpp>
#include <rclcpp/rclcpp.hpp>

namespace warehouse::bench {

using SteadyClock = std::chrono::steady_clock;
using namespace std::chrono_literals;

struct Point {
  double x;
  double y;
};

inline double distance(Point a, Point b) { return std::hypot(a.x - b.x, a.y - b.y); }

inline double distanceToSegment(Point p, Point a, Point b) {
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const double square = dx * dx + dy * dy;
  const double t =
      square > 0.0 ? std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / square, 0.0, 1.0) : 0.0;
  return distance(p, {a.x + t * dx, a.y + t * dy});
}

inline std::string csv(std::string_view field) {
  std::string result = "\"";
  for (const char ch : field) {
    result += ch;
    if (ch == '"') {
      result += ch;
    }
  }
  result += '"';
  return result;
}

inline std::string environment(const char *key) {
  const char *value = std::getenv(key);
  if (!value || *value == '\0') {
    throw std::runtime_error(std::string("Missing benchmark metadata: ") + key);
  }
  return value;
}

inline std::string metadata() {
  return csv(environment("WAREHOUSE_GIT_COMMIT")) + "," + csv(environment("ROS_DISTRO")) + "," +
         csv(environment("WAREHOUSE_HARDWARE")) + "," +
         csv(environment("WAREHOUSE_BENCH_MAP_HASH"));
}

inline void waitForActive(const rclcpp::Node::SharedPtr &node, const std::string &name) {
  using Service = lifecycle_msgs::srv::GetState;
  const auto client = node->create_client<Service>(name + "/get_state");
  const auto deadline = SteadyClock::now() + 90s;
  while (rclcpp::ok() && SteadyClock::now() < deadline) {
    if (!client->wait_for_service(500ms)) {
      continue;
    }
    auto future = client->async_send_request(std::make_shared<Service::Request>());
    if (rclcpp::spin_until_future_complete(node, future, 1s) == rclcpp::FutureReturnCode::SUCCESS &&
        future.get()->current_state.id == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
      return;
    }
    std::this_thread::sleep_for(100ms);
  }
  throw std::runtime_error(name + " did not activate");
}

inline geometry_msgs::msg::PoseStamped pose(Point p, double yaw, const rclcpp::Time &stamp) {
  geometry_msgs::msg::PoseStamped message;
  message.header.frame_id = "map";
  message.header.stamp = stamp;
  message.pose.position.x = p.x;
  message.pose.position.y = p.y;
  message.pose.orientation.z = std::sin(yaw / 2.0);
  message.pose.orientation.w = std::cos(yaw / 2.0);
  return message;
}

inline std::ofstream openCsv(const std::string &path, std::string_view header,
                             bool append = false) {
  const bool needs_header =
      !append || !std::filesystem::exists(path) || std::filesystem::file_size(path) == 0;
  std::ofstream output(path, append ? std::ios::app : std::ios::trunc);
  output.exceptions(std::ios::failbit | std::ios::badbit);
  output << std::setprecision(12);
  if (needs_header) {
    output << header << '\n';
  }
  return output;
}

} // namespace warehouse::bench
