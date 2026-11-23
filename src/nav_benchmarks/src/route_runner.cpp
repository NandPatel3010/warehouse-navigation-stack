#include "benchmark_common.hpp"
#include "nav_sim_tools/scene.hpp"

#include <limits>
#include <optional>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>

namespace warehouse::bench {
namespace {

using Action = nav2_msgs::action::NavigateToPose;
using Odom = nav_msgs::msg::Odometry;

struct Registration {
  Point offset;
  double yaw_rad;

  Point toMap(Point world) const {
    return {offset.x + std::cos(yaw_rad) * world.x - std::sin(yaw_rad) * world.y,
            offset.y + std::sin(yaw_rad) * world.x + std::cos(yaw_rad) * world.y};
  }
};

struct Sample {
  Point point;
  double stamp_s;
};

struct Route {
  std::string id;
  std::string profile;
  bool dynamic;
  unsigned seed;
  Point start;
  double start_yaw;
  Point goal;
  double goal_yaw;
  Registration registration;
  std::string tree;
  int timeout_s;
};

double number(const char *value) {
  std::size_t end = 0;
  const double parsed = std::stod(value, &end);
  if (value[end] != '\0' || !std::isfinite(parsed)) {
    throw std::invalid_argument(std::string("Invalid numeric argument: ") + value);
  }
  return parsed;
}

Sample asSample(const Odom &odom) {
  return {{odom.pose.pose.position.x, odom.pose.pose.position.y},
          rclcpp::Time(odom.header.stamp).seconds()};
}

double boxClearance(Point p, const scene::Box &box, Point center) {
  constexpr double robot_radius_m = 0.125;
  const double dx = std::max(std::abs(p.x - center.x) - box.width_m * 0.5, 0.0);
  const double dy = std::max(std::abs(p.y - center.y) - box.depth_m * 0.5, 0.0);
  return std::hypot(dx, dy) - robot_radius_m;
}

class Observations {
public:
  Observations(const rclcpp::Node::SharedPtr &node, const Route &route)
      : registration_(route.registration), start_(route.start), goal_(route.goal) {
    const auto qos = rclcpp::SensorDataQoS();
    robot_sub_ = node->create_subscription<Odom>("/ground_truth/odom", qos,
                                                 [this](Odom::ConstSharedPtr msg) { robot(*msg); });
    moving_sub_ = node->create_subscription<Odom>(
        "/ground_truth/moving_box", qos,
        [this](Odom::ConstSharedPtr msg) { moving_ = asSample(*msg); });
    blocking_sub_ = node->create_subscription<Odom>(
        "/ground_truth/blocking_box", qos,
        [this](Odom::ConstSharedPtr msg) { blocking_ = asSample(*msg); });
    scan_sub_ = node->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", qos, [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
          scan_seen_ = !msg->ranges.empty();
        });
    path_sub_ = node->create_subscription<nav_msgs::msg::Path>(
        "/plan", qos, [this](nav_msgs::msg::Path::ConstSharedPtr msg) {
          if (!active_ || msg->poses.empty()) {
            return;
          }
          ++plans_;
          path_.clear();
          path_.reserve(msg->poses.size());
          for (const auto &p : msg->poses) {
            path_.push_back({p.pose.position.x, p.pose.position.y});
          }
        });
  }

  [[nodiscard]] bool ready(bool dynamic) const {
    return scan_seen_ && robot_ && (!dynamic || (moving_ && blocking_));
  }

  [[nodiscard]] Point position() const { return robot_.value().point; }
  [[nodiscard]] bool measured() const { return previous_.has_value() && plans_ > 0; }
  [[nodiscard]] bool detoured() const {
    return blocker_seen_ && detour_m_ > 1.0 && plans_ > 1 && collisions_ == 0;
  }

  void begin() { active_ = true; }

  void report(std::ostream &out) const {
    const auto replans = plans_ > 0 ? plans_ - 1 : 0;
    out << ',' << collisions_ << ',' << distance_m_ << ',';
    if (track_samples_ > 0) {
      out << 100.0 * std::sqrt(track_squared_ / track_samples_) << ',' << 100.0 * track_max_m_;
    } else {
      out << ',';
    }
    out << ',' << replans << ',';
    if (previous_) {
      out << minimum_m_;
    }
    out << ',' << track_samples_ << ',' << dynamic_samples_ << ',' << blocker_seen_ << '\n';
  }

private:
  void robot(const Odom &odom) {
    const Sample sample = asSample(odom);
    robot_ = sample;
    if (!active_ || (previous_ && sample.stamp_s <= previous_->stamp_s)) {
      return;
    }
    if (previous_) {
      distance_m_ += distance(sample.point, previous_->point);
    }
    previous_ = sample;
    detour_m_ = std::max(detour_m_, distanceToSegment(sample.point, start_, goal_));
    double clearance = std::numeric_limits<double>::infinity();
    const auto consider = [&](const scene::Box &box, Point center) {
      clearance = std::min(clearance, boxClearance(sample.point, box, center));
    };
    for (const auto &box : scene::kBoundary) {
      consider(box, {box.x_m, box.y_m});
    }
    for (const auto &box : scene::kShelves) {
      consider(box, {box.x_m, box.y_m});
    }
    const bool synchronized = moving_ && blocking_ &&
                              std::abs(sample.stamp_s - moving_->stamp_s) <= 0.12 &&
                              std::abs(sample.stamp_s - blocking_->stamp_s) <= 0.12;
    if (synchronized) {
      consider(scene::kMovingBox, moving_->point);
      consider(scene::kBlockingBox, blocking_->point);
      ++dynamic_samples_;
      blocker_seen_ = blocker_seen_ || blocking_->point.x < 10.0;
    }
    minimum_m_ = std::min(minimum_m_, clearance);
    const bool touching = clearance <= 0;
    if (touching && !touching_) {
      ++collisions_;
    }
    touching_ = touching;
    if (path_.empty()) {
      return;
    }
    const auto map_point = registration_.toMap(sample.point);
    double error = distance(map_point, path_.front());
    for (std::size_t i = 1; i < path_.size(); ++i) {
      error = std::min(error, distanceToSegment(map_point, path_[i - 1], path_[i]));
    }
    track_squared_ += error * error;
    track_max_m_ = std::max(track_max_m_, error);
    ++track_samples_;
  }

  Registration registration_;
  Point start_, goal_;
  rclcpp::Subscription<Odom>::SharedPtr robot_sub_, moving_sub_, blocking_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  std::optional<Sample> robot_, moving_, blocking_, previous_;
  std::vector<Point> path_;
  bool active_ = false, scan_seen_ = false, touching_ = false, blocker_seen_ = false;
  unsigned plans_ = 0, collisions_ = 0, track_samples_ = 0, dynamic_samples_ = 0;
  double distance_m_ = 0.0, track_squared_ = 0.0, track_max_m_ = 0.0;
  double minimum_m_ = std::numeric_limits<double>::infinity();
  double detour_m_ = 0.0;
};

int run(const Route &route, const std::string &output) {
  std::optional<Point> estimated_position;
  std::optional<Point> filtered_position;
  auto node = rclcpp::Node::make_shared(
      "warehouse_route_runner",
      rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time", true)}));
  auto client = rclcpp_action::create_client<Action>(node, "navigate_to_pose");
  auto trigger = node->create_publisher<std_msgs::msg::Bool>("/warehouse/start_dynamics", 1);
  const auto odom_sub = node->create_subscription<Odom>(
      "/odom", rclcpp::SensorDataQoS(), [&](Odom::ConstSharedPtr msg) {
        const auto &position = msg->pose.pose.position;
        filtered_position = Point{position.x, position.y};
      });
  const auto amcl_sub = node->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/amcl_pose", rclcpp::QoS(1).transient_local(),
      [&](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg) {
        if (route.id == "dynamic_smoke") {
          const auto &position = msg->pose.pose.position;
          RCLCPP_INFO_THROTTLE(
              node->get_logger(), *node->get_clock(), 2000,
              "AMCL update %.2f s: (%.2f, %.2f), variance (%.3f, %.3f)",
              rclcpp::Time(msg->header.stamp).seconds(), position.x, position.y,
              msg->pose.covariance[0], msg->pose.covariance[7]);
        }
      });
  Observations observations(node, route);
  waitForActive(node, "/bt_navigator");
  if (!client->wait_for_action_server(10s)) {
    throw std::runtime_error("NavigateToPose action is unavailable");
  }
  const auto ready_deadline = SteadyClock::now() + 20s;
  while (!(filtered_position && observations.ready(route.dynamic) &&
           (!route.dynamic || trigger->get_subscription_count() > 0))) {
    if (!rclcpp::ok() || SteadyClock::now() >= ready_deadline) {
      throw std::runtime_error("Robot ground truth, LiDAR, or dynamics never became ready");
    }
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(20ms);
  }
  if (distance(route.start, observations.position()) > 0.15) {
    throw std::runtime_error("Robot spawned too far from requested start");
  }

  Action::Goal goal;
  goal.pose = pose(route.registration.toMap(route.goal),
                   route.goal_yaw + route.registration.yaw_rad, node->now());
  goal.behavior_tree = route.tree;
  observations.begin();
  const auto began = node->now();
  const Point odom_start = *filtered_position;
  const Registration odom_to_world{route.start, route.start_yaw};
  double next_trace_s = 0.0;
  rclcpp_action::Client<Action>::SendGoalOptions goal_options;
  goal_options.feedback_callback = [&](auto, const auto &feedback) {
    const auto &position = feedback->current_pose.pose.position;
    estimated_position = Point{position.x, position.y};
  };
  auto sent = client->async_send_goal(goal, goal_options);
  if (rclcpp::spin_until_future_complete(node, sent, 10s) != rclcpp::FutureReturnCode::SUCCESS ||
      !sent.get()) {
    throw std::runtime_error("Navigation action was not accepted");
  }
  const auto handle = sent.get();
  if (route.dynamic) {
    std_msgs::msg::Bool start;
    start.data = true;
    trigger->publish(start);
  }
  auto future = client->async_get_result(handle);
  bool ready = false;
  const auto wall_deadline = SteadyClock::now() + std::chrono::seconds(4 * route.timeout_s);
  while (rclcpp::ok() && SteadyClock::now() < wall_deadline &&
         (node->now() - began).seconds() < route.timeout_s) {
    if (rclcpp::spin_until_future_complete(node, future, 100ms) ==
        rclcpp::FutureReturnCode::SUCCESS) {
      ready = true;
      break;
    }
    const double elapsed = (node->now() - began).seconds();
    if (route.id == "dynamic_smoke" && elapsed >= next_trace_s && estimated_position) {
      next_trace_s = elapsed + 2.0;
      const Point odom_world = odom_to_world.toMap(
          {filtered_position->x - odom_start.x, filtered_position->y - odom_start.y});
      const Point truth = observations.position();
      RCLCPP_INFO(node->get_logger(),
                  "Detour trace %.2f s: Nav2 (%.2f, %.2f), odom (%.2f, %.2f), truth (%.2f, %.2f)",
                  node->now().seconds(), estimated_position->x, estimated_position->y,
                  odom_world.x, odom_world.y, truth.x, truth.y);
    }
  }
  const double elapsed = (node->now() - began).seconds();
  std::string status;
  bool success = false;
  if (ready) {
    const auto result = future.get();
    status = result.result ? "nav2_" + std::to_string(result.result->error_code) : "missing_result";
    success = result.code == rclcpp_action::ResultCode::SUCCEEDED;
    if (success) {
      status = "success";
    }
  } else {
    status = elapsed >= route.timeout_s ? "sim_timeout" : "wall_watchdog";
    auto canceled = client->async_cancel_goal(handle);
    rclcpp::spin_until_future_complete(node, canceled, 3s);
  }
  const Point terminal_world = observations.position();
  const double terminal_error_m = distance(route.goal, terminal_world);
  const bool goal_observed = terminal_error_m <= 0.30;
  auto out = openCsv(output,
                     "commit,ros_distro,hardware,map_hash,route_id,seed,profile,dynamic,"
                     "start_x_m,start_y_m,start_yaw_rad,goal_x_m,goal_y_m,goal_yaw_rad,"
                     "map_x_offset_m,map_y_offset_m,map_yaw_rad,timeout_s,"
                     "success,status,goal_observed,terminal_error_m,elapsed_sim_s,collisions,"
                     "distance_m,rms_cross_track_cm,max_cross_track_cm,replans,"
                     "min_clearance_m,track_samples,dynamic_samples,blocker_seen",
                     true);
  out << metadata() << ',' << csv(route.id) << ',' << route.seed << ',' << csv(route.profile) << ','
      << route.dynamic << ',' << route.start.x << ',' << route.start.y << ',' << route.start_yaw
      << ',' << route.goal.x << ',' << route.goal.y << ',' << route.goal_yaw << ','
      << route.registration.offset.x << ',' << route.registration.offset.y << ','
      << route.registration.yaw_rad << ',' << route.timeout_s << ',' << success << ',' << status
      << ',' << goal_observed << ',' << terminal_error_m << ',' << elapsed;
  observations.report(out);
  RCLCPP_INFO(node->get_logger(), "Route %s: %s, ground-truth goal error %.3f m", route.id.c_str(),
              status.c_str(), terminal_error_m);
  if (route.id == "smoke" && (!success || !goal_observed || !observations.measured())) {
    return 2;
  }
  if (route.id == "dynamic_smoke" && (!success || !goal_observed || !observations.detoured())) {
    if (estimated_position) {
      const auto truth = route.registration.toMap(terminal_world);
      RCLCPP_ERROR(node->get_logger(),
                   "Last Nav2 estimate (%.3f, %.3f), map-frame ground truth (%.3f, %.3f)",
                   estimated_position->x, estimated_position->y, truth.x, truth.y);
    }
    return 3;
  }
  return 0;
}

} // namespace
} // namespace warehouse::bench

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    if (argc != 17) {
      throw std::invalid_argument(
          "usage: route_runner CSV ID PROFILE DYNAMIC SEED SX SY SYAW GX GY GYAW "
          "MAP_X_OFFSET MAP_Y_OFFSET MAP_YAW BT_XML TIMEOUT_S");
    }
    using warehouse::bench::number;
    const warehouse::bench::Route route{
        argv[2],
        argv[3],
        std::string(argv[4]) == "true",
        static_cast<unsigned>(std::stoul(argv[5])),
        {number(argv[6]), number(argv[7])},
        number(argv[8]),
        {number(argv[9]), number(argv[10])},
        number(argv[11]),
        {{number(argv[12]), number(argv[13])}, number(argv[14])},
        argv[15],
        std::stoi(argv[16]),
    };
    if (route.timeout_s <= 0) {
      throw std::invalid_argument("Timeout must be positive");
    }
    const int outcome = warehouse::bench::run(route, argv[1]);
    rclcpp::shutdown();
    return outcome;
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("route_runner"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
}
