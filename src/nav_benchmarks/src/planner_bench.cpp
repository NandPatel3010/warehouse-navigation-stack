#include "benchmark_common.hpp"
#include "nav_planner/planner_core.hpp"

#include <array>
#include <cstdint>
#include <limits>
#include <random>
#include <set>
#include <utility>
#include <vector>

#include <nav2_msgs/action/compute_path_to_pose.hpp>
#include <nav2_msgs/srv/get_costmap.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

namespace warehouse::bench {
namespace {

using Action = nav2_msgs::action::ComputePathToPose;
using Costmap = nav2_msgs::srv::GetCostmap;

struct Snapshot {
  planner::Grid grid;
  Point origin;
  std::vector<Point> obstacles;
};

struct Trial {
  bool success;
  std::string outcome;
  double milliseconds;
  std::vector<Point> path;
};

struct Metrics {
  double length_m = 0.0;
  double heading_change_rad = 0.0;
  double max_curvature_inv_m = 0.0;
  double minimum_clearance_m = std::numeric_limits<double>::infinity();
  double mean_clearance_m = std::numeric_limits<double>::quiet_NaN();
};

Snapshot getSnapshot(const rclcpp::Node::SharedPtr &node) {
  auto client = node->create_client<Costmap>("/global_costmap/get_costmap");
  if (!client->wait_for_service(10s)) {
    throw std::runtime_error("Global costmap service is unavailable");
  }
  auto future = client->async_send_request(std::make_shared<Costmap::Request>());
  if (rclcpp::spin_until_future_complete(node, future, 10s) != rclcpp::FutureReturnCode::SUCCESS) {
    throw std::runtime_error("Unable to read a global costmap snapshot");
  }
  const auto result = future.get();
  const auto &map = result->map;
  const auto &meta = map.metadata;
  Snapshot snapshot{
      {static_cast<int>(meta.size_x), static_cast<int>(meta.size_y), meta.resolution, map.data},
      {meta.origin.position.x, meta.origin.position.y},
      {}};
  const auto &grid = snapshot.grid;
  if (grid.width <= 0 || grid.height <= 0 || grid.resolution_m <= 0 ||
      grid.costs.size() != static_cast<std::size_t>(grid.width) * grid.height) {
    throw std::runtime_error("Global costmap snapshot is empty or malformed");
  }
  for (int y = 0; y < grid.height; ++y) {
    for (int x = 0; x < grid.width; ++x) {
      if (grid.costs[grid.index({x, y})] == 254) {
        const auto center = grid.center({x, y});
        snapshot.obstacles.push_back({center.x + snapshot.origin.x, center.y + snapshot.origin.y});
      }
    }
  }
  if (snapshot.obstacles.empty()) {
    throw std::runtime_error("No lethal cells found. Check map loading before benchmarking.");
  }
  return snapshot;
}

Metrics measure(const std::vector<Point> &path, const Snapshot &map) {
  Metrics result;
  if (path.empty()) {
    return result;
  }
  const double half_cell = map.grid.resolution_m * 0.5;
  const auto clearance = [&](Point p) {
    double minimum = std::numeric_limits<double>::infinity();
    for (const auto obstacle : map.obstacles) {
      const double dx = std::max(std::abs(p.x - obstacle.x) - half_cell, 0.0);
      const double dy = std::max(std::abs(p.y - obstacle.y) - half_cell, 0.0);
      minimum = std::min(minimum, dx * dx + dy * dy);
    }
    return std::sqrt(minimum);
  };
  std::vector<Point> unique{path.front()};
  for (const auto p : path) {
    if (distance(unique.back(), p) > 1e-6) {
      unique.push_back(p);
    }
  }
  double integral = 0.0;
  double previous_clearance = clearance(unique.front());
  result.minimum_clearance_m = previous_clearance;
  double previous_heading = 0.0;
  double previous_length = 0.0;
  for (std::size_t i = 1; i < unique.size(); ++i) {
    const auto a = unique[i - 1];
    const auto b = unique[i];
    const double length = distance(a, b);
    result.length_m += length;
    const double heading = std::atan2(b.y - a.y, b.x - a.x);
    if (i > 1) {
      const double turn =
          std::abs(std::remainder(heading - previous_heading, 2.0 * std::acos(-1.0)));
      result.heading_change_rad += turn;
      result.max_curvature_inv_m =
          std::max(result.max_curvature_inv_m, turn / ((length + previous_length) * 0.5));
    }
    previous_heading = heading;
    previous_length = length;
    const int steps = static_cast<int>(std::ceil(length / half_cell));
    for (int j = 1; j <= steps; ++j) {
      const double t = static_cast<double>(j) / steps;
      const double current_clearance = clearance({a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)});
      result.minimum_clearance_m = std::min(result.minimum_clearance_m, current_clearance);
      integral += (previous_clearance + current_clearance) * (length / steps) * 0.5;
      previous_clearance = current_clearance;
    }
  }
  result.mean_clearance_m =
      result.length_m > 0.0 ? integral / result.length_m : result.minimum_clearance_m;
  return result;
}

Trial throughAction(const rclcpp::Node::SharedPtr &node,
                    const rclcpp_action::Client<Action>::SharedPtr &client, const std::string &id,
                    Point a, Point b) {
  Action::Goal goal;
  goal.start = pose(a, 0.0, node->now());
  goal.goal = pose(b, 0.0, goal.start.header.stamp);
  goal.use_start = true;
  goal.planner_id = id;
  const auto start = SteadyClock::now();
  const auto sent = client->async_send_goal(goal);
  const auto elapsed = [&] {
    return std::chrono::duration<double, std::milli>(SteadyClock::now() - start).count();
  };
  if (rclcpp::spin_until_future_complete(node, sent, 10s) != rclcpp::FutureReturnCode::SUCCESS) {
    throw std::runtime_error("Planner transport timed out before goal acceptance");
  }
  const auto handle = sent.get();
  if (!handle) {
    return {false, "rejected", elapsed(), {}};
  }
  const auto response = client->async_get_result(handle);
  if (rclcpp::spin_until_future_complete(node, response, 15s) !=
      rclcpp::FutureReturnCode::SUCCESS) {
    const auto canceled = client->async_cancel_goal(handle);
    rclcpp::spin_until_future_complete(node, canceled, 3s);
    throw std::runtime_error("Planner transport timeout; stopping to avoid overlapping requests");
  }
  const double milliseconds = elapsed();
  const auto result = response.get();
  if (!result.result) {
    return {false, "missing_result", milliseconds, {}};
  }
  if (result.code != rclcpp_action::ResultCode::SUCCEEDED || result.result->path.poses.empty()) {
    return {false, "nav2_" + std::to_string(result.result->error_code), milliseconds, {}};
  }
  Trial trial{true, "success", milliseconds, {}};
  for (const auto &point : result.result->path.poses) {
    trial.path.push_back({point.pose.position.x, point.pose.position.y});
  }
  return trial;
}

Trial throughCore(const Snapshot &map, Point a, Point b, const planner::Options &options) {
  const auto start = SteadyClock::now();
  const auto result = planner::plan(map.grid, {a.x - map.origin.x, a.y - map.origin.y},
                                    {b.x - map.origin.x, b.y - map.origin.y}, options);
  const double elapsed =
      std::chrono::duration<double, std::milli>(SteadyClock::now() - start).count();
  Trial trial{result.status == planner::Status::success,
              result.status == planner::Status::success
                  ? "success"
                  : "core_" + std::to_string(static_cast<int>(result.status)),
              elapsed,
              {}};
  for (const auto point : result.path) {
    trial.path.push_back({point.x + map.origin.x, point.y + map.origin.y});
  }
  return trial;
}

void run(const rclcpp::Node::SharedPtr &node, const std::string &map_id, const std::string &output,
         unsigned seed, int count, int repeats, bool sweep) {
  if (count <= 0 || repeats <= 0) {
    throw std::invalid_argument("Pair count and repeat count must be positive");
  }
  const std::string run_metadata = metadata();
  waitForActive(node, "/planner_server");
  const auto map = getSnapshot(node);
  const auto client = rclcpp_action::create_client<Action>(node, "compute_path_to_pose");
  if (!client->wait_for_action_server(10s)) {
    throw std::runtime_error("ComputePathToPose action is unavailable");
  }
  std::vector<Point> free;
  for (int y = 0; y < map.grid.height; ++y) {
    for (int x = 0; x < map.grid.width; ++x) {
      if (map.grid.costs[map.grid.index({x, y})] == 0) {
        const auto p = map.grid.center({x, y});
        free.push_back({p.x + map.origin.x, p.y + map.origin.y});
      }
    }
  }
  if (free.size() < 2) {
    throw std::runtime_error("Map has fewer than two zero-cost cells");
  }
  std::vector<std::pair<Point, Point>> pairs;
  std::set<std::pair<std::size_t, std::size_t>> used;
  std::mt19937 rng(seed);
  std::uniform_int_distribution<std::size_t> cell(0, free.size() - 1);
  for (int attempts = 0; static_cast<int>(pairs.size()) < count && attempts < 1000 * count;
       ++attempts) {
    const auto from = cell(rng);
    const auto to = cell(rng);
    const auto a = free[from];
    const auto b = free[to];
    if (distance(a, b) >= 1.5 && used.emplace(from, to).second) {
      pairs.emplace_back(a, b);
    }
  }
  if (static_cast<int>(pairs.size()) != count) {
    throw std::runtime_error(
        "Map does not provide enough pairs with the requested minimum spacing");
  }

  const std::array<std::string, 8> ids{"NavFn",         "Smac2D",        "Warehouse",
                                       "WarehouseCore", "ClearanceZero", "ClearanceHigh",
                                       "SmoothingOff",  "SmoothingLight"};
  const std::size_t limit = sweep ? ids.size() : 4;
  const auto parameters = std::make_shared<rclcpp::SyncParametersClient>(node, "/planner_server");
  const std::vector<std::string> names{
      "Warehouse.w_length",           "Warehouse.w_clearance",
      "Warehouse.allow_unknown",      "Warehouse.snap_radius_m",
      "Warehouse.spacing_m",          "Warehouse.smoothing_iterations",
      "Warehouse.smoothing_strength", "Warehouse.smoothing_anchor",
      "Warehouse.budget_ms"};
  const auto values = parameters->get_parameters(names, 5s);
  planner::Options options;
  options.w_length = values.at(0).as_double();
  options.w_clearance = values.at(1).as_double();
  options.allow_unknown = values.at(2).as_bool();
  options.snap_radius_m = values.at(3).as_double();
  options.spacing_m = values.at(4).as_double();
  options.smoothing_iterations = static_cast<int>(values.at(5).as_int());
  options.smoothing_strength = values.at(6).as_double();
  options.smoothing_anchor = values.at(7).as_double();
  options.budget = std::chrono::milliseconds(values.at(8).as_int());
  const auto one = [&](const std::string &id, const std::pair<Point, Point> &pair) {
    if (id == "WarehouseCore") {
      return throughCore(map, pair.first, pair.second, options);
    }
    return throughAction(node, client, id, pair.first, pair.second);
  };
  for (std::size_t i = 0; i < limit; ++i) {
    for (std::size_t warmup = 0; warmup < 3; ++warmup) {
      one(ids[i], pairs[warmup % pairs.size()]);
    }
  }

  auto out = openCsv(output, "commit,ros_distro,hardware,map_hash,map,seed,pair_id,repeat,planner,"
                             "start_x_m,start_y_m,goal_x_m,goal_y_m,success,status,latency_ms,"
                             "length_m,heading_change_rad,max_curvature_inv_m,min_clearance_m,"
                             "mean_clearance_m");
  for (int repeat = 0; repeat < repeats; ++repeat) {
    for (std::size_t pair_index = 0; pair_index < pairs.size(); ++pair_index) {
      const auto &pair = pairs[pair_index];
      for (std::size_t offset = 0; offset < limit; ++offset) {
        const auto &id = ids[(offset + pair_index + repeat) % limit];
        const auto trial = one(id, pair);
        out << run_metadata << ',' << csv(map_id) << ',' << seed << ',' << pair_index << ','
            << repeat << ',' << id << ',' << pair.first.x << ',' << pair.first.y << ','
            << pair.second.x << ',' << pair.second.y << ',' << trial.success << ',' << trial.outcome
            << ',' << trial.milliseconds;
        if (trial.success) {
          const auto m = measure(trial.path, map);
          out << ',' << m.length_m << ',' << m.heading_change_rad << ',' << m.max_curvature_inv_m
              << ',' << m.minimum_clearance_m << ',' << m.mean_clearance_m;
        } else {
          out << ",,,,,";
        }
        out << '\n';
      }
      out.flush();
    }
  }
}

} // namespace
} // namespace warehouse::bench

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    if (argc != 7) {
      throw std::invalid_argument(
          "usage: planner_bench MAP_ID OUTPUT_CSV SEED PAIRS REPEATS SWEEP");
    }
    auto node = rclcpp::Node::make_shared("offline_planner_benchmark");
    warehouse::bench::run(node, argv[1], argv[2], static_cast<unsigned>(std::stoul(argv[3])),
                          std::stoi(argv[4]), std::stoi(argv[5]), std::string(argv[6]) == "true");
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("planner_bench"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
}
