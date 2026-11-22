#include "nav_planner/planner_core.hpp"

#include <cmath>
#include <mutex>
#include <utility>

#include "nav2_core/global_planner.hpp"
#include "nav2_core/planner_exceptions.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace warehouse::planner {

/** Run the ROS-independent planner on a consistent snapshot of Nav2's global costmap. */
class PlannerPlugin final : public nav2_core::GlobalPlanner {
public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent, std::string name,
                 std::shared_ptr<tf2_ros::Buffer>,
                 std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override {
    node_ = parent;
    costmap_ = std::move(costmap);
    const auto node = node_.lock();
    const auto parameter = [&](const auto &key, auto value) {
      const auto full_key = name + "." + key;
      if (!node->has_parameter(full_key)) {
        node->declare_parameter(full_key, value);
      }
      return node->get_parameter(full_key).template get_value<decltype(value)>();
    };
    options_.w_length = parameter("w_length", options_.w_length);
    options_.w_clearance = parameter("w_clearance", options_.w_clearance);
    options_.allow_unknown = parameter("allow_unknown", options_.allow_unknown);
    options_.snap_radius_m = parameter("snap_radius_m", options_.snap_radius_m);
    options_.spacing_m = parameter("spacing_m", options_.spacing_m);
    options_.smoothing_iterations =
        parameter("smoothing_iterations", options_.smoothing_iterations);
    options_.smoothing_anchor = parameter("smoothing_anchor", options_.smoothing_anchor);
    options_.smoothing_strength = parameter("smoothing_strength", options_.smoothing_strength);
    options_.budget = std::chrono::milliseconds(parameter("budget_ms", options_.budget.count()));
  }

  void cleanup() override { costmap_.reset(); }
  void activate() override {}
  void deactivate() override {}

  nav_msgs::msg::Path createPlan(const geometry_msgs::msg::PoseStamped &start,
                                 const geometry_msgs::msg::PoseStamped &goal,
                                 std::function<bool()> canceled) override {
    auto *map = costmap_->getCostmap();
    const auto frame = costmap_->getGlobalFrameID();
    if (start.header.frame_id != frame || goal.header.frame_id != frame) {
      throw nav2_core::PlannerTFError("Planner inputs must use the global costmap frame");
    }
    Grid grid{};
    double origin_x = 0.0;
    double origin_y = 0.0;
    {
      const std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map->getMutex());
      grid.width = static_cast<int>(map->getSizeInCellsX());
      grid.height = static_cast<int>(map->getSizeInCellsY());
      grid.resolution_m = map->getResolution();
      origin_x = map->getOriginX();
      origin_y = map->getOriginY();
      const auto size = static_cast<std::size_t>(grid.width) * grid.height;
      grid.costs.assign(map->getCharMap(), map->getCharMap() + size);
    }
    const Point a{start.pose.position.x - origin_x, start.pose.position.y - origin_y};
    const Point b{goal.pose.position.x - origin_x, goal.pose.position.y - origin_y};
    if (!grid.cellAt(a)) {
      throw nav2_core::StartOutsideMapBounds("Start lies outside the global costmap");
    }
    if (!grid.cellAt(b)) {
      throw nav2_core::GoalOutsideMapBounds("Goal lies outside the global costmap");
    }
    const auto result = plan(grid, a, b, options_, canceled);
    switch (result.status) {
    case Status::invalid_start:
      throw nav2_core::StartOccupied("Start is blocked");
    case Status::invalid_goal:
      throw nav2_core::GoalOccupied("Goal is blocked");
    case Status::unreachable:
      throw nav2_core::NoValidPathCouldBeFound("No collision-free path");
    case Status::timeout:
      throw nav2_core::PlannerTimedOut("Warehouse planner time budget expired");
    case Status::canceled:
      throw nav2_core::PlannerCancelled("Warehouse planner request canceled");
    case Status::success:
      break;
    }

    nav_msgs::msg::Path path;
    path.header.frame_id = frame;
    path.header.stamp = node_.lock()->now();
    path.poses.reserve(result.path.size());
    for (std::size_t i = 0; i < result.path.size(); ++i) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position.x = origin_x + result.path[i].x;
      pose.pose.position.y = origin_y + result.path[i].y;
      if (i + 1 < result.path.size()) {
        const auto next = result.path[i + 1];
        tf2::Quaternion heading;
        heading.setRPY(0.0, 0.0, std::atan2(next.y - result.path[i].y, next.x - result.path[i].x));
        pose.pose.orientation = tf2::toMsg(heading);
      } else {
        pose.pose.orientation = goal.pose.orientation;
      }
      path.poses.push_back(pose);
    }
    return path;
  }

private:
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  Options options_;
};

} // namespace warehouse::planner

PLUGINLIB_EXPORT_CLASS(warehouse::planner::PlannerPlugin, nav2_core::GlobalPlanner)
