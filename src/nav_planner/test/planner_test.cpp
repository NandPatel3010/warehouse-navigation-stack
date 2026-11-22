#include "nav_planner/planner_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <utility>

#include <gtest/gtest.h>

namespace warehouse::planner {
namespace {

Grid grid(int width, int height) {
  return {width, height, 1.0, std::vector<std::uint8_t>(width * height)};
}

double dijkstra(const Grid &map, Cell start, Cell goal, const Options &o) {
  std::vector<double> distances(map.costs.size(), std::numeric_limits<double>::infinity());
  std::vector<bool> visited(map.costs.size());
  distances[map.index(start)] = 0;
  const auto free = [&](Cell c) { return map.contains(c) && map.costs[map.index(c)] < 253; };
  for (std::size_t i = 0; i < map.costs.size(); ++i) {
    int best = -1;
    for (std::size_t j = 0; j < distances.size(); ++j) {
      if (!visited[j] && (best < 0 || distances[j] < distances[best])) {
        best = static_cast<int>(j);
      }
    }
    if (best < 0 || !std::isfinite(distances[best]) || best == map.index(goal)) {
      break;
    }
    visited[best] = true;
    const Cell current{best % map.width, best / map.width};
    for (int y = -1; y <= 1; ++y) {
      for (int x = -1; x <= 1; ++x) {
        const Cell next{current.x + x, current.y + y};
        if ((x == 0 && y == 0) || !free(next) || !free({next.x, current.y}) ||
            !free({current.x, next.y})) {
          continue;
        }
        const int index = map.index(next);
        const double cost = std::hypot(x, y) * map.resolution_m *
                            (o.w_length + o.w_clearance * map.costs[index] / 252.0);
        distances[index] = std::min(distances[index], distances[best] + cost);
      }
    }
  }
  return distances[map.index(goal)];
}

double headingChange(const std::vector<Point> &path) {
  double change = 0;
  const double revolution = 2.0 * std::acos(-1.0);
  for (std::size_t i = 2; i < path.size(); ++i) {
    const auto a = path[i - 2];
    const auto b = path[i - 1];
    const auto c = path[i];
    const double before = std::atan2(b.y - a.y, b.x - a.x);
    const double after = std::atan2(c.y - b.y, c.x - b.x);
    change += std::abs(std::remainder(after - before, revolution));
  }
  return change;
}

TEST(Planner, EmptyGridProducesStraightResampledPath) {
  const auto map = grid(8, 8);
  const auto result = plan(map, {0.5, 1.5}, {6.5, 4.5}, {});
  ASSERT_EQ(result.status, Status::success);
  EXPECT_NEAR(result.path.back().x, 6.5, 1e-9);
  for (const auto p : result.path) {
    EXPECT_NEAR(p.y, 1.5 + (p.x - 0.5) * 0.5, 1e-9);
  }
}

TEST(Planner, RoutesAroundWallAndNeverCornersThroughBlockedNeighbors) {
  auto map = grid(7, 7);
  for (int y = 0; y < 5; ++y) {
    map.costs[map.index({3, y})] = 254;
  }
  const auto result = plan(map, {0.5, 1.5}, {6.5, 1.5}, {});
  ASSERT_EQ(result.status, Status::success);
  EXPECT_TRUE(std::any_of(result.path.begin(), result.path.end(), [](Point p) { return p.y > 5; }));
  for (std::size_t i = 1; i < result.path.size(); ++i) {
    EXPECT_TRUE(segmentIsFree(map, result.path[i - 1], result.path[i], false));
  }
  EXPECT_FALSE(segmentIsFree(map, {2.5, 4.5}, {3.5, 5.5}, false));
}

TEST(Planner, AgreesWithDijkstraAndOctileIsALowerBound) {
  std::mt19937 rng(41);
  std::uniform_int_distribution<int> value(0, 300);
  Options options;
  options.smoothing_iterations = 0;
  options.spacing_m = 0.6;
  for (int trial = 0; trial < 60; ++trial) {
    auto map = grid(6, 6);
    for (auto &cell : map.costs) {
      cell = static_cast<std::uint8_t>(std::min(254, value(rng)));
    }
    map.costs.front() = map.costs.back() = 0;
    const double expected = dijkstra(map, {0, 0}, {5, 5}, options);
    const auto result = plan(map, {0.5, 0.5}, {5.5, 5.5}, options);
    EXPECT_LE(octile({0, 0}, {5, 5}, 1.0, options.w_length), expected + 1e-9);
    if (std::isfinite(expected)) {
      ASSERT_EQ(result.status, Status::success);
      EXPECT_NEAR(result.grid_cost, expected, 1e-9);
    } else {
      EXPECT_EQ(result.status, Status::unreachable);
    }
  }
}

TEST(Planner, ClearanceWeightAvoidsInflatedShelfFace) {
  auto map = grid(9, 7);
  for (int x = 2; x < 7; ++x) {
    map.costs[map.index({x, 1})] = 254;
    map.costs[map.index({x, 2})] = 200;
    map.costs[map.index({x, 3})] = 100;
  }
  Options options;
  options.smoothing_iterations = 0;
  options.w_clearance = 0;
  const auto length_only = plan(map, {0.5, 2.5}, {8.5, 2.5}, options);
  options.w_clearance = 12;
  const auto weighted = plan(map, {0.5, 2.5}, {8.5, 2.5}, options);
  const auto clearance = [](const Result &result) {
    double minimum_m = std::numeric_limits<double>::infinity();
    for (const auto p : result.path) {
      minimum_m = std::min(
          minimum_m, std::hypot(p.x - std::clamp(p.x, 2.0, 7.0), p.y - std::clamp(p.y, 1.0, 2.0)));
    }
    return minimum_m;
  };
  ASSERT_EQ(length_only.status, Status::success);
  ASSERT_EQ(weighted.status, Status::success);
  EXPECT_GT(clearance(weighted), clearance(length_only));
}

TEST(Planner, SmoothingReducesHeadingChange) {
  const auto map = grid(9, 8);
  Options options;
  options.smoothing_iterations = 0;
  const auto raw = plan(map, {1.5, 1.5}, {7.5, 4.5}, options);
  options.smoothing_iterations = 20;
  const auto smoothed = plan(map, {1.5, 1.5}, {7.5, 4.5}, options);
  ASSERT_EQ(raw.status, Status::success);
  ASSERT_EQ(smoothed.status, Status::success);
  EXPECT_LT(headingChange(smoothed.path), headingChange(raw.path));
}

TEST(Planner, HandlesOccupiedUnknownUnreachableAndSameCell) {
  auto map = grid(5, 5);
  map.costs[map.index({0, 0})] = 255;
  EXPECT_EQ(plan(map, {0.5, 0.5}, {4.5, 4.5}, {}).status, Status::invalid_start);
  Options options;
  options.allow_unknown = true;
  EXPECT_EQ(plan(map, {0.5, 0.5}, {4.5, 4.5}, options).status, Status::success);
  options.allow_unknown = false;
  options.snap_radius_m = 1.0;
  EXPECT_EQ(plan(map, {0.5, 0.5}, {4.5, 4.5}, options).status, Status::success);
  EXPECT_EQ(plan(map, {1.5, 0.5}, {1.5, 0.5}, {}).path.size(), 1U);
  for (int y = 0; y < 5; ++y) {
    map.costs[map.index({2, y})] = 254;
  }
  EXPECT_EQ(plan(map, {1.5, 0.5}, {4.5, 4.5}, {}).status, Status::unreachable);
}

TEST(Planner, DistinguishesTimeoutFromCancellation) {
  Options options;
  options.budget = std::chrono::milliseconds(0);
  const auto map = grid(5, 5);
  EXPECT_EQ(plan(map, {0.5, 0.5}, {4.5, 4.5}, options).status, Status::timeout);
  EXPECT_EQ(plan(map, {0.5, 0.5}, {4.5, 4.5}, options, [] { return true; }).status,
            Status::canceled);
}

} // namespace
} // namespace warehouse::planner
