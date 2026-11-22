#include "nav_planner/planner_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
#include <utility>

namespace warehouse::planner {
namespace {

constexpr int kInscribed = 253;
constexpr int kUnknown = 255;
constexpr double kDiagonal = 1.4142135623730951;
constexpr double kEpsilon = 1e-10;
using Clock = std::chrono::steady_clock;

int risk(const Grid &grid, Cell cell, bool allow_unknown) {
  if (!grid.contains(cell)) {
    return kInscribed;
  }
  const int cost = grid.costs[grid.index(cell)];
  return cost == kUnknown && allow_unknown ? kInscribed - 1 : cost;
}

double distance(Point a, Point b) { return std::hypot(b.x - a.x, b.y - a.y); }

Point interpolate(Point a, Point b, double t) {
  return {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t};
}

int segmentRisk(const Grid &grid, Point a, Point b, bool allow_unknown) {
  const auto first = grid.cellAt(a);
  const auto last = grid.cellAt(b);
  if (!first || !last) {
    return kInscribed;
  }
  Cell cell = *first;
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  const int sx = dx < 0.0 ? -1 : 1;
  const int sy = dy < 0.0 ? -1 : 1;
  const double res = grid.resolution_m;
  const double infinity = std::numeric_limits<double>::infinity();
  const double step_x = dx == 0.0 ? infinity : res / std::abs(dx);
  const double step_y = dy == 0.0 ? infinity : res / std::abs(dy);
  double tx = dx == 0.0 ? infinity : ((cell.x + (sx > 0 ? 1 : 0)) * res - a.x) / dx;
  double ty = dy == 0.0 ? infinity : ((cell.y + (sy > 0 ? 1 : 0)) * res - a.y) / dy;
  const bool along_x_boundary = dx == 0.0 && std::abs(a.x / res - cell.x) < kEpsilon;
  const bool along_y_boundary = dy == 0.0 && std::abs(a.y / res - cell.y) < kEpsilon;
  int maximum = 0;
  const auto visit = [&](Cell touched) {
    maximum = std::max(maximum, risk(grid, touched, allow_unknown));
    if (along_x_boundary) {
      maximum = std::max(maximum, risk(grid, {touched.x - 1, touched.y}, allow_unknown));
    }
    if (along_y_boundary) {
      maximum = std::max(maximum, risk(grid, {touched.x, touched.y - 1}, allow_unknown));
    }
  };
  visit(cell);
  while ((cell.x != last->x || cell.y != last->y) && maximum < kInscribed) {
    const double next_x = cell.x == last->x ? infinity : tx;
    const double next_y = cell.y == last->y ? infinity : ty;
    if (std::abs(next_x - next_y) < kEpsilon) {
      visit({cell.x + sx, cell.y});
      visit({cell.x, cell.y + sy});
      cell.x += sx;
      cell.y += sy;
      tx += step_x;
      ty += step_y;
    } else if (next_x < next_y) {
      cell.x += sx;
      tx += step_x;
    } else {
      cell.y += sy;
      ty += step_y;
    }
    visit(cell);
  }
  return maximum;
}

std::optional<Cell> endpoint(const Grid &grid, Point point, const Options &options,
                             const std::function<Status()> &interrupt) {
  const auto cell = grid.cellAt(point);
  if (cell && risk(grid, *cell, options.allow_unknown) < kInscribed) {
    return cell;
  }
  if (!cell || options.snap_radius_m == 0.0) {
    return std::nullopt;
  }
  const int range =
      static_cast<int>(std::min(std::ceil(options.snap_radius_m / grid.resolution_m),
                                static_cast<double>(std::max(grid.width, grid.height))));
  double best = options.snap_radius_m;
  std::optional<Cell> nearest;
  for (int y = std::max(0, cell->y - range); y <= std::min(grid.height - 1, cell->y + range); ++y) {
    for (int x = std::max(0, cell->x - range); x <= std::min(grid.width - 1, cell->x + range);
         ++x) {
      if (interrupt() != Status::success) {
        return std::nullopt;
      }
      const Cell candidate{x, y};
      const double metres = distance(point, grid.center(candidate));
      if (metres <= best && risk(grid, candidate, options.allow_unknown) < kInscribed &&
          (!nearest || metres < best)) {
        nearest = candidate;
        best = metres;
      }
    }
  }
  return nearest;
}

struct Frontier {
  int index;
  double cost;
  double estimate;

  bool operator<(const Frontier &other) const {
    return estimate == other.estimate ? cost < other.cost : estimate > other.estimate;
  }
};

bool subdivide(Point a, Point b, double spacing_m, std::vector<Point> &out,
               const std::function<Status()> &interrupt) {
  const double required = std::max(1.0, std::ceil(distance(a, b) / spacing_m));
  if (required > std::numeric_limits<int>::max()) {
    throw std::invalid_argument("Path spacing is too small for the grid extent");
  }
  const int steps = static_cast<int>(required);
  for (int i = 0; i < steps; ++i) {
    if (interrupt() != Status::success) {
      return false;
    }
    out.push_back(interpolate(a, b, static_cast<double>(i + 1) / steps));
  }
  return true;
}

std::vector<Point> smooth(const Grid &grid, const std::vector<Point> &raw, const Options &options,
                          const std::function<Status()> &interrupt) {
  if (raw.size() < 3 || options.smoothing_iterations == 0) {
    return raw;
  }
  const auto edgeRisk = [&](Point a, Point b) {
    return segmentRisk(grid, a, b, options.allow_unknown);
  };
  std::vector<Point> waypoints{raw.front()};
  for (std::size_t anchor = 0; anchor + 1 < raw.size();) {
    std::size_t best = anchor + 1;
    int allowed_risk = edgeRisk(raw[anchor], raw[best]);
    for (std::size_t candidate = best + 1; candidate < raw.size(); ++candidate) {
      if (interrupt() != Status::success) {
        return {};
      }
      allowed_risk = std::max(allowed_risk, edgeRisk(raw[candidate - 1], raw[candidate]));
      if (edgeRisk(raw[anchor], raw[candidate]) <= allowed_risk) {
        best = candidate;
      }
    }
    waypoints.push_back(raw[best]);
    anchor = best;
  }
  // Preserve enough interior vertices after shortcutting for a corner to move.
  std::vector<Point> result{waypoints.front()};
  for (std::size_t i = 1; i < waypoints.size(); ++i) {
    if (!subdivide(waypoints[i - 1], waypoints[i], options.spacing_m, result, interrupt)) {
      return {};
    }
  }
  const auto anchor = result;
  for (int iteration = 0; iteration < options.smoothing_iterations; ++iteration) {
    for (std::size_t i = 1; i + 1 < result.size(); ++i) {
      if (interrupt() != Status::success) {
        return {};
      }
      const auto before = result[i - 1];
      const auto current = result[i];
      const auto after = result[i + 1];
      const auto candidate = interpolate(
          interpolate(current, interpolate(before, after, 0.5), options.smoothing_strength),
          anchor[i], options.smoothing_anchor);
      const int cap = std::max(edgeRisk(before, current), edgeRisk(current, after));
      if (std::max(edgeRisk(before, candidate), edgeRisk(candidate, after)) <= cap) {
        result[i] = candidate;
      }
    }
  }
  return result;
}

std::vector<Point> resample(const Grid &grid, const std::vector<Point> &path,
                            const Options &options, const std::function<Status()> &interrupt) {
  if (path.size() < 2) {
    return path;
  }
  // Try fixed arc-length samples first. If a chord cuts a corner, retain the
  // corner vertices and subdivide each edge to keep spacing bounded.
  std::vector<Point> sampled{path.front()};
  double remaining = options.spacing_m;
  for (std::size_t i = 1; i < path.size(); ++i) {
    const auto a = path[i - 1];
    const auto b = path[i];
    const double length = distance(a, b);
    while (remaining < length) {
      if (interrupt() != Status::success) {
        return {};
      }
      sampled.push_back(interpolate(a, b, remaining / length));
      remaining += options.spacing_m;
    }
    remaining -= length;
  }
  sampled.push_back(path.back());
  for (std::size_t i = 1; i < sampled.size(); ++i) {
    if (interrupt() != Status::success) {
      return {};
    }
    if (!segmentIsFree(grid, sampled[i - 1], sampled[i], options.allow_unknown)) {
      sampled.assign(1, path.front());
      for (std::size_t j = 1; j < path.size(); ++j) {
        if (!subdivide(path[j - 1], path[j], options.spacing_m, sampled, interrupt)) {
          return {};
        }
      }
      break;
    }
  }
  return sampled;
}

} // namespace

bool Grid::contains(Cell cell) const {
  return cell.x >= 0 && cell.y >= 0 && cell.x < width && cell.y < height;
}

int Grid::index(Cell cell) const { return cell.y * width + cell.x; }

Point Grid::center(Cell cell) const {
  return {(cell.x + 0.5) * resolution_m, (cell.y + 0.5) * resolution_m};
}

std::optional<Cell> Grid::cellAt(Point point) const {
  if (!(point.x >= 0 && point.y >= 0 && point.x < width * resolution_m &&
        point.y < height * resolution_m)) {
    return std::nullopt;
  }
  return Cell{static_cast<int>(point.x / resolution_m), static_cast<int>(point.y / resolution_m)};
}

double octile(Cell from, Cell to, double resolution_m, double w_length) {
  const int dx = std::abs(from.x - to.x);
  const int dy = std::abs(from.y - to.y);
  return w_length * resolution_m * (std::max(dx, dy) + (kDiagonal - 1.0) * std::min(dx, dy));
}

bool segmentIsFree(const Grid &grid, Point a, Point b, bool allow_unknown) {
  return segmentRisk(grid, a, b, allow_unknown) < kInscribed;
}

Result plan(const Grid &grid, Point start, Point goal, const Options &o,
            const std::function<bool()> &canceled) {
  if (grid.width <= 0 || grid.height <= 0 || !(grid.resolution_m > 0) ||
      !std::isfinite(grid.resolution_m) ||
      grid.width > std::numeric_limits<int>::max() / grid.height ||
      grid.costs.size() != static_cast<std::size_t>(grid.width * grid.height) ||
      !std::isfinite(o.w_length) || !(o.w_length > 0) || !std::isfinite(o.w_clearance) ||
      !(o.w_clearance >= 0) || !std::isfinite(o.spacing_m) || !(o.spacing_m > 0) ||
      !std::isfinite(o.snap_radius_m) || !(o.snap_radius_m >= 0) || o.smoothing_iterations < 0 ||
      !(o.smoothing_anchor >= 0 && o.smoothing_anchor <= 1) ||
      !(o.smoothing_strength >= 0 && o.smoothing_strength <= 1) || o.budget.count() < 0) {
    throw std::invalid_argument("Invalid planning grid or options");
  }
  const auto began = Clock::now();
  const auto interrupt = [&]() {
    if (canceled && canceled()) {
      return Status::canceled;
    }
    return Clock::now() - began >= o.budget ? Status::timeout : Status::success;
  };
  const auto source = endpoint(grid, start, o, interrupt);
  const auto target = endpoint(grid, goal, o, interrupt);
  if (const auto status = interrupt(); status != Status::success) {
    return {status};
  }
  if (!source) {
    return {Status::invalid_start};
  }
  if (!target) {
    return {Status::invalid_goal};
  }
  const auto snap = [&](Point original, Cell selected) {
    const auto cell = grid.cellAt(original);
    return cell && grid.index(*cell) == grid.index(selected) ? original : grid.center(selected);
  };
  start = snap(start, *source);
  goal = snap(goal, *target);
  const int begin_index = grid.index(*source);
  const int goal_index = grid.index(*target);
  std::vector<double> costs(grid.costs.size(), std::numeric_limits<double>::infinity());
  std::vector<int> parents(grid.costs.size(), -1);
  std::vector<bool> closed(grid.costs.size(), false);
  std::vector<Frontier> storage;
  storage.reserve(grid.costs.size());
  std::priority_queue<Frontier> open(std::less<Frontier>{}, std::move(storage));
  costs[begin_index] = 0.0;
  open.push({begin_index, 0.0, octile(*source, *target, grid.resolution_m, o.w_length)});
  while (!open.empty()) {
    if (const auto status = interrupt(); status != Status::success) {
      return {status};
    }
    const auto current = open.top();
    open.pop();
    if (closed[current.index]) {
      continue;
    }
    if (current.index == goal_index) {
      break;
    }
    closed[current.index] = true;
    const Cell cell{current.index % grid.width, current.index / grid.width};
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        const Cell next{cell.x + dx, cell.y + dy};
        const int next_risk = risk(grid, next, o.allow_unknown);
        const bool diagonal = dx != 0 && dy != 0;
        if ((dx == 0 && dy == 0) || next_risk >= kInscribed ||
            (diagonal && (risk(grid, {next.x, cell.y}, o.allow_unknown) >= kInscribed ||
                          risk(grid, {cell.x, next.y}, o.allow_unknown) >= kInscribed))) {
          continue;
        }
        const int next_index = grid.index(next);
        const double length = grid.resolution_m * (diagonal ? kDiagonal : 1.0);
        const double cost =
            current.cost + length * (o.w_length + o.w_clearance * next_risk / (kInscribed - 1));
        if (!closed[next_index] && cost < costs[next_index]) {
          costs[next_index] = cost;
          parents[next_index] = current.index;
          open.push(
              {next_index, cost, cost + octile(next, *target, grid.resolution_m, o.w_length)});
        }
      }
    }
  }
  if (!std::isfinite(costs[goal_index])) {
    return {Status::unreachable};
  }
  std::vector<Point> raw;
  for (int index = goal_index; index != -1; index = parents[index]) {
    raw.push_back(grid.center({index % grid.width, index / grid.width}));
  }
  std::reverse(raw.begin(), raw.end());
  if (begin_index == goal_index) {
    raw = {start};
    if (distance(start, goal) > 0.0) {
      raw.push_back(goal);
    }
  } else {
    if (distance(start, raw.front()) > 0.0) {
      raw.insert(raw.begin(), start);
    }
    if (distance(goal, raw.back()) > 0.0) {
      raw.push_back(goal);
    }
  }
  auto path = resample(grid, smooth(grid, raw, o, interrupt), o, interrupt);
  if (const auto status = interrupt(); status != Status::success) {
    return {status};
  }
  for (std::size_t i = 1; i < path.size(); ++i) {
    if (const auto status = interrupt(); status != Status::success) {
      return {status};
    }
    if (!segmentIsFree(grid, path[i - 1], path[i], o.allow_unknown)) {
      return {Status::unreachable};
    }
  }
  return {Status::success, costs[goal_index], std::move(path)};
}

} // namespace warehouse::planner
