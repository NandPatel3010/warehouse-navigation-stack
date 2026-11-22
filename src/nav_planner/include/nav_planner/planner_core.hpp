#pragma once

#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

namespace warehouse::planner {

struct Cell {
  int x;
  int y;
};

struct Point {
  double x;
  double y;
};

/** Row-major grid in metres, with the lower left corner at (0, 0).
 *  Costs use the Nav2 convention: 253–254 blocked, 255 unknown.
 */
struct Grid {
  int width;
  int height;
  double resolution_m;
  std::vector<std::uint8_t> costs;

  [[nodiscard]] bool contains(Cell cell) const;
  [[nodiscard]] int index(Cell cell) const;
  [[nodiscard]] Point center(Cell cell) const;
  [[nodiscard]] std::optional<Cell> cellAt(Point point) const;
};

struct Options {
  double w_length = 1.0;
  double w_clearance = 2.0;
  bool allow_unknown = false;
  double snap_radius_m = 0.0;
  double spacing_m = 0.10;
  int smoothing_iterations = 20;
  double smoothing_strength = 0.35;
  double smoothing_anchor = 0.15;
  std::chrono::milliseconds budget{500};
};

enum class Status { success, invalid_start, invalid_goal, unreachable, timeout, canceled };

struct Result {
  Status status;
  double grid_cost = 0.0;
  std::vector<Point> path{};
};

/** Octile lower bound for an eight-connected grid with nonnegative clearance penalties. */
[[nodiscard]] double octile(Cell from, Cell to, double resolution_m, double w_length);

/** Return true if every grid cell touched by a segment is traversable. */
[[nodiscard]] bool segmentIsFree(const Grid &grid, Point a, Point b, bool allow_unknown);

/** Search an immutable cost grid. Exceptions signal malformed inputs or parameters.
 *  The returned grid cost covers the discrete search, before smoothing and resampling.
 */
[[nodiscard]] Result plan(const Grid &grid, Point start, Point goal, const Options &options,
                          const std::function<bool()> &canceled = {});

} // namespace warehouse::planner
