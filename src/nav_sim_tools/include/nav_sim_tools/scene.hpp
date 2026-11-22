#pragma once

#include <array>

namespace warehouse::scene {

struct Box {
  const char *name;
  double x_m;
  double y_m;
  double width_m;
  double depth_m;
  double height_m;
};

inline constexpr double kSpawnX = -4.9;
inline constexpr double kSpawnY = -3.2;
inline constexpr double kParkX = 20.0;
inline constexpr Box kMovingBox{"moving_box", -2.9, -3.2, 0.55, 0.55, 0.68};
inline constexpr Box kBlockingBox{"blocking_box", 0.0, -1.0, 1.58, 0.65, 0.68};

inline constexpr std::array<Box, 4> kBoundary{{
    {"west", -5.8, 0, 0.16, 9.76, 1.8},
    {"east", 5.8, 0, 0.16, 9.76, 1.8},
    {"north", 0, 4.8, 11.76, 0.16, 1.8},
    {"south", 0, -4.8, 11.76, 0.16, 1.8},
}};

inline constexpr std::array<Box, 11> kShelves{{
    {"shelf_a1", -2.7, -2.0, 3.5, 0.55, 1.4},
    {"shelf_a2", 2.7, -2.0, 3.5, 0.55, 1.4},
    {"shelf_b1", -2.7, 0.0, 3.5, 0.55, 1.4},
    {"shelf_b2", 2.7, 0.0, 3.5, 0.55, 1.4},
    {"shelf_c1", -2.7, 2.0, 3.5, 0.55, 1.4},
    {"shelf_c2", 2.7, 2.0, 3.5, 0.55, 1.4},
    {"pallet", 3.4, 3.3, 1.0, 0.7, 0.7},
    {"cart", -3.6, 3.5, 0.8, 0.6, 0.85},
    {"receiving_cabinet", 1.60, -3.45, 0.48, 0.90, 1.30},
    {"service_cabinet", -2.05, 1.45, 0.82, 0.38, 1.10},
    {"packing_station", 1.85, 3.05, 0.60, 0.54, 0.92},
}};

inline constexpr std::array<Box, 5> kMaze{{
    {"maze_a", -3.5, 0.8, 0.18, 7.6, 1.4},
    {"maze_b", -1.7, -0.8, 0.18, 7.6, 1.4},
    {"maze_c", 0.5, 0.8, 0.18, 7.6, 1.4},
    {"maze_d", 2.5, -0.8, 0.18, 7.6, 1.4},
    {"maze_e", 4.1, 1.8, 0.18, 5.7, 1.4},
}};

} // namespace warehouse::scene
