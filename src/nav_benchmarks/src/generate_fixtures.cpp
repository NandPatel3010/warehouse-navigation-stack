#include "nav_sim_tools/scene.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

using warehouse::scene::Box;
constexpr double kResolution = 0.05;
constexpr double kOriginX = -6.0;
constexpr double kOriginY = -5.0;
constexpr int kWidth = 240;
constexpr int kHeight = 200;
constexpr unsigned kSeed = 1729;

void writeMap(const std::filesystem::path &directory, const std::string &name,
              const std::vector<Box> &boxes) {
  std::ofstream yaml(directory / (name + ".yaml"));
  yaml.exceptions(std::ios::failbit | std::ios::badbit);
  yaml << "image: " << name << ".pgm\nmode: trinary\nresolution: " << kResolution << "\norigin: ["
       << kOriginX << ", " << kOriginY
       << ", 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n";
  std::ofstream image(directory / (name + ".pgm"), std::ios::binary);
  image.exceptions(std::ios::failbit | std::ios::badbit);
  image << "P5\n" << kWidth << ' ' << kHeight << "\n255\n";
  for (int row = kHeight - 1; row >= 0; --row) {
    for (int column = 0; column < kWidth; ++column) {
      const double x = kOriginX + (column + 0.5) * kResolution;
      const double y = kOriginY + (row + 0.5) * kResolution;
      const bool inside = std::abs(x) < 5.8 && std::abs(y) < 4.8;
      const bool obstacle = std::any_of(boxes.begin(), boxes.end(), [&](const auto &box) {
        return std::abs(x - box.x_m) <= box.width_m * 0.5 &&
               std::abs(y - box.y_m) <= box.depth_m * 0.5;
      });
      image.put(static_cast<char>(obstacle ? 0 : (inside ? 254 : 205)));
    }
  }
}

void writeRoutes(const std::filesystem::path &path, std::mt19937 rng) {
  constexpr std::array<std::pair<double, double>, 18> positions{{
      {-4.9, -3.2},
      {-4.9, -1.0},
      {-4.9, 1.0},
      {-4.9, 3.2},
      {4.9, -3.2},
      {4.9, -1.0},
      {4.9, 1.0},
      {4.9, 3.2},
      {0.0, -3.5},
      {0.0, -1.0},
      {0.0, 1.0},
      {0.0, 3.6},
      {-2.6, -1.0},
      {-2.6, 1.0},
      {-2.6, -3.3},
      {2.6, -1.0},
      {2.6, 1.0},
      {2.6, -3.3},
  }};
  std::ofstream routes(path);
  routes.exceptions(std::ios::failbit | std::ios::badbit);
  routes << "route_id,seed,start_x_m,start_y_m,start_yaw_rad,goal_x_m,goal_y_m,goal_yaw_rad\n";
  std::set<std::pair<std::size_t, std::size_t>> used;
  std::uniform_int_distribution<std::size_t> index(0, positions.size() - 1);
  std::uniform_real_distribution<double> heading(-std::acos(-1.0), std::acos(-1.0));
  for (int route = 0; route < 30;) {
    const auto first = index(rng);
    const auto second = index(rng);
    const auto a = positions[first];
    const auto b = positions[second];
    if (std::hypot(a.first - b.first, a.second - b.second) < 3.0 ||
        !used.emplace(first, second).second) {
      continue;
    }
    routes << route << ',' << kSeed + static_cast<unsigned>(route) << ',' << a.first << ','
           << a.second << ',' << heading(rng) << ',' << b.first << ',' << b.second << ','
           << heading(rng) << '\n';
    ++route;
  }
}

} // namespace

int main(int argc, char **argv) {
  try {
    if (argc != 3) {
      throw std::invalid_argument("usage: generate_fixtures MAPS_DIRECTORY ROUTES_CSV");
    }
    using namespace warehouse::scene;
    const std::filesystem::path directory(argv[1]);
    std::filesystem::create_directories(directory);
    const std::filesystem::path routes(argv[2]);
    if (!routes.parent_path().empty()) {
      std::filesystem::create_directories(routes.parent_path());
    }
    std::mt19937 rng(kSeed);
    std::uniform_real_distribution<double> jitter(-0.10, 0.10);
    const std::vector<Box> boundary(kBoundary.begin(), kBoundary.end());
    auto warehouse = boundary;
    warehouse.insert(warehouse.end(), kShelves.begin(), kShelves.end());
    writeMap(directory, "warehouse_geometry", warehouse);
    auto narrow = boundary;
    for (int row = -2; row <= 2; ++row) {
      narrow.push_back({"aisle", -2.3 + jitter(rng), 1.5 * row, 4.6, 0.76, 1.0});
      narrow.push_back({"aisle", 2.9 + jitter(rng), 1.5 * row, 4.0, 0.78, 1.0});
    }
    writeMap(directory, "synthetic_narrow", narrow);
    auto scattered = boundary;
    for (int row = -2; row <= 2; ++row) {
      for (int column = -2; column <= 2; ++column) {
        scattered.push_back(
            {"prop", column * 2.0 + jitter(rng), row * 1.5 + jitter(rng), 0.55, 0.60, 1.0});
      }
    }
    writeMap(directory, "synthetic_scattered", scattered);
    auto maze = boundary;
    for (auto wall : kMaze) {
      wall.x_m += jitter(rng);
      maze.push_back(wall);
    }
    writeMap(directory, "synthetic_maze", maze);
    writeRoutes(routes, std::mt19937(kSeed));
    return 0;
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
