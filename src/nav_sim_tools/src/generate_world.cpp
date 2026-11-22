#include "nav_sim_tools/scene.hpp"

#include <fstream>
#include <iostream>
#include <string>
#include <string_view>

namespace {

void addBox(std::ostream &out, warehouse::scene::Box box, std::string_view color) {
  const auto geometry = [&] {
    out << "<geometry><box><size>" << box.width_m << ' ' << box.depth_m << ' ' << box.height_m
        << "</size></box></geometry>";
  };
  out << "<model name='" << box.name << "'><static>true</static><pose>" << box.x_m << ' ' << box.y_m
      << ' ' << box.height_m * 0.5 << " 0 0 0</pose>\n"
      << "<link name='body'><collision name='collision'>";
  geometry();
  out << "</collision><visual name='visual'>";
  geometry();
  out << "<material><ambient>" << color << "</ambient><diffuse>" << color
      << "</diffuse></material></visual></link></model>\n";
}

} // namespace

int main(int argc, char **argv) {
  using namespace warehouse::scene;
  if (argc != 3 ||
      (std::string_view(argv[1]) != "warehouse" && std::string_view(argv[1]) != "maze")) {
    std::cerr << "usage: generate_world warehouse|maze OUTPUT.sdf\n";
    return 1;
  }
  const std::string world = argv[1];
  std::ofstream out(argv[2]);
  out << "<?xml version='1.0'?><sdf version='1.9'><world name='" << world << "'>\n";
  out << R"(
  <physics name="standard" type="ode">
    <max_step_size>0.001</max_step_size><real_time_factor>1</real_time_factor>
  </physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
    <render_engine>ogre2</render_engine>
  </plugin>
  <plugin filename="libwarehouse_scene_system.so" name="warehouse::scene::SceneSystem"/>
  <scene><ambient>0.45 0.45 0.45 1</ambient><background>0.75 0.79 0.80 1</background></scene>
  <light name="sun" type="directional">
    <pose>0 0 8 0 0 0</pose><direction>-0.4 -0.3 -1</direction>
    <diffuse>0.8 0.8 0.75 1</diffuse><specular>0.15 0.15 0.15 1</specular>
  </light>
  )";
  addBox(out, {"floor", 0, 0, 45, 45, 0.10}, "0.48 0.50 0.52 1");
  // The floor's top is 0.10 m, so spawn_z uses 0.11 m.
  for (const auto &wall : kBoundary) {
    addBox(out, wall, "0.62 0.70 0.75 1");
  }
  if (world == "warehouse") {
    for (const auto &shelf : kShelves) {
      addBox(out, shelf, "0.18 0.29 0.39 1");
    }
    auto moving = kMovingBox;
    auto blocker = kBlockingBox;
    moving.x_m = kParkX;
    blocker.x_m = kParkX + 2.0;
    addBox(out, moving, "0.86 0.48 0.08 1");
    addBox(out, blocker, "0.75 0.19 0.13 1");
  } else {
    for (const auto &wall : kMaze) {
      addBox(out, wall, "0.31 0.40 0.50 1");
    }
  }
  out << "</world></sdf>\n";
  return out ? 0 : 1;
}
