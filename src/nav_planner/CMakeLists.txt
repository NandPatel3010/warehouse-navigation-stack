cmake_minimum_required(VERSION 3.16)
project(nav_planner LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
add_compile_options(-Wall -Wextra -Wpedantic -Werror)

find_package(ament_cmake REQUIRED)
set(plugin_deps geometry_msgs nav2_core nav2_costmap_2d nav_msgs pluginlib rclcpp
  rclcpp_lifecycle tf2 tf2_geometry_msgs tf2_ros)
foreach(dependency IN LISTS plugin_deps)
  find_package(${dependency} REQUIRED)
endforeach()

add_library(planner_core STATIC src/planner_core.cpp)
set_target_properties(planner_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(planner_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(planner_core PUBLIC cxx_std_17)

add_library(planner_plugin SHARED src/planner_plugin.cpp)
target_link_libraries(planner_plugin planner_core)
ament_target_dependencies(planner_plugin ${plugin_deps})
pluginlib_export_plugin_description_file(nav2_core plugins.xml)

install(TARGETS planner_core EXPORT planner_core_targets ARCHIVE DESTINATION lib)
install(TARGETS planner_plugin LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(planner_core_targets HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(nav_planner_test test/planner_test.cpp)
  target_link_libraries(nav_planner_test planner_core)
endif()

ament_package()
