cmake_minimum_required(VERSION 3.16)
project(nav_controller LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
add_compile_options(-Wall -Wextra -Wpedantic -Werror)

find_package(ament_cmake REQUIRED)
set(plugin_deps geometry_msgs nav2_core nav2_costmap_2d nav_msgs pluginlib rclcpp
  rclcpp_lifecycle tf2 tf2_geometry_msgs tf2_ros std_msgs)
foreach(dependency IN LISTS plugin_deps)
  find_package(${dependency} REQUIRED)
endforeach()

add_library(controller_core STATIC src/controller_core.cpp)
set_target_properties(controller_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(controller_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(controller_core PUBLIC cxx_std_17)

add_library(controller_plugin SHARED src/controller_plugin.cpp)
target_link_libraries(controller_plugin controller_core)
ament_target_dependencies(controller_plugin ${plugin_deps})
pluginlib_export_plugin_description_file(nav2_core plugins.xml)

install(TARGETS controller_core EXPORT controller_core_targets ARCHIVE DESTINATION lib)
install(TARGETS controller_plugin LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(controller_core_targets HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(nav_controller_test test/controller_test.cpp)
  target_link_libraries(nav_controller_test controller_core)
endif()

ament_package()
