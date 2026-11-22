cmake_minimum_required(VERSION 3.16)
project(nav_sim_tools LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
add_compile_options(-Wall -Wextra -Wpedantic -Werror)

find_package(ament_cmake REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-sim8 REQUIRED)

add_library(scene_layout INTERFACE)
target_include_directories(scene_layout INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
add_library(warehouse_scene_system SHARED src/scene_system.cpp)
target_link_libraries(warehouse_scene_system PRIVATE scene_layout gz-sim8::gz-sim8)
add_executable(generate_world src/generate_world.cpp)
target_link_libraries(generate_world PRIVATE scene_layout)
install(TARGETS warehouse_scene_system LIBRARY DESTINATION lib)
install(TARGETS generate_world RUNTIME DESTINATION lib/${PROJECT_NAME})
install(TARGETS scene_layout EXPORT scene_layout_targets)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(scene_layout_targets)

foreach(world IN ITEMS warehouse maze)
  add_custom_command(
    OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/${world}.sdf
    COMMAND $<TARGET_FILE:generate_world> ${world} ${CMAKE_CURRENT_BINARY_DIR}/${world}.sdf
    DEPENDS generate_world VERBATIM)
  list(APPEND worlds ${CMAKE_CURRENT_BINARY_DIR}/${world}.sdf)
endforeach()
add_custom_target(generated_worlds ALL DEPENDS ${worlds})
install(FILES ${worlds} DESTINATION share/${PROJECT_NAME}/worlds)

ament_environment_hooks(hooks/gazebo.sh.in)
ament_package()
