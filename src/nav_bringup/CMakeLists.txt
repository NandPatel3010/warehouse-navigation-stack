cmake_minimum_required(VERSION 3.16)
project(nav_bringup LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(workspace_smoke_test test/workspace_smoke_test.cpp)
  target_compile_options(workspace_smoke_test PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
function(install_tree profile planner_id controller_id)
  configure_file(behavior_trees/navigation.xml.in behavior_trees/${profile}.xml @ONLY)
  install(FILES "${CMAKE_CURRENT_BINARY_DIR}/behavior_trees/${profile}.xml"
    DESTINATION share/${PROJECT_NAME}/behavior_trees)
endfunction()
install_tree(navfn_dwb NavFn DWB)
install_tree(warehouse_dwb Warehouse DWB)
install_tree(warehouse_pp Warehouse WarehousePP)
install_tree(warehouse_rpp Warehouse RPP)

ament_package()
