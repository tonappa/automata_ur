cmake_minimum_required(VERSION 3.8)
project(ur_automata_scan)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometric_shapes REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json REQUIRED)

# planning_scene_client.hpp is used by ur_automata_hsi.
install(DIRECTORY include/ DESTINATION include)

# OR-Tools from /opt/ortools (docker/Dockerfile); without it only the headers are
# installed. Searched after the ROS packages: its prefix holds a Boost config that
# MoveIt would otherwise pick instead of the system Boost.
list(APPEND CMAKE_PREFIX_PATH /opt/ortools)
find_package(ortools CONFIG QUIET)
if(NOT ortools_FOUND)
  message(WARNING "OR-Tools not found in /opt/ortools: scan_tsp_node is not built.")
  ament_package()
  return()
endif()

# Waypoints, sequence DP, recording and plan files, PTP time estimate: no ROS node.
add_library(scan_core STATIC
  src/sphere_waypoint_generator.cpp
  src/scan_sequence_planner.cpp
  src/scan_recording.cpp
  src/plan_file.cpp
  src/tsp_planning.cpp
)
target_include_directories(scan_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(scan_core geometry_msgs Eigen3)
target_link_libraries(scan_core yaml-cpp::yaml-cpp)

# OR-Tools headers (abseil, protobuf) stay inside route_solver.cpp.
add_library(route_solver STATIC src/route_solver.cpp)
target_include_directories(route_solver PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(route_solver PRIVATE ortools::ortools)

add_executable(scan_tsp_node
  src/scan_tsp_node.cpp
  src/scan_plan.cpp
  src/scan_execute.cpp
  src/scan_common.cpp
)
target_link_libraries(scan_tsp_node
  scan_core
  route_solver
  yaml-cpp::yaml-cpp
  nlohmann_json::nlohmann_json
)
ament_target_dependencies(scan_tsp_node
  rclcpp
  geometry_msgs
  visualization_msgs
  moveit_ros_planning_interface
  moveit_ros_planning
  moveit_msgs
  Eigen3
  std_msgs
  std_srvs
  geometric_shapes
  tf2_eigen
  tf2_ros
)
# Keep /opt/ortools/lib in the rpath of the installed binary.
set_target_properties(scan_tsp_node PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)

install(TARGETS scan_tsp_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_sequence_planner test/test_sequence_planner.cpp)
  target_link_libraries(test_sequence_planner scan_core)
  ament_add_gtest(test_sectors test/test_sectors.cpp)
  target_link_libraries(test_sectors scan_core)
  ament_target_dependencies(test_sectors geometry_msgs Eigen3)
  ament_add_gtest(test_scan_recording test/test_scan_recording.cpp)
  target_link_libraries(test_scan_recording scan_core)
  ament_add_gtest(test_plan_file test/test_plan_file.cpp)
  target_link_libraries(test_plan_file scan_core)
  ament_add_gtest(test_tsp_planning test/test_tsp_planning.cpp)
  target_link_libraries(test_tsp_planning scan_core route_solver)
  ament_add_gtest(test_frustum_markers test/test_frustum_markers.cpp)
  target_include_directories(test_frustum_markers PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_target_dependencies(test_frustum_markers rclcpp visualization_msgs)
endif()

ament_package()
