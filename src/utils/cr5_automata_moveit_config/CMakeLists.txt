cmake_minimum_required(VERSION 3.22)
project(cr5_automata_moveit_config)

find_package(ament_cmake REQUIRED)

# launch/ is not installed: robot1 is driven by its own PC, its move_group and
# controllers must never start in the ROS domain of this robot.
install(DIRECTORY config meshes urdf DESTINATION share/${PROJECT_NAME})
install(FILES .setup_assistant DESTINATION share/${PROJECT_NAME})

ament_package()
