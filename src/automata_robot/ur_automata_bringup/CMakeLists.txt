cmake_minimum_required(VERSION 3.22)
project(ur_automata_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/orchestrator_interface.py DESTINATION lib/${PROJECT_NAME}
        RENAME orchestrator_interface)
install(PROGRAMS scripts/joint_state_prefix.py DESTINATION lib/${PROJECT_NAME}
        RENAME joint_state_prefix)

ament_package()
