cmake_minimum_required(VERSION 3.8)
project(robot_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch urdf worlds
  DESTINATION share/${PROJECT_NAME}/
)

install(PROGRAMS scripts/cloud_to_livox_custom.py scripts/gripper_standin.py scripts/sim_glasses.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
