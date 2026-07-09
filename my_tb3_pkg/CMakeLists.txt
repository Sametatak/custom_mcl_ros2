cmake_minimum_required(VERSION 3.10)
project(my_tb3_pkg)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  launch
  config
  maps
  models
  rviz
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/emcl2_icp_supervisor_node.py
  scripts/icp_scan_match_quality_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
