cmake_minimum_required(VERSION 3.8)
project(tiago_pro_isaac)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch urdf
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  scripts/export_urdf.py
  scripts/home_pose.py
  scripts/moveit_goal_test.py
  scripts/nav2_goal_test.py
  scripts/scan_fov_filter.py
  scripts/scan_merger.py
  scripts/virtual_base_driver.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
