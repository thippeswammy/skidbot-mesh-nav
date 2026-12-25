cmake_minimum_required(VERSION 3.8)
project(skidbot_navigation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME}
)
install(PROGRAMS scripts/simple_localization_node.py scripts/simple_mbf_goal_bridge.py scripts/test_nav_goal.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
