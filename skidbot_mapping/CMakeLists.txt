cmake_minimum_required(VERSION 3.8)
project(skidbot_mapping)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(grid_map_msgs REQUIRED)
find_package(grid_map_pcl REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_executable(pcd_to_gridmap_node src/pcd_to_gridmap_node.cpp)
ament_target_dependencies(pcd_to_gridmap_node
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  grid_map_ros
  grid_map_msgs
  grid_map_pcl
  pcl_ros
  pcl_conversions
  tf2
  tf2_ros
  tf2_geometry_msgs
)
install(TARGETS pcd_to_gridmap_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config rviz maps
  DESTINATION share/${PROJECT_NAME}
)
install(PROGRAMS scripts/grid_map_to_mesh.py scripts/pcd_publisher.py scripts/generate_perfect_pcd.py scripts/view_h5.py scripts/record_slam.sh scripts/create_grid_map.sh
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
