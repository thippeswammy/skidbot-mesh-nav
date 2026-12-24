# mesh-navigation-robot

Navigation over uneven terrain for `mesh_bot`, a simulated four-wheel robot with a 3D lidar and IMU, planning on a **3D mesh** with Move Base Flex and `mesh_navigation`.

## Status

Tested on ROS 2 Jazzy:

| Part | State |
|---|---|
| Build of the mesh stack and `mesh_nav_bringup` | Works |
| Simulation, localization, goal forwarding from RViz | Works |
| Planning and driving on a flat test mesh, obstacle layer off | Works |
| Planning on the included terrain maps | **Does not work** |

Two problems remain:

1. **The included maps are not drivable surfaces.** They are an export of the world's collision shapes, with tops, bottoms and walls. `height_diff` marks almost every vertex as too steep. A new mesh of the ground surface is needed.
2. **The obstacle layer blocks every path.** This happens even on a flat mesh. Its input is the raw point cloud, ground returns included, which is the likely reason.

## Build

```bash
mkdir -p ws/src && cd ws/src
git clone https://github.com/thippeswammy/mesh-navigation-robot
cd ..
colcon build --packages-up-to mesh_nav_bringup mbf_mesh_nav cvp_mesh_planner mesh_controller mesh_layers
source install/setup.bash
```

Building the whole workspace also builds `elevation_mapping_cupy`, which needs a CUDA GPU setup.

## Run

```bash
ros2 launch mesh_nav_bringup mesh_navigation_3d.launch.py
```

Sometimes the Gazebo to ROS bridge (`parameter_bridge`) crashes at startup, and no clock or sensor data arrives. Stop the launch and start it again.

The RViz mesh and Move Base Flex plugins that the RViz layout refers to are not part of the build command above and were not tested. Goals sent with **2D Goal Pose** are forwarded to the mesh planner.

## Still here from before

`navigation_3d.launch.py` uses Nav2 instead of the mesh planner. It stays until mesh navigation works on the terrain. Nav2 with a 3D lidar otherwise lives in [nav2-3d-lidar-robot](https://github.com/thippeswammy/nav2-3d-lidar-robot).
