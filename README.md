# skidbot-mesh-nav

Navigation over uneven terrain for `skidbot`, a simulated four-wheel skid-steer robot with a 3D lidar and IMU, planning on a **3D mesh** with Move Base Flex and `mesh_navigation`.

## Status

Tested on ROS 2 Jazzy:

| Part | State |
|---|---|
| Build of the mesh stack and the `skidbot_*` packages | Works |
| Simulation, localization, goal forwarding from RViz | Works |
| Planning and driving on a flat test mesh, obstacle layer off | Works |
| Planning on the included terrain maps | **Does not work** |

Two problems remain:

1. **The included maps are not drivable surfaces.** They are an export of the world's collision shapes, with tops, bottoms and walls. `height_diff` marks almost every vertex as too steep. A new mesh of the ground surface is needed.
2. **The obstacle layer blocks every path.** This happens even on a flat mesh. Its input is the raw point cloud, ground returns included, which is the likely reason.

## Packages

Each folder has one job.

| Folder | What it holds |
|---|---|
| `skidbot_description` | The robot model |
| `skidbot_gazebo` | Simulation: the terrain world |
| `skidbot_mapping` | 3D lidar SLAM, grid maps, mesh generation, saved maps |
| `skidbot_navigation` | Mesh navigation, localization, goal forwarding, and a Nav2 alternative |
| `skidbot_bringup` | Simulation, perception and mesh server together |
| `external` | Third-party code: `mesh_navigation`, `mesh_tools`, `move_base_flex`, `lvr2`, `lidarslam_ros2`, `elevation_mapping_cupy` |

## Build

```bash
mkdir -p skidbot-mesh-nav-ws/src && cd skidbot-mesh-nav-ws/src
git clone https://github.com/thippeswammy/skidbot-mesh-nav
cd ..
colcon build --packages-up-to skidbot_bringup mbf_mesh_nav cvp_mesh_planner mesh_controller mesh_layers
source install/setup.bash
```

Building the whole workspace also builds `elevation_mapping_cupy`, which needs a CUDA GPU setup.

## Run

| Command | What it does |
|---|---|
| `ros2 launch skidbot_navigation sim_mesh_navigation.launch.py` | Simulation and mesh navigation: the main one |
| `ros2 launch skidbot_gazebo simulation.launch.py` | Simulation only |
| `ros2 launch skidbot_mapping mapping_3d.launch.py` | Simulation and 3D lidar SLAM |
| `ros2 run skidbot_mapping record_slam.sh <name>` | Record a bag while mapping |
| `ros2 launch skidbot_mapping mapping_from_bag.launch.py` | SLAM from a bag played with `ros2 bag play` |
| `ros2 launch skidbot_navigation sim_nav2.launch.py` | Nav2 in place of the mesh planner (does not work yet, see below) |
| `ros2 launch skidbot_bringup full_stack.launch.py` | Needs `elevation_mapping_cupy` and CUDA (not tested) |

Since the split, `sim_mesh_navigation.launch.py` has reached a goal only on a flat test mesh, with the `obstacle` and `obstacle_inflation` layers removed from `mbf_mesh.yaml`. As committed, it answers `No path found`. The simulation and mapping launches were only checked for starting up and using the right clock.

`sim_nav2.launch.py` needs `ros-<distro>-spatio-temporal-voxel-layer`. Even with it, Nav2 does not become active on Jazzy: its bring-up also starts a collision monitor, which `nav2.yaml` does not configure, and stops there. The docking server it starts is not configured either.

Goals sent with RViz's **2D Goal Pose** are forwarded to the mesh planner. The RViz mesh and Move Base Flex plugins that the RViz layout refers to are not part of the build command above and were not tested.

The bridge that carries `/clock` can abort with `failed to publish message`, mostly while nodes are starting. It restarts by itself. The sensor bridge has also aborted once at startup in testing; if no sensor data arrives, start the launch again.

## Clock

Every launch file takes `use_sim_time` and applies it to all the nodes it starts. It is `true` by default, so time comes from `/clock` (Gazebo, or a bag being played). `grid_map_visualization.launch.py` and `elevation_mapping.launch.py` default to `false`, the computer's clock.

`record_slam.sh` stamps the bag with simulator time. Play it with `ros2 bag play <folder> --clock` while `mapping_from_bag.launch.py` is running.

## Related repositories

- [diffbot-nav2](https://github.com/thippeswammy/diffbot-nav2): a different, two-wheel robot that navigates with Nav2 on a flat grid, for level floors.

The layout before this split is tagged [`before-restructure`](https://github.com/thippeswammy/skidbot-mesh-nav/tree/before-restructure).
