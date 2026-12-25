# skidbot-mesh-nav

Navigation over uneven terrain for `skidbot`, a simulated four-wheel skid-steer robot with a 3D lidar and IMU, planning on a **3D mesh** with Move Base Flex and `mesh_navigation`.

## Status

Tested on ROS 2 Jazzy:

| Part | State |
|---|---|
| Build of the mesh stack and the `skidbot_*` packages | Works |
| Simulation, localization, goal forwarding from RViz | Works |
| Planning and driving on the included terrain (ramps, platform, obstacles), obstacle layer on | Works |
| A new obstacle seen only by the lidar | Works: the path goes around it |
| Nav2 in place of the mesh planner | **Does not work** |

These results are from the simulator, with the robot's position taken from Gazebo's ground truth.

## The navigation mesh

`skidbot_mapping/maps/uneven_terrain.ply` is the drivable surface of the world: one connected sheet, with walls, obstacles and the sides of the platform left out. After changing the world, make it again:

```bash
python3 skidbot_gazebo/scripts/sdf_to_ply.py skidbot_gazebo/worlds/uneven_terrain.world \
    skidbot_mapping/maps/uneven_terrain.ply
```

then rebuild `skidbot_mapping`. The launch file starts a fresh working file (`~/mesh_navigation_map.h5`) each time, so the new mesh and any changed layer settings take effect. If you pass your own `mesh_map_working_path`, delete that file after such a change.

## Changes to third-party code

| Where | Change |
|---|---|
| `mesh_layers` obstacle layer | New `min_obstacle_height`, so that lidar returns from the ground are not counted as obstacles |
| `mesh_layers` inflation layer | `inflation_radius` and `inscribed_radius` are now applied in metres; a stray square root had shrunk a 0.4 m keep-out to 0.16 m |
| `mbf_abstract_nav` | A new goal sent while driving no longer crashes the server when the robot arrives |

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

`sim_mesh_navigation.launch.py` has been tested by driving to goals across the terrain, with and without an added box, and by sending new goals while driving. The controller finishes a goal only once the robot also faces roughly the goal's direction. The simulation and mapping launches were only checked for starting up and using the right clock.

`sim_nav2.launch.py` needs `ros-<distro>-spatio-temporal-voxel-layer`. Even with it, Nav2 does not become active on Jazzy: its bring-up also starts a collision monitor, which `nav2.yaml` does not configure, and stops there. The docking server it starts is not configured either.

Goals sent with RViz's **2D Goal Pose** are forwarded to the mesh planner. The RViz mesh and Move Base Flex plugins that the RViz layout refers to are not part of the build command above and were not tested.

The bridge that carries `/clock` can abort with `failed to publish message`, mostly while nodes are starting. It restarts by itself. The sensor bridge has also aborted once at startup in testing; if no sensor data arrives, start the launch again.

## Clock

Every launch file takes `use_sim_time` and applies it to all the nodes it starts. It is `true` by default, so time comes from `/clock` (Gazebo, or a bag being played). `grid_map_visualization.launch.py` and `elevation_mapping.launch.py` default to `false`, the computer's clock.

`record_slam.sh` stamps the bag with simulator time. Play it with `ros2 bag play <folder> --clock` while `mapping_from_bag.launch.py` is running.

## Related repositories

- [diffbot-nav2](https://github.com/thippeswammy/diffbot-nav2): a different, two-wheel robot that navigates with Nav2 on a flat grid, for level floors.

The layout before this split is tagged [`before-restructure`](https://github.com/thippeswammy/skidbot-mesh-nav/tree/before-restructure).
