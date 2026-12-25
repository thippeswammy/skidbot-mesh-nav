import os
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import SetParameter
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def generate_launch_description():

    # 1. Simulation
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('skidbot_gazebo'), 'launch', 'simulation.launch.py'))
    )

    # 2. Perception (Elevation Mapping)
    perception = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('skidbot_mapping'), 'launch', 'perception.launch.py'))
    )

    # 3. Mesh Generation (Optional: Can be run manually or triggered)
    # mesh_gen = IncludeLaunchDescription(
    #    PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('skidbot_mapping'), 'launch', 'mesh_gen.launch.py'))
    # )

    # 4. Navigation
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('skidbot_navigation'), 'launch', 'mesh_server.launch.py'))
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='true: follow /clock (simulator or bag); false: wall clock'),
        SetParameter(name='use_sim_time', value=LaunchConfiguration('use_sim_time')),
        simulation,
        perception,
        # mesh_gen, 
        navigation
    ])
