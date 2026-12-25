#!/bin/bash

# Default bag name if none provided
BAG_NAME=${1:-"slam_data_$(date +%Y%m%d_%H%M%S)"}

echo "Starting ROS2 bag recording for SLAM..."
echo "Recording to: $BAG_NAME"
echo "Required topics: /input_cloud, /imu, /odom, /tf, /tf_static"

# Record the topics
# --use-sim-time stamps the bag with the simulator's clock, like the data in it.
# /clock itself is left out; play the bag with: ros2 bag play <bag> --clock
ros2 bag record --use-sim-time \
    /input_cloud \
    /imu \
    /odom \
    /tf \
    /tf_static \
    -o "$BAG_NAME"

echo "Recording stopped."
