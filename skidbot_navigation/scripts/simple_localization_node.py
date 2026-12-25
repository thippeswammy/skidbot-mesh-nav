#!/usr/bin/env python3

import numpy as np

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped, PoseArray
from nav_msgs.msg import Odometry
import tf2_ros
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

class SimpleLocalizationNode(Node):
    def __init__(self):
        super().__init__('simple_localization_node')
        
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('z_offset', 0.0)
        
        self.map_frame = self.get_parameter('map_frame').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.z_offset = self.get_parameter('z_offset').value
        
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        # Subscribe to Gazebo Ground Truth Pose
        # The bridge typically publishes to /model/<name>/pose of type tf2_msgs/TFMessage or geometry_msgs/PoseArray
        # But commonly we bridge /model/skidbot/odometry which is Odometry.
        # Let's use the same Odometry topic from the bridge, but treat it as absolute truth for map->base
        # Subscribe to Gazebo Ground Truth Pose (Bridged as PoseStamped)
        from tf2_msgs.msg import TFMessage
        self.pose_sub = self.create_subscription(
            TFMessage,
            '/tf_gt',
            self.tf_gt_callback,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        )
        
        self.get_logger().info("Simple Localization Node (TF-GT) Started. Waiting for /tf_gt...")

    def tf_gt_callback(self, msgs):
        # find the transform from world/uneven_terrain to base_footprint (or link)
        # Gazebo PosePublisher with static_publisher:true usually publishes world->model
        for transform in msgs.transforms:
            # Check for the robot's model pose
            if transform.child_frame_id == 'skidbot':
                t_map_base = self.transform_to_matrix(transform.transform)
                # Apply Z-offset to align base_footprint with ground truth mesh
                t_map_base[2, 3] += self.z_offset
                self.process_localization(t_map_base, transform.header.stamp)
                break

    def process_localization(self, t_map_base, stamp):
        # 2. Get T_odom_base from TF
        try:
            # Look up the latest available transform
            trans = self.tf_buffer.lookup_transform(
                self.odom_frame,
                self.base_frame,
                rclpy.time.Time()
            )
            
            t_odom_base = self.transform_to_matrix(trans.transform)
            
            # 3. Compute T_map_odom
            t_map_odom = t_map_base @ np.linalg.inv(t_odom_base)
            
            # 4. publish
            self.publish_transform(t_map_odom, stamp)
            
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
            self.get_logger().warn(f"Could not lookup odom->base: {e}", throttle_duration_sec=5.0)
            pass

    def transform_to_matrix(self, transform):
        """Return the 4x4 homogeneous matrix of a geometry_msgs/Transform."""
        q = transform.rotation
        x, y, z, w = np.array([q.x, q.y, q.z, q.w]) / np.linalg.norm([q.x, q.y, q.z, q.w])
        matrix = np.identity(4)
        matrix[:3, :3] = [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
        t = transform.translation
        matrix[:3, 3] = [t.x, t.y, t.z]
        return matrix

    @staticmethod
    def matrix_to_quaternion(matrix):
        """Return (x, y, z, w) for the rotation part of a 4x4 matrix."""
        m = matrix[:3, :3]
        # Eigenvector of the largest eigenvalue of this symmetric matrix is the quaternion
        k = np.array([
            [m[0, 0] - m[1, 1] - m[2, 2], 0, 0, 0],
            [m[0, 1] + m[1, 0], m[1, 1] - m[0, 0] - m[2, 2], 0, 0],
            [m[0, 2] + m[2, 0], m[1, 2] + m[2, 1], m[2, 2] - m[0, 0] - m[1, 1], 0],
            [m[2, 1] - m[1, 2], m[0, 2] - m[2, 0], m[1, 0] - m[0, 1], m[0, 0] + m[1, 1] + m[2, 2]],
        ]) / 3.0
        values, vectors = np.linalg.eigh(k)
        q = vectors[:, np.argmax(values)]
        return q if q[3] >= 0 else -q

    def publish_transform(self, matrix, stamp):
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = self.map_frame
        t.child_frame_id = self.odom_frame
        
        t.transform.translation.x = float(matrix[0, 3])
        t.transform.translation.y = float(matrix[1, 3])
        t.transform.translation.z = float(matrix[2, 3])
        
        q = self.matrix_to_quaternion(matrix)
        t.transform.rotation.x = float(q[0])
        t.transform.rotation.y = float(q[1])
        t.transform.rotation.z = float(q[2])
        t.transform.rotation.w = float(q[3])
        
        self.tf_broadcaster.sendTransform(t)

def main(args=None):
    rclpy.init(args=args)
    node = SimpleLocalizationNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
