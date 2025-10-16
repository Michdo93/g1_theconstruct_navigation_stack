#!/usr/bin/env python3
# minimal_mapper.py
#
# Subscribes to a PointCloud2 and an Odometry topic,
# accumulates points in map frame using the latest odom pose,
# and saves a PCD map via Open3D.

import atexit
import math
import numpy as np
import open3d as o3d

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2  # built-in converter in ROS 2 Python


def quat_to_rot(qx, qy, qz, qw):
    """Quaternion → 3x3 rotation matrix (ROS xyzw)."""
    x, y, z, w = qx, qy, qz, qw
    xx, yy, zz = x*x, y*y, z*z
    xy, xz, yz = x*y, x*z, y*z
    wx, wy, wz = w*x, w*y, w*z
    R = np.array([
        [1 - 2*(yy + zz),     2*(xy - wz),         2*(xz + wy)],
        [    2*(xy + wz),  1 - 2*(xx + zz),        2*(yz - wx)],
        [    2*(xz - wy),      2*(yz + wx),    1 - 2*(xx + yy)]
    ], dtype=np.float64)
    return R


class MinimalMapper(Node):
    def __init__(self):
        super().__init__('minimal_mapper')

        # ---------- parameters ----------
        self.declare_parameter('cloud_topic', '/livox/lidar')
        self.declare_parameter('odom_topic', '/Odometry')
        self.declare_parameter('output_pcd', 'map.pcd')
        self.declare_parameter('save_every_n_clouds', 50)
        self.declare_parameter('voxel_downsample', 0.0)  # 0 disables

        self.cloud_topic = self.get_parameter('cloud_topic').get_parameter_value().string_value
        self.odom_topic = self.get_parameter('odom_topic').get_parameter_value().string_value
        self.output_pcd = self.get_parameter('output_pcd').get_parameter_value().string_value
        self.save_every_n = self.get_parameter('save_every_n_clouds').get_parameter_value().integer_value
        self.voxel_size = float(self.get_parameter('voxel_downsample').get_parameter_value().double_value)

        # ---------- state ----------
        self.has_pose = False
        self.R = np.eye(3)
        self.t = np.zeros((3, 1))
        self.cloud_counter = 0

        self.map_o3d = o3d.geometry.PointCloud()

        # ---------- subs ----------
        self.sub_odom = self.create_subscription(Odometry, self.odom_topic, self.odom_cb, 50)
        self.sub_cloud = self.create_subscription(PointCloud2, self.cloud_topic, self.cloud_cb, 10)

        self.get_logger().info(f'minimal_mapper: listening cloud="{self.cloud_topic}", odom="{self.odom_topic}"')
        self.get_logger().info(f'writing PCD to "{self.output_pcd}" (every {self.save_every_n} clouds; voxel={self.voxel_size if self.voxel_size>0 else "off"})')

        # save on exit
        atexit.register(self.save_map_safely)

    # ---------- callbacks ----------
    def odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.R = quat_to_rot(q.x, q.y, q.z, q.w)
        self.t = np.array([[p.x], [p.y], [p.z]], dtype=np.float64)
        self.has_pose = True

    def cloud_cb(self, msg: PointCloud2):
        if not self.has_pose:
            self.get_logger().warn_once('No odometry received yet; skipping clouds until odom arrives.')
            return

        # Read xyz (ignore NaNs)
        pts_iter = point_cloud2.read_points(msg, field_names=('x','y','z'), skip_nans=True)
        pts = np.fromiter((c for xyz in pts_iter for c in xyz), dtype=np.float64)
        if pts.size == 0:
            return
        pts = pts.reshape(-1, 3).T  # 3xN

        # Transform to map frame using latest odom pose: p_map = R*p + t
        pts_map = (self.R @ pts) + self.t  # 3xN
        pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts_map.T))

        # Optionally downsample each incoming cloud before merging
        if self.voxel_size > 0.0:
            pc = pc.voxel_down_sample(self.voxel_size)

        # Accumulate
        self.map_o3d += pc
        self.cloud_counter += 1

        # Periodic save
        if self.cloud_counter % self.save_every_n == 0:
            self.save_map()

    # ---------- io ----------
    def save_map(self):
        if len(self.map_o3d.points) == 0:
            self.get_logger().warn('save_map: no points yet.')
            return

        map_out = self.map_o3d
        # (optional) final downsample before writing
        if self.voxel_size > 0.0:
            map_out = map_out.voxel_down_sample(self.voxel_size)

        o3d.io.write_point_cloud(self.output_pcd, map_out, write_ascii=False, compressed=False)
        self.get_logger().info(f'PCD saved: {self.output_pcd}  (points: {len(map_out.points)})')

    def save_map_safely(self):
        try:
            self.save_map()
        except Exception as e:
            # avoid noisy tracebacks on Ctrl+C
            print(f"[minimal_mapper] save on exit failed: {e}")


def main():
    rclpy.init()
    node = MinimalMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
