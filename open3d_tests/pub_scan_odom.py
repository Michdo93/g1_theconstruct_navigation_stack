#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Header
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
import numpy as np

class Pub(Node):
    def __init__(self):
        super().__init__('pub_scan_odom')
        self.pub_scan = self.create_publisher(PointCloud2, '/cloud_registered', 10)
        self.pub_odom = self.create_publisher(Odometry, '/Odometry', 10)

        # Precompute a small flat grid of points (no Open3D needed)
        xs = np.linspace(-5.0, 5.0, 60, dtype=np.float32)
        ys = np.linspace(-5.0, 5.0, 60, dtype=np.float32)
        self.points = np.array([(x, y, 0.0) for x in xs for y in ys], dtype=np.float32)

        self.timer = self.create_timer(0.1, self.tick)  # 10 Hz

    def tick(self):
        now = self.get_clock().now().to_msg()

        # Build PointCloud2 with a Header up front (returns a message, not None)
        header = Header()
        header.stamp = now
        header.frame_id = 'base_link'
        pc2_msg = point_cloud2.create_cloud_xyz32(header, self.points.tolist())
        self.pub_scan.publish(pc2_msg)

        # Publish a simple static odom -> base_link
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.orientation.w = 1.0
        self.pub_odom.publish(odom)

def main():
    rclpy.init()
    node = Pub()
    rclpy.spin(node)

if __name__ == '__main__':
    main()
