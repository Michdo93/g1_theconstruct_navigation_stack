#!/usr/bin/env python3
import os
import argparse
import math
import numpy as np

import rclpy
from rclpy.node import Node
from std_msgs.msg import Header
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

def write_ply_xyz(points_xyz: np.ndarray, path: str):
    """Write ASCII PLY with XYZ only (no dependencies)."""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        f.write("ply\nformat ascii 1.0\n")
        f.write(f"element vertex {points_xyz.shape[0]}\n")
        f.write("property float x\nproperty float y\nproperty float z\n")
        f.write("end_header\n")
        for x, y, z in points_xyz:
            f.write(f"{x} {y} {z}\n")

def generate_structured_map(
    room_half=12.0,
    wall_span=8.0,
    wall_z=2.0,
    wall_density=0.05,
    floor_density=0.10,
):
    """
    Make a simple room (-H..H)^2 with four outer walls + two crossing inner walls.
    Walls are vertical surfaces from z in [0, wall_z].
    Returns Nx3 numpy array.
    """
    # Helper to build a vertical panel as a dense point grid:
    def panel_line(x_vals, y_vals, z_vals):
        X, Y, Z = np.meshgrid(x_vals, y_vals, z_vals, indexing='xy')
        return np.column_stack((X.ravel(), Y.ravel(), Z.ravel()))

    # Outer walls at x = ±room_half and y = ±room_half
    xs = np.arange(-room_half, room_half + 1e-6, wall_density)
    ys = np.arange(-room_half, room_half + 1e-6, wall_density)
    zs = np.arange(0.0, wall_z + 1e-6, wall_density)

    outer_walls = []
    # x = -H, x = +H
    outer_walls.append(panel_line(np.array([-room_half]), ys, zs))
    outer_walls.append(panel_line(np.array([ room_half]), ys, zs))
    # y = -H, y = +H
    outer_walls.append(panel_line(xs, np.array([-room_half]), zs))
    outer_walls.append(panel_line(xs, np.array([ room_half]), zs))

    # Two interior crossing walls: x=0 and y=0 in a reduced span
    xs_i = np.arange(-wall_span, wall_span + 1e-6, wall_density)
    ys_i = np.arange(-wall_span, wall_span + 1e-6, wall_density)
    inner_walls = []
    inner_walls.append(panel_line(np.array([0.0]), ys_i, zs))
    inner_walls.append(panel_line(xs_i, np.array([0.0]), zs))

    # (Optional) sparse floor points for context
    xs_f = np.arange(-room_half, room_half + 1e-6, floor_density)
    ys_f = np.arange(-room_half, room_half + 1e-6, floor_density)
    Xf, Yf = np.meshgrid(xs_f, ys_f, indexing='xy')
    floor = np.column_stack((Xf.ravel(), Yf.ravel(), np.zeros_like(Xf).ravel()))

    pts = np.vstack(outer_walls + inner_walls + [floor]).astype(np.float32)
    return pts

class SimMovingPublisher(Node):
    def __init__(self, map_points, scan_radius=6.0, noise_std=0.01, hz=10.0, speed=0.25):
        super().__init__('sim_moving_scan_odom')
        self.map_points = map_points
        self.scan_radius = float(scan_radius)
        self.noise_std = float(noise_std)
        self.speed = float(speed)

        self.pub_scan = self.create_publisher(PointCloud2, '/cloud_registered', 10)
        self.pub_odom = self.create_publisher(Odometry, '/Odometry', 10)

        self.t = 0.0
        self.timer = self.create_timer(1.0 / hz, self.tick)

        self.get_logger().info(
            f"[sim] Publishing at {hz:.1f} Hz | scan_radius={self.scan_radius} m | noise_std={self.noise_std} m"
        )

    def figure8_pose(self, t):
        """
        A smooth, bounded figure-8 trajectory in XY with gentle yaw.
        """
        A = 6.0                     # size
        x = A * math.sin(self.speed * t)
        y = A * math.sin(self.speed * t) * math.cos(self.speed * t)  # lemniscate-ish
        z = 0.2                     # slight height above floor
        # Direction of travel for yaw:
        dx = A * self.speed * math.cos(self.speed * t)
        dy = A * self.speed * (math.cos(2 * self.speed * t) - math.sin(2 * self.speed * t)) / 2.0
        yaw = math.atan2(dy, dx + 1e-9)
        return np.array([x, y, z], dtype=np.float32), yaw

    @staticmethod
    def yaw_to_quat(yaw):
        """Quaternion (x,y,z,w) for yaw about z."""
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        return (0.0, 0.0, sy, cy)

    def tick(self):
        self.t += 0.1
        p, yaw = self.figure8_pose(self.t)

        # Crop global map around the current odom pose (points are published in odom frame)
        d2 = np.sum((self.map_points[:, :2] - p[:2])**2, axis=1)
        mask = d2 <= (self.scan_radius ** 2)
        scan = self.map_points[mask]

        # Add small Gaussian noise to make ICP non-trivial
        if self.noise_std > 0.0 and scan.size > 0:
            scan = scan + np.random.normal(0.0, self.noise_std, scan.shape).astype(np.float32)

        now = self.get_clock().now().to_msg()

        # PointCloud2 in ODOME frame (your node's crop uses baselink->odom, so publishing in odom is easiest)
        header = Header()
        header.stamp = now
        header.frame_id = 'odom'
        pc2_msg = point_cloud2.create_cloud_xyz32(header, scan.tolist())
        self.pub_scan.publish(pc2_msg)

        # Odometry: odom -> base_link
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = float(p[0])
        odom.pose.pose.position.y = float(p[1])
        odom.pose.pose.position.z = float(p[2])
        qx, qy, qz, qw = self.yaw_to_quat(yaw)
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        self.pub_odom.publish(odom)

def main():
    parser = argparse.ArgumentParser(description="Sim publisher for moving odom and cropped scans.")
    parser.add_argument('--path-map', default='/tmp/sim_map.ply', help='Where to write/read the synthetic map PLY.')
    parser.add_argument('--regen', action='store_true', help='Force regenerate the map file.')
    parser.add_argument('--scan-radius', type=float, default=6.0, help='Meters around the robot to include in scan.')
    parser.add_argument('--noise-std', type=float, default=0.01, help='Std dev of Gaussian noise (m).')
    parser.add_argument('--hz', type=float, default=10.0, help='Publish rate.')
    parser.add_argument('--speed', type=float, default=0.25, help='Figure-8 speed multiplier.')
    args = parser.parse_args()

    # Build map points (and write to disk so your localization node can consume the same map)
    if args.regen or not os.path.exists(args.path_map):
        pts = generate_structured_map()
        write_ply_xyz(pts, args.path_map)
        print(f"[sim] Wrote synthetic map with {pts.shape[0]} pts to {args.path_map}")
    else:
        # Read back minimal PLY (xyz-only ASCII)
        # If you already generated with this script, fast parse is enough:
        with open(args.path_map, 'r') as f:
            lines = f.readlines()
        # Find header end
        idx = lines.index('end_header\n')
        data = [list(map(float, ln.strip().split())) for ln in lines[idx+1:] if ln.strip()]
        pts = np.array(data, dtype=np.float32)
        print(f"[sim] Loaded existing map with {pts.shape[0]} pts from {args.path_map}")

    rclpy.init()
    node = SimMovingPublisher(pts, args.scan_radius, args.noise_std, args.hz, args.speed)
    node.get_logger().info(
        f"Use this map path for the localization node: path_map:={args.path_map}"
    )
    rclpy.spin(node)

if __name__ == '__main__':
    main()
