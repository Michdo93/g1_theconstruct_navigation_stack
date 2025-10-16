#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
sim_moving_scan_odom.py

Publishes:
  - /cloud_registered  (PointCloud2, in 'odom' frame)
  - /Odometry          (Odometry,   odom -> base_link)

Generates a simple “room” map (or loads it from --path-map), moves a robot
along a smooth figure-8, crops a local scan, adds noise, and publishes both
the scan and odometry.  You can inject odometry drift so your localizer
estimates a non-trivial map→odom transform.

Example:
  python3 sim_moving_scan_odom.py \
    --path-map /tmp/sim_map.ply \
    --odom-xy-drift 0.02 \
    --odom-yaw-drift-deg 0.05 \
    --hz 10

Then start your localization node pointing at the same map file.
"""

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


# -------------------- Map I/O --------------------

def write_ply_xyz(points_xyz: np.ndarray, path: str):
    """Write ASCII PLY with XYZ only (no dependencies)."""
    dirname = os.path.dirname(path)
    if dirname:
        os.makedirs(dirname, exist_ok=True)
    with open(path, 'w') as f:
        f.write("ply\nformat ascii 1.0\n")
        f.write(f"element vertex {points_xyz.shape[0]}\n")
        f.write("property float x\nproperty float y\nproperty float z\n")
        f.write("end_header\n")
        for x, y, z in points_xyz:
            f.write(f"{x} {y} {z}\n")


def read_ply_xyz(path: str) -> np.ndarray:
    """Minimal ASCII PLY reader for xyz-only files written by write_ply_xyz()."""
    with open(path, 'r') as f:
        lines = f.readlines()

    # Find end_header (robust to trailing spaces/newlines)
    end_idx = None
    for i, ln in enumerate(lines):
        if ln.strip().lower() == 'end_header':
            end_idx = i
            break
    if end_idx is None:
        raise RuntimeError(f"Not a simple ASCII PLY (no end_header): {path}")

    data = []
    for ln in lines[end_idx + 1:]:
        ln = ln.strip()
        if not ln:
            continue
        xs = ln.split()
        if len(xs) < 3:
            continue
        data.append([float(xs[0]), float(xs[1]), float(xs[2])])
    if not data:
        return np.empty((0, 3), dtype=np.float32)
    return np.array(data, dtype=np.float32)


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
    Returns Nx3 numpy array (float32).
    """
    def panel_line(x_vals, y_vals, z_vals):
        X, Y, Z = np.meshgrid(x_vals, y_vals, z_vals, indexing='xy')
        return np.column_stack((X.ravel(), Y.ravel(), Z.ravel()))

    xs = np.arange(-room_half, room_half + 1e-6, wall_density)
    ys = np.arange(-room_half, room_half + 1e-6, wall_density)
    zs = np.arange(0.0, wall_z + 1e-6, wall_density)

    outer_walls = [
        panel_line(np.array([-room_half]), ys, zs),
        panel_line(np.array([ room_half]), ys, zs),
        panel_line(xs, np.array([-room_half]), zs),
        panel_line(xs, np.array([ room_half]), zs),
    ]

    xs_i = np.arange(-wall_span, wall_span + 1e-6, wall_density)
    ys_i = np.arange(-wall_span, wall_span + 1e-6, wall_density)
    inner_walls = [
        panel_line(np.array([0.0]), ys_i, zs),
        panel_line(xs_i, np.array([0.0]), zs),
    ]

    xs_f = np.arange(-room_half, room_half + 1e-6, floor_density)
    ys_f = np.arange(-room_half, room_half + 1e-6, floor_density)
    Xf, Yf = np.meshgrid(xs_f, ys_f, indexing='xy')
    floor = np.column_stack((Xf.ravel(), Yf.ravel(), np.zeros_like(Xf).ravel()))

    pts = np.vstack(outer_walls + inner_walls + [floor]).astype(np.float32)
    return pts


# -------------------- Simulator Node --------------------

def rotz(theta: float) -> np.ndarray:
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s, 0.0],
                     [s,  c, 0.0],
                     [0.0, 0.0, 1.0]], dtype=np.float32)


class SimMovingPublisher(Node):
    def __init__(self, map_points,
                 scan_radius=6.0, noise_std=0.01, hz=10.0, speed=0.25,
                 odom_xy_drift=0.0, odom_yaw_drift_deg=0.0):
        super().__init__('sim_moving_scan_odom')
        self.map_points = np.asarray(map_points, dtype=np.float32)
        self.scan_radius = float(scan_radius)
        self.noise_std = float(noise_std)
        self.speed = float(speed)
        self.dt = 1.0 / float(hz)

        # Odometry drift parameters
        self.odom_xy_drift = float(odom_xy_drift)                     # meters/second along +X_map
        self.odom_yaw_rate = math.radians(float(odom_yaw_drift_deg))  # rad/s

        # Publishers
        self.pub_scan = self.create_publisher(PointCloud2, '/cloud_registered', 10)
        self.pub_odom = self.create_publisher(Odometry, '/Odometry', 10)

        # Time state
        self.t = 0.0
        self.drift_t = 0.0

        self.timer = self.create_timer(self.dt, self.tick)
        self.get_logger().info(
            f"[sim] Hz={hz:.1f} | scan_radius={self.scan_radius} m | noise_std={self.noise_std} m | "
            f"odom_xy_drift={self.odom_xy_drift} m/s | odom_yaw_drift={math.degrees(self.odom_yaw_rate):.4f} deg/s"
        )

    # ---------- Drift model: map -> odom ----------

    def map_to_odom(self):
        """
        E(t): map->odom transform with linear +X drift and yaw drift.
        Returns (R_mo, t_mo), mapping p_map -> p_odom = R_mo @ p_map + t_mo
        """
        yaw = self.odom_yaw_rate * self.drift_t
        R_mo = rotz(yaw)
        t_mo = np.array([self.odom_xy_drift * self.drift_t, 0.0, 0.0], dtype=np.float32)
        return R_mo, t_mo

    def odom_of_map_points(self, pts_map):
        R_mo, t_mo = self.map_to_odom()
        return (pts_map @ R_mo.T) + t_mo[None, :]

    # ---------- Trajectory ----------

    def figure8_pose(self, t):
        """
        Smooth figure-8 in XY with gentle yaw (ground truth in MAP frame).
        Returns (position_map [3], yaw_map [rad]).
        """
        A = 6.0
        x = A * math.sin(self.speed * t)
        y = A * math.sin(self.speed * t) * math.cos(self.speed * t)
        z = 0.2
        dx = A * self.speed * math.cos(self.speed * t)
        dy = A * self.speed * (math.cos(2 * self.speed * t) - math.sin(2 * self.speed * t)) / 2.0
        yaw = math.atan2(dy, dx + 1e-9)
        return np.array([x, y, z], dtype=np.float32), yaw

    @staticmethod
    def yaw_to_quat(yaw):
        cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
        return (0.0, 0.0, sy, cy)

    # ---------- Main timer ----------

    def tick(self):
        self.t += self.dt
        self.drift_t += self.dt

        # Ground truth pose in MAP
        p_map, yaw_map = self.figure8_pose(self.t)

        # Crop global MAP around the true pose, then transform to ODOM
        d2 = np.sum((self.map_points[:, :2] - p_map[:2]) ** 2, axis=1)
        mask = d2 <= (self.scan_radius ** 2)
        scan_map = self.map_points[mask]
        if self.noise_std > 0.0 and scan_map.size > 0:
            scan_map = scan_map + np.random.normal(0.0, self.noise_std, scan_map.shape).astype(np.float32)
        scan_odom = self.odom_of_map_points(scan_map)

        # Publish scan in ODOM
        now = self.get_clock().now().to_msg()
        header = Header()
        header.stamp = now
        header.frame_id = 'odom'
        pc2_msg = point_cloud2.create_cloud_xyz32(header, scan_odom.tolist())
        self.pub_scan.publish(pc2_msg)

        # Publish odometry: odom->base_link = E(t)^-1 * (map->base_link_true)
        R_mo, t_mo = self.map_to_odom()  # map->odom
        R_om = R_mo.T
        t_om = -(R_mo.T @ t_mo)          # inverse translation

        p_odom = (R_om @ p_map) + t_om
        yaw_odom = yaw_map - (self.odom_yaw_rate * self.drift_t)

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = float(p_odom[0])
        odom.pose.pose.position.y = float(p_odom[1])
        odom.pose.pose.position.z = float(p_odom[2])
        qx, qy, qz, qw = self.yaw_to_quat(yaw_odom)
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        self.pub_odom.publish(odom)


# -------------------- CLI --------------------

def main():
    parser = argparse.ArgumentParser(description="Sim publisher for moving odom and cropped scans, with optional odom drift.")
    parser.add_argument('--path-map', default='/tmp/sim_map.ply',
                        help='Where to write/read the synthetic map PLY (xyz-only ASCII).')
    parser.add_argument('--regen', action='store_true',
                        help='Force regenerate the map file.')
    parser.add_argument('--scan-radius', type=float, default=6.0,
                        help='Meters around the robot to include in each scan.')
    parser.add_argument('--noise-std', type=float, default=0.01,
                        help='Std dev of Gaussian noise (meters).')
    parser.add_argument('--hz', type=float, default=10.0,
                        help='Publish rate (Hz).')
    parser.add_argument('--speed', type=float, default=0.25,
                        help='Figure-8 speed multiplier.')
    parser.add_argument('--odom-xy-drift', type=float, default=0.0,
                        help='Linear drift of odom frame along +X_map (m/s). Try 0.02.')
    parser.add_argument('--odom-yaw-drift-deg', type=float, default=0.0,
                        help='Yaw drift of odom frame (deg/s). Try 0.05.')
    args = parser.parse_args()

    # Build or load the map points
    if args.regen or not os.path.exists(args.path_map):
        pts = generate_structured_map()
        write_ply_xyz(pts, args.path_map)
        print(f"[sim] Wrote synthetic map with {pts.shape[0]} pts to {args.path_map}")
    else:
        pts = read_ply_xyz(args.path_map)
        print(f"[sim] Loaded existing map with {pts.shape[0]} pts from {args.path_map}")

    rclpy.init()
    node = SimMovingPublisher(
        pts,
        scan_radius=args.scan_radius,
        noise_std=args.noise_std,
        hz=args.hz,
        speed=args.speed,
        odom_xy_drift=args.odom_xy_drift,
        odom_yaw_drift_deg=args.odom_yaw_drift_deg
    )
    node.get_logger().info(
        f"Use this map path for your localization node: path_map:={args.path_map}"
    )
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
