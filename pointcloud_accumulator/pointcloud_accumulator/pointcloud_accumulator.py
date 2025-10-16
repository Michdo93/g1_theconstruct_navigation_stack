#!/usr/bin/env python3
import rclpy
import numpy as np 
import open3d as o3d
from rclpy.node import Node
from datetime import datetime
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
import tf2_ros
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener


class PointCloudAccumulator(Node):
    def __init__(self):
        super().__init__("pointcloud_accumulator")
        
        # Declare parameters
        self.declare_parameter('pointcloud_topic', '/livox/lidar')
        self.declare_parameter('fixed_frame', 'odom')  # The fixed/map frame
        self.declare_parameter('lidar_frame', 'mid360_link')  # The lidar sensor frame
        self.declare_parameter('use_tf', True)
        self.declare_parameter('voxel_size', 0.01)  # Voxel size for downsampling (1cm)
        
        # Get parameters
        self.pointcloud_topic = self.get_parameter('pointcloud_topic').value
        self.fixed_frame = self.get_parameter('fixed_frame').value
        self.lidar_frame = self.get_parameter('lidar_frame').value
        self.use_tf = self.get_parameter('use_tf').value
        self.voxel_size = self.get_parameter('voxel_size').value
        
        # Initialize TF2
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # Subscribe to point cloud
        self.subscription = self.create_subscription(
            PointCloud2,
            self.pointcloud_topic,
            self.pointcloud_callback,
            10,
        )
        
        self.all_points = []
        self.transform_count = 0
        self.failed_transform_count = 0
        
        self.get_logger().info(f"Accumulating point clouds from '{self.pointcloud_topic}'")
        self.get_logger().info(f"Using TF: {self.use_tf}")
        self.get_logger().info(f"Fixed frame: '{self.fixed_frame}', Lidar frame: '{self.lidar_frame}'")
        self.get_logger().info(f"Voxel size for downsampling: {self.voxel_size}m")

    def pointcloud_callback(self, msg):
        points = pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)
        points_np = np.array(
            [(p["x"], p["y"], p["z"]) for p in points], dtype=np.float32
        )
        
        if len(points_np) > 0:
            # Transform points if TF is enabled
            if self.use_tf:
                try:
                    # Try to get transform at message time first
                    try:
                        transform = self.tf_buffer.lookup_transform(
                            self.fixed_frame,  # target frame (odom)
                            self.lidar_frame,  # source frame (mid360_link)
                            msg.header.stamp,
                            timeout=rclpy.duration.Duration(seconds=0.1)
                        )
                    except TransformException:
                        # If that fails, use the latest available transform
                        self.get_logger().debug(
                            f"Using latest transform instead of message timestamp"
                        )
                        transform = self.tf_buffer.lookup_transform(
                            self.fixed_frame,  # target frame (odom)
                            self.lidar_frame,  # source frame (mid360_link)
                            rclpy.time.Time(),  # Latest available transform
                            timeout=rclpy.duration.Duration(seconds=1.0)
                        )
                    
                    # Apply transformation
                    transformed_points = self.transform_pointcloud(points_np, transform)
                    self.all_points.append(transformed_points)
                    self.transform_count += 1
                    
                    # Log every 10th transform to reduce spam
                    if self.transform_count % 10 == 0:
                        self.get_logger().info(
                            f"Added {len(transformed_points)} transformed points. "
                            f"Total points: {sum(len(p) for p in self.all_points):,} "
                            f"(Transforms: {self.transform_count}, Failed: {self.failed_transform_count})"
                        )
                except TransformException as ex:
                    self.failed_transform_count += 1
                    self.get_logger().warn(
                        f"Could not transform from {self.lidar_frame} to {self.fixed_frame}: {ex}"
                    )
                    # If transform fails, skip this point cloud
                    return
            else:
                # No transformation, just add points
                self.all_points.append(points_np)
                self.get_logger().info(
                    f"Added {len(points_np)} points (no transform). "
                    f"Total: {sum(len(p) for p in self.all_points):,}"
                )
    
    def transform_pointcloud(self, points, transform):
        """
        Transform a point cloud using a ROS transform
        
        Args:
            points: Nx3 numpy array of points
            transform: geometry_msgs/TransformStamped
        
        Returns:
            Nx3 numpy array of transformed points
        """
        # Extract translation and rotation from transform
        translation = np.array([
            transform.transform.translation.x,
            transform.transform.translation.y,
            transform.transform.translation.z
        ])
        
        # Convert quaternion to rotation matrix
        q = transform.transform.rotation
        rotation_matrix = self.quaternion_to_rotation_matrix(q.x, q.y, q.z, q.w)
        
        # Apply transformation: p' = R * p + t
        transformed_points = np.dot(points, rotation_matrix.T) + translation
        
        return transformed_points
    
    def quaternion_to_rotation_matrix(self, x, y, z, w):
        """
        Convert quaternion to 3x3 rotation matrix
        """
        # Normalize quaternion
        norm = np.sqrt(x**2 + y**2 + z**2 + w**2)
        if norm > 0:
            x, y, z, w = x/norm, y/norm, z/norm, w/norm
        else:
            x, y, z, w = 0, 0, 0, 1
        
        # Compute rotation matrix
        return np.array([
            [1 - 2*y**2 - 2*z**2, 2*x*y - 2*z*w, 2*x*z + 2*y*w],
            [2*x*y + 2*z*w, 1 - 2*x**2 - 2*z**2, 2*y*z - 2*x*w],
            [2*x*z - 2*y*w, 2*y*z + 2*x*w, 1 - 2*x**2 - 2*y**2]
        ])

    def save_to_pcd(self):
        if not self.all_points:
            self.get_logger().warn("No point cloud data received.")
            return
        
        # Merge all point clouds
        merged = np.concatenate(self.all_points, axis=0)
        
        # Create Open3D point cloud
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(merged)
        
        # Apply voxel downsampling to remove duplicate/overlapping points
        self.get_logger().info(f"Downsampling with voxel size: {self.voxel_size}m")
        pcd_downsampled = pcd.voxel_down_sample(self.voxel_size)
        
        # Save to file
        filename = f"pointcloud_{datetime.now().strftime('%Y%m%d_%H%M%S')}.pcd"
        o3d.io.write_point_cloud(filename, pcd_downsampled)
        
        self.get_logger().info(
            f"\n=== Point Cloud Saved ==="
            f"\nFilename: {filename}"
            f"\nTotal points collected: {len(merged):,}"
            f"\nPoints after downsampling: {len(pcd_downsampled.points):,}"
            f"\nReduction: {(1 - len(pcd_downsampled.points)/len(merged))*100:.1f}%"
            f"\nSuccessful transforms: {self.transform_count}"
            f"\nFailed transforms: {self.failed_transform_count}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = PointCloudAccumulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("￼ Interrupted. Saving point cloud...")
        node.save_to_pcd()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
