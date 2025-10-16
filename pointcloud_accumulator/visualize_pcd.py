#!/usr/bin/env python3
import open3d as o3d
import sys

def visualize_pcd(pcd_file):
    """
    Visualize a .pcd file using Open3D
    
    Args:
        pcd_file: Path to the .pcd file
    """
    try:
        # Read the point cloud
        print(f"Loading point cloud from: {pcd_file}")
        pcd = o3d.io.read_point_cloud(pcd_file)
        
        # Print some information about the point cloud
        print(f"Point cloud has {len(pcd.points)} points")
        
        # Visualize the point cloud
        print("Visualizing point cloud (press Q or ESC to close)")
        o3d.visualization.draw_geometries([pcd], 
                                        window_name="Point Cloud Viewer",
                                        width=800, 
                                        height=600,
                                        left=50, 
                                        top=50)
        
    except Exception as e:
        print(f"Error: {e}")
        sys.exit(1)

if __name__ == "__main__":
    if len(sys.argv) != 2:
        print("Usage: python visualize_pcd.py <path_to_pcd_file>")
        sys.exit(1)
    
    pcd_file = sys.argv[1]
    visualize_pcd(pcd_file)
