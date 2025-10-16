#!/usr/bin/env python3
import open3d as o3d
import numpy as np
import sys
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

def print_point_cloud_info(pcd):
    """Print detailed information about the point cloud"""
    points = np.asarray(pcd.points)
    print(f"Point cloud has {len(pcd.points)} points")
    print(f"Has colors: {pcd.has_colors()}")
    print(f"Has normals: {pcd.has_normals()}")
    
    if len(points) > 0:
        print(f"\nBounding box:")
        print(f"  X: [{points[:, 0].min():.3f}, {points[:, 0].max():.3f}]")
        print(f"  Y: [{points[:, 1].min():.3f}, {points[:, 1].max():.3f}]")
        print(f"  Z: [{points[:, 2].min():.3f}, {points[:, 2].max():.3f}]")
        print(f"  Center: [{points[:, 0].mean():.3f}, {points[:, 1].mean():.3f}, {points[:, 2].mean():.3f}]")

def add_height_based_colors(pcd):
    """Add height-based coloring to point cloud"""
    points = np.asarray(pcd.points)
    if len(points) == 0:
        return pcd
        
    # Color based on Z-coordinate (height)
    z_values = points[:, 2]
    colors = np.zeros((len(points), 3))
    
    # Normalize Z values to [0, 1]
    z_min, z_max = z_values.min(), z_values.max()
    if z_max > z_min:
        z_normalized = (z_values - z_min) / (z_max - z_min)
        # Create a color gradient (blue to red)
        colors[:, 0] = z_normalized  # Red channel
        colors[:, 2] = 1 - z_normalized  # Blue channel
    else:
        # If all points have same height, use gray
        colors[:] = [0.5, 0.5, 0.5]
    
    pcd.colors = o3d.utility.Vector3dVector(colors)
    return pcd

def visualize_with_matplotlib(pcd, sample_size=50000):
    """Fallback visualization using matplotlib"""
    points = np.asarray(pcd.points)
    if len(points) == 0:
        print("No points to visualize")
        return
        
    # Sample points if too many for matplotlib
    if len(points) > sample_size:
        print(f"Sampling {sample_size} points for matplotlib visualization...")
        indices = np.random.choice(len(points), sample_size, replace=False)
        points = points[indices]
    
    # Create 3D plot
    fig = plt.figure(figsize=(12, 8))
    ax = fig.add_subplot(111, projection='3d')
    
    # Color by height
    colors = points[:, 2]  # Z values for coloring
    
    scatter = ax.scatter(points[:, 0], points[:, 1], points[:, 2], 
                        c=colors, cmap='viridis', s=0.1, alpha=0.6)
    
    ax.set_xlabel('X')
    ax.set_ylabel('Y')
    ax.set_zlabel('Z')
    ax.set_title(f'Point Cloud Visualization ({len(points)} points)')
    
    # Add colorbar
    plt.colorbar(scatter, ax=ax, label='Height (Z)')
    
    print("\nMatplotlib Controls:")
    print("- Mouse: Rotate and zoom")
    print("- Close window to exit")
    
    plt.show()

def try_open3d_visualization(pcd):
    """Try Open3D visualization with proper error handling"""
    try:
        print("Attempting Open3D visualization...")
        
        # Create coordinate frame
        coordinate_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(
            size=1.0, origin=[0, 0, 0])
        
        # Set up visualization
        vis = o3d.visualization.Visualizer()
        
        # Try to create window
        if not vis.create_window(window_name="Advanced Point Cloud Viewer", width=1024, height=768):
            print("Failed to create Open3D window")
            return False
        
        # Add geometries
        vis.add_geometry(pcd)
        vis.add_geometry(coordinate_frame)
        
        # Try to get render options
        render_option = vis.get_render_option()
        if render_option is None:
            print("Failed to get render options")
            vis.destroy_window()
            return False
        
        # Set render options
        render_option.point_size = 2.0
        render_option.background_color = np.array([0.1, 0.1, 0.1])  # Dark gray background
        render_option.show_coordinate_frame = True
        
        # Set view control
        view_control = vis.get_view_control()
        if view_control is not None:
            view_control.set_zoom(0.8)
        
        print("\nOpen3D Controls:")
        print("- Mouse: Rotate (left), Pan (middle), Zoom (right/scroll)")
        print("- Q/ESC: Quit")
        print("- H: Help")
        print("- P: Take screenshot")
        print("- +/-: Increase/decrease point size")
        
        # Run visualization
        vis.run()
        vis.destroy_window()
        return True
        
    except Exception as e:
        print(f"Open3D visualization failed: {e}")
        return False

def visualize_pcd_advanced(pcd_file):
    """
    Advanced visualization of a .pcd file with fallback options
    
    Args:
        pcd_file: Path to the .pcd file
    """
    try:
        # Read the point cloud
        print(f"Loading point cloud from: {pcd_file}")
        pcd = o3d.io.read_point_cloud(pcd_file)
        
        # Print information about the point cloud
        print_point_cloud_info(pcd)
        
        # If no colors, apply height-based coloring
        if not pcd.has_colors():
            print("\nNo colors found, applying height-based coloring...")
            pcd = add_height_based_colors(pcd)
        
        # Estimate normals if not present
        if not pcd.has_normals():
            print("Computing normals...")
            pcd.estimate_normals()
        
        # Try Open3D visualization first
        if not try_open3d_visualization(pcd):
            print("\nOpen3D visualization failed, falling back to matplotlib...")
            visualize_with_matplotlib(pcd)
        
    except Exception as e:
        print(f"Error: {e}")
        sys.exit(1)

if __name__ == "__main__":
    if len(sys.argv) != 2:
        print("Usage: python visualize_pcd_advanced.py <path_to_pcd_file>")
        sys.exit(1)
    
    pcd_file = sys.argv[1]
    visualize_pcd_advanced(pcd_file)
