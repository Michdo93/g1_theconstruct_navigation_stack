#!/usr/bin/env python3
import open3d as o3d
import numpy as np
import sys
import os
import argparse
from pathlib import Path

# Detect headless environment early
def is_headless_environment():
    """Check if we're running in a headless environment (cloud server)"""
    # Check for display
    if not os.environ.get('DISPLAY'):
        return True
    
    # Check for SSH connection (common in cloud environments)
    if os.environ.get('SSH_CLIENT') or os.environ.get('SSH_TTY'):
        return True
        
    # Check for common cloud environment variables
    cloud_indicators = ['AWS_EXECUTION_ENV', 'GOOGLE_CLOUD_PROJECT', 'AZURE_CLIENT_ID']
    if any(os.environ.get(var) for var in cloud_indicators):
        return True
        
    return False

# Set matplotlib backend early based on environment
IS_HEADLESS = is_headless_environment()
if IS_HEADLESS:
    import matplotlib
    matplotlib.use('Agg')  # Non-interactive backend for headless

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
        colors[:, 1] = 0.3 * (1 - np.abs(z_normalized - 0.5) * 2)  # Green for mid values
    else:
        # If all points have same height, use gray
        colors[:] = [0.5, 0.5, 0.5]
    
    pcd.colors = o3d.utility.Vector3dVector(colors)
    return pcd

def create_plotly_visualization(pcd, output_path="point_cloud.html", sample_size=100000):
    """Create interactive 3D visualization using Plotly"""
    try:
        import plotly.graph_objects as go
        import plotly.colors as pc
    except ImportError:
        print("Plotly not installed. Installing...")
        os.system("pip install plotly")
        import plotly.graph_objects as go
        import plotly.colors as pc
    
    points = np.asarray(pcd.points)
    if len(points) == 0:
        print("No points to visualize")
        return False
        
    # Sample points if too many
    if len(points) > sample_size:
        print(f"Sampling {sample_size} points for Plotly visualization...")
        indices = np.random.choice(len(points), sample_size, replace=False)
        points = points[indices]
    
    # Get or create colors
    if pcd.has_colors():
        colors = np.asarray(pcd.colors)
        if len(colors) > sample_size:
            colors = colors[indices]
        # Convert RGB colors to color strings
        color_values = ['rgb({},{},{})'.format(int(r*255), int(g*255), int(b*255)) 
                       for r, g, b in colors]
    else:
        # Use height-based coloring
        z_values = points[:, 2]
        z_min, z_max = z_values.min(), z_values.max()
        if z_max > z_min:
            z_normalized = (z_values - z_min) / (z_max - z_min)
        else:
            z_normalized = np.ones_like(z_values) * 0.5
        color_values = z_normalized
    
    # Create the 3D scatter plot
    fig = go.Figure(data=[go.Scatter3d(
        x=points[:, 0],
        y=points[:, 1],
        z=points[:, 2],
        mode='markers',
        marker=dict(
            size=2,
            color=color_values,
            colorscale='Viridis' if not pcd.has_colors() else None,
            opacity=0.8,
            colorbar=dict(title="Height (Z)") if not pcd.has_colors() else None
        ),
        text=[f'Point {i}<br>X: {x:.3f}<br>Y: {y:.3f}<br>Z: {z:.3f}' 
              for i, (x, y, z) in enumerate(points[::max(1, len(points)//1000)])],
        hovertemplate='<b>%{text}</b><extra></extra>'
    )])
    
    fig.update_layout(
        title=f'Interactive Point Cloud ({len(points)} points)',
        scene=dict(
            xaxis_title='X',
            yaxis_title='Y',
            zaxis_title='Z',
            camera=dict(
                eye=dict(x=1.5, y=1.5, z=1.5)
            )
        ),
        width=1200,
        height=800
    )
    
    # Save the HTML file
    fig.write_html(output_path)
    print(f"Interactive visualization saved to: {os.path.abspath(output_path)}")
    return True

def visualize_with_matplotlib_static(pcd, output_path="point_cloud.png", sample_size=50000):
    """Create static matplotlib visualization for headless environments"""
    points = np.asarray(pcd.points)
    if len(points) == 0:
        print("No points to visualize")
        return False
        
    # Sample points if too many for matplotlib
    if len(points) > sample_size:
        print(f"Sampling {sample_size} points for matplotlib visualization...")
        indices = np.random.choice(len(points), sample_size, replace=False)
        points = points[indices]
    
    # Create 3D plot
    fig = plt.figure(figsize=(15, 10))
    ax = fig.add_subplot(111, projection='3d')
    
    # Get colors
    if pcd.has_colors():
        colors = np.asarray(pcd.colors)
        if len(colors) > sample_size:
            colors = colors[indices]
        # Use RGB colors directly
        color_values = colors
        cmap_to_use = None
    else:
        # Color by height
        color_values = points[:, 2]  # Z values for coloring
        cmap_to_use = 'viridis'
    
    scatter = ax.scatter(points[:, 0], points[:, 1], points[:, 2], 
                        c=color_values, cmap=cmap_to_use, s=0.5, alpha=0.7)
    
    ax.set_xlabel('X')
    ax.set_ylabel('Y')
    ax.set_zlabel('Z')
    ax.set_title(f'Point Cloud Visualization ({len(points)} points)')
    
    # Add colorbar
    if not pcd.has_colors():
        plt.colorbar(scatter, ax=ax, label='Height (Z)')
    
    # Save the figure
    plt.tight_layout()
    plt.savefig(output_path, dpi=150, bbox_inches='tight')
    print(f"Static visualization saved to: {os.path.abspath(output_path)}")
    plt.close()
    return True

def visualize_with_matplotlib_interactive(pcd, sample_size=50000):
    """Interactive matplotlib visualization for GUI environments"""
    points = np.asarray(pcd.points)
    if len(points) == 0:
        print("No points to visualize")
        return False
        
    # Sample points if too many for matplotlib
    if len(points) > sample_size:
        print(f"Sampling {sample_size} points for matplotlib visualization...")
        indices = np.random.choice(len(points), sample_size, replace=False)
        points = points[indices]
    
    # Create 3D plot
    fig = plt.figure(figsize=(12, 8))
    ax = fig.add_subplot(111, projection='3d')
    
    # Get colors
    if pcd.has_colors():
        colors = np.asarray(pcd.colors)
        if len(colors) > sample_size:
            colors = colors[indices]
        color_values = colors
    else:
        color_values = points[:, 2]  # Z values for coloring
    
    scatter = ax.scatter(points[:, 0], points[:, 1], points[:, 2], 
                        c=color_values, cmap='viridis', s=0.1, alpha=0.6)
    
    ax.set_xlabel('X')
    ax.set_ylabel('Y')
    ax.set_zlabel('Z')
    ax.set_title(f'Point Cloud Visualization ({len(points)} points)')
    
    # Add colorbar
    if not pcd.has_colors():
        plt.colorbar(scatter, ax=ax, label='Height (Z)')
    
    print("\nMatplotlib Controls:")
    print("- Mouse: Rotate and zoom")
    print("- Close window to exit")
    
    plt.show()
    return True

def try_open3d_visualization(pcd):
    """Try Open3D visualization with proper error handling"""
    if IS_HEADLESS:
        print("Headless environment detected, skipping Open3D")
        return False
        
    try:
        print("Attempting Open3D visualization...")
        
        # Create coordinate frame
        coordinate_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(
            size=1.0, origin=[0, 0, 0])
        
        # Set up visualization
        vis = o3d.visualization.Visualizer()
        
        # Try to create window
        if not vis.create_window(window_name="Point Cloud Viewer", width=1024, height=768):
            print("Failed to create Open3D window")
            return False
        
        # Add geometries
        vis.add_geometry(pcd)
        vis.add_geometry(coordinate_frame)
        
        # Set render options
        render_option = vis.get_render_option()
        if render_option is not None:
            render_option.point_size = 2.0
            render_option.background_color = np.array([0.1, 0.1, 0.1])
            render_option.show_coordinate_frame = True
        
        # Set view control
        view_control = vis.get_view_control()
        if view_control is not None:
            view_control.set_zoom(0.8)
        
        print("\nOpen3D Controls:")
        print("- Mouse: Rotate (left), Pan (middle), Zoom (right/scroll)")
        print("- Q/ESC: Quit")
        
        # Run visualization
        vis.run()
        vis.destroy_window()
        return True
        
    except Exception as e:
        print(f"Open3D visualization failed: {e}")
        return False

def visualize_pcd_cloud_friendly(pcd_file, force_html=False, force_static=False):
    """
    Cloud-friendly visualization of a .pcd file with automatic fallback
    
    Args:
        pcd_file: Path to the .pcd file
        force_html: Force HTML output even in GUI environments
        force_static: Force static PNG output
    """
    try:
        # Read the point cloud
        print(f"Loading point cloud from: {pcd_file}")
        pcd = o3d.io.read_point_cloud(pcd_file)
        
        # Print information about the point cloud
        print_point_cloud_info(pcd)
        
        # Detect environment
        print(f"\nEnvironment: {'Headless/Cloud' if IS_HEADLESS else 'GUI/Local'}")
        
        # If no colors, apply height-based coloring
        if not pcd.has_colors():
            print("No colors found, applying height-based coloring...")
            pcd = add_height_based_colors(pcd)
        
        # Estimate normals if not present
        if not pcd.has_normals():
            print("Computing normals...")
            pcd.estimate_normals()
        
        output_base = Path(pcd_file).stem
        
        # Choose visualization strategy
        if force_static or IS_HEADLESS:
            print("\nCreating static visualization...")
            visualize_with_matplotlib_static(pcd, f"{output_base}_static.png")
            
        if force_html or IS_HEADLESS:
            print("\nCreating interactive HTML visualization...")
            create_plotly_visualization(pcd, f"{output_base}_interactive.html")
            
        if not IS_HEADLESS and not force_static and not force_html:
            # Try Open3D first, then matplotlib
            if not try_open3d_visualization(pcd):
                print("\nOpen3D failed, using matplotlib...")
                visualize_with_matplotlib_interactive(pcd)
        
        if IS_HEADLESS:
            print("\n" + "="*60)
            print("CLOUD SERVER DETECTED")
            print("="*60)
            print(f"✓ Static image: {output_base}_static.png")
            print(f"✓ Interactive HTML: {output_base}_interactive.html")
            print("\nTo view:")
            print("1. Download the HTML file to your local machine")
            print("2. Open it in your web browser for full interactivity")
            print("3. Or view the PNG for a quick preview")
        
    except Exception as e:
        print(f"Error: {e}")
        sys.exit(1)

def main():
    parser = argparse.ArgumentParser(description='Cloud-friendly point cloud visualization')
    parser.add_argument('pcd_file', help='Path to the .pcd file')
    parser.add_argument('--html', action='store_true', help='Force HTML output')
    parser.add_argument('--static', action='store_true', help='Force static PNG output')
    parser.add_argument('--both', action='store_true', help='Generate both HTML and static outputs')
    
    args = parser.parse_args()
    
    if not os.path.exists(args.pcd_file):
        print(f"Error: File '{args.pcd_file}' not found")
        sys.exit(1)
    
    force_html = args.html or args.both
    force_static = args.static or args.both
    
    visualize_pcd_cloud_friendly(args.pcd_file, force_html, force_static)

if __name__ == "__main__":
    main()
