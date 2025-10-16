#!/usr/bin/env python3
import argparse
import random
import numpy as np
import open3d as o3d

def read_pcd(path: str) -> o3d.geometry.PointCloud:
    pcd = o3d.io.read_point_cloud(path)
    if pcd.is_empty():
        raise RuntimeError(f"Failed to read or empty cloud: {path}")
    return pcd

def parse_crop(crop_str: str):
    vals = [float(v) for v in crop_str.split(",")]
    if len(vals) != 6:
        raise ValueError("crop must be xmin,xmax,ymin,ymax,zmin,zmax")
    (xmin, xmax, ymin, ymax, zmin, zmax) = vals
    return np.array([xmin, ymin, zmin]), np.array([xmax, ymax, zmax])

def main():
    ap = argparse.ArgumentParser(description="Simple Open3D point cloud viewer")
    ap.add_argument("files", nargs="+", help="Point cloud files (.ply/.pcd/.xyz ...)")
    ap.add_argument("--voxel", type=float, default=0.0, help="Voxel downsample size (meters)")
    ap.add_argument("--crop", type=str, default="", help="Axis-aligned crop: xmin,xmax,ymin,ymax,zmin,zmax")
    ap.add_argument("--random-color", action="store_true", help="Give each file a random uniform color")
    ap.add_argument("--normals", action="store_true", help="Estimate normals (useful for shading)")
    ap.add_argument("--frame", type=float, default=1.0, help="Draw coordinate frame of given size")
    ap.add_argument("--bg-dark", action="store_true", help="Dark background in the viewer")
    args = ap.parse_args()

    geoms = []
    bbox = None
    if args.crop:
        mn, mx = parse_crop(args.crop)
        bbox = o3d.geometry.AxisAlignedBoundingBox(mn, mx)

    for path in args.files:
        pcd = read_pcd(path)

        if bbox is not None:
            pcd = pcd.crop(bbox)

        if args.voxel and args.voxel > 0:
            pcd = pcd.voxel_down_sample(args.voxel)

        if args.normals:
            # pick a search radius based on voxel or a default
            rad = max(args.voxel * 2.0, 0.1) if args.voxel > 0 else 0.2
            pcd.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=rad, max_nn=30))
            pcd.orient_normals_to_align_with_direction()

        if args.random_color:
            pcd.paint_uniform_color([random.random(), random.random(), random.random()])

        geoms.append(pcd)

    if args.frame > 0:
        geoms.append(o3d.geometry.TriangleMesh.create_coordinate_frame(size=args.frame))

    vis = o3d.visualization.Visualizer()
    vis.create_window(window_name="pcd_viewer", width=1280, height=800, visible=True)
    opt = vis.get_render_option()
    if opt is not None:
        opt.background_color = (0.05, 0.05, 0.05) if args.bg_dark else (1.0, 1.0, 1.0)
        opt.point_size = 2.0

    for g in geoms:
        vis.add_geometry(g)

    vis.run()
    vis.destroy_window()

if __name__ == "__main__":
    main()
