#!/usr/bin/env python3
import argparse
import os
import numpy as np
import open3d as o3d


def read_pcd(path: str) -> o3d.geometry.PointCloud:
    pcd = o3d.io.read_point_cloud(path)
    if pcd.is_empty():
        raise RuntimeError(f"Failed to read or empty cloud: {path}")
    return pcd


def build_output_path(input_path: str, z_threshold: float, explicit_output: str | None) -> str:
    if explicit_output:
        return explicit_output

    base, ext = os.path.splitext(input_path)
    # e.g. input.pcd -> input_z0.50_filtered.pcd
    return f"{base}_z{z_threshold:.2f}_filtered{ext}"


def filter_by_height(pcd: o3d.geometry.PointCloud, z_threshold: float) -> o3d.geometry.PointCloud:
    """
    Keep only points with z >= z_threshold.
    (i.e., remove everything from that height *downwards*.)
    """
    pts = np.asarray(pcd.points)
    if pts.size == 0:
        print("[WARN] Point cloud has no points.")
        return pcd

    mask = pts[:, 2] >= z_threshold
    indices = np.where(mask)[0]

    if indices.size == 0:
        print("[WARN] All points are below the threshold; result will be an empty cloud.")

    filtered = pcd.select_by_index(indices.tolist())
    return filtered


def main():
    ap = argparse.ArgumentParser(
        description="Filter a point cloud by height (remove all points below a given z)."
    )
    ap.add_argument("file", help="Input point cloud file (.pcd/.ply/.xyz ...)")
    ap.add_argument(
        "--z-threshold",
        type=float,
        required=True,
        help="Remove all points with z < this value (height in same units as the cloud).",
    )
    ap.add_argument(
        "-o", "--output",
        type=str,
        default="",
        help="Output point cloud file. If not given, appends _z<val>_filtered to the input name.",
    )
    ap.add_argument(
        "--no-vis",
        action="store_true",
        help="Do not open a viewer; just save the filtered cloud.",
    )
    args = ap.parse_args()

    # 1) Load
    print(f"[INFO] Reading: {args.file}")
    pcd = read_pcd(args.file)

    # 2) Filter
    print(f"[INFO] Filtering points with z < {args.z_threshold} (keeping z >= {args.z_threshold})")
    filtered = filter_by_height(pcd, args.z_threshold)

    # 3) Save
    out_path = build_output_path(args.file, args.z_threshold, args.output or None)
    print(f"[INFO] Saving filtered point cloud to: {out_path}")
    ok = o3d.io.write_point_cloud(out_path, filtered)
    if not ok:
        raise RuntimeError(f"Failed to write output point cloud: {out_path}")

    # 4) Visualize (optional)
    if not args.no_vis:
        print("[INFO] Opening viewer (showing filtered cloud only)...")
        o3d.visualization.draw_geometries(
            [filtered],
            window_name=f"Filtered (z >= {args.z_threshold})",
            width=1280,
            height=800,
        )


if __name__ == "__main__":
    main()
