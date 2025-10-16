#!/usr/bin/env python3
"""
Point Cloud → PGM Occupancy Map (for ROS map_server)

- Loads a point cloud (.pcd/.ply/.xyz/…)
- Optionally filters ground by Z threshold
- Projects to 2D occupancy grid (binary: 0=occupied, 255=free)
- Writes .pgm + matching .yaml (origin is lower-left in map frame)

Author: (cleaned by Nova)
"""

import argparse
from pathlib import Path

import numpy as np
import open3d as o3d
from PIL import Image
import yaml


def load_point_cloud(path: Path) -> np.ndarray:
    pcd = o3d.io.read_point_cloud(str(path))
    if pcd.is_empty():
        raise RuntimeError(f"Empty or unreadable point cloud: {path}")
    pts = np.asarray(pcd.points, dtype=np.float32)
    # Drop NaNs/Infs
    mask = np.isfinite(pts).all(axis=1)
    pts = pts[mask]
    if pts.size == 0:
        raise RuntimeError("No valid points after removing NaN/Inf.")
    return pts


def points_to_grid(
    points_xyz: np.ndarray,
    resolution: float,
    z_thresh: float | None,
) -> tuple[np.ndarray, float, float, int, int]:
    """
    Returns:
        grid (H,W) uint8, origin_x, origin_y, W, H
    """
    pts = points_xyz

    # Optional ground filtering: keep points with z > z_thresh
    if z_thresh is not None:
        pts = pts[pts[:, 2] > z_thresh]
        if pts.size == 0:
            raise RuntimeError("No points left after Z filtering.")

    min_x, min_y = np.min(pts[:, 0]), np.min(pts[:, 1])
    max_x, max_y = np.max(pts[:, 0]), np.max(pts[:, 1])

    width  = int(np.ceil((max_x - min_x) / resolution)) + 1
    height = int(np.ceil((max_y - min_y) / resolution)) + 1

    # Start as free (255)
    grid = np.full((height, width), 255, dtype=np.uint8)

    # Rasterize: top row = max_y, bottom row = min_y
    xs = ((pts[:, 0] - min_x) / resolution).astype(int)
    ys = ((max_y - pts[:, 1]) / resolution).astype(int)
    valid = (xs >= 0) & (xs < width) & (ys >= 0) & (ys < height)
    grid[ys[valid], xs[valid]] = 0  # occupied = black

    # Origin of the lower-left pixel in the map frame:
    # Our (0,0) pixel is (min_x, max_y), so lower-left is (min_x, max_y - (height-1)*res)
    origin_x = float(min_x)
    origin_y = float(max_y) - float(height - 1) * float(resolution)

    return grid, origin_x, origin_y, width, height


def write_pgm(path: Path, grid: np.ndarray) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(grid).save(str(path))


def write_yaml(yaml_path: Path, image_rel: str, resolution: float, origin_xyz: tuple[float, float, float],
               occupied_thresh: float, free_thresh: float, negate: int = 0) -> None:
    data = {
        "image": image_rel,
        "resolution": float(resolution),
        "origin": [float(origin_xyz[0]), float(origin_xyz[1]), float(origin_xyz[2])],
        "negate": int(negate),
        "occupied_thresh": float(occupied_thresh),
        "free_thresh": float(free_thresh),
    }
    with open(yaml_path, "w") as f:
        yaml.safe_dump(data, f, sort_keys=False)


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(description="Convert 3D point cloud to 2D PGM occupancy map for ROS.")
    ap.add_argument("input", type=Path, help="Input point cloud (.pcd/.ply/.xyz/…)")
    ap.add_argument("--out-dir", type=Path, default=Path.cwd(), help="Output directory for map files")
    ap.add_argument("--name", type=str, default="map", help="Base name for outputs (map.pgm/map.yaml)")
    ap.add_argument("--resolution", type=float, default=0.05, help="Meters per pixel (e.g., 0.05)")
    ap.add_argument("--z-thresh", type=float, default=0.2,
                    help="Keep points with z > threshold (meters). Use negative to disable.")
    ap.add_argument("--occupied-thresh", type=float, default=0.65, help="YAML occupied_thresh")
    ap.add_argument("--free-thresh", type=float, default=0.196, help="YAML free_thresh")
    ap.add_argument("--negate", type=int, choices=(0, 1), default=0, help="YAML negate")
    return ap.parse_args()


def main():
    args = parse_args()

    in_path: Path = args.input
    out_dir: Path = args.out_dir
    name: str = args.name

    z_thresh = None if args.z_thresh < 0.0 else float(args.z_thresh)

    pts = load_point_cloud(in_path)
    grid, ox, oy, W, H = points_to_grid(pts, args.resolution, z_thresh)

    pgm_path = out_dir / f"{name}.pgm"
    yaml_path = out_dir / f"{name}.yaml"

    write_pgm(pgm_path, grid)

    # Image path in YAML is typically relative to the YAML file
    image_rel = pgm_path.name
    write_yaml(
        yaml_path=yaml_path,
        image_rel=image_rel,
        resolution=args.resolution,
        origin_xyz=(ox, oy, 0.0),
        occupied_thresh=args.occupied_thresh,
        free_thresh=args.free_thresh,
        negate=args.negate,
    )

    print(f"[OK] Wrote: {pgm_path} ({W}x{H}), origin=({ox:.3f},{oy:.3f},0)")
    print(f"[OK] Wrote: {yaml_path}")


if __name__ == "__main__":
    main()
