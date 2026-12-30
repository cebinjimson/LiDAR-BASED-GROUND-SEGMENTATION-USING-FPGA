"""Display ground (green) and non-ground (red) KITTI points in 3D."""
import argparse
from pathlib import Path

import numpy as np

from festa_model import METHODS, load_bin, prepare_frame, segment


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scan", type=Path)
    parser.add_argument("--method", choices=METHODS, default="baseline")
    parser.add_argument("--precision", choices=("fixed", "float"), default="fixed")
    parser.add_argument("--compare-float", action="store_true", help="Report fixed/float label agreement")
    args = parser.parse_args()
    if args.compare_float and args.precision != "fixed":
        parser.error("--compare-float requires fixed mode")

    import open3d as o3d

    points = load_bin(args.scan)
    frame = prepare_frame(points, fixed=args.precision == "fixed")
    ground = getattr(segment(frame), args.method)
    print(f"{args.method}: {ground.sum()} ground / {len(ground)} ROI points")
    if not len(ground):
        return
    if args.compare_float:
        floating = getattr(segment(prepare_frame(points, fixed=False)), args.method)
        print(f"Fixed/float label agreement: {np.mean(ground == floating):.2%}")
    cloud = o3d.geometry.PointCloud()
    cloud.points = o3d.utility.Vector3dVector(frame.points[:, :3].astype(np.float64))
    colors = np.where(ground[:, None], [0.13, 0.55, 0.13], [0.86, 0.08, 0.24])
    cloud.colors = o3d.utility.Vector3dVector(colors)
    axes = o3d.geometry.TriangleMesh.create_coordinate_frame(size=3.0)
    o3d.visualization.draw_geometries([cloud, axes], window_name=f"LiDAR — {args.method}")


if __name__ == "__main__":
    main()
