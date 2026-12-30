"""Overlay segmented LiDAR points on a calibrated KITTI raw camera image."""
import argparse
from pathlib import Path

import numpy as np

from festa_model import METHODS, load_bin, prepare_frame, segment


def read_calib_file(filepath):
    data = {}
    with open(filepath, "r") as f:
        for line in f:
            line = line.strip()
            if not line or ":" not in line:
                continue
            key, val = line.split(":", 1)
            try:
                numeric_vals = np.array([float(x) for x in val.strip().split()])
                if len(numeric_vals) > 0:
                    data[key.strip()] = numeric_vals
            except ValueError:
                continue
    return data

def get_projection_matrices(calib_cam_path, calib_velo_path):
    cam_calib = read_calib_file(calib_cam_path)
    velo_calib = read_calib_file(calib_velo_path)

    R_velo = velo_calib["R"].reshape(3, 3)
    T_velo = velo_calib["T"].reshape(3, 1)
    Tr_velo_to_cam = np.vstack([np.hstack([R_velo, T_velo]), [0, 0, 0, 1]])

    R_rect_00 = np.eye(4)
    R_rect_00[:3, :3] = cam_calib["R_rect_00"].reshape(3, 3)

    P_rect_02 = cam_calib["P_rect_02"].reshape(3, 4)

    return P_rect_02 @ R_rect_00 @ Tr_velo_to_cam

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scan", type=Path)
    parser.add_argument("image", type=Path)
    parser.add_argument("calib_dir", type=Path, help="KITTI raw calibration folder")
    parser.add_argument("--method", choices=METHODS, default="baseline")
    parser.add_argument("--output", type=Path, default=Path("segmented_projection.png"))
    parser.add_argument("--show", action="store_true")
    args = parser.parse_args()

    import cv2

    frame = prepare_frame(load_bin(args.scan))
    ground = getattr(segment(frame), args.method)
    image = cv2.imread(str(args.image))
    if image is None:
        raise FileNotFoundError(args.image)
    projection = get_projection_matrices(args.calib_dir / "calib_cam_to_cam.txt",
                                         args.calib_dir / "calib_velo_to_cam.txt")
    projected = frame.points[:, :3] @ projection[:, :3].T + projection[:, 3]
    front = projected[:, 2] > 0
    pixels = projected[front, :2] / projected[front, 2, None]
    visible = ((pixels >= 0) & (pixels < [image.shape[1], image.shape[0]])).all(axis=1)
    pixels = pixels[visible].astype(np.int32)
    ground = ground[front][visible]

    overlay = image.copy()
    for mask, color in ((ground, (0, 230, 0)), (~ground, (0, 0, 240))):
        for u, v in pixels[mask]:
            cv2.circle(overlay, (int(u), int(v)), 2, color, -1)
    blended = cv2.addWeighted(overlay, 0.8, image, 0.2, 0)
    if not cv2.imwrite(str(args.output), blended):
        raise OSError(f"Could not write {args.output}")
    print(f"Projected {len(pixels)} points to {args.output}")
    if args.show:
        cv2.imshow("LiDAR segmentation", blended)
        cv2.waitKey(0)
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
