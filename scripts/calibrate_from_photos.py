"""Checkerboard intrinsic calibration from still photos -> ORB-SLAM3-style YAML for the video resolution.

Still photos (e.g. 4096x3072, 4:3) and video (1920x1080, 16:9) use the same sensor; the video is
assumed to be the full sensor width scaled down and centre-cropped vertically. The intrinsics are
converted accordingly (fx, fy, cx scaled; cy scaled then shifted by the crop). Distortion coefficients
are unchanged by uniform scaling + cropping.

usage:
  python scripts/calibrate_from_photos.py samples/IMG_*.jpg --out calib_photos.yaml
         [--cols 9 --rows 6 --square 0.02 --video-size 1920x1080]
"""
import argparse
import glob
import sys
from pathlib import Path

import cv2
import numpy as np


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("images", nargs="+")
    ap.add_argument("--cols", type=int, default=9, help="inner corners along the long side")
    ap.add_argument("--rows", type=int, default=6, help="inner corners along the short side")
    ap.add_argument("--square", type=float, default=0.02, help="square size [m]")
    ap.add_argument("--video-size", default="1920x1080")
    ap.add_argument("--out", default="calib_photos.yaml")
    a = ap.parse_args()

    files = sorted({f for p in a.images for f in glob.glob(p)})
    pattern = (a.cols, a.rows)
    objp = np.zeros((a.cols * a.rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:a.cols, 0:a.rows].T.reshape(-1, 2) * a.square

    obj_pts, img_pts, used, size = [], [], [], None
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-4)
    for f in files:
        img = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
        if img is None:
            continue
        if size is None:
            size = img.shape[::-1]
        elif img.shape[::-1] != size:
            print(f"skip {Path(f).name}: size {img.shape[::-1]} != {size}")
            continue
        # detect on a half-size copy (fast, low memory), refine at full resolution
        small = cv2.resize(img, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
        ok, c = cv2.findChessboardCornersSB(small, pattern, flags=cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE)
        if not ok:
            print(f"no board: {Path(f).name}")
            continue
        c = cv2.cornerSubPix(img, (c * 2.0).astype(np.float32), (11, 11), (-1, -1), crit)
        obj_pts.append(objp)
        img_pts.append(c)
        used.append(Path(f).name)
    if len(used) < 6:
        sys.exit(f"only {len(used)} usable images - need at least 6")

    flags = cv2.CALIB_FIX_K3
    rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(obj_pts, img_pts, size, None, None, flags=flags)
    per_view = []
    for o, i, r, t in zip(obj_pts, img_pts, rvecs, tvecs):
        proj, _ = cv2.projectPoints(o, r, t, K, dist)
        per_view.append(float(np.sqrt(np.mean(np.sum((proj - i) ** 2, axis=2)))))
    k1, k2, p1, p2, k3 = dist.ravel()[:5]
    print(f"photos used: {len(used)}/{len(files)}  size {size[0]}x{size[1]}  RMS {rms:.3f} px")
    print(f"photo K: fx={K[0,0]:.2f} fy={K[1,1]:.2f} cx={K[0,2]:.2f} cy={K[1,2]:.2f}")
    print(f"dist: k1={k1:.5f} k2={k2:.5f} p1={p1:.5f} p2={p2:.5f} k3={k3:.5f}")
    print("per-view RMS px:", " ".join(f"{e:.2f}" for e in per_view))

    vw, vh = map(int, a.video_size.lower().split("x"))
    s = vw / size[0]
    crop_y = (size[1] * s - vh) / 2.0
    fx, fy, cx, cy = K[0, 0] * s, K[1, 1] * s, K[0, 2] * s, K[1, 2] * s - crop_y
    print(f"video K ({vw}x{vh}, scale {s:.5f}, vertical crop {crop_y:.1f}px): "
          f"fx={fx:.2f} fy={fy:.2f} cx={cx:.2f} cy={cy:.2f}")

    Path(a.out).write_text(
        "%YAML:1.0\n"
        f"# Checkerboard calibration from {len(used)} still photos ({size[0]}x{size[1]}), "
        f"{a.cols}x{a.rows} inner corners, {a.square*1000:.1f} mm squares, RMS {rms:.3f} px.\n"
        f"# Converted to {vw}x{vh} video: scale {s:.5f}, centre crop {crop_y:.1f} px vertically.\n"
        'Camera.type: "PinHole"\n'
        f"Camera.width: {vw}\nCamera.height: {vh}\n"
        f"Camera1.fx: {fx:.6f}\nCamera1.fy: {fy:.6f}\nCamera1.cx: {cx:.6f}\nCamera1.cy: {cy:.6f}\n"
        f"Camera1.k1: {k1:.9f}\nCamera1.k2: {k2:.9f}\nCamera1.p1: {p1:.9f}\nCamera1.p2: {p2:.9f}\nCamera1.k3: {k3:.9f}\n",
        encoding="utf-8")
    print(f"wrote {a.out}")


if __name__ == "__main__":
    main()
