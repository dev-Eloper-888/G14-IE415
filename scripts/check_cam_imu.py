"""Estimate camera-IMU rotation R_cb and time offset from the data (no assumptions about the phone).

Rotation of the camera between frame pairs (from ArUco marker poses) is compared with the gyro
rotation integrated over the same interval. For each candidate time offset, R_cb is fitted with
Kabsch on the rotation axes*angles; the offset with the smallest residual wins.

usage: python scripts/check_cam_imu.py <dataset_id> [--step 6]
"""
import argparse
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as Rot

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from backend.app.services import vi_slam_service as vs  # noqa: E402


def gyro_rotvec(gyr, t1, t2, offset):
    """Body-frame rotation vector from t1 to t2 (camera time); IMU time = camera time + offset."""
    a, b = t1 + offset, t2 + offset
    tg = gyr[:, 0]
    i0, i1 = np.searchsorted(tg, a), np.searchsorted(tg, b)
    R = Rot.identity()
    prev = a
    for i in range(i0, i1 + 1):
        tn = min(tg[i], b) if i < len(tg) else b
        w = gyr[min(i, len(tg) - 1), 1:4]
        R = R * Rot.from_rotvec(w * (tn - prev))
        prev = tn
    return R.as_rotvec()


def kabsch(A, B):
    """R minimising |R A - B| (rows are vectors)."""
    H = A.T @ B
    U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    return Vt.T @ np.diag([1, 1, d]) @ U.T


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dataset")
    ap.add_argument("--step", type=int, default=6, help="frame gap for each rotation pair")
    a = ap.parse_args()
    acc, gyr, frames, dets = vs.load_dataset(a.dataset)[:4]
    gyr = np.asarray(gyr, float)
    if gyr[0, 0] > 1e6:
        gyr[:, 0] *= 1e-9
    ft = {i: (t * 1e-9 if t > 1e6 else t) for i, t in frames}

    pairs = []
    for i in sorted(dets):
        j = i + a.step
        if j not in dets:
            continue
        common = set(dets[i]) & set(dets[j])
        if not common:
            continue
        m = min(common, key=lambda k: dets[i][k][1])
        Rc1, Rc2 = dets[i][m][0][:3, :3], dets[j][m][0][:3, :3]   # C_R_M at both frames
        # camera rotation C1 -> C2 expressed in C1:  C1_R_C2 = Rc1 @ Rc2^T
        rv = Rot.from_matrix(Rc1 @ Rc2.T).as_rotvec()
        if np.linalg.norm(rv) > np.deg2rad(3):        # only clearly rotating pairs
            pairs.append((ft[i], ft[j], rv))
    print(f"{len(pairs)} rotating frame pairs")
    best = None
    for off_ms in range(-200, 201, 5):
        off = off_ms / 1000
        B = np.array([p[2] for p in pairs])
        A = np.array([gyro_rotvec(gyr, p[0], p[1], off) for p in pairs])
        keep = np.ones(len(A), bool)
        for _ in range(4):                # refit without the worst pairs (IPPE flips, blur)
            R = kabsch(A[keep], B[keep])  # camera rotvec = R_cb @ body rotvec
            e = np.linalg.norm(A @ R.T - B, axis=1)
            keep = e <= np.percentile(e, 70)
        res = np.degrees(np.sqrt(np.mean(e[keep] ** 2)))
        if best is None or res < best[0]:
            best = (res, off_ms, R)
    res, off_ms, R = best
    print(f"best time offset (IMU - camera): {off_ms} ms, residual {res:.2f} deg per pair")
    print("estimated R_cb:\n", np.round(R, 3))
    print("nominal R_cb (landscape):\n", vs.R_CB_LANDSCAPE)
    ang = np.degrees(np.linalg.norm(Rot.from_matrix(R @ vs.R_CB_LANDSCAPE.T).as_rotvec()))
    print(f"angle between estimated and nominal R_cb: {ang:.1f} deg")


if __name__ == "__main__":
    main()
