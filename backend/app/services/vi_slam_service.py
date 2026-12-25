"""
Visual-inertial EKF-SLAM with ArUco landmarks on an imported dataset.

State  x = [p, v, R_wb, b_a, b_g]   (15-dim error state, right-multiplicative rotation error)
Propagation: IMU (accel + gyro) at ~400 Hz.
Landmarks:   ArUco marker poses W_T_M, initialised online with
                 W_T_M = W_T_C * C_T_M
             and used afterwards as pose measurements
                 W_T_C = W_T_M * (C_T_M)^-1,   W_T_B = W_T_C * C_T_B.
Final frame: re-expressed in the marker-0 frame when marker 0 is mapped.

Baselines produced on the same data:
    * IMU-only propagation (EKF with no marker updates)
    * marker-only PnP poses (no IMU; only where a mapped marker is visible)

Relocalisation: --map <room_map.json from an earlier run> fixes the landmarks and
localises the platform against them (repeat-run experiment).

Entry points: run_vi_slam() (used by POST /api/v1/slam/{dataset_id}/run) and
scripts/run_vi_slam.py (command line).
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import sys
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as Rot

from backend.app.core.config import settings

ROOT = Path(__file__).resolve().parents[3]

G = 9.80665
VALID_IDS = set(range(10))

# Camera <- body rotation for an Android phone held in landscape (device +X up),
# rear camera:  x_c = -y_b, y_c = -x_b, z_c = -z_b
R_CB_LANDSCAPE = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def exp_so3(w):
    return Rot.from_rotvec(w).as_matrix()


def log_so3(R):
    return Rot.from_matrix(R).as_rotvec()


def T_from(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def inv_T(T):
    R, t = T[:3, :3], T[:3, 3]
    return T_from(R.T, -R.T @ t)


def average_poses(Ts, w=None):
    w = np.ones(len(Ts)) if w is None else np.asarray(w, float)
    t = np.average([T[:3, 3] for T in Ts], axis=0, weights=w)
    R = Rot.from_matrix([T[:3, :3] for T in Ts]).mean(weights=w).as_matrix()
    return T_from(R, t)


# ---------------------------------------------------------------- data loading
def load_dataset(ds_id: str):
    ds = settings.EXTRACTED_DIR / ds_id
    acc = np.loadtxt(ds / "imu_accel.csv", delimiter=",", skiprows=1)
    gyr = np.loadtxt(ds / "imu_gyro.csv", delimiter=",", skiprows=1)
    frames = []
    with open(ds / "images.csv") as f:
        for r in csv.DictReader(f):
            frames.append((int(r["frame_index"]), int(r["timestamp_nanos"])))
    # use the PnP cache that belongs to the ACTIVE calibration (a new profile => new detections)
    from backend.app.services.mapping_service import room_mapping_service
    _, _, calib_id = room_mapping_service._get_active_camera_params(dataset_id=ds_id)
    cache = room_mapping_service._detection_cache_path(ds, calib_id, 0.10)
    if not cache.is_file():
        return acc, gyr, frames, None
    raw = json.load(open(cache))["frames"]
    dets = {}
    for k, v in raw.items():
        out = {}
        for mid, corners, sols in v:
            if mid not in VALID_IDS or not sols:
                continue
            R9, t3, rmse = sols[0]
            if rmse > 3.0:
                continue
            out[mid] = (T_from(np.array(R9).reshape(3, 3), np.array(t3)), rmse)
        if out:
            dets[int(k)] = out
    return acc, gyr, frames, dets


# ---------------------------------------------------------------- the filter
class VISlam:
    def __init__(self, R_cb, sigma_p=0.04, sigma_th_deg=3.0, fixed_map=None, use_markers=True):
        self.R_cb = R_cb
        self.sp, self.sth = sigma_p, np.deg2rad(sigma_th_deg)
        self.landmarks: dict[int, np.ndarray] = dict(fixed_map or {})
        self.fixed = fixed_map is not None
        self.pending: dict[int, list] = {}
        self.obs_count: dict[int, int] = {k: 0 for k in self.landmarks}
        self.use_markers = use_markers
        self.innov_log = []          # (t, marker, |dp|, |dth| deg, gap_s)
        self.last_seen: dict[int, float] = {}
        self.n_updates = 0
        self.last_update_t = None    # time of the last accepted marker update (any marker)
        self.reanchors = []          # (t, marker, |dp| m) hard resets after marker-free stretches

    def init_state(self, R_wb, p, g_w, ba, bg):
        self.p, self.v, self.R = p.copy(), np.zeros(3), R_wb.copy()
        self.ba, self.bg, self.g = ba.copy(), bg.copy(), g_w.copy()
        self.P = np.diag([0.01] * 3 + [0.05] * 3 + [0.003] * 3 + [0.02] * 3 + [1e-4] * 3)

    def propagate(self, a_m, w_m, dt):
        na, ng, nba, nbg = 0.08, 0.004, 0.002, 0.0002  # continuous noise densities
        a = a_m - self.ba
        w = w_m - self.bg
        Ra = self.R @ a
        self.p = self.p + self.v * dt + 0.5 * (Ra + self.g) * dt * dt
        self.v = self.v + (Ra + self.g) * dt
        self.R = self.R @ exp_so3(w * dt)
        F = np.eye(15)
        F[0:3, 3:6] = np.eye(3) * dt
        F[3:6, 6:9] = -self.R @ skew(a) * dt
        F[3:6, 9:12] = -self.R * dt
        F[6:9, 6:9] = exp_so3(-w * dt)
        F[6:9, 12:15] = -np.eye(3) * dt
        Q = np.zeros((15, 15))
        Q[3:6, 3:6] = np.eye(3) * na**2 * dt
        Q[6:9, 6:9] = np.eye(3) * ng**2 * dt
        Q[9:12, 9:12] = np.eye(3) * nba**2 * dt
        Q[12:15, 12:15] = np.eye(3) * nbg**2 * dt
        self.P = F @ self.P @ F.T + Q

    def vertical_velocity_update(self, sigma=0.15):
        """Pedestrian pseudo-measurement: hand-held walking keeps vertical speed ~0."""
        u = -self.g / np.linalg.norm(self.g)          # world 'up'
        H = np.zeros((1, 15))
        H[0, 3:6] = u
        r = np.array([0.0 - u @ self.v])
        S = H @ self.P @ H.T + sigma**2
        K = self.P @ H.T / S
        dx = (K @ r).ravel()
        self.p += dx[0:3]
        self.v += dx[3:6]
        self.R = self.R @ exp_so3(dx[6:9])
        self.ba += dx[9:12]
        self.bg += dx[12:15]
        self.P = (np.eye(15) - K @ H) @ self.P

    def T_wc(self):
        return T_from(self.R @ self.R_cb.T, self.p)

    def pose_update(self, R_meas_wb, p_meas, scale, t, mid):
        r = np.concatenate([p_meas - self.p, log_so3(self.R.T @ R_meas_wb)])
        H = np.zeros((6, 15))
        H[0:3, 0:3] = np.eye(3)
        H[3:6, 6:9] = np.eye(3)
        Rn = np.diag([(self.sp * scale) ** 2] * 3 + [(self.sth * scale) ** 2] * 3)
        S = H @ self.P @ H.T + Rn
        gap = t - self.last_seen.get(mid, t)
        self.innov_log.append((t, mid, float(np.linalg.norm(r[:3])), float(np.rad2deg(np.linalg.norm(r[3:]))), gap))
        d2 = float(r @ np.linalg.solve(S, r))
        since_any = 0.0 if self.last_update_t is None else t - self.last_update_t
        if d2 > 200.0 and since_any > 2.0:
            # Re-anchor: after a marker-free stretch the inertial estimate can be metres off, and a single
            # Kalman step only corrects it partially (the next sightings would then be gated out).
            # Take the marker-measured position and reset the position/velocity covariance.
            self.reanchors.append((t, mid, float(np.linalg.norm(r[:3]))))
            # Orientation is kept: the filter's gravity-referenced attitude is better than a single PnP pose.
            self.p, self.v = p_meas.copy(), np.zeros(3)
            self.P[0:6, :] = 0.0
            self.P[:, 0:6] = 0.0
            self.P[0:3, 0:3] = np.eye(3) * (self.sp * scale) ** 2
            self.P[3:6, 3:6] = np.eye(3) * 0.25
            self.n_updates += 1
            self.last_update_t = t
            return True
        if d2 > 200.0 and gap < 1.0:      # gross outlier (IPPE flip) while tracking normally
            return False
        K = self.P @ H.T @ np.linalg.inv(S)
        dx = K @ r
        self.p += dx[0:3]
        self.v += dx[3:6]
        self.R = self.R @ exp_so3(dx[6:9])
        self.ba += dx[9:12]
        self.bg += dx[12:15]
        I_KH = np.eye(15) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ Rn @ K.T
        self.n_updates += 1
        self.last_update_t = t
        return True

    def process_frame(self, t, dets, holdout=False):
        """dets: {mid: (C_T_M, rmse)}. Returns list of marker-only camera poses W_T_C."""
        known = [m for m in dets if m in self.landmarks]
        meas_poses = []
        # 1) updates from mapped markers
        for m in known:
            C_T_M, rmse = dets[m]
            W_T_C = self.landmarks[m] @ inv_T(C_T_M)
            meas_poses.append(W_T_C)
            if self.use_markers and not holdout:
                dist = np.linalg.norm(C_T_M[:3, 3])
                scale = max(1.0, dist / 1.0) * max(1.0, rmse / 0.5)
                self.pose_update(W_T_C[:3, :3] @ self.R_cb, W_T_C[:3, 3], scale, t, m)
            self.last_seen[m] = t
            self.obs_count[m] = self.obs_count.get(m, 0) + 1
        # 2) initialise new landmarks  W_T_M = W_T_C * C_T_M
        if self.use_markers:   # new markers are added to a loaded map too (relocalise + extend)
            if known:   # co-visible with a mapped marker: chain from its measured camera pose
                W_T_C_ref = average_poses(meas_poses)
            else:       # otherwise from the current filter estimate (inertial bridging)
                W_T_C_ref = self.T_wc()
            for m in dets:
                if m in self.landmarks:
                    continue
                self.pending.setdefault(m, []).append((W_T_C_ref @ dets[m][0], 1.0 / max(dets[m][1], 0.1)))
                if len(self.pending[m]) >= 5:
                    Ts, ws = zip(*self.pending.pop(m))
                    self.landmarks[m] = average_poses(Ts, ws)
                    self.obs_count[m] = 5
                    self.last_seen[m] = t
        return meas_poses


def run(acc, gyr, frames, dets, R_cb, use_markers=True, fixed_map=None, holdout_every=0, vertical=True):
    t_ns0 = acc[0, 0]
    ts_acc = (acc[:, 0] - t_ns0) / 1e9
    gyr_i = np.column_stack([np.interp(acc[:, 0], gyr[:, 0], gyr[:, k]) for k in (1, 2, 3)])
    acc_v = acc[:, 1:4]
    frame_t = {fi: (ts - t_ns0) / 1e9 for fi, ts in frames}

    # first frame with a usable marker initialises pose & world frame
    ordered = sorted(f for f in dets if f in frame_t)
    if fixed_map is not None:
        ordered_fix = [f for f in ordered if any(m in fixed_map for m in dets[f])]
        if not ordered_fix:
            raise ValueError("No marker of the saved map is visible in this run: cannot relocalise.")
        f0 = ordered_fix[0]
    else:
        f0 = ordered[0]
    t0 = frame_t[f0]
    slam = VISlam(R_cb, fixed_map=fixed_map, use_markers=use_markers)
    d0 = dets[f0]
    if fixed_map is not None:
        m0 = min((m for m in d0 if m in fixed_map), key=lambda m: d0[m][1])
        W_T_C0 = fixed_map[m0] @ inv_T(d0[m0][0])
        reloc_info = {"relocalised_at_s": t0, "marker": m0}
    else:
        m0 = min(d0, key=lambda m: d0[m][1])
        slam.landmarks[m0] = np.eye(4)        # first marker = provisional world origin
        slam.obs_count[m0] = 0
        W_T_C0 = inv_T(d0[m0][0])
        reloc_info = None
    R_wb0 = W_T_C0[:3, :3] @ R_cb
    win = (ts_acc > t0 - 0.5) & (ts_acc < t0 + 0.5)
    a_mean = acc_v[win].mean(0)
    g_w = -G * (R_wb0 @ (a_mean / np.linalg.norm(a_mean)))
    ba0 = np.zeros(3)
    bg0 = gyr_i[: max(50, int(np.sum(ts_acc < 1.0)))].mean(0) * 0.0
    slam.init_state(R_wb0, W_T_C0[:3, 3], g_w, ba0, bg0)

    frame_queue = [(frame_t[f], f) for f in ordered if frame_t[f] > t0]
    qi = 0
    traj, marker_only, cam_poses = [], [], []
    start = int(np.searchsorted(ts_acc, t0))
    obs_counter = 0
    tic = time.time()
    for i in range(start, len(ts_acc) - 1):
        dt = ts_acc[i + 1] - ts_acc[i]
        if dt <= 0 or dt > 0.1:
            continue
        slam.propagate(0.5 * (acc_v[i] + acc_v[i + 1]), 0.5 * (gyr_i[i] + gyr_i[i + 1]), dt)
        if vertical and i % 20 == 0:
            slam.vertical_velocity_update()
        while qi < len(frame_queue) and frame_queue[qi][0] <= ts_acc[i + 1]:
            tf, fi = frame_queue[qi]
            obs_counter += 1
            hold = holdout_every > 0 and obs_counter % holdout_every == 0
            if hold:   # evaluate prediction against marker pose before (not) updating
                for m, (C_T_M, _) in dets[fi].items():
                    if m in slam.landmarks:
                        W_T_C = slam.landmarks[m] @ inv_T(C_T_M)
                        marker_only.append((tf, *W_T_C[:3, 3], "holdout", *slam.p))
            known_before = [m for m in dets[fi] if m in slam.landmarks]
            poses = slam.process_frame(tf, dets[fi], holdout=hold)
            for W_T_C in poses:
                if not hold:
                    marker_only.append((tf, *W_T_C[:3, 3], "used", *slam.p))
            if poses:
                cam_poses.append((fi, tf, average_poses(poses), known_before,
                                  float(np.mean([dets[fi][m][1] for m in known_before]))))
            qi += 1
        if i % 4 == 0:
            sd = np.sqrt(np.diag(slam.P)[:3])
            traj.append((ts_acc[i + 1], *slam.p, *Rot.from_matrix(slam.R).as_quat(), *sd,
                         *slam.v, *slam.ba, *slam.bg))
    runtime = time.time() - tic
    slam.cam_poses = cam_poses
    slam.t_ns0 = int(t_ns0)
    return slam, np.array(traj), marker_only, runtime, reloc_info, (ts_acc[-1] - t0)


# ---------------------------------------------------------------- outputs
def to_marker0_frame(slam, traj, marker_only):
    """Re-express everything in the marker-0 frame if marker 0 was mapped."""
    T = np.eye(4) if (0 not in slam.landmarks or slam.fixed) else inv_T(slam.landmarks[0])
    # gravity-align: z = up, x = marker x-axis projected onto the horizontal plane
    up = -(T[:3, :3] @ slam.g)
    up /= np.linalg.norm(up)
    x = np.array([1.0, 0, 0]) - up * up[0]
    x /= np.linalg.norm(x)
    y = np.cross(up, x)
    A = np.eye(4)
    A[:3, :3] = np.vstack([x, y, up])
    return A @ T


def apply_T(T, pts):
    pts = np.asarray(pts, float).reshape(-1, 3)
    return (T[:3, :3] @ pts.T).T + T[:3, 3]


def path_length(P):
    if len(P) < 2:
        return 0.0
    # light smoothing to avoid counting sensor noise
    k = 25
    if len(P) > k:
        P = np.column_stack([np.convolve(P[:, j], np.ones(k) / k, mode="valid") for j in range(3)])
    return float(np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1)))


def marker_corners(T, s=0.10):
    h = s / 2
    c = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]])
    return apply_T(T, c)


def write_outputs(out_dir: Path, ds_id, T_out, slam, traj, base_traj, marker_only, metrics):
    out_dir.mkdir(parents=True, exist_ok=True)
    P = apply_T(T_out, traj[:, 1:4])
    Pb = apply_T(T_out, base_traj[:, 1:4]) if base_traj is not None else None
    with open(out_dir / "trajectory_vi_slam.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "x", "y", "z", "sigma_x", "sigma_y", "sigma_z"])
        for row, p in zip(traj, P):
            w.writerow([f"{row[0]:.4f}", *np.round(p, 4), *np.round(row[8:11], 4)])
    lm = {}
    for m, T in sorted(slam.landmarks.items()):
        Tm = T_out @ T
        lm[str(m)] = {
            "T_w_m": np.round(Tm, 6).tolist(),
            "position": np.round(Tm[:3, 3], 4).tolist(),
            "observations": int(slam.obs_count.get(m, 0)),
        }
    (out_dir / "slam_map.json").write_text(json.dumps({
        "dataset_id": ds_id,
        "world_frame": "origin at marker 0 (or first marker), gravity-aligned: z up, x = marker-0 x-axis projected horizontal",
        "marker_size_m": 0.10,
        "landmarks": lm,
    }, indent=2))
    (out_dir / "metrics.json").write_text(json.dumps(metrics, indent=2))

    # ---------- static figure
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig = plt.figure(figsize=(16, 7))
    ax = fig.add_subplot(1, 2, 1, projection="3d")
    ax.plot(P[:, 0], P[:, 1], P[:, 2], color="#1f77b4", lw=1.6, label="VI-SLAM (EKF + ArUco)")
    if marker_only:
        Mo = apply_T(T_out, np.array([m[1:4] for m in marker_only], float))
        ax.scatter(Mo[:, 0], Mo[:, 1], Mo[:, 2], s=3, color="#ff7f0e", alpha=0.5, label="marker-only PnP poses")
    for m, T in slam.landmarks.items():
        C = marker_corners(T_out @ T)
        C = np.vstack([C, C[:1]])
        ax.plot(C[:, 0], C[:, 1], C[:, 2], color="k", lw=2)
        c = (T_out @ T)[:3, 3]
        ax.text(c[0], c[1], c[2] + 0.08, f"ID {m}", fontsize=10, weight="bold")
    ax.scatter(*[[P[0, 0]], [P[0, 1]], [P[0, 2]]], color="g", s=60, label="start")
    ax.scatter(*[[P[-1, 0]], [P[-1, 1]], [P[-1, 2]]], color="r", s=60, label="end")
    ax.set_xlabel("X [m]")
    ax.set_ylabel("Y [m] (horizontal)")
    ax.set_zlabel("Z [m] (up, gravity-aligned)")
    allp = np.vstack([P] + [(T_out @ T)[:3, 3][None] for T in slam.landmarks.values()])
    mid, rng = allp.mean(0), (allp.max(0) - allp.min(0)).max() / 2 + 0.2
    ax.set_xlim(mid[0] - rng, mid[0] + rng)
    ax.set_ylim(mid[1] - rng, mid[1] + rng)
    ax.set_zlim(mid[2] - rng, mid[2] + rng)
    ax.set_title(f"3D marker map + trajectory\n{ds_id}")
    ax.legend(loc="upper left", fontsize=8)

    ax2 = fig.add_subplot(1, 2, 2)
    ax2.plot(P[:, 0], P[:, 1], color="#1f77b4", lw=1.6, label="VI-SLAM (EKF + ArUco)")
    if Pb is not None:
        lim = 3 * rng
        sel = np.all(np.abs(Pb[:, [0, 1]] - mid[[0, 1]]) < lim, axis=1)
        ax2.plot(Pb[sel, 0], Pb[sel, 1], color="#d62728", lw=1, ls="--", label="IMU-only baseline (clipped)")
    for m, T in slam.landmarks.items():
        c = (T_out @ T)[:3, 3]
        ax2.scatter(c[0], c[1], marker="s", s=80, color="k")
        ax2.annotate(f"ID {m}", (c[0], c[1]), textcoords="offset points", xytext=(5, 5))
    ax2.set_aspect("equal")
    ax2.set_xlim(mid[0] - rng * 1.3, mid[0] + rng * 1.3)
    ax2.set_ylim(mid[1] - rng * 1.3, mid[1] + rng * 1.3)
    ax2.set_xlabel("X [m]")
    ax2.set_ylabel("Y [m]")
    ax2.set_title("Top-down view")
    ax2.grid(alpha=0.3)
    ax2.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(out_dir / "map_trajectory_3d.png", dpi=130)
    plt.close(fig)

    # ---------- interactive figure
    try:
        import plotly.graph_objects as go
        f = go.Figure()
        f.add_trace(go.Scatter3d(x=P[:, 0], y=P[:, 2], z=-P[:, 1], mode="lines",
                                 line=dict(width=5, color=traj[:, 0], colorscale="Viridis",
                                           colorbar=dict(title="t [s]")), name="VI-SLAM trajectory"))
        if marker_only:
            f.add_trace(go.Scatter3d(x=Mo[:, 0], y=Mo[:, 2], z=-Mo[:, 1], mode="markers",
                                     marker=dict(size=2, color="orange"), name="marker-only PnP"))
        for m, T in slam.landmarks.items():
            C = marker_corners(T_out @ T)
            C = np.vstack([C, C[:1]])
            f.add_trace(go.Scatter3d(x=C[:, 0], y=C[:, 2], z=-C[:, 1], mode="lines+text",
                                     line=dict(width=8, color="black"), text=[f"ID {m}"] + [""] * 4,
                                     name=f"marker {m}"))
        f.add_trace(go.Scatter3d(x=[P[0, 0]], y=[P[0, 1]], z=[P[0, 2]], mode="markers",
                                 marker=dict(size=7, color="green"), name="start"))
        f.add_trace(go.Scatter3d(x=[P[-1, 0]], y=[P[-1, 1]], z=[P[-1, 2]], mode="markers",
                                 marker=dict(size=7, color="red"), name="end"))
        f.update_layout(title=f"VI-SLAM 3D map + trajectory — {ds_id}",
                        scene=dict(xaxis_title="X [m]", yaxis_title="Y [m]", zaxis_title="Z up [m]",
                                   aspectmode="data"))
        f.write_html(out_dir / "map_trajectory_3d.html", include_plotlyjs=True)
    except ImportError:
        pass




# ---------------------------------------------------------------- backend integration
# Dashboard convention (RoomMapView): x right, y DOWN, z horizontal (top-down = X-Z).
# Our output frame is gravity-aligned z-up, so (x, y, z_up) -> (x, -z_up, y).
_R_DASH = np.array([[1.0, 0, 0], [0, 0, -1.0], [0, 1.0, 0]])


def _quat_wxyz(R):
    q = Rot.from_matrix(R).as_quat()
    return [float(q[3]), float(q[0]), float(q[1]), float(q[2])]


def _euler(R):
    return [float(a) for a in Rot.from_matrix(R).as_euler("xyz", degrees=True)]


def run_vi_slam(dataset_id: str, map_from: str | None = None, vertical: bool = True,
                out_dir: Path | None = None) -> dict:
    """Runs VI-SLAM on a dataset, writes dashboard-compatible results and returns metrics.

    map_from: dataset id whose saved VI-SLAM map is used for relocalisation (repeat run).
    Writes into the dataset folder:
        room_map.json       (RoomMapResult  -> GET /mapping/{id}/room-map)
        es_ekf_result.json  (EsEkfResult    -> GET /fusion/{id}/es-ekf-result)
        vi_slam/ slam_map.json, metrics.json, trajectory_vi_slam.csv, map_trajectory_3d.{png,html}
    """
    from backend.app.models.schemas import (
        EsEkfResult, EsEkfStatePoint, RoomLandmark, RoomMapResult, RoomTrajectoryPoint, MappingRequest,
    )
    from backend.app.services.mapping_service import room_mapping_service

    ds_dir = settings.EXTRACTED_DIR / dataset_id
    if not ds_dir.is_dir():
        raise FileNotFoundError(f"Dataset '{dataset_id}' not found.")

    acc, gyr, frames, dets = load_dataset(dataset_id)
    if dets is None:   # run ArUco detection + PnP once (cached on disk by the mapping service)
        room_mapping_service.build_room_map(MappingRequest(dataset_id=dataset_id))
        acc, gyr, frames, dets = load_dataset(dataset_id)
    if not dets:
        raise ValueError("No valid ArUco markers (DICT_4X4_50, IDs 0-9) detected in this dataset.")

    fixed = None
    if map_from:
        map_path = settings.EXTRACTED_DIR / map_from / "vi_slam" / "slam_map.json"
        if not map_path.is_file():
            raise FileNotFoundError(f"No VI-SLAM map for '{map_from}'. Run VI-SLAM on it first.")
        fixed = {int(k): np.array(v["T_w_m"]) for k, v in json.load(open(map_path))["landmarks"].items()}

    slam, traj, mo, rt, reloc, dur = run(acc, gyr, frames, dets, R_CB_LANDSCAPE, fixed_map=fixed, vertical=vertical)
    _, base_traj, _, _, _, _ = run(acc, gyr, frames, dets, R_CB_LANDSCAPE, use_markers=False, fixed_map=fixed,
                                   vertical=vertical)
    _, _, mo_hold, _, _, _ = run(acc, gyr, frames, dets, R_CB_LANDSCAPE, fixed_map=fixed, holdout_every=4,
                                 vertical=vertical)
    T_out = to_marker0_frame(slam, traj, mo)

    def rmse(rows, kind):
        e = [np.linalg.norm(np.array(r[1:4], float) - np.array(r[5:8], float)) for r in rows if r[4] == kind]
        return (float(np.sqrt(np.mean(np.square(e)))) if e else None), len(e)

    n_det = len(dets)
    metrics = {
        "dataset": dataset_id,
        "mode": f"relocalisation on saved map of {map_from}" if fixed else "SLAM (map built online)",
        "vertical_velocity_constraint": vertical,
        "duration_s": round(dur, 2),
        "frames": len(frames),
        "frames_with_valid_markers": n_det,
        "marker_detection_rate": round(n_det / max(1, len(frames)), 3),
        "landmarks": {str(m): int(slam.obs_count.get(m, 0)) for m in sorted(slam.landmarks)},
        "marker_updates_applied": slam.n_updates,
        "path_length_m": {"vi_slam": round(path_length(traj[:, 1:4]), 3),
                          "imu_only": round(path_length(base_traj[:, 1:4]), 3)},
        "endpoint_separation_imu_only_vs_slam_m": round(float(np.linalg.norm(base_traj[-1, 1:4] - traj[-1, 1:4])), 3),
        "rmse_vs_marker_poses_in_sample_m": rmse(mo, "used")[0],
        "rmse_vs_marker_poses_holdout_m": rmse(mo_hold, "holdout")[0],
        "holdout_count": rmse(mo_hold, "holdout")[1],
        "reobservation_after_gap": [
            {"t_s": round(t, 2), "marker": m, "gap_s": round(g, 2), "pos_residual_m": round(dp, 3),
             "rot_residual_deg": round(dth, 2)}
            for t, m, dp, dth, g in slam.innov_log if g >= 2.0
        ],
        "relocalisation": reloc,
        "reanchors": [{"t_s": round(t, 2), "marker": int(m), "jump_m": round(d, 3)} for t, m, d in slam.reanchors],
        "runtime_s": round(rt, 2),
        "realtime_factor": round(dur / rt, 2) if rt > 0 else None,
        "R_cb": R_CB_LANDSCAPE.tolist(),
    }
    write_outputs(out_dir or (ds_dir / "vi_slam"), dataset_id, T_out, slam, traj, base_traj, mo, metrics)
    if out_dir is not None and out_dir != ds_dir / "vi_slam":
        # the relocalisation map must always be available inside the dataset folder
        write_outputs(ds_dir / "vi_slam", dataset_id, T_out, slam, traj, base_traj, mo, metrics)

    # ---- dashboard formats
    D = np.eye(4)
    D[:3, :3] = _R_DASH
    T_dash = D @ T_out
    landmarks = []
    for m, T in sorted(slam.landmarks.items()):
        Tm = T_dash @ T
        landmarks.append(RoomLandmark(
            marker_id=int(m),
            position_world=[float(x) for x in Tm[:3, 3]],
            orientation_quat_wxyz=_quat_wxyz(Tm[:3, :3]),
            orientation_euler_deg=_euler(Tm[:3, :3]),
            observation_count=int(slam.obs_count.get(m, 0)),
            mean_reprojection_rmse_px=0.0,
            planar_ambiguity_ratio=1.0,
            is_primary_anchor=(m == 0),
            corner_positions_world=[[float(c) for c in row] for row in marker_corners(Tm)],
            status="ANCHOR_ORIGIN" if m == 0 else "ESTIMATED",
        ))
    tpts = []
    for fi, tf, W_T_C, mids, rmse_px in slam.cam_poses:
        Tc = T_dash @ W_T_C
        tpts.append(RoomTrajectoryPoint(
            frame_index=int(fi), timestamp_nanos=int(slam.t_ns0 + tf * 1e9),
            position_world=[float(x) for x in Tc[:3, 3]],
            orientation_quat_wxyz=_quat_wxyz(Tc[:3, :3]), orientation_euler_deg=_euler(Tc[:3, :3]),
            observed_marker_ids=[int(x) for x in mids], reprojection_rmse_px=rmse_px,
            status="RELOCALIZED" if fixed else "TRACKED",
        ))
    room_map = RoomMapResult(
        dataset_id=dataset_id, status="SUCCESS",
        world_frame_definition="VI-SLAM: origin marker 0, gravity-aligned (X right, Y down, Z horizontal)",
        primary_anchor_marker_id=0 if 0 in slam.landmarks else int(min(slam.landmarks)),
        total_frames_processed=len(frames), frames_with_detections=n_det,
        landmarks_count=len(landmarks), landmarks=landmarks,
        trajectory_points_count=len(tpts), trajectory=tpts,
        mean_trajectory_reprojection_rmse=float(np.mean([p.reprojection_rmse_px for p in tpts])) if tpts else 0.0,
        multi_marker_bundle_count=sum(1 for p in tpts if len(p.observed_marker_ids) > 1),
        diagnostics=[f"VI-SLAM EKF with online ArUco landmark initialisation ({metrics['mode']}).",
                     f"Landmarks: {metrics['landmarks']}",
                     f"Hold-out RMSE vs marker poses: {metrics['rmse_vs_marker_poses_holdout_m']} m"],
        warnings=["Camera-IMU rotation is the nominal landscape-phone rotation (not calibrated)."],
    )
    (ds_dir / "room_map.json").write_text(room_map.model_dump_json(), encoding="utf-8")

    # frame index lookup for EKF states
    f_ts = np.array([(ts - slam.t_ns0) / 1e9 for _, ts in frames])
    f_id = np.array([fi for fi, _ in frames])
    states = []
    Rd = T_dash[:3, :3]
    step = max(1, len(traj) // 4000)
    for row in traj[::step]:
        p = T_dash[:3, :3] @ row[1:4] + T_dash[:3, 3]
        R_wb = Rd @ Rot.from_quat(row[4:8]).as_matrix()
        k = int(np.clip(np.searchsorted(f_ts, row[0]), 0, len(f_id) - 1))
        sd = np.abs(Rd @ row[8:11])
        states.append(EsEkfStatePoint(
            t_sec=float(row[0]), frame_index=int(f_id[k]),
            position=[float(x) for x in p], velocity=[float(x) for x in Rd @ row[11:14]],
            orientation_euler_deg=_euler(R_wb), quaternion_wxyz=_quat_wxyz(R_wb),
            gyro_bias=[float(x) for x in row[17:20]], accel_bias=[float(x) for x in row[14:17]],
            position_std_m=[float(x) for x in sd], velocity_std_m_s=[0.0, 0.0, 0.0],
            attitude_std_deg=[0.0, 0.0, 0.0], update_type="PROPAGATION",
        ))
    ekf = EsEkfResult(
        dataset_id=dataset_id, status="SUCCESS", total_states=len(states), trajectory=states,
        final_gyro_bias=[float(x) for x in slam.bg], final_accel_bias=[float(x) for x in slam.ba],
        gravity_vector_world=[float(x) for x in Rd @ (T_out[:3, :3] @ slam.g)],
        r_cb_status="NOMINAL_LANDSCAPE_PHONE", t_cb_status="EXPLICIT_ZERO_LEVER_ARM_ASSUMPTION",
        aruco_updates_count=slam.n_updates, vo_updates_count=0,
        diagnostics=[f"VI-SLAM ({metrics['mode']}), path {metrics['path_length_m']['vi_slam']} m, "
                     f"IMU-only {metrics['path_length_m']['imu_only']} m."],
        warnings=[],
    )
    (ds_dir / "es_ekf_result.json").write_text(ekf.model_dump_json(), encoding="utf-8")
    return metrics
