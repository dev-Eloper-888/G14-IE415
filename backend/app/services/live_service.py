"""
Real-time visual + inertial ingest from the Android app, with online VI-SLAM.

Transport: plain TCP (no extra dependencies on the phone), default port 8765.
Every message = 1 byte type + 4 byte big-endian payload length + payload.

    'H'  hello      UTF-8 JSON: {"protocol":1, "device":..., "width":W, "height":H,
                                 "sensor_orientation":deg, "camera_timestamp_source":...}
    'I'  IMU batch  N x struct '>Bqfff'  (kind 0=accel m/s^2, 1=gyro rad/s; SensorEvent timestamp ns)
    'F'  frame      struct '>qii' (timestamp ns, width, height) + JPEG bytes (raw sensor orientation)
    'B'  bye        empty

Camera frames are sent in the sensor's native (landscape) buffer orientation, so the
camera<-body rotation is the fixed R_CB_LANDSCAPE whatever way the phone is held.

Each connection is also written to disk as a normal dataset (live_<timestamp>) so it can be
re-processed offline with the full pipeline afterwards.
"""
from __future__ import annotations

import csv
import io
import json
import socket
import socketserver
import struct
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path
from typing import Optional

import cv2
import numpy as np

from backend.app.core.config import settings
from backend.app.services.vi_slam_service import (
    G, R_CB_LANDSCAPE, VALID_IDS, VISlam, T_from, apply_T, inv_T, marker_corners, to_marker0_frame,
)

LIVE_PORT = 8765
MARKER_SIZE_M = 0.10
IMU_REC = struct.Struct(">Bqfff")
FRAME_HDR = struct.Struct(">qii")


def _recv_exact(sock: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("client closed")
        buf += chunk
    return bytes(buf)


class LiveSession:
    """One phone connection: recording + online VI-SLAM."""

    def __init__(self, peer: str):
        self.peer = peer
        self.started = time.time()
        self.session_id = "live_" + datetime.now().strftime("%Y%m%d_%H%M%S")
        self.dir = settings.EXTRACTED_DIR / self.session_id
        (self.dir / "frames").mkdir(parents=True, exist_ok=True)
        self.hello: dict = {}
        self.lock = threading.Lock()

        self._acc_f = open(self.dir / "imu_accel.csv", "w", newline="")
        self._gyr_f = open(self.dir / "imu_gyro.csv", "w", newline="")
        self._img_f = open(self.dir / "images.csv", "w", newline="")
        self._acc_w, self._gyr_w, self._img_w = csv.writer(self._acc_f), csv.writer(self._gyr_f), csv.writer(self._img_f)
        self._acc_w.writerow(["timestamp_nanos", "ax", "ay", "az"])
        self._gyr_w.writerow(["timestamp_nanos", "wx", "wy", "wz"])
        self._img_w.writerow(["frame_index", "timestamp_nanos", "file_name", "exposure_time_nanos"])

        # stats
        self.n_frames = self.n_acc = self.n_gyr = 0
        self.n_marker_frames = 0
        self.bytes_rx = 0
        self.frame_times: deque = deque(maxlen=60)
        self.last_markers: list[int] = []
        self.last_jpeg: Optional[bytes] = None
        self.status = "WAITING_FOR_MARKER"
        self.connected = True
        self.proc_ms: deque = deque(maxlen=60)

        # estimator
        self.K = self.D = None
        self.detector = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), self._params())
        h = MARKER_SIZE_M / 2
        self.obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float32)
        self.slam: Optional[VISlam] = None
        self.t0_ns: Optional[int] = None
        self.acc_buf: deque = deque()          # (ts_ns, xyz) awaiting propagation
        self.recent_acc: deque = deque(maxlen=400)
        self.last_gyro = np.zeros(3)
        self.last_imu_ts: Optional[int] = None
        self.pending_frames: deque = deque()   # (ts_ns, dets)
        self.traj: list = []
        self._prop_count = 0

    @staticmethod
    def _params():
        p = cv2.aruco.DetectorParameters()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        return p

    # ------------------------------------------------------------- input
    def on_hello(self, hello: dict):
        self.hello = hello
        w, h = int(hello.get("width", 1280)), int(hello.get("height", 720))
        from backend.app.services.calibration_service import calibration_service
        calib = calibration_service.get_active_calibration()
        if calib is None:
            raise RuntimeError("No active camera calibration on the laptop.")
        self.K, self.D = calibration_service.adapt_camera_matrix(calib, w, h)
        manifest = {
            "dataset_id": self.session_id,
            "source": "IE415 Android live stream",
            "device": {"manufacturer": hello.get("manufacturer", "Samsung"), "model": hello.get("model", "Galaxy S21 FE"),
                       "market_name": hello.get("device", "Samsung Galaxy S21 FE"),
                       "camera_timestamp_source": hello.get("camera_timestamp_source", "UNKNOWN")},
            "camera_settings": {"target_resolution": {"width": w, "height": h}, "fps": hello.get("fps", 10)},
            "sensor_orientation": hello.get("sensor_orientation"),
            "calibration_id": calib.calibration_id,
        }
        (self.dir / "manifest.json").write_text(json.dumps(manifest, indent=2))

    def on_imu(self, payload: bytes):
        recs = [IMU_REC.unpack_from(payload, o) for o in range(0, len(payload) - IMU_REC.size + 1, IMU_REC.size)]
        recs.sort(key=lambda r: r[1])
        with self.lock:
            for kind, ts, x, y, z in recs:
                if kind == 0:
                    self.n_acc += 1
                    self._acc_w.writerow([ts, x, y, z])
                    self.acc_buf.append((ts, np.array([x, y, z])))
                    self.recent_acc.append((ts, np.array([x, y, z])))
                else:
                    self.n_gyr += 1
                    self._gyr_w.writerow([ts, x, y, z])
                    self.last_gyro = np.array([x, y, z])
            self._advance()

    def on_frame(self, payload: bytes):
        ts, w, h = FRAME_HDR.unpack_from(payload, 0)
        jpeg = payload[FRAME_HDR.size:]
        tic = time.perf_counter()
        idx = self.n_frames
        name = f"frames/frame_{idx:06d}.jpg"
        (self.dir / name).write_bytes(jpeg)
        img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_GRAYSCALE)
        dets = self._detect(img) if img is not None else {}
        with self.lock:
            self._img_w.writerow([idx, ts, name, 0])
            self.n_frames += 1
            self.frame_times.append(time.time())
            self.last_markers = sorted(dets)
            if dets:
                self.n_marker_frames += 1
            self.last_jpeg = self._annotate(img, dets) if img is not None else jpeg
            self.pending_frames.append((ts, dets))
            self._advance()
        self.proc_ms.append((time.perf_counter() - tic) * 1000)

    # ------------------------------------------------------------- vision
    def _detect(self, gray) -> dict:
        corners, ids, _ = self.detector.detectMarkers(gray)
        out = {}
        if ids is None:
            return out
        self._last_corners = (corners, ids)
        for c, mid in zip(corners, ids.flatten()):
            mid = int(mid)
            if mid not in VALID_IDS or mid in out:
                continue
            c2 = c[0].astype(np.float32)
            n, rvecs, tvecs, _ = cv2.solvePnPGeneric(self.obj, c2, self.K, self.D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if n == 0:
                continue
            best = None
            for rv, tv in zip(rvecs, tvecs):
                proj, _ = cv2.projectPoints(self.obj, rv, tv, self.K, self.D)
                rmse = float(np.sqrt(np.mean(np.sum((c2 - proj.reshape(-1, 2)) ** 2, axis=1))))
                if best is None or rmse < best[1]:
                    best = (T_from(cv2.Rodrigues(rv)[0], tv.flatten()), rmse)
            if best[1] <= 3.0:
                out[mid] = best
        return out

    def _annotate(self, gray, dets) -> bytes:
        vis = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        if dets and getattr(self, "_last_corners", None) is not None:
            cv2.aruco.drawDetectedMarkers(vis, *self._last_corners)
            for mid, (T, _) in dets.items():
                cv2.drawFrameAxes(vis, self.K, self.D, cv2.Rodrigues(T[:3, :3])[0], T[:3, 3], MARKER_SIZE_M * 0.6)
        scale = 640.0 / vis.shape[1]
        vis = cv2.resize(vis, None, fx=scale, fy=scale)
        return cv2.imencode(".jpg", vis, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()

    # ------------------------------------------------------------- estimator
    def _advance(self):
        """Fuse buffered IMU and frames in timestamp order (called with lock held)."""
        if self.slam is None:
            self._try_init()
            if self.slam is None:
                # keep the buffers bounded until a marker is seen
                while len(self.acc_buf) > 400:
                    self.acc_buf.popleft()
                while len(self.pending_frames) > 5:
                    self.pending_frames.popleft()
                return
        while True:
            next_frame_ts = self.pending_frames[0][0] if self.pending_frames else None
            if self.acc_buf and (next_frame_ts is None or self.acc_buf[0][0] <= next_frame_ts):
                ts, a = self.acc_buf.popleft()
                if self.last_imu_ts is not None:
                    dt = (ts - self.last_imu_ts) / 1e9
                    if 0 < dt < 0.1:
                        self.slam.propagate(a, self.last_gyro, dt)
                        self._prop_count += 1
                        if self._prop_count % 20 == 0:
                            self.slam.vertical_velocity_update()
                        if self._prop_count % 10 == 0:
                            self.traj.append(((ts - self.t0_ns) / 1e9, *self.slam.p))
                self.last_imu_ts = ts
            elif next_frame_ts is not None and (self.acc_buf or self.last_imu_ts >= next_frame_ts):
                # next IMU sample is already later than the frame (or IMU has caught up): fuse the frame now
                ts, dets = self.pending_frames.popleft()
                if dets:
                    self.slam.process_frame((ts - self.t0_ns) / 1e9, dets)
            else:
                break   # wait for more IMU to cover the next frame

    def _try_init(self):
        while self.pending_frames:
            ts, dets = self.pending_frames[0]
            if not dets:
                self.pending_frames.popleft()
                continue
            acc = [a for t, a in self.recent_acc if abs(t - ts) < 5e8]
            if len(acc) < 20:
                return
            m0 = min(dets, key=lambda m: dets[m][1])
            W_T_C0 = inv_T(dets[m0][0])
            R_wb0 = W_T_C0[:3, :3] @ R_CB_LANDSCAPE
            a_mean = np.mean(acc, axis=0)
            g_w = -G * (R_wb0 @ (a_mean / np.linalg.norm(a_mean)))
            slam = VISlam(R_CB_LANDSCAPE)
            slam.landmarks[m0] = np.eye(4)
            slam.obs_count[m0] = 0
            slam.init_state(R_wb0, W_T_C0[:3, 3], g_w, np.zeros(3), np.zeros(3))
            self.slam = slam
            self.t0_ns = ts
            self.last_imu_ts = ts
            while self.acc_buf and self.acc_buf[0][0] <= ts:
                self.acc_buf.popleft()
            self.pending_frames.popleft()
            slam.process_frame(0.0, dets)
            self.status = "TRACKING"
            return

    # ------------------------------------------------------------- output
    def snapshot(self) -> dict:
        with self.lock:
            now = time.time()
            ft = list(self.frame_times)
            fps = (len(ft) - 1) / (ft[-1] - ft[0]) if len(ft) > 2 and ft[-1] > ft[0] else 0.0
            elapsed = max(1e-3, now - self.started)
            out = {
                "session_id": self.session_id,
                "peer": self.peer,
                "connected": self.connected,
                "status": self.status,
                "device": self.hello.get("device"),
                "resolution": [self.hello.get("width"), self.hello.get("height")],
                "elapsed_s": round(elapsed, 1),
                "frames": self.n_frames,
                "frames_with_markers": self.n_marker_frames,
                "fps": round(fps, 1),
                "accel_hz": round(self.n_acc / elapsed, 1),
                "gyro_hz": round(self.n_gyr / elapsed, 1),
                "rx_kbps": round(self.bytes_rx * 8 / 1000 / elapsed, 1),
                "proc_ms": round(float(np.mean(self.proc_ms)), 1) if self.proc_ms else None,
                "visible_markers": self.last_markers,
                "landmarks": [],
                "trajectory": [],
                "pose": None,
            }
            if self.slam is None:
                return out
            T = to_marker0_frame(self.slam, None, None)
            P = np.array([r[1:4] for r in self.traj]) if self.traj else np.zeros((0, 3))
            step = max(1, len(P) // 2000)
            Pw = apply_T(T, P[::step]) if len(P) else P
            out["trajectory"] = np.round(Pw, 3).tolist()
            out["pose"] = np.round(apply_T(T, self.slam.p[None])[0], 3).tolist()
            out["position_sigma_m"] = np.round(np.sqrt(np.diag(self.slam.P)[:3]), 3).tolist()
            out["marker_updates"] = self.slam.n_updates
            out["landmarks"] = [
                {"id": int(m), "position": np.round((T @ Tm)[:3, 3], 3).tolist(),
                 "corners": np.round(marker_corners(T @ Tm), 3).tolist(),
                 "observations": int(self.slam.obs_count.get(m, 0))}
                for m, Tm in sorted(self.slam.landmarks.items())
            ]
            return out

    def close(self):
        with self.lock:
            self.connected = False
            self.status = "ENDED"
            for f in (self._acc_f, self._gyr_f, self._img_f):
                f.close()
        try:
            from backend.app.services.dataset_service import dataset_service
            dataset_service.validate_extracted_dir(self.session_id, self.dir)
        except Exception as e:  # pragma: no cover
            print(f"[live] validation of {self.session_id} failed: {e}")
        if self.slam is not None:
            (self.dir / "live_slam_state.json").write_text(json.dumps(self.snapshot()))


class LiveManager:
    def __init__(self):
        self.sessions: list[LiveSession] = []
        self._server: Optional[socketserver.ThreadingTCPServer] = None

    @property
    def current(self) -> Optional[LiveSession]:
        return self.sessions[-1] if self.sessions else None

    def start(self, port: int = LIVE_PORT):
        if self._server is not None:
            return
        manager = self

        class Handler(socketserver.BaseRequestHandler):
            def handle(self):
                sock = self.request
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                sess = LiveSession(f"{self.client_address[0]}:{self.client_address[1]}")
                manager.sessions.append(sess)
                print(f"[live] connected {sess.peer} -> {sess.session_id}")
                try:
                    while True:
                        kind, length = struct.unpack(">cI", _recv_exact(sock, 5))
                        payload = _recv_exact(sock, length) if length else b""
                        sess.bytes_rx += 5 + length
                        if kind == b"H":
                            sess.on_hello(json.loads(payload.decode("utf-8")))
                        elif kind == b"I":
                            sess.on_imu(payload)
                        elif kind == b"F":
                            if sess.K is None:
                                continue
                            sess.on_frame(payload)
                        elif kind == b"B":
                            break
                except (ConnectionError, OSError):
                    pass
                except Exception as e:
                    print(f"[live] session error: {e!r}")
                finally:
                    sess.close()
                    print(f"[live] disconnected {sess.peer} ({sess.n_frames} frames)")

        socketserver.ThreadingTCPServer.allow_reuse_address = True
        socketserver.ThreadingTCPServer.daemon_threads = True
        self._server = socketserver.ThreadingTCPServer(("0.0.0.0", port), Handler)
        threading.Thread(target=self._server.serve_forever, daemon=True, name="live-ingest").start()
        print(f"[live] listening for the Android app on TCP port {port}")

    def stop(self):
        if self._server:
            self._server.shutdown()
            self._server.server_close()
            self._server = None


live_manager = LiveManager()


def local_ip_addresses() -> list[str]:
    ips = set()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))
        ips.add(s.getsockname()[0])
        s.close()
    except Exception:
        pass
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ips.add(info[4][0])
    except Exception:
        pass
    return sorted(ip for ip in ips if not ip.startswith("127."))
