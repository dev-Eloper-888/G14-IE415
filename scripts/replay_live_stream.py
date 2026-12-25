"""
Replays an imported dataset to the live ingest server exactly like the Android app does
(same TCP protocol), to test real-time VI-SLAM without a phone.

    python scripts/replay_live_stream.py opencamera_20261208_035232 [--speed 1.0] [--fps 10]
"""
import argparse
import csv
import json
import socket
import struct
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from backend.app.core.config import settings  # noqa: E402


def send(sock, kind: bytes, payload: bytes):
    sock.sendall(kind + struct.pack(">I", len(payload)) + payload)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dataset")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--speed", type=float, default=1.0, help="1.0 = real time")
    ap.add_argument("--fps", type=float, default=10.0)
    ap.add_argument("--width", type=int, default=1280)
    a = ap.parse_args()

    ds = settings.EXTRACTED_DIR / a.dataset
    acc = np.loadtxt(ds / "imu_accel.csv", delimiter=",", skiprows=1)
    gyr = np.loadtxt(ds / "imu_gyro.csv", delimiter=",", skiprows=1)
    frames = [(int(r["timestamp_nanos"]), r["file_name"]) for r in csv.DictReader(open(ds / "images.csv"))]

    events = [(int(r[0]), 0, r[1:]) for r in acc] + [(int(r[0]), 1, r[1:]) for r in gyr]
    last = None
    for ts, name in frames:
        if last is None or ts - last >= 1e9 / a.fps:
            events.append((ts, 2, name))
            last = ts
    events.sort(key=lambda e: e[0])

    first = cv2.imread(str(ds / frames[0][1]))
    h = int(round(first.shape[0] * a.width / first.shape[1]))
    sock = socket.create_connection((a.host, a.port))
    send(sock, b"H", json.dumps({"protocol": 1, "device": "replay " + a.dataset, "model": "Galaxy S21 FE",
                                 "width": a.width, "height": h, "fps": a.fps,
                                 "camera_timestamp_source": "REALTIME"}).encode())
    t0_ev, t0_wall = events[0][0], time.time()
    imu_batch = bytearray()
    n_frames = 0
    for ts, kind, data in events:
        wait = (ts - t0_ev) / 1e9 / a.speed - (time.time() - t0_wall)
        if kind < 2:
            imu_batch += struct.pack(">Bqfff", kind, ts, *map(float, data))
            if wait > 0.02 or len(imu_batch) > 21 * 200:
                send(sock, b"I", bytes(imu_batch))
                imu_batch.clear()
        else:
            if imu_batch:
                send(sock, b"I", bytes(imu_batch))
                imu_batch.clear()
            img = cv2.resize(cv2.imread(str(ds / data)), (a.width, h))
            jpeg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()
            send(sock, b"F", struct.pack(">qii", ts, a.width, h) + jpeg)
            n_frames += 1
        if wait > 0:
            time.sleep(wait)
    if imu_batch:
        send(sock, b"I", bytes(imu_batch))
    send(sock, b"B", b"")
    sock.close()
    print(f"replayed {n_frames} frames, {len(acc)} accel, {len(gyr)} gyro in {time.time() - t0_wall:.1f} s")


if __name__ == "__main__":
    main()
