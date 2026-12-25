"""
Import an OpenCamera recording (MP4 + sensor CSVs) and a Kalibr/ORB-SLAM3 YAML
calibration into the backend dataset format, so the existing pipeline
(ArUco room mapping -> ES-EKF -> evaluation) can run on it.

OpenCamera layout (per recording):
    samples/VID_<id>.mp4
    samples/<id>/VID_<id>accel.csv          ax,ay,az,timestamp_ns
    samples/<id>/VID_<id>gyro.csv           gx,gy,gz,timestamp_ns
    samples/<id>/VID_<id>_imu_timestamps.csv  one timestamp_ns per video frame
                                            (same SensorEvent clock as the IMU)

Usage (from project root):
    python scripts/import_opencamera.py 20261208_035232 --calib S21FE_Kalibr_IMU_SAVE.yaml
"""
from __future__ import annotations

import argparse
import csv
import json
import re
import sys
from datetime import datetime
from pathlib import Path

import cv2

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from backend.app.core.config import settings  # noqa: E402


def parse_kalibr_yaml(path: Path) -> dict:
    vals = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        m = re.match(r"^\s*([A-Za-z0-9_.]+)\s*:\s*([-+0-9.eE]+)\s*$", line)
        if m:
            vals[m.group(1)] = float(m.group(2))
    return vals


def write_calibration(yaml_path: Path, device: str) -> str:
    """Register the YAML as a calibration profile (history + active) and return its id."""
    from backend.app.models.schemas import CalibrationResult
    from backend.app.services import calibration_profile_service as profiles

    v = profiles.parse_calibration_yaml(yaml_path.read_text(encoding="utf-8"))
    stem = re.sub(r"[^A-Za-z0-9]+", "_", yaml_path.stem).strip("_")
    calib_id = f"kalibr_{stem}" if "kalibr" in stem.lower() else f"checkerboard_{stem}"
    rmse = re.search(r"RMS\s+([0-9.]+)\s*px", yaml_path.read_text(encoding="utf-8"))
    calib = CalibrationResult(
        calibration_id=calib_id,
        dataset_id="yaml_import",
        device_model=device,
        image_resolution=[int(v["width"]), int(v["height"])],
        camera_matrix={"fx": v["fx"], "fy": v["fy"], "cx": v["cx"], "cy": v["cy"]},
        distortion_coefficients={"k1": v["k1"], "k2": v["k2"], "p1": v["p1"], "p2": v["p2"], "k3": v["k3"]},
        mean_reprojection_error_rmse=float(rmse.group(1)) if rmse else 0.0,
        per_view_errors=[],
        valid_views_count=0,
        total_views_analyzed=0,
        grid_coverage_ratio=1.0,
        quality_assessment="ACCEPTABLE_PROVISIONAL",
        distortion_model="FULL_5PARAM",
        created_at=datetime.now().isoformat(),
        diagnostics=None,
    )
    profiles.activate_profile(calib)
    return calib_id


def read_xyz_t(path: Path) -> list[tuple[int, float, float, float]]:
    rows = []
    with open(path, newline="", encoding="utf-8") as f:
        for r in csv.reader(f):
            if len(r) < 4:
                continue
            try:
                rows.append((int(r[3]), float(r[0]), float(r[1]), float(r[2])))
            except ValueError:
                continue
    rows.sort()
    # drop duplicate / non-monotonic timestamps
    out, last = [], None
    for row in rows:
        if last is None or row[0] > last:
            out.append(row)
            last = row[0]
    return out


def import_recording(rec_id: str, samples_dir: Path, stride: int, device: str = "Samsung Galaxy S21 FE") -> Path:
    rec_dir = samples_dir / rec_id
    video = samples_dir / f"VID_{rec_id}.mp4"
    accel = read_xyz_t(rec_dir / f"VID_{rec_id}accel.csv")
    gyro = read_xyz_t(rec_dir / f"VID_{rec_id}gyro.csv")
    frame_ts = [int(l.strip()) for l in (rec_dir / f"VID_{rec_id}_imu_timestamps.csv").read_text().split() if l.strip()]

    ds_id = f"opencamera_{rec_id}"
    ds_dir = settings.EXTRACTED_DIR / ds_id
    frames_dir = ds_dir / "frames"
    frames_dir.mkdir(parents=True, exist_ok=True)

    with open(ds_dir / "imu_accel.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["timestamp_nanos", "ax", "ay", "az"])
        w.writerows(accel)
    with open(ds_dir / "imu_gyro.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["timestamp_nanos", "wx", "wy", "wz"])
        w.writerows(gyro)

    cap = cv2.VideoCapture(str(video))
    width, height = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    rows, i, out_idx = [], 0, 0
    while True:
        ok, frame = cap.read()
        if not ok or i >= len(frame_ts):
            break
        if i % stride == 0:
            name = f"frames/frame_{out_idx:06d}.jpg"
            cv2.imwrite(str(ds_dir / name), frame, [cv2.IMWRITE_JPEG_QUALITY, 92])
            rows.append([out_idx, frame_ts[i], name, 0])
            out_idx += 1
        i += 1
    cap.release()

    with open(ds_dir / "images.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["frame_index", "timestamp_nanos", "file_name", "exposure_time_nanos"])
        w.writerows(rows)

    manifest = {
        "dataset_id": ds_id,
        "source": "OpenCamera",
        "device": {"manufacturer": device.split()[0], "model": " ".join(device.split()[1:]) or device, "market_name": device,
                   "camera_timestamp_source": "SENSOR_EVENT_CLOCK (OpenCamera)"},
        "camera_settings": {"target_resolution": {"width": width, "height": height}, "fps": 30.0 / stride},
        "session": {
            "frame_count": len(rows),
            "accel_count": len(accel),
            "gyro_count": len(gyro),
            "duration_s": (frame_ts[min(i, len(frame_ts)) - 1] - frame_ts[0]) / 1e9,
        },
        "timebase": "SensorEvent clock shared by IMU and frame timestamps (OpenCamera)",
    }
    (ds_dir / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    from backend.app.services.dataset_service import dataset_service
    v = dataset_service.validate_extracted_dir(ds_id, ds_dir)
    print(f"[{ds_id}] validation: valid={v.is_valid} errors={v.errors} warnings={len(v.warnings)}")
    print(f"[{ds_id}] {len(rows)} frames, {len(accel)} accel, {len(gyro)} gyro -> {ds_dir}")
    return ds_dir


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("recordings", nargs="+")
    ap.add_argument("--samples", default=str(ROOT / "samples"))
    ap.add_argument("--calib", default=str(ROOT / "S21FE_Kalibr_IMU_SAVE.yaml"))
    ap.add_argument("--stride", type=int, default=1, help="keep every Nth video frame")
    ap.add_argument("--device", default="Samsung Galaxy S21 FE", help="phone name stored in the manifest/profile")
    a = ap.parse_args()
    print("active calibration ->", write_calibration(Path(a.calib), a.device))
    for rec in a.recordings:
        import_recording(rec, Path(a.samples), a.stride, a.device)


if __name__ == "__main__":
    main()
