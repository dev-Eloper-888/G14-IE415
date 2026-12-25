# Visual-Inertial SLAM with ArUco Landmark Anchors

A phone (Samsung Galaxy S21 FE or OnePlus CPH2805, recording with OpenCamera) records camera frames and IMU data while walking through a room with ArUco markers on the wall. A Python backend runs **VI-SLAM**: a 15-state error-state EKF (ES-EKF) driven by the IMU, with the markers mapped online as landmarks. Each marker sighting corrects the pose, which keeps inertial drift bounded. A React dashboard shows the 3D map, trajectory, calibration, live stream and evaluation, and it runs as a desktop app on the laptop.

---

## Quick start

```powershell
python -m pip install -r backend/requirements.txt
npm --prefix frontend install
powershell -ExecutionPolicy Bypass -File scripts\build_app.ps1
```

Then open **VI-SLAM Dashboard** from the Desktop or Start Menu.

---

## 1. Results

All recordings were made with OpenCamera at 1920×1080 and 30 fps, with the IMU at ~400 Hz. The room has DICT_4X4_50 markers with IDs 0–9 and 10 cm side length.

| Phone / calibration | Recording | Markers mapped | Hold-out error vs marker poses | Path length VI-SLAM / IMU only |
|---------------------|-----------|----------------|-------------------------------|--------------------------------|
| S21 FE / Kalibr `S21FE_Kalibr_IMU_SAVE.yaml` | `opencamera_20261208_035232` (builds the map) | 0, 2, 4, 5, 7 | 0.152 m | 6.9 m / 55.9 m |
| | `opencamera_20261208_035618` (reuses the run-1 map) | same map | 0.105 m | relocalised at 57.9 s on marker 0 |
| | live replay of `..._035232` over TCP | 0, 2, 4, 5, 7 | — | ~16–18 ms processing per frame |
| OnePlus CPH2805 / checkerboard `samples/calib_photos_20261208.yaml` | `opencamera_20261208_062909` | 0, 2, 4, 5, 7 | 0.131 m | 36.4 m / 253.0 m |
| | `opencamera_20261208_063154` | 0, 2, 3 | 0.902 m | 41.1 m / 657.0 m |

How to read this table:
- Errors are measured against marker-based camera poses (solvePnP); no external ground truth was available.
- Hold-out leaves out every 4th marker observation from the filter and scores the filter's pose at those frames.
- "IMU only" is the same EKF with marker updates switched off.
- Both OnePlus recordings have a ~30 s stretch with no marker in view. There the trajectory relies on the IMU alone and drifts by metres. Positions of markers seen only on either side of that stretch (4, 5, 7 vs 0, 2 in `..._062909`; marker 3 in `..._063154`) are therefore unreliable. Reusing the `..._062909` map for `..._063154` gives 5.2 m hold-out error for this reason. Keep at least one marker in view for better results.

---

## 2. System overview

```
OpenCamera (MP4 + IMU CSVs)        Android app (Live tab)
  | scripts/import_opencamera.py     | TCP :8765 (JPEG frames + IMU)
  v                                  v
FastAPI backend (Python) -----------------------------------------------
  datasets -> calibration profiles -> ArUco detection -> VI-SLAM (ES-EKF) -> evaluation
  live ingest server: online VI-SLAM, each session saved as a dataset
  serves the built dashboard
  | REST API /api/v1
  v
React dashboard (Vite, TypeScript, Tailwind) in an Edge app window (VISlam.pyw)
```

### VI-SLAM (`backend/app/services/vi_slam_service.py`)
- **State**: position, velocity and orientation, plus accelerometer and gyroscope biases. The 15-dimensional error state uses a right-multiplicative rotation error.
- **Propagation**: midpoint integration of every accelerometer and gyroscope sample.
- **Markers**: detected with ArUco DICT_4X4_50 (10 cm), with per-marker pose from `solvePnPGeneric` / IPPE_SQUARE.
  - A new marker is initialised after 5 observations: `W_T_M = W_T_C * C_T_M`.
  - Each later sighting is a pose measurement, `W_T_C = W_T_M * (C_T_M)^-1`, then `W_T_B = W_T_C * C_T_B`.
  - Outliers are rejected with a Mahalanobis gate.
- **Walking constraint**: a soft zero-vertical-velocity pseudo-measurement (σ = 0.15 m/s).
- **Camera-IMU rotation**: the nominal landscape-phone rotation `R_cb = [[0,-1,0],[-1,0,0],[0,0,-1]]`. The `T_b_c1` in the Kalibr file is an identity, so it is not used. The lever arm is zero.
- **Output frame**: marker 0, gravity-aligned, with z up.
- **Map reuse**: a saved landmark map from another dataset can be loaded. The filter relocalises on the first marker it recognises, and new markers are added to the map.
- **Re-anchoring**: after more than 2 s without any marker update, a sighting that fails the outlier gate resets the position (and velocity) to the marker measurement instead of being rejected. These events are listed as `reanchors` in `metrics.json`.
- **Outputs**:
  - in the dataset folder: `vi_slam/`, `room_map.json` and `es_ekf_result.json` (the 3D viewer and evaluation read these);
  - in `results/<dataset>/` when run from the command line.

### Live mode (`backend/app/services/live_service.py`)
A TCP server on port 8765 receives the phone's stream and runs the same filter online, frame by frame. It exposes the current state to the dashboard and saves the session as a dataset named `live_<timestamp>`.

### Calibration profiles (`backend/app/services/calibration_profile_service.py`)
- Import ORB-SLAM3 (`Camera1.*`), Kalibr or OpenCV YAML, or run a checkerboard calibration.
- Edit intrinsics and distortion in the dashboard.
- Every change is saved as a new profile, and older profiles can be re-activated or exported as YAML.
- ArUco detection caches are kept per calibration, so VI-SLAM always uses the active profile.

---

## 3. Repository layout

```
.
|-- VISlam.pyw                  desktop app launcher (no console window)
|-- S21FE_Kalibr_IMU_SAVE.yaml  S21 FE camera calibration (Kalibr / ORB-SLAM3 format)
|-- samples/                    OpenCamera recordings (MP4 + IMU CSV folders), checkerboard photos, OnePlus calibration YAML
|-- Checkerboard/               checkerboard images for intrinsic calibration
|-- android/                    Android app (Kotlin, Jetpack Compose, CameraX) with Live streaming tab
|-- backend/
|   |-- app/
|   |   |-- api/v1/endpoints/   datasets, calibration, vision, imu, mapping, fusion,
|   |   |                       slam, live, evaluation
|   |   |-- core/config.py      storage paths
|   |   |-- models/             pydantic schemas
|   |   |-- services/           vi_slam, live, calibration_profile, calibration, dataset,
|   |   |                       vision, imu, mapping, es_ekf, evaluation, ...
|   |   `-- main.py             FastAPI app (also serves frontend/dist)
|   |-- tests/                  pytest suite
|   `-- requirements.txt
|-- frontend/                   React dashboard (production build in frontend/dist)
|-- scripts/
|   |-- build_app.ps1           builds the dashboard, icon and shortcuts
|   |-- import_opencamera.py    OpenCamera recording -> dataset (+ calibration profile)
|   |-- calibrate_from_photos.py checkerboard photos -> calibration YAML for the video size
|   |-- run_vi_slam.py          VI-SLAM from the command line
|   |-- replay_live_stream.py   replays a dataset over the live protocol
|   `-- evaluate_dataset_benchmark.py
|-- results/<dataset>/          VI-SLAM outputs (3D map HTML/PNG, trajectory CSV, metrics)
|-- benchmark_results/          evaluation outputs (metrics CSV/JSON, comparison plots)
|-- docs/dataset_specification.md
`-- logs/backend.log            desktop app backend log
```

### Data storage
Datasets, uploads and calibration profiles are stored **outside the repository**. The location is set in `backend/app/core/config.py`:

| Setting | Default | Environment variable |
|---------|---------|----------------------|
| Data root | `F:\IE415_DATA` | `IE415_DATA_DIR` |
| Uploaded ZIPs | `<root>\uploads` | `IE415_UPLOAD_DIR` |
| Datasets | `<root>\extracted\<dataset_id>` | `IE415_EXTRACTED_DIR` |
| Temporary files | `<root>\temp` | `IE415_TEMP_DIR` |
| Calibration profiles | `<root>\calibration` | `IE415_CALIB_DIR` |

If the data root is missing or not writable, the backend reports the storage as unavailable. To fall back to `<project>\datasets`, set `IE415_ALLOW_FALLBACK=true`.

---

## 4. Prerequisites

| Tool | Version | Needed for |
|------|---------|-----------|
| Python | 3.11+ (tested with 3.14) | backend, scripts, desktop app |
| Node.js | 18+ | building the dashboard |
| Microsoft Edge | ships with Windows 11 | desktop app window |
| JDK 17+ and Android SDK (API 35) | — | building the Android app |

---

## 5. Run it

### 5.1 Desktop app

Build it once, and again after any frontend change:

```powershell
powershell -ExecutionPolicy Bypass -File scripts\build_app.ps1
```

This builds `frontend/dist` and adds a **VI-SLAM Dashboard** shortcut to the Desktop and Start Menu. The shortcut runs `VISlam.pyw`, which:
- starts the backend on `127.0.0.1:8010` with no console window;
- opens the dashboard in its own Edge app window;
- stops the backend when the window closes.

If the backend fails to start, a message box points to `logs\backend.log`.

### 5.2 Development mode

```powershell
python -m uvicorn backend.app.main:app --host 127.0.0.1 --port 8001
```

```powershell
$env:VITE_API_BASE_URL = "http://127.0.0.1:8001"; npm --prefix frontend run dev
```

Open http://127.0.0.1:5173. The API docs are at http://127.0.0.1:8001/docs. Run both commands from the project root.

> Don't run development mode and the desktop app at the same time: only the first backend started gets the live port 8765.

### 5.3 Tests

```powershell
python -m pytest backend/tests -o addopts="" -q
```

---

## 6. Workflow

### 6.1 Room
Print DICT_4X4_50 markers with IDs 0–9 at **exactly 10 cm** side length, and stick them on the wall. Marker 0 defines the world origin.

### 6.2 Calibration (Camera Calibration tab)
- **Import**: paste or upload a YAML, for example `S21FE_Kalibr_IMU_SAVE.yaml`. It becomes the active profile.
- **Edit**: change fx, fy, cx, cy, k1–k3, p1 and p2, then save. This creates a new profile.
- **Profiles**: re-activate an earlier profile, or export the active one as YAML.
- **Checkerboard photos**: calibrate from still photos of the 9×6 inner-corner, 20 mm board. The script converts the result to the 1920×1080 video, assuming the video uses the full sensor width centre-cropped to 16:9. Then import the YAML:
  ```powershell
  python scripts/calibrate_from_photos.py "samples/IMG_20261208_06*.jpg" --out samples/calib_photos_20261208.yaml
  ```

### 6.3 Record and import
- **OpenCamera**: record with IMU logging on, copy the recording into `samples/`, then import it:
  ```powershell
  python scripts/import_opencamera.py 20261208_035232 20261208_035618
  ```
  This creates the datasets `opencamera_<id>`, validates them, and registers the calibration as the active profile. The default is the S21 FE Kalibr YAML. For another phone, pass its YAML and name:
  ```powershell
  python scripts/import_opencamera.py 20261208_062909 20261208_063154 --calib samples/calib_photos_20261208.yaml --device "OnePlus CPH2805"
  ```
  VI-SLAM uses the **active** profile, so activate the matching profile (Camera Calibration tab) before running a recording from the other phone.
- **Live**: stream from the phone (section 7). The session is saved as a dataset automatically.

### 6.4 Dashboard
| Tab | What it does |
|-----|--------------|
| Overview | First-frame preview, camera stream, hardware diagnostics, 6-axis IMU stream, validation status |
| Dataset Manager | Upload, list, validate and delete datasets |
| Camera Calibration | Profile editor (import / edit / activate / export), checkerboard calibration, camera-IMU sync |
| 2D Vision | ArUco detection and tracking per frame |
| IMU Analytics | Gravity, bias and dead-reckoning analysis |
| 3D SLAM Viewer | **Run VI-SLAM**, optionally reusing the map of another dataset; metrics; interactive 3D map |
| Live Stream | Live top-down map, camera frame and rates from the phone |
| Evaluation | Benchmark of IMU dead-reckoning vs EKF without markers vs EKF with markers |

### 6.5 VI-SLAM from the command line

```powershell
python scripts/run_vi_slam.py opencamera_20261208_035232
```

```powershell
python scripts/run_vi_slam.py opencamera_20261208_035618 --map-from opencamera_20261208_035232
```

Each run writes these files to `results/<dataset>/`:
- `map_trajectory_3d.html` (interactive) and `map_trajectory_3d.png`;
- `trajectory_vi_slam.csv`, `slam_map.json` and `metrics.json`.

Use `--no-vertical` to switch off the walking constraint.

### 6.6 Main API endpoints (`/api/v1`)
| Endpoint | Purpose |
|----------|---------|
| `GET /datasets`, `GET /datasets/{id}` | list datasets / validation details |
| `POST /slam/{id}/run` with body `{"map_from": null, "vertical_constraint": true}` | run VI-SLAM |
| `GET /slam/{id}/metrics`, `GET /slam/{id}/view` | metrics / interactive 3D view |
| `GET /mapping/{id}/room-map`, `GET /fusion/{id}/es-ekf-result` | map and trajectory for the dashboard |
| `GET/PUT /calibration/current`, `POST /calibration/import-yaml` | active calibration profile |
| `GET /calibration/profiles`, `POST /calibration/profiles/{cid}/activate`, `GET /calibration/current/yaml` | profile history, activate, export |
| `POST /evaluation/{id}/benchmark` | evaluation benchmark |
| `GET /live/status`, `GET /live/state`, `GET /live/frame.jpg` | live ingest status, filter state, latest annotated frame |

---

## 7. Real-time streaming (phone → laptop)

1. Start the desktop app. Its backend opens the live ingest server on **TCP 8765**.
2. Allow the port once in Windows Firewall, from an admin PowerShell:
   ```powershell
   New-NetFirewallRule -DisplayName "IE415 live" -Direction Inbound -Protocol TCP -LocalPort 8765 -Action Allow
   ```
3. On the phone, open the **Live** tab of the Android app and enter the laptop IP shown in the dashboard's **Live Stream** tab. The phone and laptop must be on the same Wi-Fi.
4. Press *Start streaming* and point the camera at a marker. The Live Stream tab shows the trajectory, mapped markers, camera frame and rates.

What the phone sends:
- 1280×720 JPEG frames, 10 fps by default;
- every accelerometer and gyroscope sample, with its SensorEvent timestamp.

Wire format: a 1-byte type, a 4-byte big-endian length, then the payload.

| Type | Payload |
|------|---------|
| `H` | hello (JSON) |
| `I` | IMU records `>Bqfff`; kind 0 = accelerometer, 1 = gyroscope |
| `F` | frame header `>qii`, then the JPEG |
| `B` | bye |

To test without a phone, replay a recording:

```powershell
python scripts/replay_live_stream.py opencamera_20261208_035232 --speed 2
```

---

## 8. Dataset format

```
<dataset_id>/
|-- manifest.json            device and session metadata
|-- frames/frame_XXXXXX.jpg  camera frames
|-- images.csv               frame index, timestamp_ns, filename
|-- imu_accel.csv            timestamp_ns, ax, ay, az  (m/s^2)
|-- imu_gyro.csv             timestamp_ns, gx, gy, gz  (rad/s)
`-- validation_summary.json  written by the validator
```

See [`docs/dataset_specification.md`](docs/dataset_specification.md).
