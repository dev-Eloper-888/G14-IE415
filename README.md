
# Visual-Inertial SLAM with ArUco Landmark Anchors

A phone (Samsung Galaxy S21 FE or OnePlus CPH2805) records camera frames and IMU data while walking through a room with ArUco markers on the wall. A Python backend runs **VI-SLAM**: a 15-state error-state EKF (ES-EKF) driven by the IMU, with the markers mapped online as landmarks. Each marker sighting corrects the pose, which keeps inertial drift bounded. A React dashboard shows the 3D map, trajectory, calibration, live stream and evaluation, and it runs as a desktop app on the laptop.

**Repository:** https://github.com/dev-Eloper-888/G14-IE415

---

## Quick start

Clone the repository:

```powershell
git clone https://github.com/dev-Eloper-888/G14-IE415.git
cd G14-IE415
```

Install dependencies and build the desktop application:

```powershell
python -m pip install -r backend/requirements.txt
npm --prefix frontend install
powershell -ExecutionPolicy Bypass -File scripts\build_app.ps1
```

Then open **VI-SLAM Dashboard** from the Desktop or Start Menu.

> **Repository scope:** This repository contains the application source code, documentation, calibration resources and supporting scripts. Raw recordings, generated logs, experimental results and benchmark outputs are excluded from Git and maintained locally. They may be published separately later.

---

## 1. Results

All recordings were made with OpenCamera at 1920×1080 and 30 fps, with the IMU at approximately 400 Hz. The room contains DICT_4X4_50 markers with IDs 0–9 and 10 cm side length.

| Phone / calibration | Recording | Markers mapped | Hold-out error vs marker poses | Path length VI-SLAM / IMU only |
|---|---|---|---|---|
| S21 FE / Kalibr `S21FE_Kalibr_IMU_SAVE.yaml` | `opencamera_20261208_035232` (builds the map) | 0, 2, 4, 5, 7 | 0.152 m | 6.9 m / 55.9 m |
| | `opencamera_20261208_035618` (reuses the run-1 map) | Same map | 0.105 m | Relocalised at 57.9 s on marker 0 |
| | Live replay of `..._035232` over TCP | 0, 2, 4, 5, 7 | — | Approximately 16–18 ms processing per frame |
| OnePlus CPH2805 / checkerboard `calib_photos_20261208.yaml` | `opencamera_20261208_062909` | 0, 2, 4, 5, 7 | 0.131 m | 36.4 m / 253.0 m |
| | `opencamera_20261208_063154` | 0, 2, 3 | 0.902 m | 41.1 m / 657.0 m |

### Interpretation

- Errors are measured against marker-based camera poses using `solvePnP`; no external ground truth was available.
- Hold-out evaluation excludes every fourth marker observation from the filter and scores the filter's pose at those frames.
- **IMU only** is the same EKF with marker updates switched off.
- Both OnePlus recordings have an approximately 30-second stretch with no marker in view. During this period, the trajectory relies on the IMU alone and drifts by metres.
- Positions of markers seen only on either side of that stretch are unreliable. Reusing the `..._062909` map for `..._063154` gives 5.2 m hold-out error.
- Keeping at least one marker visible improves drift control.

The table records previously obtained experimental results. The raw datasets, generated maps and benchmark files are not included in the initial repository release.

---

## 2. System overview

```text
OpenCamera (MP4 + IMU CSVs)       Android app (Live tab)
            |                               |
 scripts/import_opencamera.py       TCP :8765 (JPEG + IMU)
            |                               |
            +---------------+---------------+
                            |
                     FastAPI backend
                            |
       datasets -> calibration -> ArUco detection
                            |
                      VI-SLAM (ES-EKF)
                            |
                    mapping and evaluation
                            |
                       REST API /api/v1
                            |
       React dashboard (Vite, TypeScript, Tailwind)
                            |
                    VISlam.pyw launcher
                            |
                     Edge app window
```

### VI-SLAM

Implementation: `backend/app/services/vi_slam_service.py`

- **State:** position, velocity and orientation, plus accelerometer and gyroscope biases.
- **Error state:** 15-dimensional error state using a right-multiplicative rotation error.
- **Propagation:** midpoint integration of accelerometer and gyroscope samples.
- **Marker detection:** ArUco DICT_4X4_50 with 10 cm markers.
- **Pose estimation:** `solvePnPGeneric` with IPPE_SQUARE.
- **Marker initialization:** a new marker is initialized after five observations.

```text
W_T_M = W_T_C × C_T_M
```

- **Pose correction:** subsequent observations produce a camera pose measurement.

```text
W_T_C = W_T_M × inverse(C_T_M)
W_T_B = W_T_C × C_T_B
```

- **Outlier rejection:** Mahalanobis gating.
- **Walking constraint:** soft zero-vertical-velocity pseudo-measurement with σ = 0.15 m/s.
- **Camera–IMU rotation:** nominal landscape-phone rotation:

```text
R_cb = [[ 0, -1,  0],
        [-1,  0,  0],
        [ 0,  0, -1]]
```

The `T_b_c1` in the Kalibr file is identity and is not used. The lever arm is assumed to be zero.

- **Output frame:** marker 0, gravity-aligned, with z up.
- **Map reuse:** a previously saved landmark map can be loaded for another recording.
- **Relocalization:** the filter relocalizes on the first recognized marker.
- **Re-anchoring:** after more than two seconds without a marker update, a sighting that fails the outlier gate resets position and velocity to the marker measurement. These events are recorded as `reanchors` in `metrics.json`.

### Generated outputs

Depending on the execution mode, the system writes:

- `vi_slam/`
- `room_map.json`
- `es_ekf_result.json`
- `trajectory_vi_slam.csv`
- `slam_map.json`
- `metrics.json`
- Interactive 3D HTML map
- 3D trajectory PNG

These outputs are generated locally and are excluded from the initial GitHub release.

### Live mode

Implementation: `backend/app/services/live_service.py`

A TCP server on port `8765` receives the phone's stream and runs the same filter online, frame by frame. It exposes the current state to the dashboard and saves the session as a dataset named `live_<timestamp>`.

### Calibration profiles

Implementation: `backend/app/services/calibration_profile_service.py`

- Import ORB-SLAM3 (`Camera1.*`), Kalibr or OpenCV YAML.
- Run checkerboard calibration.
- Edit intrinsics and distortion through the dashboard.
- Save every change as a new profile.
- Reactivate older profiles or export them as YAML.
- Maintain ArUco detection caches per calibration profile.

---

## 3. Repository layout

```text
G14-IE415/
|-- .gitignore                  Git exclusions
|-- README.md                   Project documentation
|-- VISlam.pyw                  Desktop application launcher
|-- S21FE_Kalibr_IMU_SAVE.yaml  S21 FE camera calibration
|
|-- Checkerboard/               Calibration images/resources
|
|-- android/                    Android application
|   |-- app/                    Kotlin, Jetpack Compose, CameraX
|   |-- gradle/                 Gradle wrapper configuration
|   |-- build.gradle.kts
|   |-- settings.gradle.kts
|   `-- gradlew
|
|-- backend/
|   |-- app/
|   |   |-- api/v1/endpoints/  API endpoints
|   |   |-- core/config.py     Storage configuration
|   |   |-- models/            Pydantic schemas
|   |   |-- services/          SLAM, IMU, vision, calibration,
|   |   |                     mapping, live and evaluation services
|   |   `-- main.py            FastAPI application
|   |-- tests/                 Pytest suite
|   `-- requirements.txt
|
|-- frontend/                   React, Vite and TypeScript dashboard
|
|-- scripts/
|   |-- build_app.ps1
|   |-- import_opencamera.py
|   |-- calibrate_from_photos.py
|   |-- run_vi_slam.py
|   |-- replay_live_stream.py
|   `-- evaluate_dataset_benchmark.py
|
`-- docs/
    `-- dataset_specification.md
```

### Local directories excluded from Git

The following directories may exist in a working copy but are not included in the initial repository push:

```text
samples/              Raw recordings and calibration inputs
logs/                 Application and backend logs
results/              SLAM maps, trajectories and metrics
benchmark_results/    Benchmark outputs and comparison plots
android/.gradle/      Generated Gradle state
android/.gradle_home/ Downloaded Gradle dependencies and caches
```

The Gradle caches are regenerated when building the Android application and should not be committed.

### Data storage

Datasets, uploads and calibration profiles are stored outside the repository. The location is configured in `backend/app/core/config.py`.

| Setting | Default | Environment variable |
|---|---|---|
| Data root | `F:\IE415_DATA` | `IE415_DATA_DIR` |
| Uploaded ZIPs | `<root>\uploads` | `IE415_UPLOAD_DIR` |
| Datasets | `<root>\extracted\<dataset_id>` | `IE415_EXTRACTED_DIR` |
| Temporary files | `<root>\temp` | `IE415_TEMP_DIR` |
| Calibration profiles | `<root>\calibration` | `IE415_CALIB_DIR` |

The default data root reflects the original development environment. Contributors should configure a writable location available on their own machine.

For example:

```powershell
$env:IE415_DATA_DIR = "C:\IE415_DATA"
```

If the configured root is missing or not writable, the backend reports storage as unavailable. To allow fallback to `<project>\datasets`:

```powershell
$env:IE415_ALLOW_FALLBACK = "true"
```

Environment variables set this way apply to the current PowerShell session. Configure them persistently if required by the desktop launcher.

---

## 4. Prerequisites

| Tool | Version | Needed for |
|---|---|---|
| Python | 3.11+ (tested with 3.14) | Backend, scripts and desktop app |
| Node.js | 18+ | Building the dashboard |
| Microsoft Edge | Windows 11 installation | Desktop app window |
| JDK | 17+ | Building the Android app |
| Android SDK | API 35 | Android application |

Android Studio is recommended for configuring the Android SDK and building the mobile application.

---

## 5. Run the application

### 5.1 Desktop app

Build the application once, and rebuild after frontend changes:

```powershell
powershell -ExecutionPolicy Bypass -File scripts\build_app.ps1
```

This builds `frontend/dist` and adds a **VI-SLAM Dashboard** shortcut to the Desktop and Start Menu.

The shortcut launches `VISlam.pyw`, which:

- Starts the backend on `127.0.0.1:8010`.
- Opens the dashboard in its own Edge app window.
- Stops the backend when the window closes.

If the backend fails to start, a message box points to the local `logs\backend.log` file.

### 5.2 Development mode

Run the backend from the repository root:

```powershell
python -m uvicorn backend.app.main:app --host 127.0.0.1 --port 8001
```

In a second PowerShell window, run the frontend:

```powershell
$env:VITE_API_BASE_URL = "http://127.0.0.1:8001"
npm --prefix frontend run dev
```

- Dashboard: http://127.0.0.1:5173
- API documentation: http://127.0.0.1:8001/docs

Do not run development mode and the desktop application simultaneously. Only the first backend started obtains the live streaming port `8765`.

### 5.3 Tests

```powershell
python -m pytest backend/tests -o addopts="" -q
```

### 5.4 Android application

Open the `android/` directory in Android Studio, configure the Android SDK and allow Gradle to synchronize dependencies.

Alternatively, from PowerShell:

```powershell
cd android
.\gradlew.bat assembleDebug
```

The generated APK is stored under:

```text
android/app/build/outputs/apk/debug/
```

The APK and Gradle caches are local build outputs and are not committed.

---

## 6. Workflow

### 6.1 Room setup

Print DICT_4X4_50 markers with IDs 0–9 at **exactly 10 cm** side length and attach them to the wall.

Marker 0 defines the world origin.

### 6.2 Calibration

Use the **Camera Calibration** tab to:

- Import a YAML file, such as `S21FE_Kalibr_IMU_SAVE.yaml`.
- Edit `fx`, `fy`, `cx`, `cy`, `k1`–`k3`, `p1` and `p2`.
- Save and reactivate calibration profiles.
- Export the active calibration as YAML.

For checkerboard calibration, place your photos in a local, Git-ignored `samples/` directory:

```powershell
python scripts/calibrate_from_photos.py "samples/IMG_20261208_06*.jpg" --out samples/calib_photos_20261208.yaml
```

The board uses 9×6 inner corners with 20 mm squares. The script converts the calibration to 1920×1080 video resolution, assuming full sensor width centre-cropped to 16:9.

The sample photos and generated OnePlus calibration YAML must be supplied locally. They are not part of the initial repository release.

### 6.3 Record and import

**OpenCamera:** Record with IMU logging enabled, copy the recording into the local `samples/` directory, and import it:

```powershell
python scripts/import_opencamera.py 20261208_035232 20261208_035618
```

This creates datasets named `opencamera_<id>`, validates them and registers the calibration as the active profile.

The default is the S21 FE Kalibr YAML.

For another phone:

```powershell
python scripts/import_opencamera.py 20261208_062909 20261208_063154 --calib samples/calib_photos_20261208.yaml --device "OnePlus CPH2805"
```

VI-SLAM uses the **active calibration profile**. Activate the matching profile before processing a recording from another device.

**Live mode:** Stream from the phone using the Android application. The session is automatically saved as a dataset.

### 6.4 Dashboard

| Tab | Purpose |
|---|---|
| Overview | First-frame preview, camera stream, hardware diagnostics, 6-axis IMU and validation status |
| Dataset Manager | Upload, list, validate and delete datasets |
| Camera Calibration | Profile editor, import, edit, activate, export and camera–IMU synchronization |
| 2D Vision | ArUco detection and tracking per frame |
| IMU Analytics | Gravity, bias and dead-reckoning analysis |
| 3D SLAM Viewer | Run VI-SLAM, reuse maps, inspect metrics and view the interactive 3D map |
| Live Stream | Live top-down map, camera frame and processing rates |
| Evaluation | Compare IMU dead reckoning, EKF without markers and EKF with markers |

### 6.5 Run VI-SLAM from the command line

Build a new map:

```powershell
python scripts/run_vi_slam.py opencamera_20261208_035232
```

Reuse the first recording's map:

```powershell
python scripts/run_vi_slam.py opencamera_20261208_035618 --map-from opencamera_20261208_035232
```

Each run writes to `results/<dataset>/`:

- `map_trajectory_3d.html`
- `map_trajectory_3d.png`
- `trajectory_vi_slam.csv`
- `slam_map.json`
- `metrics.json`

Disable the walking constraint with `--no-vertical`.

The `results/` directory is generated locally and ignored by Git.

### 6.6 Main API endpoints

All endpoints use the `/api/v1` prefix.

| Endpoint | Purpose |
|---|---|
| `GET /datasets` | List datasets |
| `GET /datasets/{id}` | Dataset and validation details |
| `POST /slam/{id}/run` | Run VI-SLAM |
| `GET /slam/{id}/metrics` | SLAM metrics |
| `GET /slam/{id}/view` | Interactive 3D view |
| `GET /mapping/{id}/room-map` | Room map |
| `GET /fusion/{id}/es-ekf-result` | Filter trajectory |
| `GET/PUT /calibration/current` | Active calibration |
| `POST /calibration/import-yaml` | Import calibration YAML |
| `GET /calibration/profiles` | Calibration history |
| `POST /calibration/profiles/{cid}/activate` | Activate profile |
| `GET /calibration/current/yaml` | Export active profile |
| `POST /evaluation/{id}/benchmark` | Run evaluation benchmark |
| `GET /live/status` | Live ingest status |
| `GET /live/state` | Current filter state |
| `GET /live/frame.jpg` | Latest annotated frame |

Example SLAM request body:

```json
{
  "map_from": null,
  "vertical_constraint": true
}
```

---

## 7. Real-time streaming

Phone → Laptop

1. Start the desktop application. The backend opens the live ingest server on **TCP 8765**.
2. Allow the port through Windows Firewall using an administrator PowerShell:

```powershell
New-NetFirewallRule -DisplayName "IE415 live" -Direction Inbound -Protocol TCP -LocalPort 8765 -Action Allow
```

3. Open the **Live** tab of the Android application.
4. Enter the laptop IP displayed in the dashboard's **Live Stream** tab.
5. Ensure the phone and laptop are connected to the same Wi-Fi network.
6. Press **Start streaming** and point the camera at a marker.

The Live Stream tab displays the trajectory, mapped markers, camera frame and processing rates.

### Streaming configuration

- JPEG frames: 1280×720.
- Frame rate: 10 fps by default.
- IMU: every accelerometer and gyroscope sample.
- Timestamps: Android SensorEvent timestamps.

### Wire format

Each message contains:

```text
1-byte message type
4-byte big-endian payload length
Message payload
```

| Type | Payload |
|---|---|
| `H` | Hello message (JSON) |
| `I` | IMU records `>Bqfff`; kind 0 = accelerometer, 1 = gyroscope |
| `F` | Frame header `>qii`, followed by JPEG data |
| `B` | Bye message |

To test without a phone, replay an available local dataset:

```powershell
python scripts/replay_live_stream.py opencamera_20261208_035232 --speed 2
```

---

## 8. Dataset format

```text
<dataset_id>/
|-- manifest.json             Device and session metadata
|-- frames/
|   `-- frame_XXXXXX.jpg      Camera frames
|-- images.csv                Frame index, timestamp_ns, filename
|-- imu_accel.csv             timestamp_ns, ax, ay, az (m/s²)
|-- imu_gyro.csv              timestamp_ns, gx, gy, gz (rad/s)
`-- validation_summary.json   Generated validation summary
```

See [`docs/dataset_specification.md`](docs/dataset_specification.md) for the detailed dataset specification.

---

## 9. Version control and repository policy

### Included in the repository

- Python backend and state-estimation implementation.
- React dashboard source code.
- Android application source code.
- Gradle wrapper and build configuration.
- Calibration YAML and supporting calibration resources.
- Processing, replay and evaluation scripts.
- Documentation and tests.

### Excluded from the initial release

- Raw phone recordings.
- IMU recording collections.
- Extracted datasets.
- Generated SLAM trajectories and maps.
- Experimental result files.
- Benchmark outputs.
- Runtime logs.
- Python virtual environments.
- Gradle dependency caches.
- Android build outputs and generated APKs.
- Local environment and credential files.

These exclusions are defined in [`.gitignore`](.gitignore).

### Updating the repository

After making source-code changes:

```powershell
git add .
git commit -m "Describe the changes"
git push origin main
```

### Publishing results later

When experimental results are ready for publication, update `.gitignore` to allow the required output directories.

For example, to include `results/` and `benchmark_results/`, remove their corresponding ignore rules and run:

```powershell
git add .gitignore results/ benchmark_results/
git commit -m "Add experimental results and benchmarks"
git push origin main
```

Check the file sizes before committing. GitHub rejects individual files larger than 100 MB. Large recordings and datasets should be distributed separately or managed using Git LFS where appropriate.

---

## 10. Known limitations

- Inertial drift increases during extended periods without visible markers.
- Marker-based evaluation is not equivalent to external ground-truth trajectory measurement.
- Camera–IMU rotation currently uses a nominal mounting assumption rather than a verified device-specific extrinsic calibration.
- The camera–IMU lever arm is assumed to be zero.
- The walking constraint assumes approximately planar pedestrian motion.
- Re-anchoring can introduce discontinuities in the estimated trajectory.
- The supplied experimental results depend on locally available datasets that are not included in the initial repository release.
