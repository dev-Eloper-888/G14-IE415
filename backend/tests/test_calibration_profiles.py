"""Calibration profile import / edit / history / export (isolated calibration directory)."""
import pytest
from fastapi.testclient import TestClient

from backend.app.main import app
from backend.app.services import calibration_profile_service as profiles
from backend.app.services.calibration_service import calibration_service

ORB_SLAM3_YAML = """%YAML:1.0
Camera1.fx: 1498.508707
Camera1.fy: 1497.310154
Camera1.cx: 957.001811
Camera1.cy: 531.789902
Camera1.k1: -0.006630510
Camera1.k2: 0.195652676
Camera1.p1: -0.002069594
Camera1.p2: -0.003490024
Camera1.k3: 0.0
Camera.width: 1920
Camera.height: 1080
"""

KALIBR_CAMCHAIN = """cam0:
  camera_model: pinhole
  intrinsics: [1500.1, 1499.2, 960.5, 540.2]
  distortion_model: radtan
  distortion_coeffs: [0.01, -0.02, 0.001, 0.0005]
  resolution: [1920, 1080]
"""

OPENCV_FS = """%YAML:1.0
image_width: 1280
image_height: 720
camera_matrix: !!opencv-matrix
   rows: 3
   cols: 3
   dt: d
   data: [ 1000.0, 0., 640.0, 0., 1001.0, 360.0, 0., 0., 1. ]
distortion_coefficients: !!opencv-matrix
   rows: 1
   cols: 5
   dt: d
   data: [ 0.1, -0.2, 0.001, 0.002, 0.05 ]
"""


@pytest.fixture
def isolated_calib(tmp_path, monkeypatch):
    """Point the global calibration service at a temp dir so the real active profile is untouched."""
    monkeypatch.setattr(calibration_service, "_custom_calib_dir", tmp_path / "calib")
    yield tmp_path / "calib"


def test_parse_orbslam3_yaml():
    v = profiles.parse_calibration_yaml(ORB_SLAM3_YAML)
    assert v["fx"] == pytest.approx(1498.508707)
    assert v["cy"] == pytest.approx(531.789902)
    assert v["k2"] == pytest.approx(0.195652676)
    assert (v["width"], v["height"]) == (1920, 1080)


def test_parse_kalibr_camchain():
    v = profiles.parse_calibration_yaml(KALIBR_CAMCHAIN)
    assert (v["fx"], v["fy"], v["cx"], v["cy"]) == (1500.1, 1499.2, 960.5, 540.2)
    assert (v["k1"], v["k2"], v["p1"], v["p2"], v["k3"]) == (0.01, -0.02, 0.001, 0.0005, 0.0)
    assert (v["width"], v["height"]) == (1920, 1080)


def test_parse_opencv_filestorage():
    v = profiles.parse_calibration_yaml(OPENCV_FS)
    assert (v["fx"], v["fy"], v["cx"], v["cy"]) == (1000.0, 1001.0, 640.0, 360.0)
    assert v["k3"] == pytest.approx(0.05)
    assert (v["width"], v["height"]) == (1280, 720)


def test_parse_rejects_incomplete_yaml():
    with pytest.raises(ValueError, match="missing"):
        profiles.parse_calibration_yaml("Camera1.fx: 100\n")


def test_import_edit_history_activate_export(isolated_calib):
    c = TestClient(app)
    base = "/api/v1/calibration"

    r = c.post(f"{base}/import-yaml", json={"yaml_text": ORB_SLAM3_YAML})
    assert r.status_code == 200
    imported = r.json()
    assert imported["camera_matrix"]["fx"] == pytest.approx(1498.508707)
    assert (isolated_calib / "active_calibration.json").is_file()

    edit = {"image_width": 1920, "image_height": 1080, "fx": 1500.0, "fy": 1497.3,
            "cx": 957.0, "cy": 531.8, "k1": -0.0066, "k2": 0.1957, "p1": 0.0, "p2": 0.0, "k3": 0.0}
    r = c.put(f"{base}/current", json=edit)
    assert r.status_code == 200
    edited = r.json()
    assert edited["calibration_id"] != imported["calibration_id"]   # new id => caches recompute
    assert c.get(f"{base}/current").json()["camera_matrix"]["fx"] == 1500.0

    listed = c.get(f"{base}/profiles").json()
    ids = [p["calibration_id"] for p in listed]
    assert imported["calibration_id"] in ids and edited["calibration_id"] in ids
    assert [p["calibration_id"] for p in listed if p["is_active"]] == [edited["calibration_id"]]

    r = c.post(f"{base}/profiles/{imported['calibration_id']}/activate")
    assert r.status_code == 200
    assert c.get(f"{base}/current").json()["calibration_id"] == imported["calibration_id"]

    y = c.get(f"{base}/current/yaml").text
    assert "Camera1.fx: 1498.508707" in y and "Camera.width: 1920" in y
    # exported YAML round-trips through the importer
    assert profiles.parse_calibration_yaml(y)["fx"] == pytest.approx(1498.508707)


def test_invalid_inputs(isolated_calib):
    c = TestClient(app)
    base = "/api/v1/calibration"
    assert c.post(f"{base}/import-yaml", json={"yaml_text": "foo: 1"}).status_code == 400
    assert c.put(f"{base}/current", json={"image_width": 1920, "image_height": 1080,
                                         "fx": -1, "fy": 1, "cx": 0, "cy": 0}).status_code == 422
    assert c.post(f"{base}/profiles/does_not_exist/activate").status_code == 404
