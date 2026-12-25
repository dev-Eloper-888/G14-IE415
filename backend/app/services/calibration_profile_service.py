"""
Camera calibration profiles: import (Kalibr / ORB-SLAM3 / OpenCV YAML), manual edit,
history, activation and export back to ORB-SLAM3-style YAML.

Every change creates a NEW calibration_id, so per-calibration caches (ArUco PnP cache
files are keyed by calibration id) are recomputed automatically.
"""
from __future__ import annotations

import json
import re
from datetime import datetime
from pathlib import Path
from typing import Optional

from pydantic import BaseModel, Field

from backend.app.models.schemas import CalibrationResult
from backend.app.services.calibration_service import calibration_service


class CalibrationProfileEdit(BaseModel):
    device_model: str = "Samsung Galaxy S21 FE"
    image_width: int = Field(gt=0)
    image_height: int = Field(gt=0)
    fx: float = Field(gt=0)
    fy: float = Field(gt=0)
    cx: float
    cy: float
    k1: float = 0.0
    k2: float = 0.0
    p1: float = 0.0
    p2: float = 0.0
    k3: float = 0.0
    source: str = "MANUAL_EDIT"
    reprojection_rmse_px: Optional[float] = None


class CalibrationYamlImport(BaseModel):
    yaml_text: str
    device_model: Optional[str] = None


def _num(s: str) -> float:
    return float(s.strip())


def parse_calibration_yaml(text: str) -> dict:
    """Accepts ORB-SLAM3 settings (Camera1.fx / Camera.fx), Kalibr camchain
    (intrinsics/distortion_coeffs/resolution) or OpenCV FileStorage (camera_matrix data)."""
    flat: dict[str, float] = {}
    for line in text.splitlines():
        m = re.match(r"^\s*([A-Za-z0-9_.]+)\s*:\s*([-+0-9.eE]+)\s*(#.*)?$", line)
        if m:
            flat[m.group(1)] = _num(m.group(2))

    def pick(*keys):
        for k in keys:
            if k in flat:
                return flat[k]
        return None

    out = {
        "fx": pick("Camera1.fx", "Camera.fx", "fx"),
        "fy": pick("Camera1.fy", "Camera.fy", "fy"),
        "cx": pick("Camera1.cx", "Camera.cx", "cx"),
        "cy": pick("Camera1.cy", "Camera.cy", "cy"),
        "k1": pick("Camera1.k1", "Camera.k1", "k1") or 0.0,
        "k2": pick("Camera1.k2", "Camera.k2", "k2") or 0.0,
        "p1": pick("Camera1.p1", "Camera.p1", "p1") or 0.0,
        "p2": pick("Camera1.p2", "Camera.p2", "p2") or 0.0,
        "k3": pick("Camera1.k3", "Camera.k3", "k3") or 0.0,
        "width": pick("Camera.width", "Camera1.width", "image_width", "width"),
        "height": pick("Camera.height", "Camera1.height", "image_height", "height"),
    }

    def list_after(key):
        m = re.search(key + r"\s*:\s*\[([^\]]*)\]", text, re.S)
        return [_num(x) for x in m.group(1).split(",") if x.strip()] if m else None

    # Kalibr camchain
    intr = list_after("intrinsics")
    if out["fx"] is None and intr and len(intr) >= 4:
        out.update(fx=intr[0], fy=intr[1], cx=intr[2], cy=intr[3])
    dist = list_after("distortion_coeffs")
    if dist:
        for k, v in zip(["k1", "k2", "p1", "p2", "k3"], dist):
            out[k] = v
    res = list_after("resolution")
    if out["width"] is None and res and len(res) >= 2:
        out["width"], out["height"] = res[0], res[1]

    # OpenCV FileStorage camera_matrix / distortion_coefficients
    if out["fx"] is None:
        cm = re.search(r"camera_matrix\s*:.*?data\s*:\s*\[([^\]]*)\]", text, re.S)
        if cm:
            v = [_num(x) for x in cm.group(1).split(",") if x.strip()]
            out.update(fx=v[0], cx=v[2], fy=v[4], cy=v[5])
        dc = re.search(r"distortion_coefficients\s*:.*?data\s*:\s*\[([^\]]*)\]", text, re.S)
        if dc:
            v = [_num(x) for x in dc.group(1).split(",") if x.strip()]
            for k, val in zip(["k1", "k2", "p1", "p2", "k3"], v):
                out[k] = val

    missing = [k for k in ("fx", "fy", "cx", "cy", "width", "height") if out[k] is None]
    if missing:
        raise ValueError(f"Calibration YAML is missing: {', '.join(missing)}")
    return out


def _history_dir() -> Path:
    d = calibration_service.calib_dir / "profiles"
    d.mkdir(parents=True, exist_ok=True)
    return d


def _invalidate_caches() -> None:
    from backend.app.services import mapping_service
    from backend.app.api.v1.endpoints import mapping, fusion
    mapping_service._room_map_cache.clear()
    mapping._map_cache.clear()
    fusion._fusion_cache.clear()


def save_profile(edit: CalibrationProfileEdit, dataset_id: str = "manual") -> CalibrationResult:
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    slug = re.sub(r"[^a-z0-9]+", "_", edit.source.lower()).strip("_")
    calib = CalibrationResult(
        calibration_id=f"{slug}_{stamp}",
        dataset_id=dataset_id,
        device_model=edit.device_model,
        image_resolution=[edit.image_width, edit.image_height],
        camera_matrix={"fx": edit.fx, "fy": edit.fy, "cx": edit.cx, "cy": edit.cy},
        distortion_coefficients={"k1": edit.k1, "k2": edit.k2, "p1": edit.p1, "p2": edit.p2, "k3": edit.k3},
        mean_reprojection_error_rmse=edit.reprojection_rmse_px or 0.0,
        per_view_errors=[],
        valid_views_count=0,
        total_views_analyzed=0,
        grid_coverage_ratio=1.0,
        quality_assessment="ACCEPTABLE_PROVISIONAL",
        distortion_model="FULL_5PARAM",
        created_at=datetime.now().isoformat(),
        diagnostics=None,
    )
    activate_profile(calib)
    return calib


def activate_profile(calib: CalibrationResult) -> None:
    calibration_service.save_calibration(calib)          # writes active_calibration.json
    (_history_dir() / f"{calib.calibration_id}.json").write_text(calib.model_dump_json(indent=2), encoding="utf-8")
    _invalidate_caches()


def import_yaml(req: CalibrationYamlImport) -> CalibrationResult:
    v = parse_calibration_yaml(req.yaml_text)
    edit = CalibrationProfileEdit(
        device_model=req.device_model or "Samsung Galaxy S21 FE",
        image_width=int(v["width"]), image_height=int(v["height"]),
        fx=v["fx"], fy=v["fy"], cx=v["cx"], cy=v["cy"],
        k1=v["k1"], k2=v["k2"], p1=v["p1"], p2=v["p2"], k3=v["k3"],
        source="YAML_IMPORT",
    )
    return save_profile(edit, dataset_id="yaml_import")


def list_profiles() -> list[dict]:
    active = calibration_service.get_active_calibration()
    active_id = active.calibration_id if active else None
    items = []
    seen = set()
    for p in sorted(_history_dir().glob("*.json"), reverse=True):
        try:
            d = json.loads(p.read_text(encoding="utf-8"))
        except Exception:
            continue
        seen.add(d["calibration_id"])
        items.append({k: d[k] for k in ("calibration_id", "device_model", "image_resolution", "camera_matrix",
                                        "mean_reprojection_error_rmse", "created_at")}
                     | {"is_active": d["calibration_id"] == active_id})
    if active and active_id not in seen:   # active profile created before history existed
        (_history_dir() / f"{active_id}.json").write_text(active.model_dump_json(indent=2), encoding="utf-8")
        items.insert(0, {"calibration_id": active_id, "device_model": active.device_model,
                         "image_resolution": active.image_resolution,
                         "camera_matrix": active.camera_matrix.model_dump(),
                         "mean_reprojection_error_rmse": active.mean_reprojection_error_rmse,
                         "created_at": active.created_at, "is_active": True})
    items.sort(key=lambda x: x["created_at"], reverse=True)
    return items


def activate_by_id(calibration_id: str) -> CalibrationResult:
    p = _history_dir() / f"{calibration_id}.json"
    if not p.is_file():
        raise FileNotFoundError(f"Calibration profile '{calibration_id}' not found.")
    calib = CalibrationResult(**json.loads(p.read_text(encoding="utf-8")))
    activate_profile(calib)
    return calib


def export_yaml(calib: CalibrationResult) -> str:
    k, d = calib.camera_matrix, calib.distortion_coefficients
    w, h = calib.image_resolution
    return f"""%YAML:1.0
# {calib.device_model}
# calibration_id: {calib.calibration_id}  created: {calib.created_at}
# reprojection RMSE: {calib.mean_reprojection_error_rmse:.4f} px

File.version: "1.0"
Camera.type: "PinHole"

Camera1.fx: {k.fx:.6f}
Camera1.fy: {k.fy:.6f}
Camera1.cx: {k.cx:.6f}
Camera1.cy: {k.cy:.6f}

Camera1.k1: {d.k1:.9f}
Camera1.k2: {d.k2:.9f}
Camera1.p1: {d.p1:.9f}
Camera1.p2: {d.p2:.9f}
Camera1.k3: {d.k3:.9f}

Camera.width: {w}
Camera.height: {h}
"""
