import json
from typing import Optional

from fastapi import APIRouter, HTTPException, status
from fastapi.responses import FileResponse
from pydantic import BaseModel

from backend.app.core.config import settings
from backend.app.services.task_manager import dataset_task_manager
from backend.app.services.vi_slam_service import run_vi_slam

router = APIRouter()


class ViSlamRequest(BaseModel):
    map_from: Optional[str] = None   # dataset id whose saved map is reused (relocalisation)
    vertical_constraint: bool = True


def _invalidate_dashboard_caches(dataset_id: str) -> None:
    """room-map / es-ekf-result GET endpoints keep in-memory copies; drop them so the new files are served."""
    from backend.app.api.v1.endpoints import fusion, mapping
    mapping._map_cache.pop(dataset_id, None)
    fusion._fusion_cache.pop(dataset_id, None)


@router.post("/{dataset_id}/run")
def run(dataset_id: str, request: Optional[ViSlamRequest] = None) -> dict:
    """Runs VI-SLAM (IMU EKF + online ArUco landmarks) and stores results in the dashboard formats."""
    req = request or ViSlamRequest()
    acquired, busy_msg = dataset_task_manager.try_acquire_dataset(dataset_id, "VI_SLAM")
    if not acquired:
        raise HTTPException(status_code=status.HTTP_409_CONFLICT, detail=busy_msg)
    try:
        metrics = run_vi_slam(dataset_id, map_from=req.map_from, vertical=req.vertical_constraint)
        _invalidate_dashboard_caches(dataset_id)
        return metrics
    except FileNotFoundError as e:
        raise HTTPException(status_code=status.HTTP_404_NOT_FOUND, detail=str(e))
    except ValueError as e:
        raise HTTPException(status_code=status.HTTP_422_UNPROCESSABLE_ENTITY, detail=str(e))
    finally:
        dataset_task_manager.release_dataset(dataset_id)


@router.get("/{dataset_id}/metrics")
def get_metrics(dataset_id: str) -> dict:
    path = settings.EXTRACTED_DIR / dataset_id / "vi_slam" / "metrics.json"
    if not path.is_file():
        raise HTTPException(status_code=404, detail="VI-SLAM has not been run on this dataset yet.")
    return json.loads(path.read_text(encoding="utf-8"))


@router.get("/{dataset_id}/view")
def get_view(dataset_id: str):
    """Interactive 3D map + trajectory (Plotly HTML)."""
    path = settings.EXTRACTED_DIR / dataset_id / "vi_slam" / "map_trajectory_3d.html"
    if not path.is_file():
        raise HTTPException(status_code=404, detail="VI-SLAM has not been run on this dataset yet.")
    return FileResponse(path, media_type="text/html")
