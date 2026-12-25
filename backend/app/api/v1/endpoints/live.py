from fastapi import APIRouter, HTTPException
from fastapi.responses import Response

from backend.app.services.live_service import LIVE_PORT, live_manager, local_ip_addresses

router = APIRouter()


@router.get("/status")
def live_status() -> dict:
    """Ingest server address (enter it in the Android app) and recent sessions."""
    return {
        "listening": live_manager._server is not None,
        "port": LIVE_PORT,
        "laptop_ips": local_ip_addresses(),
        "sessions": [
            {"session_id": s.session_id, "peer": s.peer, "connected": s.connected, "frames": s.n_frames}
            for s in reversed(live_manager.sessions[-10:])
        ],
    }


@router.get("/state")
def live_state() -> dict:
    """Live VI-SLAM state of the current (latest) session."""
    sess = live_manager.current
    if sess is None:
        raise HTTPException(status_code=404, detail="No phone has connected yet.")
    return sess.snapshot()


@router.get("/frame.jpg")
def live_frame():
    sess = live_manager.current
    if sess is None or sess.last_jpeg is None:
        raise HTTPException(status_code=404, detail="No frame received yet.")
    return Response(content=sess.last_jpeg, media_type="image/jpeg", headers={"Cache-Control": "no-store"})
