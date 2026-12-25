"""
Command-line entry for the VI-SLAM service (backend/app/services/vi_slam_service.py).

Usage (from project root):
    python scripts/run_vi_slam.py opencamera_20261208_035232
    python scripts/run_vi_slam.py opencamera_20261208_035618 --map-from opencamera_20261208_035232
"""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from backend.app.services.vi_slam_service import run_vi_slam  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dataset")
    ap.add_argument("--map-from", help="dataset id whose VI-SLAM map is reused (relocalisation)")
    ap.add_argument("--out", default=str(ROOT / "results"))
    ap.add_argument("--no-vertical", action="store_true", help="disable pedestrian vertical-velocity constraint")
    a = ap.parse_args()
    m = run_vi_slam(a.dataset, map_from=a.map_from, vertical=not a.no_vertical, out_dir=Path(a.out) / a.dataset)
    print(json.dumps({k: v for k, v in m.items() if k not in ("reobservation_after_gap", "R_cb")}, indent=2))
    print("outputs ->", Path(a.out) / a.dataset)


if __name__ == "__main__":
    main()
