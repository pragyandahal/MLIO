"""
Open3D visualizer for MLIO.

One Open3D window shows:
  - local voxel map
  - registered scans from *all* LiDARs (distinct colours per sensor)
  - IMU-predicted trajectory / pose triad
  - GTSAM-optimized trajectory / pose triad
  - ground-truth trajectory / pose triad (if ``gt_poses.csv`` is present)

Replay runs on a background thread; the main thread polls Open3D.
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path
from typing import List, Optional

import yaml

from .o3d_scene import Open3DScene
from .replay_worker import ReplayWorker
from .viz_bridge import VizBridge, VizSnapshot

_EMPTY = VizSnapshot()


def _lidar_frames_from_calib(calib_yaml: str) -> List[str]:
    with open(calib_yaml) as f:
        data = yaml.safe_load(f)
    return [entry["frame"] for entry in data.get("lidars", [])]


def run_visualizer(
    data_dir: str,
    params_yaml: str,
    calib_yaml: str,
    max_measurements: int = 0,
    playback_rate: float = 1.0,
    argv: Optional[list] = None,
) -> int:
    del argv  # unused; kept for CLI compatibility

    bridge = VizBridge()
    # Create the Open3D window before starting the estimator thread so GL
    # init does not race GTSAM/TBB thread-pool creation.
    scene = Open3DScene()

    from data_loader import DataLoader
    calib_frames = _lidar_frames_from_calib(calib_yaml)
    discovered = DataLoader.discover_lidar_frames(data_dir)
    missing = [f for f in calib_frames if f not in discovered]
    if missing:
        raise FileNotFoundError(
            f"Calibrated lidars missing under {data_dir}: {missing} "
            f"(found {discovered})"
        )
    print(f"[viz] Lidar frames (calib): {calib_frames}")
    print(f"[viz] Lidar folders (disk): {discovered}")

    worker = ReplayWorker(
        data_dir=data_dir,
        params_yaml=params_yaml,
        calib_yaml=calib_yaml,
        lidar_frames=calib_frames,
        bridge=bridge,
        max_measurements=max_measurements,
        playback_rate=playback_rate,
    )
    worker.start()

    last_status = ""
    try:
        while scene.alive:
            err = bridge.error()
            if err is not None:
                print(f"[viz] error: {err}", file=sys.stderr)
                break

            snap = bridge.take_snapshot()
            if snap is not None:
                scene.update(snap)
                if snap.status and snap.status != last_status:
                    print(f"[viz] {snap.status}")
                    last_status = snap.status
                elif snap.scan_frames or snap.scan_frame:
                    frames = ",".join(snap.scan_frames) if snap.scan_frames else snap.scan_frame
                    n_scans = len(snap.scan_frames) if snap.scan_frames else 1
                    print(
                        f"\r[viz] t={snap.timestamp:.2f}s  "
                        f"lidars={n_scans}[{frames}]  map={snap.map_points}  "
                        f"states={snap.state_count}",
                        end="",
                        flush=True,
                    )
                if snap.done:
                    print()
                    print("[viz] replay done — close the Open3D window to exit")
                    while scene.alive:
                        scene.update(_EMPTY)
                        time.sleep(1.0 / 30.0)
                    break
            else:
                scene.update(_EMPTY)
            time.sleep(1.0 / 30.0)
    finally:
        worker.request_stop()
        worker.join(timeout=3.0)
        scene.close()

    return 1 if bridge.error() else 0


def _parse_args(argv=None):
    p = argparse.ArgumentParser(description="MLIO Open3D visualizer")
    p.add_argument("--data", required=True)
    p.add_argument("--params", required=True)
    p.add_argument("--calib", required=True)
    p.add_argument("--max", type=int, default=0)
    p.add_argument("--rate", type=float, default=1.0,
                   help="Playback rate multiplier (1.0 = realtime)")
    return p.parse_args(argv)


def main(argv=None) -> int:
    args = _parse_args(argv)
    return run_visualizer(
        data_dir=args.data,
        params_yaml=args.params,
        calib_yaml=args.calib,
        max_measurements=args.max,
        playback_rate=args.rate,
    )


if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    raise SystemExit(main())
