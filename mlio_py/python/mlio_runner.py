"""
mlio_runner.py
--------------
Top-level offline replay entry point.

Ties DataLoader + MLIONode together: streams measurements from disk in
timestamp order and feeds them to the C++ estimator one at a time.

Usage (standalone)
------------------
python mlio_runner.py \\
    --data    /path/to/dataset \\
    --params  /path/to/config/mlio_params.yaml \\
    --calib   /path/to/config/calibration.yaml \\
    [--save   /path/to/results.csv]

Usage (programmatic)
--------------------
from mlio_runner import MLIORunner

runner = MLIORunner(
    data_dir    = "data/",
    params_yaml = "config/mlio_params.yaml",
    calib_yaml  = "config/calibration.yaml",
)
runner.register_state_callback(lambda s: print(s["timestamp"]))
runner.run()
"""

from __future__ import annotations

import argparse
import csv
import sys
import time
from pathlib import Path
from typing import Callable, Dict, List, Optional

import numpy as np
import yaml

from data_loader import DataLoader, ImuData, GnssData, LidarData
from mlio_node import MLIONode


def _lidar_frames_from_calib(calib_yaml: str) -> List[str]:
    """Extract lidar frame names from calibration.yaml."""
    with open(calib_yaml) as f:
        data = yaml.safe_load(f)
    return [entry["frame"] for entry in data.get("lidars", [])]


class MLIORunner:
    """
    Offline data replay driver.

    Parameters
    ----------
    data_dir    : path to dataset root (see DataLoader for layout).
    params_yaml : path to mlio_params.yaml.
    calib_yaml  : path to calibration.yaml.
    buf_maxlen  : per-sensor buffer capacity passed to DataLoader (0 = unlimited).
    """

    def __init__(
        self,
        data_dir: str | Path,
        params_yaml: str,
        calib_yaml: str,
        buf_maxlen: int = 0,
    ) -> None:
        self._data_dir    = Path(data_dir)
        self._params_yaml = params_yaml
        self._calib_yaml  = calib_yaml

        lidar_frames = _lidar_frames_from_calib(calib_yaml)
        print(f"[MLIORunner] Lidar frames from calib: {lidar_frames}")

        # Discover on-disk lidar_* folders and reconcile with calib.
        discovered = DataLoader.discover_lidar_frames(self._data_dir)
        print(f"[MLIORunner] Lidar folders on disk:   {discovered}")
        if not discovered:
            raise FileNotFoundError(
                f"[MLIORunner] No lidar_* folders under {self._data_dir}"
            )
        missing = [f for f in lidar_frames if f not in discovered]
        if missing:
            raise FileNotFoundError(
                f"[MLIORunner] Calibrated lidars missing on disk: {missing} "
                f"(found {discovered})"
            )

        self.loader = DataLoader(
            data_dir     = self._data_dir,
            lidar_frames = lidar_frames,
            buf_maxlen   = buf_maxlen,
            require_all_calib_lidars = True,
        )
        self.node = MLIONode(
            params_yaml = params_yaml,
            calib_yaml  = calib_yaml,
        )

        print(self.loader.summary())

        # Counters for progress reporting
        self._imu_count   = 0
        self._lidar_count = 0
        self._gnss_count  = 0

        # Saved trajectory (timestamp, x, y, z from T_odom_imu)
        self._trajectory: List[Dict] = []
        self.node.register_state_callback(self._record_state)

    # ------------------------------------------------------------------
    # Callback registration (forwards to MLIONode)
    # ------------------------------------------------------------------

    def register_state_callback(self, cb: Callable[[dict], None]) -> None:
        """Register a callable that receives state dicts on every IMU step."""
        self.node.register_state_callback(cb)

    def register_map_callback(self, cb: Callable[[np.ndarray], None]) -> None:
        """Register a callable that receives the local map (Nx3 numpy)."""
        self.node.register_map_callback(cb)

    # ------------------------------------------------------------------
    # Run
    # ------------------------------------------------------------------

    def run(self, max_measurements: int = 0, report_every: int = 500) -> None:
        """
        Replay the entire dataset through the estimator.

        Parameters
        ----------
        max_measurements : stop after this many (0 = run to completion).
        report_every     : print a progress line every N measurements.
        """
        print("[MLIORunner] Starting replay ...")
        t_wall_start = time.time()
        total = 0

        for sensor, timestamp, data in self.loader.stream():
            if max_measurements > 0 and total >= max_measurements:
                break

            if sensor == "imu":
                self.node.feed_imu(timestamp, data.acc, data.gyro)
                self._imu_count += 1

            elif sensor == "gnss":
                self.node.feed_gnss(
                    timestamp,
                    data.lat, data.lon, data.alt,
                    data.cov_xyz,
                )
                self._gnss_count += 1

            else:
                # sensor is frame_id (e.g. "lidar_front")
                self.node.feed_lidar(sensor, timestamp, data.points)
                self._lidar_count += 1

            total += 1
            if report_every > 0 and total % report_every == 0:
                elapsed = time.time() - t_wall_start
                print(
                    f"[MLIORunner] {total:7d} meas | "
                    f"imu={self._imu_count} lidar={self._lidar_count} "
                    f"gnss={self._gnss_count} | {elapsed:.1f}s"
                )

        elapsed = time.time() - t_wall_start
        print(
            f"[MLIORunner] Done. {total} measurements in {elapsed:.2f}s  "
            f"({total / elapsed:.0f} meas/s)\n"
            f"  IMU={self._imu_count}  LiDAR={self._lidar_count}  "
            f"GNSS={self._gnss_count}  states={len(self._trajectory)}"
        )

    # ------------------------------------------------------------------
    # Save results
    # ------------------------------------------------------------------

    def save_trajectory(self, output_path: str | Path) -> None:
        """
        Save the estimated trajectory to a CSV file.

        Columns: timestamp, x, y, z, qx, qy, qz, qw  (odom frame)
        """
        path = Path(output_path)
        path.parent.mkdir(parents=True, exist_ok=True)
        with open(path, "w", newline="") as f:
            writer = csv.DictWriter(
                f, fieldnames=["timestamp", "x", "y", "z",
                               "qx", "qy", "qz", "qw"])
            writer.writeheader()
            writer.writerows(self._trajectory)
        print(f"[MLIORunner] Trajectory saved to {path}  ({len(self._trajectory)} poses)")

    # ------------------------------------------------------------------
    # Internal
    # ------------------------------------------------------------------

    def _record_state(self, state: dict) -> None:
        T = state["T_odom_imu"]
        from scipy.spatial.transform import Rotation
        q = Rotation.from_matrix(T[:3, :3]).as_quat()   # xyzw
        self._trajectory.append({
            "timestamp": state["timestamp"],
            "x": T[0, 3], "y": T[1, 3], "z": T[2, 3],
            "qx": q[0], "qy": q[1], "qz": q[2], "qw": q[3],
        })


# ---------------------------------------------------------------------------
# CLI entry point
# ---------------------------------------------------------------------------

def _parse_args(argv=None):
    p = argparse.ArgumentParser(
        description="MLIO offline replay from CSV + PCD dataset")
    p.add_argument("--data",   required=True,  help="Path to dataset root directory")
    p.add_argument("--params", required=True,  help="Path to mlio_params.yaml")
    p.add_argument("--calib",  required=True,  help="Path to calibration.yaml")
    p.add_argument("--save",   default=None,   help="Save trajectory to this CSV path")
    p.add_argument("--max",    type=int, default=0,
                   help="Stop after N measurements (0 = all)")
    p.add_argument("--viz", action="store_true",
                   help="Launch the Open3D visualizer "
                        "(local map, registered scan, IMU vs GTSAM poses)")
    p.add_argument("--rate", type=float, default=1.0,
                   help="Viz playback rate multiplier (only with --viz)")
    return p.parse_args(argv)


def main(argv=None):
    args = _parse_args(argv)

    if args.viz:
        from viz.viz_app import run_visualizer
        raise SystemExit(run_visualizer(
            data_dir=args.data,
            params_yaml=args.params,
            calib_yaml=args.calib,
            max_measurements=args.max,
            playback_rate=args.rate,
        ))

    runner = MLIORunner(
        data_dir    = args.data,
        params_yaml = args.params,
        calib_yaml  = args.calib,
    )
    runner.run(max_measurements=args.max)

    if args.save:
        runner.save_trajectory(args.save)


if __name__ == "__main__":
    main(sys.argv[1:])
