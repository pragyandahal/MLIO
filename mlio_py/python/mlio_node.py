"""
mlio_node.py
------------
High-level Python wrapper around the pybind11 MLIOEstimator.

MLIONode owns per-sensor TimestampedBuffers (not used for replay — those
live in DataLoader) but exposes a clean feed_* interface and lets callers
register Python callbacks for state, map, and scan updates.
"""

from __future__ import annotations

from typing import Callable, Dict, List, Optional

import numpy as np

from sensor_buffers import TimestampedBuffer
from data_loader import ImuData, GnssData, LidarData

# C++ extension — built by mlio_py/CMakeLists.txt → mlio_core.so
try:
    import mlio_core
except ImportError as e:
    raise ImportError(
        "mlio_core extension not found. "
        "Build the project with cmake and ensure the .so is on PYTHONPATH.\n"
        f"Original error: {e}"
    )


class MLIONode:
    """
    Wraps the C++ MLIOEstimator exposed via pybind11.

    Parameters
    ----------
    params_yaml : path to mlio_params.yaml
    calib_yaml  : path to calibration.yaml
    buf_maxlen  : per-sensor buffer capacity (default 500)
    """

    def __init__(
        self,
        params_yaml: str,
        calib_yaml: str,
        buf_maxlen: int = 500,
    ) -> None:
        self._est = mlio_core.MLIOEstimator(params_yaml, calib_yaml)

        self._imu_buf: TimestampedBuffer[ImuData] = TimestampedBuffer(buf_maxlen)
        self._gnss_buf: TimestampedBuffer[GnssData] = TimestampedBuffer(buf_maxlen)
        self._lidar_bufs: Dict[str, TimestampedBuffer[LidarData]] = {}

        self._state_callbacks: List[Callable] = []
        self._map_callbacks: List[Callable] = []
        self._scan_callbacks: List[Callable] = []

        self._est.on_state = self._on_state_cb
        self._est.set_map_callback(self._on_map_cb)
        self._est.set_scan_callback(self._on_scan_cb)

    # ------------------------------------------------------------------
    # Callback registration
    # ------------------------------------------------------------------

    def register_state_callback(self, cb: Callable[[dict], None]) -> None:
        """
        Register a callable invoked on every IMU state update.

        Dict keys:
          timestamp, T_odom_imu (4x4 predicted), T_odom_imu_opt (4x4 optimized),
          T_map_imu (4x4), has_optimized (bool), velocity, angular_vel,
          acc_bias, gyro_bias, cov_pose, cov_vel.
        """
        self._state_callbacks.append(cb)

    def register_map_callback(self, cb: Callable[[np.ndarray], None]) -> None:
        """Receive the local voxel map as an Nx3 float64 array."""
        self._map_callbacks.append(cb)

    def register_scan_callback(self, cb: Callable[[dict], None]) -> None:
        """
        Receive each registered LiDAR scan.

        Dict keys:
          timestamp, frame_id, points_odom (Nx3), T_odom_lidar (4x4),
          T_odom_imu (4x4).
        """
        self._scan_callbacks.append(cb)

    # ------------------------------------------------------------------
    # Feed methods
    # ------------------------------------------------------------------

    def feed_imu(self, timestamp: float,
                 acc: np.ndarray, gyro: np.ndarray) -> None:
        self._imu_buf.push(timestamp, ImuData(timestamp, acc, gyro))
        self._est.feed_imu(timestamp,
                           acc.astype(np.float64),
                           gyro.astype(np.float64))

    def feed_lidar(self, frame_id: str,
                   timestamp: float,
                   points: np.ndarray) -> None:
        if frame_id not in self._lidar_bufs:
            self._lidar_bufs[frame_id] = TimestampedBuffer(self._imu_buf._maxlen)
        pts3 = points[:, :3].astype(np.float64) if points.ndim == 2 and points.shape[1] >= 3 else points
        self._lidar_bufs[frame_id].push(timestamp, LidarData(timestamp, frame_id, pts3))
        self._est.feed_lidar(frame_id, timestamp, pts3)

    def feed_gnss(self, timestamp: float,
                  lat: float, lon: float, alt: float,
                  cov_xyz: np.ndarray) -> None:
        self._gnss_buf.push(timestamp, GnssData(timestamp, lat, lon, alt, cov_xyz))
        self._est.feed_gnss(timestamp, lat, lon, alt,
                            cov_xyz.astype(np.float64))

    def feed_wheel_speed(self, timestamp: float, speed: float) -> None:
        self._est.feed_wheel_speed(timestamp, speed)

    # ------------------------------------------------------------------
    # Internal callbacks
    # ------------------------------------------------------------------

    def _on_state_cb(self, state: mlio_core.StateOutput) -> None:
        if not self._state_callbacks:
            return
        d = {
            "timestamp":       state.timestamp,
            "T_odom_imu":      np.array(state.T_odom_imu, dtype=np.float64),
            "T_odom_imu_opt":  np.array(state.T_odom_imu_opt, dtype=np.float64),
            "T_map_imu":       np.array(state.T_map_imu, dtype=np.float64),
            "has_optimized":   bool(state.has_optimized),
            "velocity":        np.array(state.velocity, dtype=np.float64),
            "angular_vel":     np.array(state.angular_vel, dtype=np.float64),
            "acc_bias":        np.array(state.acc_bias, dtype=np.float64),
            "gyro_bias":       np.array(state.gyro_bias, dtype=np.float64),
            "cov_pose":        np.array(state.cov_pose, dtype=np.float64),
            "cov_vel":         np.array(state.cov_vel, dtype=np.float64),
        }
        for cb in self._state_callbacks:
            cb(d)

    def _on_map_cb(self, pts: np.ndarray) -> None:
        for cb in self._map_callbacks:
            cb(pts)

    def _on_scan_cb(self, scan: mlio_core.ScanOutput) -> None:
        if not self._scan_callbacks:
            return
        d = {
            "timestamp":    scan.timestamp,
            "frame_id":     scan.frame_id,
            "points_odom":  np.array(scan.points_odom, dtype=np.float64),
            "T_odom_lidar": np.array(scan.T_odom_lidar, dtype=np.float64),
            "T_odom_imu":   np.array(scan.T_odom_imu, dtype=np.float64),
        }
        for cb in self._scan_callbacks:
            cb(d)
