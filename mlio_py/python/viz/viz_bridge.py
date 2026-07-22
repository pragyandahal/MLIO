"""Thread-safe bridge between the estimator worker and the Open3D UI loop."""

from __future__ import annotations

import threading
from collections import deque
from dataclasses import dataclass
from typing import Deque, Optional

import numpy as np


@dataclass
class VizSnapshot:
    """Latest coalesced debug state (copied for the UI thread)."""
    timestamp: float = 0.0
    local_map: Optional[np.ndarray] = None
    # Per-LiDAR registered scans in the odom frame (frame_id → Nx3).
    # Kept separately so the visualizer can show all sensors at once.
    scans: Optional[dict] = None
    scan_frames: tuple = ()
    # Back-compat aliases: concatenation of all scans / last updated frame.
    scan_points: Optional[np.ndarray] = None
    scan_frame: str = ""
    T_imu_pred: Optional[np.ndarray] = None
    T_imu_opt: Optional[np.ndarray] = None
    T_imu_gt: Optional[np.ndarray] = None
    has_optimized: bool = False
    has_gt: bool = False
    traj_pred: Optional[np.ndarray] = None
    traj_opt: Optional[np.ndarray] = None
    traj_gt: Optional[np.ndarray] = None
    velocity: Optional[np.ndarray] = None
    acc_bias: Optional[np.ndarray] = None
    gyro_bias: Optional[np.ndarray] = None
    imu_count: int = 0
    lidar_count: int = 0
    state_count: int = 0
    scan_count: int = 0
    map_points: int = 0
    done: bool = False
    status: str = ""


def _quat_pose_to_T(x: float, y: float, z: float,
                    qw: float, qx: float, qy: float, qz: float) -> np.ndarray:
    """Build 4x4 from translation + quaternion (qw, qx, qy, qz)."""
    n = math_hypot4(qw, qx, qy, qz)
    if n < 1e-12:
        qw, qx, qy, qz = 1.0, 0.0, 0.0, 0.0
    else:
        qw, qx, qy, qz = qw / n, qx / n, qy / n, qz / n
    xx, yy, zz = qx * qx, qy * qy, qz * qz
    xy, xz, yz = qx * qy, qx * qz, qy * qz
    wx, wy, wz = qw * qx, qw * qy, qw * qz
    R = np.array([
        [1 - 2 * (yy + zz), 2 * (xy - wz),     2 * (xz + wy)],
        [2 * (xy + wz),     1 - 2 * (xx + zz), 2 * (yz - wx)],
        [2 * (xz - wy),     2 * (yz + wx),     1 - 2 * (xx + yy)],
    ], dtype=np.float64)
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = (x, y, z)
    return T


def math_hypot4(a: float, b: float, c: float, d: float) -> float:
    return float(np.sqrt(a * a + b * b + c * c + d * d))


class VizBridge:
    """Producer (worker) pushes; consumer (Open3D loop) takes a snapshot."""

    def __init__(self, max_traj: int = 8000) -> None:
        self._lock = threading.Lock()
        self._dirty = False
        self._timestamp = 0.0
        self._local_map: Optional[np.ndarray] = None
        # frame_id → latest registered scan points (odom frame)
        self._scans: dict = {}
        self._scan_frame = ""
        self._T_pred: Optional[np.ndarray] = None
        self._T_opt: Optional[np.ndarray] = None
        self._T_gt: Optional[np.ndarray] = None
        self._has_opt = False
        self._traj_pred: Deque[np.ndarray] = deque(maxlen=max_traj)
        self._traj_opt: Deque[np.ndarray] = deque(maxlen=max_traj)
        self._traj_gt: Deque[np.ndarray] = deque(maxlen=max_traj)
        self._gt_times: Optional[np.ndarray] = None   # (N,)
        self._gt_xyz: Optional[np.ndarray] = None     # (N, 3)
        self._gt_quat: Optional[np.ndarray] = None    # (N, 4) qwxyz
        self._gt_cursor = 0
        self._velocity = np.zeros(3)
        self._acc_bias = np.zeros(3)
        self._gyro_bias = np.zeros(3)
        self._imu_count = 0
        self._lidar_count = 0
        self._state_count = 0
        self._scan_count = 0
        self._done = False
        self._status = "idle"
        self._error: Optional[str] = None

    def set_ground_truth(self, gt: Optional[np.ndarray]) -> None:
        """
        Optional GT table (N, 8): timestamp, x, y, z, qw, qx, qy, qz.
        Looked up by timestamp as replay advances.
        """
        with self._lock:
            if gt is None or gt.size == 0:
                self._gt_times = None
                self._gt_xyz = None
                self._gt_quat = None
                self._gt_cursor = 0
                return
            arr = np.asarray(gt, dtype=np.float64)
            order = np.argsort(arr[:, 0])
            arr = arr[order]
            self._gt_times = arr[:, 0]
            self._gt_xyz = arr[:, 1:4]
            self._gt_quat = arr[:, 4:8]  # qw qx qy qz
            self._gt_cursor = 0

    def _advance_gt(self, t: float) -> None:
        """Update GT pose/trajectory up to timestamp t (caller holds lock)."""
        if self._gt_times is None:
            return
        times = self._gt_times
        n = times.shape[0]
        i = self._gt_cursor
        if times[0] > t:
            return
        if len(self._traj_gt) == 0:
            self._traj_gt.append(self._gt_xyz[0].copy())
        while i + 1 < n and times[i + 1] <= t:
            i += 1
            self._traj_gt.append(self._gt_xyz[i].copy())
        self._gt_cursor = i
        q = self._gt_quat[i]
        xyz = self._gt_xyz[i]
        self._T_gt = _quat_pose_to_T(xyz[0], xyz[1], xyz[2], q[0], q[1], q[2], q[3])

    def push_state(self, state: dict) -> None:
        T_pred = np.asarray(state["T_odom_imu"], dtype=np.float64)
        T_opt = np.asarray(state["T_odom_imu_opt"], dtype=np.float64)
        with self._lock:
            self._timestamp = float(state["timestamp"])
            self._T_pred = T_pred
            self._T_opt = T_opt
            self._has_opt = bool(state.get("has_optimized", False))
            self._velocity = np.asarray(state["velocity"], dtype=np.float64)
            self._acc_bias = np.asarray(state["acc_bias"], dtype=np.float64)
            self._gyro_bias = np.asarray(state["gyro_bias"], dtype=np.float64)
            self._traj_pred.append(T_pred[:3, 3].copy())
            if self._has_opt:
                self._traj_opt.append(T_opt[:3, 3].copy())
            self._advance_gt(self._timestamp)
            self._state_count += 1
            self._dirty = True

    def push_map(self, pts: np.ndarray) -> None:
        arr = np.asarray(pts, dtype=np.float32)
        if arr.ndim != 2 or arr.shape[1] < 3:
            return
        with self._lock:
            self._local_map = np.ascontiguousarray(arr[:, :3])
            self._dirty = True

    def push_scan(self, scan: dict) -> None:
        pts = np.asarray(scan["points_odom"], dtype=np.float32)
        frame = str(scan.get("frame_id", "")) or "lidar"
        with self._lock:
            self._timestamp = float(scan["timestamp"])
            cloud = (
                np.ascontiguousarray(pts[:, :3]) if pts.size else pts.reshape(0, 3)
            )
            self._scans[frame] = cloud
            self._scan_frame = frame
            self._advance_gt(self._timestamp)
            self._scan_count += 1
            self._lidar_count += 1
            self._dirty = True

    def bump_imu(self) -> None:
        with self._lock:
            self._imu_count += 1

    def mark_done(self, status: str = "complete") -> None:
        with self._lock:
            self._done = True
            self._status = status
            self._dirty = True

    def mark_failed(self, msg: str) -> None:
        with self._lock:
            self._error = msg
            self._status = f"error: {msg}"
            self._done = True
            self._dirty = True

    def take_snapshot(self) -> Optional[VizSnapshot]:
        with self._lock:
            if not self._dirty and not self._done:
                return None
            self._dirty = False
            has_gt = self._T_gt is not None
            scans_copy = {k: v.copy() for k, v in self._scans.items()}
            frames = tuple(scans_copy.keys())
            if scans_copy:
                scan_all = np.vstack(list(scans_copy.values()))
            else:
                scan_all = None
            return VizSnapshot(
                timestamp=self._timestamp,
                local_map=None if self._local_map is None else self._local_map.copy(),
                scans=scans_copy,
                scan_frames=frames,
                scan_points=scan_all,
                scan_frame=self._scan_frame,
                T_imu_pred=None if self._T_pred is None else self._T_pred.copy(),
                T_imu_opt=None if self._T_opt is None else self._T_opt.copy(),
                T_imu_gt=None if self._T_gt is None else self._T_gt.copy(),
                has_optimized=self._has_opt,
                has_gt=has_gt,
                traj_pred=(
                    np.vstack(self._traj_pred).astype(np.float32) if self._traj_pred else None
                ),
                traj_opt=(
                    np.vstack(self._traj_opt).astype(np.float32) if self._traj_opt else None
                ),
                traj_gt=(
                    np.vstack(self._traj_gt).astype(np.float32) if self._traj_gt else None
                ),
                velocity=self._velocity.copy(),
                acc_bias=self._acc_bias.copy(),
                gyro_bias=self._gyro_bias.copy(),
                imu_count=self._imu_count,
                lidar_count=self._lidar_count,
                state_count=self._state_count,
                scan_count=self._scan_count,
                map_points=0 if self._local_map is None else int(self._local_map.shape[0]),
                done=self._done,
                status=self._status,
            )

    def error(self) -> Optional[str]:
        with self._lock:
            return self._error
