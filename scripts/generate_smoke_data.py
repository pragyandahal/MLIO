#!/usr/bin/env python3
"""
generate_smoke_data.py
----------------------
Synthesize a multi-LiDAR + IMU sequence: ego vehicle sits still (for IMU
attitude init), then accelerates, cruises, and yaws through a *feature-rich
urban yard* (irregular buildings, L-shapes, cargo, poles — not a corridor).

Each of the four LiDARs has a 180° horizontal FOV centred on its local +X
(front / left / rear / right via extrinsics). Neighbouring sensors overlap
on the diagonals; together they still cover the full surround.

IMU specific force / gyro and LiDAR poses are generated from the *same*
kinematic trajectory so the estimator sees consistent motion.

Layout (matches DataLoader):
  <out>/
  ├── imu.csv
  ├── lidar_front/{timestamps.csv, 000000.pcd, ...}
  ├── lidar_rear/...
  ├── lidar_left/...
  └── lidar_right/...

Usage:
  python3 scripts/generate_smoke_data.py --out data/smoke_seq
"""

from __future__ import annotations

import argparse
import csv
import math
from dataclasses import dataclass
from pathlib import Path
from typing import List, Tuple

import numpy as np

# Extrinsics copied from config/calibration.yaml (T_imu_lidar: x y z r p y)
LIDAR_EXTRINSICS = {
    "lidar_front": (1.925, 0.0, 0.55, 0.0, 0.139, 0.0),
    # yaw=π so local +X points rearward (was incorrectly roll=π, which left
    # +X facing forward and made a 90° rear FOV overlap the front).
    "lidar_rear":  (-1.925, 0.0, 0.55, 0.0, 0.139, math.pi),
    "lidar_left":  (0.0, 1.0, 0.55, 0.0, 0.0, math.pi / 2),
    "lidar_right": (0.0, -1.0, 0.55, 0.0, 0.0, -math.pi / 2),
}

G = 9.81  # matches mlio_params gravity_direction: up → +Z when stationary


def rpy_to_R(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr],
    ], dtype=np.float64)


def T_from_xyzrpy(x: float, y: float, z: float,
                  roll: float, pitch: float, yaw: float) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = rpy_to_R(roll, pitch, yaw)
    T[:3, 3] = (x, y, z)
    return T


# ---------------------------------------------------------------------------
# Ego motion: stationary (for IMU attitude init) → accel → cruise → turn
# ---------------------------------------------------------------------------

@dataclass
class EgoState:
    t: float
    x: float
    y: float
    yaw: float
    v: float          # forward speed [m/s]
    omega_z: float    # yaw rate [rad/s]
    a_long: float     # longitudinal accel in body [m/s^2]
    a_lat: float      # lateral (centripetal) accel in body [m/s^2]


def ego_state(
    t: float,
    v_cruise: float = 4.0,
    t_static: float = 2.5,
    t_accel: float = 1.5,
    t_turn: float = 3.0,
    yaw_rate: float = 0.25,
) -> EgoState:
    """
    Piecewise trajectory in the world frame (z = 0, flat ground).

    Times ``t_accel`` / ``t_turn`` are measured from the *end* of the
    stationary prefix (motion-relative):

      [0, t_static)                         stationary at origin
      [t_static, t_static+t_accel)           accelerate 0 → v_cruise along +X
      [t_static+t_accel, t_static+t_turn)    cruise straight
      [t_static+t_turn, ∞)                  cruise at constant yaw rate (CCW)

    Attitude init averages the *full* IMU buffer (``imu.buffer_length`` /
    ``imu.rate``, default 200/100 = 2.0 s), not just the 1.0 s minimum.
    Keep ``t_static`` ≥ that window so mean accel ≈ (0,0,g).
    """
    t = max(0.0, float(t))

    if t < t_static:
        return EgoState(t, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

    # Motion-relative clock
    tm = t - t_static

    if tm < t_accel:
        a_long = v_cruise / t_accel
        v = a_long * tm
        x = 0.5 * a_long * tm * tm
        return EgoState(t, x, 0.0, 0.0, v, 0.0, a_long, 0.0)

    x_a = 0.5 * v_cruise * t_accel
    if tm < t_turn:
        dt = tm - t_accel
        return EgoState(t, x_a + v_cruise * dt, 0.0, 0.0, v_cruise, 0.0, 0.0, 0.0)

    x_t = x_a + v_cruise * (t_turn - t_accel)
    dt = tm - t_turn
    yaw = yaw_rate * dt
    if abs(yaw_rate) < 1e-9:
        return EgoState(t, x_t + v_cruise * dt, 0.0, 0.0, v_cruise, 0.0, 0.0, 0.0)
    R = v_cruise / yaw_rate
    x = x_t + R * math.sin(yaw)
    y = R * (1.0 - math.cos(yaw))
    a_lat = yaw_rate * v_cruise
    return EgoState(t, x, y, yaw, v_cruise, yaw_rate, 0.0, a_lat)


def vehicle_pose(t: float, **kw) -> np.ndarray:
    s = ego_state(t, **kw)
    return T_from_xyzrpy(s.x, s.y, 0.0, 0.0, 0.0, s.yaw)


def imu_sample(t: float, **kw) -> Tuple[np.ndarray, np.ndarray]:
    """
    Specific force (ROS gravity-up) and gyro in the IMU/body frame.
    Stationary → (0, 0, +g). Forward accel adds +a_long on X; turn adds +a_lat on Y.
    """
    s = ego_state(t, **kw)
    acc = np.array([
        s.a_long + np.random.normal(0.0, 0.02),
        s.a_lat + np.random.normal(0.0, 0.02),
        G + np.random.normal(0.0, 0.02),
    ])
    gyro = np.array([
        np.random.normal(0.0, 0.001),
        np.random.normal(0.0, 0.001),
        s.omega_z + np.random.normal(0.0, 0.001),
    ])
    return acc, gyro


# ---------------------------------------------------------------------------
# Feature-rich outdoor yard (world frame)
#
# A straight corridor is longitudinally degenerate for ICP. This scene is an
# open yard with irregular buildings, L-shaped structures, staggered boxes,
# and poles of unique heights — dense unique geometry along the ego path.
# ---------------------------------------------------------------------------

def _scene_boxes() -> List[Tuple[np.ndarray, np.ndarray]]:
    """Axis-aligned boxes as (bmin, bmax) with unique sizes / placements."""
    boxes: List[Tuple[np.ndarray, np.ndarray]] = []

    def add(x0, y0, z0, x1, y1, z1):
        boxes.append((
            np.array([x0, y0, z0], dtype=np.float64),
            np.array([x1, y1, z1], dtype=np.float64),
        ))

    # ---- Large irregular buildings (non-parallel façades / different heights)
    # North side (scattered, jagged skyline)
    add(-4,  6.0, 0,  3,  14.0, 8.0)
    add( 4,  5.5, 0,  9,  11.0, 4.5)
    add(10,  7.0, 0, 14,  16.0, 11.0)
    add(15,  5.0, 0, 18,  9.0,  3.2)
    add(20,  6.5, 0, 28,  13.0, 7.5)
    add(30,  5.0, 0, 34,  10.0, 5.0)
    add(36,  8.0, 0, 42,  15.0, 9.5)
    add(44,  5.5, 0, 50,  12.0, 6.0)

    # South side (different spacing / heights — breaks left-right symmetry)
    add(-2, -13.0, 0,  5,  -5.5, 5.5)
    add( 6, -11.0, 0, 11,  -6.0, 9.0)
    add(13, -15.0, 0, 17,  -5.0, 4.0)
    add(19, -12.0, 0, 25,  -7.0, 8.0)
    add(27, -14.0, 0, 31,  -5.5, 3.5)
    add(33, -11.0, 0, 40,  -6.0, 10.0)
    add(42, -13.0, 0, 48,  -5.0, 6.5)

    # ---- L-shaped buildings (concave corners — strong ICP features)
    # L at ~x=8 (north): stem + arm
    add(7.0, 11.5, 0, 8.5, 18.0, 6.0)
    add(8.5, 11.5, 0, 13.0, 13.0, 6.0)
    # L at ~x=22 (south)
    add(21.0, -18.0, 0, 26.0, -12.5, 7.0)
    add(21.0, -12.5, 0, 22.5, -8.0, 7.0)
    # L at ~x=38 (north)
    add(37.0, 15.0, 0, 43.0, 16.5, 8.0)
    add(41.5, 10.0, 0, 43.0, 15.0, 8.0)

    # ---- Mid-path "street furniture" / cargo (unique along X, both sides)
    rng = np.random.default_rng(7)
    for i, px in enumerate(np.linspace(2.0, 52.0, 28)):
        side = 1.0 if (i % 2 == 0) else -1.0
        py = side * (2.0 + 0.7 * (i % 5) + 0.15 * rng.random())
        w = 0.35 + 0.25 * (i % 4)
        d = 0.35 + 0.20 * ((i + 1) % 3)
        h = 0.8 + 0.55 * (i % 6) + 0.2 * rng.random()
        add(px - w, py - d, 0.0, px + w, py + d, h)

    # ---- Tall poles / lamp posts (thin, unique heights — good for yaw)
    for i, px in enumerate([3, 7, 12, 16, 21, 26, 32, 37, 43, 49]):
        py = 3.8 if i % 2 == 0 else -3.8
        r = 0.12
        h = 3.0 + 0.7 * (i % 4)
        add(px - r, py - r, 0.0, px + r, py + r, h)

    # ---- Raised platforms / loading docks (horizontal planes at height)
    add(14.0, -3.5, 0.0, 16.5, -1.0, 0.55)
    add(14.0, -3.5, 0.55, 16.5, -2.8, 1.4)   # lip
    add(29.0,  1.0, 0.0, 32.0,  3.5, 0.45)
    add(29.0,  2.8, 0.45, 32.0,  3.5, 1.2)

    # ---- End-of-path plaza clutter (helps late-turn localization)
    add(46.0, -2.0, 0, 48.5, 2.0, 2.2)
    add(49.0,  3.0, 0, 52.0, 6.0, 4.0)
    add(49.0, -6.0, 0, 51.5, -3.0, 3.0)
    add(52.0, -1.0, 0, 55.0, 1.5, 5.5)

    # ---- Closed courtyard / building behind start (rear LiDAR content)
    add(-12.0, -8.0, 0, -6.0, 8.0, 7.0)
    add(-6.0,  4.0, 0, -2.0, 8.0, 4.0)
    add(-6.0, -8.0, 0, -2.0, -4.0, 4.0)

    return boxes


_SCENE_BOXES = _scene_boxes()


def ray_hit_scene(origin: np.ndarray, direction: np.ndarray,
                  max_range: float = 60.0) -> Tuple[bool, np.ndarray]:
    o = origin.astype(np.float64)
    d = direction.astype(np.float64)
    n = np.linalg.norm(d)
    if n < 1e-12:
        return False, o
    d = d / n

    best_t = max_range
    hit = False

    # Ground plane (large yard)
    if abs(d[2]) > 1e-9:
        t = (0.0 - o[2]) / d[2]
        if 0.05 < t < best_t:
            p = o + t * d
            if -20.0 < p[0] < 80.0 and -25.0 < p[1] < 25.0:
                best_t, hit = t, True

    for bmin, bmax in _SCENE_BOXES:
        t_hit = ray_aabb(o, d, bmin, bmax, max_range)
        if 0.05 < t_hit < best_t:
            best_t, hit = t_hit, True

    if not hit:
        return False, o
    return True, o + best_t * d


def ray_aabb(o: np.ndarray, d: np.ndarray,
             bmin: np.ndarray, bmax: np.ndarray, max_t: float) -> float:
    tmin, tmax = 0.0, max_t
    for i in range(3):
        if abs(d[i]) < 1e-12:
            if o[i] < bmin[i] or o[i] > bmax[i]:
                return max_t + 1.0
            continue
        inv = 1.0 / d[i]
        t1 = (bmin[i] - o[i]) * inv
        t2 = (bmax[i] - o[i]) * inv
        if t1 > t2:
            t1, t2 = t2, t1
        tmin = max(tmin, t1)
        tmax = min(tmax, t2)
        if tmin > tmax:
            return max_t + 1.0
    return tmin


# Per-sensor horizontal FOV (deg), centred on each lidar's local +X.
# With cardinal extrinsics (front/left/rear/right), 180° sectors overlap
# on the diagonals but each sensor sees a full hemisphere about its +X.
LIDAR_HFOV_DEG = 180.0


def simulate_velodyne_scan(
    T_world_lidar: np.ndarray,
    n_rings: int = 16,
    n_azimuth: int = 180,
    max_range: float = 60.0,
    vfov_deg: Tuple[float, float] = (-15.0, 15.0),
    hfov_deg: float = LIDAR_HFOV_DEG,
) -> np.ndarray:
    """
    Simulate a single LiDAR sweep.

    ``hfov_deg`` is the horizontal field of view centred on the lidar +X axis
    (default 180°). Combined with the yawed extrinsics, each sensor covers a
    hemisphere about its facing direction.
    """
    R = T_world_lidar[:3, :3]
    t = T_world_lidar[:3, 3]
    elevs = np.linspace(math.radians(vfov_deg[0]),
                        math.radians(vfov_deg[1]), n_rings)
    half_hfov = math.radians(0.5 * hfov_deg)
    # Half-open on the +edge to avoid double-counting the seam ray within
    # a single sensor's sweep.
    azims = np.linspace(-half_hfov, half_hfov, n_azimuth, endpoint=False)

    pts_lidar: List[np.ndarray] = []
    for el in elevs:
        ce, se = math.cos(el), math.sin(el)
        for az in azims:
            ca, sa = math.cos(az), math.sin(az)
            d_l = np.array([ca * ce, sa * ce, se], dtype=np.float64)
            d_w = R @ d_l
            hit, p_w = ray_hit_scene(t, d_w, max_range=max_range)
            if not hit:
                continue
            p_l = R.T @ (p_w - t)
            pts_lidar.append(p_l + np.random.normal(0.0, 0.01, size=3))

    if not pts_lidar:
        return np.zeros((0, 3), dtype=np.float64)
    return np.asarray(pts_lidar, dtype=np.float64)


def write_pcd_ascii(path: Path, points: np.ndarray) -> None:
    n = points.shape[0]
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        "FIELDS x y z\n"
        "SIZE 4 4 4\n"
        "TYPE F F F\n"
        "COUNT 1 1 1\n"
        f"WIDTH {n}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {n}\n"
        "DATA ascii\n"
    )
    with open(path, "w") as f:
        f.write(header)
        for p in points:
            f.write(f"{p[0]:.6f} {p[1]:.6f} {p[2]:.6f}\n")


def write_imu(path: Path, duration: float, rate: float, motion_kw: dict) -> None:
    n = int(duration * rate) + 1
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["timestamp_s", "ax", "ay", "az", "wx", "wy", "wz"])
        for i in range(n):
            t = i / rate
            acc, gyro = imu_sample(t, **motion_kw)
            w.writerow([f"{t:.6f}", *acc, *gyro])


def write_gt_poses(path: Path, duration: float, rate: float, motion_kw: dict) -> None:
    """
    Ground-truth IMU poses (world/odom frame), same trajectory as LiDAR/IMU.
    CSV: timestamp_s, x, y, z, qw, qx, qy, qz
    """
    n = int(duration * rate) + 1
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["timestamp_s", "x", "y", "z", "qw", "qx", "qy", "qz"])
        for i in range(n):
            t = i / rate
            s = ego_state(t, **motion_kw)
            # Flat-ground yaw-only quaternion (qw, qx, qy, qz)
            half = 0.5 * s.yaw
            qw, qx, qy, qz = math.cos(half), 0.0, 0.0, math.sin(half)
            w.writerow([
                f"{t:.6f}",
                f"{s.x:.6f}", f"{s.y:.6f}", f"{0.0:.6f}",
                f"{qw:.6f}", f"{qx:.6f}", f"{qy:.6f}", f"{qz:.6f}",
            ])


def generate(
    out: Path,
    duration: float,
    imu_rate: float,
    lidar_rate: float,
    v_cruise: float,
    rings: int,
    azimuth: int,
    t_static: float,
    t_accel: float,
    t_turn: float,
    yaw_rate: float,
) -> None:
    out.mkdir(parents=True, exist_ok=True)
    np.random.seed(42)

    motion_kw = dict(
        v_cruise=v_cruise,
        t_static=t_static,
        t_accel=t_accel,
        t_turn=t_turn,
        yaw_rate=yaw_rate,
    )

    write_imu(out / "imu.csv", duration, imu_rate, motion_kw)
    write_gt_poses(out / "gt_poses.csv", duration, imu_rate, motion_kw)
    s0 = ego_state(0.0, **motion_kw)
    s_motion = ego_state(t_static, **motion_kw)
    s1 = ego_state(duration, **motion_kw)
    print(
        f"[gen] Wrote imu.csv  ({int(duration * imu_rate) + 1} samples @ {imu_rate} Hz)\n"
        f"[gen] Wrote gt_poses.csv (ground-truth IMU trajectory)\n"
        f"[gen] Stationary prefix: {t_static:.1f}s (for IMU attitude init)\n"
        f"[gen] Then accel 0→{v_cruise:.1f} m/s over {t_accel:.1f}s, "
        f"turn ω={yaw_rate:.2f} rad/s from motion-t={t_turn:.1f}s "
        f"(wall-t={t_static + t_turn:.1f}s)\n"
        f"[gen] Pose @0s:       ({s0.x:.2f}, {s0.y:.2f}) yaw={s0.yaw:.2f}\n"
        f"[gen] Pose @motion:   ({s_motion.x:.2f}, {s_motion.y:.2f}) "
        f"yaw={s_motion.yaw:.2f}\n"
        f"[gen] Pose @end:      ({s1.x:.2f}, {s1.y:.2f}) yaw={s1.yaw:.2f}  "
        f"Δxy={math.hypot(s1.x - s0.x, s1.y - s0.y):.1f} m"
    )

    n_scans = int(duration * lidar_rate)
    for frame, xyzrpy in LIDAR_EXTRINSICS.items():
        lidar_dir = out / frame
        lidar_dir.mkdir(parents=True, exist_ok=True)
        T_imu_lidar = T_from_xyzrpy(*xyzrpy)

        ts_path = lidar_dir / "timestamps.csv"
        with open(ts_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["index", "timestamp_s"])
            for i in range(n_scans):
                # Align to the IMU time grid (integer 0.1 s at 10 Hz). Mid-scan
                # times (*.05) sit exactly on maxSearchDeviation=10 ms and get
                # rejected as LiDAR unaries.
                t = i / lidar_rate
                T_world_imu = vehicle_pose(t, **motion_kw)
                T_world_lidar = T_world_imu @ T_imu_lidar
                cloud = simulate_velodyne_scan(
                    T_world_lidar,
                    n_rings=rings,
                    n_azimuth=azimuth,
                    hfov_deg=LIDAR_HFOV_DEG,
                )
                write_pcd_ascii(lidar_dir / f"{i:06d}.pcd", cloud)
                w.writerow([i, f"{t:.6f}"])
                if i % 10 == 0 or i == n_scans - 1:
                    s = ego_state(t, **motion_kw)
                    print(
                        f"[gen] {frame} scan {i:03d}/{n_scans - 1}  "
                        f"t={t:.2f}s  ego=({s.x:.1f},{s.y:.1f})  "
                        f"points={cloud.shape[0]}"
                    )

    print(f"[gen] Done → {out}")


def main() -> None:
    p = argparse.ArgumentParser(description="Generate MLIO smoke-test sequence")
    p.add_argument("--out", default="data/smoke_seq")
    p.add_argument("--duration", type=float, default=10.5,
                   help="Total sequence length including stationary prefix [s]")
    p.add_argument("--imu-rate", type=float, default=100.0)
    p.add_argument("--lidar-rate", type=float, default=10.0)
    p.add_argument("--speed", type=float, default=4.0,
                   help="Cruise speed [m/s]")
    p.add_argument("--t-static", type=float, default=2.5,
                   help="Stationary prefix before motion [s] "
                        "(≥ imu.buffer_length/imu.rate, default 2.0 s)")
    p.add_argument("--t-accel", type=float, default=1.5,
                   help="Accel phase duration after static [s]")
    p.add_argument("--t-turn", type=float, default=3.0,
                   help="Motion-relative time when yaw turn starts [s]")
    p.add_argument("--yaw-rate", type=float, default=0.25,
                   help="Constant yaw rate during turn [rad/s]")
    p.add_argument("--rings", type=int, default=16)
    p.add_argument("--azimuth", type=int, default=180,
                   help="Horizontal beams per scan within each lidar's "
                        f"{LIDAR_HFOV_DEG:.0f}° FOV (not a full 360° sweep)")
    args = p.parse_args()

    # Attitude uses the full IMU buffer (default 2.0 s), not the 1.0 s floor.
    min_static = 2.0
    if args.t_static < min_static:
        p.error(f"--t-static must be ≥ {min_static:.1f} s "
                "(full IMU buffer used for attitude init)")

    generate(
        out=Path(args.out),
        duration=args.duration,
        imu_rate=args.imu_rate,
        lidar_rate=args.lidar_rate,
        v_cruise=args.speed,
        rings=args.rings,
        azimuth=args.azimuth,
        t_static=args.t_static,
        t_accel=args.t_accel,
        t_turn=args.t_turn,
        yaw_rate=args.yaw_rate,
    )


if __name__ == "__main__":
    main()
