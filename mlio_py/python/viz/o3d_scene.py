"""
Open3D scene for MLIO: local map, registered scan, IMU vs GTSAM trajectories.

The ground grid is not fixed at odom z=0 — it is placed in the vehicle's
local horizontal plane (from the current IMU pose) and shifted to the map's
estimated ground height so it stays aligned with the point cloud.
"""

from __future__ import annotations

import numpy as np
import open3d as o3d

from .viz_bridge import VizSnapshot

COL_MAP = (0.55, 0.70, 0.95)
# Distinct colours per LiDAR so all four 180° sectors are visible at once.
COL_SCANS = {
    "lidar_front": (1.00, 0.55, 0.10),  # orange
    "lidar_rear":  (0.95, 0.25, 0.55),  # magenta
    "lidar_left":  (0.20, 0.90, 0.45),  # green
    "lidar_right": (0.35, 0.65, 1.00),  # blue
}
_COL_SCAN_FALLBACK = (
    (1.00, 0.55, 0.10),
    (0.95, 0.25, 0.55),
    (0.20, 0.90, 0.45),
    (0.35, 0.65, 1.00),
    (1.00, 0.90, 0.20),
    (0.70, 0.40, 1.00),
)
COL_SCAN = COL_SCANS["lidar_front"]  # legacy single-scan colour
COL_TRAJ_PRED = (1.0, 0.85, 0.20)
COL_TRAJ_OPT = (0.15, 0.90, 0.75)
COL_TRAJ_GT = (0.95, 0.25, 0.55)   # magenta — ground truth
COL_GRID = (0.55, 0.55, 0.55)


def _scan_color(frame_id: str, index: int = 0):
    if frame_id in COL_SCANS:
        return COL_SCANS[frame_id]
    return _COL_SCAN_FALLBACK[index % len(_COL_SCAN_FALLBACK)]



def _downsample(pts: np.ndarray, max_n: int, rng: np.random.Generator) -> np.ndarray:
    if pts is None or pts.size == 0:
        return np.zeros((0, 3), dtype=np.float64)
    pts = np.asarray(pts, dtype=np.float64)
    n = pts.shape[0]
    if n <= max_n:
        return pts
    return pts[rng.choice(n, size=max_n, replace=False)]


def _height_colors(pts: np.ndarray, base_rgb, up: np.ndarray) -> np.ndarray:
    """Color by height along the estimated up axis (not raw odom z)."""
    if pts.shape[0] == 0:
        return np.zeros((0, 3), dtype=np.float64)
    h = pts @ up
    h0, h1 = float(np.percentile(h, 5)), float(np.percentile(h, 95))
    t = np.zeros(len(h)) if abs(h1 - h0) < 1e-3 else np.clip((h - h0) / (h1 - h0), 0.0, 1.0)
    colors = np.empty((len(h), 3), dtype=np.float64)
    colors[:, 0] = np.clip(base_rgb[0] + 0.25 * t, 0.0, 1.0)
    colors[:, 1] = np.clip(base_rgb[1] + 0.15 * t, 0.0, 1.0)
    colors[:, 2] = np.clip(base_rgb[2] - 0.10 * t, 0.0, 1.0)
    return colors


def _orthonormal_horizontal(up: np.ndarray, prefer: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Build (forward, left) spanning the plane perpendicular to `up`."""
    up = up / (np.linalg.norm(up) + 1e-12)
    fwd = prefer - np.dot(prefer, up) * up
    if np.linalg.norm(fwd) < 1e-6:
        # prefer was parallel to up — pick any orthogonal
        tmp = np.array([1.0, 0.0, 0.0]) if abs(up[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
        fwd = tmp - np.dot(tmp, up) * up
    fwd = fwd / (np.linalg.norm(fwd) + 1e-12)
    left = np.cross(up, fwd)
    left = left / (np.linalg.norm(left) + 1e-12)
    return fwd, left


def _make_grid_template(size: float, spacing: float) -> tuple[np.ndarray, np.ndarray]:
    """Grid vertices in a local frame: x forward, y left, z=0 (on the plane)."""
    n = int(size / spacing)
    pts, lines = [], []
    for i in range(-n, n + 1):
        x = i * spacing
        pts += [[x, -size, 0.0], [x, size, 0.0]]
        lines.append([len(pts) - 2, len(pts) - 1])
        y = i * spacing
        pts += [[-size, y, 0.0], [size, y, 0.0]]
        lines.append([len(pts) - 2, len(pts) - 1])
    return (
        np.asarray(pts, dtype=np.float64),
        np.asarray(lines, dtype=np.int32),
    )


def _place_grid(
    ls: o3d.geometry.LineSet,
    local_pts: np.ndarray,
    local_lines: np.ndarray,
    origin: np.ndarray,
    fwd: np.ndarray,
    left: np.ndarray,
    up: np.ndarray,
) -> None:
    """Map local (x,y,0) grid into odom: origin + x*fwd + y*left."""
    world = (
        origin[None, :]
        + local_pts[:, 0:1] * fwd[None, :]
        + local_pts[:, 1:2] * left[None, :]
        + local_pts[:, 2:3] * up[None, :]
    )
    ls.points = o3d.utility.Vector3dVector(world.astype(np.float64))
    ls.lines = o3d.utility.Vector2iVector(local_lines.astype(np.int32))
    ls.colors = o3d.utility.Vector3dVector(np.tile(COL_GRID, (local_lines.shape[0], 1)))


def _set_polyline(ls: o3d.geometry.LineSet, pts: np.ndarray, color) -> None:
    n = pts.shape[0]
    ls.points = o3d.utility.Vector3dVector(pts.astype(np.float64))
    idx = np.arange(n - 1, dtype=np.int32)
    ls.lines = o3d.utility.Vector2iVector(
        np.column_stack([idx, idx + 1]).astype(np.int32)
    )
    ls.colors = o3d.utility.Vector3dVector(np.tile(color, (max(n - 1, 0), 1)))


_AXIS_COLORS = np.array([
    [0.95, 0.25, 0.25],
    [0.30, 0.90, 0.30],
    [0.35, 0.55, 1.00],
])


def _make_axis_triad(length: float = 2.0) -> o3d.geometry.LineSet:
    ls = o3d.geometry.LineSet()
    ls.points = o3d.utility.Vector3dVector(np.array([
        [0, 0, 0], [length, 0, 0], [0, length, 0], [0, 0, length],
    ], dtype=np.float64))
    ls.lines = o3d.utility.Vector2iVector(
        np.array([[0, 1], [0, 2], [0, 3]], dtype=np.int32)
    )
    ls.colors = o3d.utility.Vector3dVector(_AXIS_COLORS)
    return ls


def _set_axis_pose(ls: o3d.geometry.LineSet, T: np.ndarray, length: float) -> None:
    o = T[:3, 3]
    R = T[:3, :3]
    pts = np.vstack([
        o,
        o + length * R[:, 0],
        o + length * R[:, 1],
        o + length * R[:, 2],
    ])
    ls.points = o3d.utility.Vector3dVector(pts.astype(np.float64))


class Open3DScene:
    """Non-blocking Open3D window updated from a VizSnapshot."""

    def __init__(
        self,
        max_map_points: int = 150_000,
        max_scan_points: int = 30_000,
        window_name: str = "MLIO — 3D View",
        grid_size: float = 40.0,
        grid_spacing: float = 5.0,
    ) -> None:
        self._max_map = max_map_points
        self._max_scan = max_scan_points
        self._rng = np.random.default_rng(0)
        self._alive = True
        self._framed = False
        self._up = np.array([0.0, 0.0, 1.0], dtype=np.float64)
        self._grid_local_pts, self._grid_local_lines = _make_grid_template(
            grid_size, grid_spacing
        )

        self.vis = o3d.visualization.Visualizer()
        self.vis.create_window(
            window_name=window_name, width=1280, height=860, visible=True
        )
        opt = self.vis.get_render_option()
        opt.point_size = 5.0
        opt.line_width = 3.0
        opt.light_on = True

        self.map_cloud = o3d.geometry.PointCloud()
        # One Open3D cloud per LiDAR frame_id (created lazily on first update).
        self.scan_clouds: dict[str, o3d.geometry.PointCloud] = {}
        self.traj_pred = o3d.geometry.LineSet()
        self.traj_opt = o3d.geometry.LineSet()
        self.traj_gt = o3d.geometry.LineSet()
        self.axis_pred = _make_axis_triad(2.0)
        self.axis_opt = _make_axis_triad(3.0)
        self.axis_gt = _make_axis_triad(2.5)
        self.grid = o3d.geometry.LineSet()
        # Initial grid at odom z=0 until the first pose/map arrives.
        _place_grid(
            self.grid,
            self._grid_local_pts,
            self._grid_local_lines,
            origin=np.zeros(3),
            fwd=np.array([1.0, 0.0, 0.0]),
            left=np.array([0.0, 1.0, 0.0]),
            up=self._up,
        )

        self._added = {
            "map": False,
            "traj_pred": False, "traj_opt": False, "traj_gt": False,
        }
        for geom in (self.grid, self.axis_pred, self.axis_opt, self.axis_gt):
            self.vis.add_geometry(geom, reset_bounding_box=False)

    @property
    def alive(self) -> bool:
        return self._alive

    def _sync_geometry(self, key: str, geom, *, frame: bool = False) -> None:
        if self._added[key]:
            self.vis.update_geometry(geom)
            return
        reset = frame and not self._framed
        self.vis.add_geometry(geom, reset_bounding_box=reset)
        self._added[key] = True
        if reset:
            self._framed = True

    def _align_grid(self, snap: VizSnapshot, map_pts: np.ndarray | None) -> None:
        """Put the grid on the map's ground plane under the current pose."""
        if snap.T_imu_pred is not None:
            T = np.asarray(snap.T_imu_pred, dtype=np.float64)
            R, t = T[:3, :3], T[:3, 3]
            up = R[:, 2].copy()
            n = np.linalg.norm(up)
            if n > 1e-9:
                up /= n
            # Prefer body +Z as "up"; flip if it points mostly downward in odom.
            if up[2] < 0:
                up = -up
            fwd, left = _orthonormal_horizontal(up, R[:, 0])
            center_xy = t.copy()
        else:
            up = self._up
            fwd = np.array([1.0, 0.0, 0.0])
            left = np.array([0.0, 1.0, 0.0])
            center_xy = np.zeros(3)

        self._up = up

        # Ground height: low percentile of map points along `up`, else IMU height.
        if map_pts is not None and map_pts.shape[0] >= 20:
            h = map_pts @ up
            ground_h = float(np.percentile(h, 5))
            # Center laterally on the vehicle (or map mean if no pose).
            if snap.T_imu_pred is None:
                center_xy = map_pts.mean(axis=0)
            origin = center_xy - np.dot(center_xy, up) * up + ground_h * up
        else:
            # No map yet — put grid through the vehicle origin's horizontal plane.
            origin = center_xy - np.dot(center_xy, up) * up

        _place_grid(
            self.grid,
            self._grid_local_pts,
            self._grid_local_lines,
            origin=origin,
            fwd=fwd,
            left=left,
            up=up,
        )
        self.vis.update_geometry(self.grid)

    def update(self, snap: VizSnapshot) -> bool:
        if not self._alive:
            return False

        map_pts = None
        if snap.local_map is not None:
            map_pts = _downsample(snap.local_map, self._max_map, self._rng)
            if map_pts.shape[0] > 0:
                self.map_cloud.points = o3d.utility.Vector3dVector(map_pts)
                # Temporary up until _align_grid refreshes self._up from pose.
                up = self._up
                if snap.T_imu_pred is not None:
                    u = np.asarray(snap.T_imu_pred, dtype=np.float64)[:3, 2]
                    n = np.linalg.norm(u)
                    if n > 1e-9:
                        up = u / n
                        if up[2] < 0:
                            up = -up
                self.map_cloud.colors = o3d.utility.Vector3dVector(
                    _height_colors(map_pts, COL_MAP, up)
                )
                self._sync_geometry("map", self.map_cloud, frame=True)

        # Per-LiDAR scans (each sensor keeps its own coloured cloud).
        scans = snap.scans if snap.scans else None
        if not scans and snap.scan_points is not None:
            scans = {snap.scan_frame or "lidar": snap.scan_points}
        if scans:
            # Budget points across active sensors so the view stays light.
            n_active = max(len(scans), 1)
            per_scan = max(self._max_scan // n_active, 2000)
            for i, (frame_id, cloud) in enumerate(scans.items()):
                pts = _downsample(cloud, per_scan, self._rng)
                if pts.shape[0] == 0:
                    continue
                if frame_id not in self.scan_clouds:
                    self.scan_clouds[frame_id] = o3d.geometry.PointCloud()
                geom = self.scan_clouds[frame_id]
                geom.points = o3d.utility.Vector3dVector(pts)
                geom.colors = o3d.utility.Vector3dVector(
                    np.tile(_scan_color(frame_id, i), (pts.shape[0], 1))
                )
                key = f"scan:{frame_id}"
                if key not in self._added:
                    self._added[key] = False
                self._sync_geometry(key, geom, frame=True)

        if snap.traj_pred is not None and snap.traj_pred.shape[0] >= 2:
            _set_polyline(self.traj_pred, snap.traj_pred, COL_TRAJ_PRED)
            self._sync_geometry("traj_pred", self.traj_pred)
        if snap.traj_opt is not None and snap.traj_opt.shape[0] >= 2:
            _set_polyline(self.traj_opt, snap.traj_opt, COL_TRAJ_OPT)
            self._sync_geometry("traj_opt", self.traj_opt)
        if snap.traj_gt is not None and snap.traj_gt.shape[0] >= 2:
            _set_polyline(self.traj_gt, snap.traj_gt, COL_TRAJ_GT)
            self._sync_geometry("traj_gt", self.traj_gt)

        if snap.T_imu_pred is not None:
            _set_axis_pose(
                self.axis_pred, np.asarray(snap.T_imu_pred, dtype=np.float64), 2.0
            )
            self.vis.update_geometry(self.axis_pred)

        if snap.T_imu_opt is not None and snap.has_optimized:
            _set_axis_pose(
                self.axis_opt, np.asarray(snap.T_imu_opt, dtype=np.float64), 3.0
            )
            self.vis.update_geometry(self.axis_opt)

        if snap.T_imu_gt is not None and snap.has_gt:
            _set_axis_pose(
                self.axis_gt, np.asarray(snap.T_imu_gt, dtype=np.float64), 2.5
            )
            self.vis.update_geometry(self.axis_gt)

        # Keep grid coplanar with the map ground / vehicle horizontal plane.
        if snap.T_imu_pred is not None or map_pts is not None:
            self._align_grid(snap, map_pts)

        self._alive = bool(self.vis.poll_events())
        if self._alive:
            self.vis.update_renderer()
        return self._alive

    def close(self) -> None:
        if self._alive:
            try:
                self.vis.destroy_window()
            except Exception:
                pass
        self._alive = False
