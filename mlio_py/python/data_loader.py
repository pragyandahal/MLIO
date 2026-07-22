"""
data_loader.py
--------------
Reads sensor data from disk into TimestampedBuffers and provides a
time-ordered stream of measurements.

Expected directory layout
-------------------------
data/
├── imu.csv                   # timestamp_s, ax, ay, az, wx, wy, wz
├── gnss.csv                  # timestamp_s, lat, lon, alt, cov_xx, cov_yy, cov_zz
├── lidar_front/
│   ├── timestamps.csv        # index, timestamp_s
│   ├── 000000.pcd
│   └── ...
├── lidar_rear/
│   └── ...
...

All timestamps are in seconds (float64).
PCD files are loaded on-demand (open3d, with ASCII/binary fallback).

Optional ground truth (if present):
  gt_poses.csv   # timestamp_s, x, y, z, qw, qx, qy, qz  (IMU in odom/world)
"""

from __future__ import annotations

import csv
import heapq
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Generator, List, Optional, Sequence, Tuple

import numpy as np

from sensor_buffers import TimestampedBuffer


# ---------------------------------------------------------------------------
# Data containers (mirrors C++ DataTypes.h)
# ---------------------------------------------------------------------------

@dataclass
class ImuData:
    timestamp: float
    acc:  np.ndarray   # shape (3,)
    gyro: np.ndarray   # shape (3,)


@dataclass
class GnssData:
    timestamp: float
    lat: float
    lon: float
    alt: float
    cov_xyz: np.ndarray  # shape (3,)


@dataclass
class LidarData:
    timestamp: float
    frame_id: str
    points: np.ndarray   # shape (N, 3)


# Alias for stream items
StreamItem = Tuple[str, float, Any]   # (sensor_name, timestamp, data)

# Merge priority at equal timestamps: IMU must run before LiDAR so the
# estimator can finish attitude/yaw init before the first scan of that tick.
_SENSOR_PRIORITY = {
    "imu": 0,
    "gnss": 1,
}


def _lidar_priority(frame_id: str) -> int:
    return 10 + hash(frame_id) % 1000  # stable-enough; tie-break is counter


# ---------------------------------------------------------------------------
# DataLoader
# ---------------------------------------------------------------------------

class DataLoader:
    """
    Loads sensor data from a structured directory and provides a
    time-ordered stream across IMU, GNSS, and every LiDAR folder.

    Parameters
    ----------
    data_dir     : path to the dataset root directory.
    lidar_frames : optional list of lidar frame names (calibration order).
                   If None/empty, every ``lidar_*`` subdirectory is discovered.
                   If provided, those frames are required to exist on disk;
                   any extra ``lidar_*`` folders are also loaded (with a warning).
    buf_maxlen   : max entries per IMU/GNSS buffer (0 = unlimited).
    require_all_calib_lidars : if True (default), raise when a requested
                   frame has no scans on disk.
    """

    def __init__(
        self,
        data_dir: str | Path,
        lidar_frames: Optional[Sequence[str]] = None,
        buf_maxlen: int = 0,
        require_all_calib_lidars: bool = True,
    ) -> None:
        self._root = Path(data_dir)
        if not self._root.is_dir():
            raise FileNotFoundError(f"DataLoader: data_dir does not exist: {self._root}")

        requested = list(lidar_frames) if lidar_frames else []
        discovered = self.discover_lidar_frames(self._root)

        if requested:
            missing_dirs = [f for f in requested if not (self._root / f).is_dir()]
            if missing_dirs:
                raise FileNotFoundError(
                    "DataLoader: calibrated lidar folders missing under "
                    f"{self._root}: {missing_dirs}"
                )
            extra = [f for f in discovered if f not in requested]
            if extra:
                print(
                    f"[DataLoader] WARNING: extra lidar folders on disk not in "
                    f"calibration list (will still load): {extra}"
                )
            # Preserve calib order, then append extras
            self._lidar_frames = requested + [f for f in discovered if f not in requested]
        else:
            if not discovered:
                print(f"[DataLoader] WARNING: no lidar_* folders under {self._root}")
            self._lidar_frames = discovered

        self.imu_buf:  TimestampedBuffer[ImuData]  = TimestampedBuffer(buf_maxlen)
        self.gnss_buf: TimestampedBuffer[GnssData] = TimestampedBuffer(buf_maxlen)
        self.lidar_bufs: Dict[str, TimestampedBuffer[LidarData]] = {
            f: TimestampedBuffer(buf_maxlen) for f in self._lidar_frames
        }

        # frame_id → list of (timestamp, pcd_path)
        self._lidar_index: Dict[str, List[Tuple[float, Path]]] = {}

        self._load_imu()
        self._load_gnss()
        for frame in self._lidar_frames:
            self._index_lidar(frame)

        if require_all_calib_lidars and requested:
            empty = [f for f in requested if not self._lidar_index.get(f)]
            if empty:
                raise RuntimeError(
                    "DataLoader: calibrated lidars have zero indexed scans: "
                    f"{empty}. Check timestamps.csv and *.pcd under {self._root}."
                )

    # ------------------------------------------------------------------
    # Discovery
    # ------------------------------------------------------------------

    @staticmethod
    def discover_lidar_frames(data_dir: str | Path) -> List[str]:
        """Return sorted ``lidar_*`` subdirectory names under ``data_dir``."""
        root = Path(data_dir)
        frames = sorted(
            p.name for p in root.iterdir()
            if p.is_dir() and p.name.startswith("lidar_")
        )
        return frames

    # ------------------------------------------------------------------
    # Public interface
    # ------------------------------------------------------------------

    def stream(self) -> Generator[StreamItem, None, None]:
        """
        Yield ``(sensor_name, timestamp, data)`` in ascending time order.

        At equal timestamps: IMU, then GNSS, then LiDARs (calib/discovery order).
        LiDAR PCDs are loaded lazily at yield time.
        """
        # heap element: (timestamp, priority, counter, sensor_name, iterator, payload)
        heap: List[Tuple[float, int, int, str, Any, Any]] = []
        counter = 0

        def _push(t: float, sensor: str, it: Any, payload: Any) -> None:
            nonlocal counter
            prio = _SENSOR_PRIORITY.get(sensor, _lidar_priority(sensor))
            # For lidars, keep calib/discovery order via frame index
            if sensor not in _SENSOR_PRIORITY:
                try:
                    prio = 10 + self._lidar_frames.index(sensor)
                except ValueError:
                    prio = 10 + len(self._lidar_frames)
            heapq.heappush(heap, (t, prio, counter, sensor, it, payload))
            counter += 1

        # Non-destructive views (do not drain buffers — stream may be re-used
        # for summary/debug after a partial consume in tests).
        imu_iter = iter(list(self.imu_buf))
        try:
            t, d = next(imu_iter)
            _push(t, "imu", imu_iter, d)
        except StopIteration:
            pass

        gnss_iter = iter(list(self.gnss_buf))
        try:
            t, d = next(gnss_iter)
            _push(t, "gnss", gnss_iter, d)
        except StopIteration:
            pass

        for frame_id in self._lidar_frames:
            idx_iter = iter(self._lidar_index.get(frame_id, []))
            try:
                t, pcd_path = next(idx_iter)
                _push(t, frame_id, idx_iter, pcd_path)
            except StopIteration:
                pass

        while heap:
            t, _, _, sensor, src_iter, payload = heapq.heappop(heap)

            if sensor == "imu":
                yield sensor, t, payload
                try:
                    nt, nd = next(src_iter)
                    _push(nt, sensor, src_iter, nd)
                except StopIteration:
                    pass

            elif sensor == "gnss":
                yield sensor, t, payload
                try:
                    nt, nd = next(src_iter)
                    _push(nt, sensor, src_iter, nd)
                except StopIteration:
                    pass

            else:
                pts = self._load_pcd(payload)
                lidar_data = LidarData(timestamp=t, frame_id=sensor, points=pts)
                # Keep a copy in the per-sensor buffer for introspection
                self.lidar_bufs[sensor].push(t, lidar_data)
                yield sensor, t, lidar_data
                try:
                    nt, np_path = next(src_iter)
                    _push(nt, sensor, src_iter, np_path)
                except StopIteration:
                    pass

    @property
    def lidar_frames(self) -> List[str]:
        return list(self._lidar_frames)

    def summary(self) -> str:
        lines = ["DataLoader summary:"]
        lines.append(f"  IMU   : {len(self.imu_buf)} measurements")
        lines.append(f"  GNSS  : {len(self.gnss_buf)} measurements")
        for f in self._lidar_frames:
            n = len(self._lidar_index.get(f, []))
            lines.append(f"  {f}: {n} scans")
        return "\n".join(lines)

    @staticmethod
    def load_gt_poses(data_dir: str | Path) -> Optional[np.ndarray]:
        """
        Load optional ground-truth IMU poses from ``gt_poses.csv``.

        Returns
        -------
        None if the file is missing, else an (N, 8) array:
          timestamp_s, x, y, z, qw, qx, qy, qz
        """
        path = Path(data_dir) / "gt_poses.csv"
        if not path.exists():
            return None
        rows = []
        with open(path, newline="") as f:
            reader = csv.reader(f)
            header = next(reader, None)
            if header and _is_float(header[0]):
                rows.append([float(x) for x in header[:8]])
            for row in reader:
                if len(row) < 8:
                    continue
                try:
                    rows.append([float(x) for x in row[:8]])
                except ValueError:
                    continue
        if not rows:
            return None
        arr = np.asarray(rows, dtype=np.float64)
        print(f"[DataLoader] Loaded {arr.shape[0]} ground-truth poses from {path.name}")
        return arr

    # ------------------------------------------------------------------
    # Private loaders
    # ------------------------------------------------------------------

    def _load_imu(self) -> None:
        path = self._root / "imu.csv"
        if not path.exists():
            print(f"[DataLoader] WARNING: imu.csv not found at {path}")
            return
        with open(path, newline="") as f:
            reader = csv.reader(f)
            header = next(reader, None)
            if header and not _is_float(header[0]):
                pass
            else:
                if header:
                    self._push_imu_row(header)
            for row in reader:
                self._push_imu_row(row)
        print(f"[DataLoader] Loaded {len(self.imu_buf)} IMU measurements.")

    def _push_imu_row(self, row: List[str]) -> None:
        if len(row) < 7:
            return
        try:
            t = float(row[0])
            acc  = np.array([float(row[1]), float(row[2]), float(row[3])])
            gyro = np.array([float(row[4]), float(row[5]), float(row[6])])
            self.imu_buf.push(t, ImuData(t, acc, gyro))
        except ValueError:
            pass

    def _load_gnss(self) -> None:
        path = self._root / "gnss.csv"
        if not path.exists():
            print(f"[DataLoader] INFO: gnss.csv not found at {path} — GNSS disabled.")
            return
        with open(path, newline="") as f:
            reader = csv.reader(f)
            header = next(reader, None)
            if header and not _is_float(header[0]):
                pass
            else:
                if header:
                    self._push_gnss_row(header)
            for row in reader:
                self._push_gnss_row(row)
        print(f"[DataLoader] Loaded {len(self.gnss_buf)} GNSS measurements.")

    def _push_gnss_row(self, row: List[str]) -> None:
        if len(row) < 7:
            return
        try:
            t   = float(row[0])
            lat = float(row[1])
            lon = float(row[2])
            alt = float(row[3])
            cov = np.array([float(row[4]), float(row[5]), float(row[6])])
            self.gnss_buf.push(t, GnssData(t, lat, lon, alt, cov))
        except ValueError:
            pass

    def _index_lidar(self, frame_id: str) -> None:
        """Build an index of (timestamp, pcd_path) for a lidar folder."""
        lidar_dir = self._root / frame_id
        ts_csv    = lidar_dir / "timestamps.csv"

        if not lidar_dir.is_dir():
            print(f"[DataLoader] WARNING: lidar directory not found: {lidar_dir}")
            self._lidar_index[frame_id] = []
            return

        index: List[Tuple[float, Path]] = []
        skipped_missing = 0

        if ts_csv.exists():
            with open(ts_csv, newline="") as f:
                reader = csv.reader(f)
                header = next(reader, None)
                rows = []
                if header and not _is_float(header[0]):
                    pass
                elif header:
                    rows.append(header)
                rows.extend(reader)
                for row in rows:
                    entry, missing = _parse_ts_row(row, lidar_dir)
                    if entry:
                        index.append(entry)
                    elif missing:
                        skipped_missing += 1
        else:
            pcd_files = sorted(lidar_dir.glob("*.pcd"))
            if not pcd_files:
                print(f"[DataLoader] WARNING: no PCD files found in {lidar_dir}")
            for i, p in enumerate(pcd_files):
                stem = p.stem
                try:
                    t = float(stem)
                except ValueError:
                    t = float(i)
                index.append((t, p))

        index.sort(key=lambda x: x[0])
        self._lidar_index[frame_id] = index
        msg = f"[DataLoader] Indexed {len(index)} scans for '{frame_id}'."
        if skipped_missing:
            msg += f" ({skipped_missing} timestamp rows skipped — PCD missing)"
        print(msg)

    # ------------------------------------------------------------------
    # PCD loading
    # ------------------------------------------------------------------

    @staticmethod
    def _load_pcd(pcd_path: Path) -> np.ndarray:
        """Load a PCD file and return an (N, 3) float64 numpy array."""
        try:
            import open3d as o3d
            cloud = o3d.io.read_point_cloud(str(pcd_path))
            pts = np.asarray(cloud.points, dtype=np.float64)
            if pts.ndim == 2 and pts.shape[0] > 0 and pts.shape[1] >= 3:
                return pts[:, :3]
            # open3d can "succeed" with an empty cloud on some ASCII PCDs —
            # fall through to the native reader.
        except ImportError:
            pass
        except Exception as e:
            print(f"[DataLoader] open3d failed on {pcd_path}: {e} — trying fallback")

        return _read_pcd_fallback(pcd_path)


# ---------------------------------------------------------------------------
# Utilities
# ---------------------------------------------------------------------------

def _is_float(s: str) -> bool:
    try:
        float(s)
        return True
    except (ValueError, TypeError):
        return False


def _parse_ts_row(
    row: List[str], lidar_dir: Path
) -> Tuple[Optional[Tuple[float, Path]], bool]:
    """
    Returns (entry_or_None, missing_pcd_flag).
    """
    if len(row) < 2:
        return None, False
    try:
        idx = int(float(row[0]))  # tolerate "0" / "0.0"
        t   = float(row[1])
        candidates = [
            lidar_dir / f"{idx:06d}.pcd",
            lidar_dir / f"{idx}.pcd",
            lidar_dir / f"{idx:04d}.pcd",
        ]
        for pcd_path in candidates:
            if pcd_path.exists():
                return (t, pcd_path), False
        return None, True
    except (ValueError, IndexError):
        return None, False


def _read_pcd_fallback(path: Path) -> np.ndarray:
    """
    Minimal PCD reader supporting ASCII and binary formats.
    Returns an (N, 3) float64 array (x, y, z only).
    """
    try:
        import struct

        with open(path, "rb") as f:
            raw = f.read()

        header_end = raw.find(b"DATA ")
        if header_end < 0:
            return np.zeros((0, 3), dtype=np.float64)

        header_str = raw[:header_end].decode("ascii", errors="ignore")
        lines = header_str.splitlines()

        fields: List[str] = []
        sizes: List[int] = []
        types: List[str] = []
        width, height, data_type = 0, 0, "ascii"
        for line in lines:
            parts = line.split()
            if not parts:
                continue
            k = parts[0].upper()
            if k == "FIELDS":
                fields = parts[1:]
            elif k == "SIZE":
                sizes = [int(x) for x in parts[1:]]
            elif k == "TYPE":
                types = parts[1:]
            elif k == "WIDTH":
                width = int(parts[1])
            elif k == "HEIGHT":
                height = int(parts[1])
            elif k == "DATA":
                data_type = parts[1].lower()

        n_pts = width * height
        data_start = header_end + len(b"DATA ") + len(data_type.encode()) + 1

        if data_type == "ascii":
            body = raw[data_start:].decode("ascii", errors="ignore")
            rows = []
            for ln in body.splitlines():
                vals = ln.split()
                if len(vals) >= 3:
                    rows.append([float(v) for v in vals[:3]])
            if not rows and n_pts == 0:
                return np.zeros((0, 3), dtype=np.float64)
            return np.array(rows, dtype=np.float64)

        if data_type == "binary" and n_pts > 0 and fields and sizes and types:
            fmt_map = {"F": ("f", 4), "D": ("d", 8), "I": ("i", 4), "U": ("I", 4)}
            row_fmt = "<"
            for t, s in zip(types, sizes):
                ch, _ = fmt_map.get(t.upper(), ("f", 4))
                # SIZE may be 4 for float; trust SIZE when present
                if s == 8 and t.upper() == "F":
                    ch = "d"
                elif s == 4 and t.upper() == "D":
                    ch = "f"
                row_fmt += ch
            row_size = struct.calcsize(row_fmt)
            body = raw[data_start:]
            xyz_idx = [fields.index(c) for c in ("x", "y", "z") if c in fields]
            if len(xyz_idx) < 3:
                return np.zeros((0, 3), dtype=np.float64)
            pts = []
            for i in range(n_pts):
                vals = struct.unpack_from(row_fmt, body, i * row_size)
                pts.append([vals[j] for j in xyz_idx])
            return np.array(pts, dtype=np.float64)

    except Exception as e:
        print(f"[DataLoader] PCD fallback reader error on {path}: {e}")

    return np.zeros((0, 3), dtype=np.float64)
