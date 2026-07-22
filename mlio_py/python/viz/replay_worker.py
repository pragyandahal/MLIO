"""Background replay worker that feeds the estimator and pushes viz updates."""

from __future__ import annotations

import threading
import time
from pathlib import Path
from typing import Optional

from data_loader import DataLoader
from mlio_node import MLIONode

from .viz_bridge import VizBridge


class ReplayWorker(threading.Thread):
    def __init__(
        self,
        data_dir: str | Path,
        params_yaml: str,
        calib_yaml: str,
        lidar_frames: list[str],
        bridge: VizBridge,
        max_measurements: int = 0,
        playback_rate: float = 1.0,
    ) -> None:
        super().__init__(daemon=True, name="mlio-replay")
        self._data_dir = Path(data_dir)
        self._params = params_yaml
        self._calib = calib_yaml
        self._frames = lidar_frames
        self._bridge = bridge
        self._max = max_measurements
        self._rate = max(0.05, float(playback_rate))
        # Do NOT name this `_stop` — that shadows threading.Thread._stop(),
        # which join() calls, and then raises TypeError: 'bool' is not callable.
        self._stop_requested = False

    def request_stop(self) -> None:
        self._stop_requested = True

    def run(self) -> None:
        try:
            loader = DataLoader(self._data_dir, self._frames)
            gt = DataLoader.load_gt_poses(self._data_dir)
            self._bridge.set_ground_truth(gt)

            node = MLIONode(self._params, self._calib)
            node.register_state_callback(self._bridge.push_state)
            node.register_map_callback(self._bridge.push_map)
            node.register_scan_callback(self._bridge.push_scan)

            last_t: Optional[float] = None
            total = 0

            for sensor, timestamp, data in loader.stream():
                if self._stop_requested:
                    break

                if last_t is not None and self._rate > 0:
                    dt = (timestamp - last_t) / self._rate
                    if 0.0 < dt < 0.5:
                        time.sleep(dt)
                last_t = timestamp

                if sensor == "imu":
                    node.feed_imu(timestamp, data.acc, data.gyro)
                    self._bridge.bump_imu()
                elif sensor == "gnss":
                    node.feed_gnss(
                        timestamp, data.lat, data.lon, data.alt, data.cov_xyz
                    )
                else:
                    node.feed_lidar(sensor, timestamp, data.points)

                total += 1
                if self._max > 0 and total >= self._max:
                    break

            self._bridge.mark_done(f"complete · {total} measurements")
        except Exception as exc:  # noqa: BLE001 — surface to UI loop
            self._bridge.mark_failed(str(exc))
