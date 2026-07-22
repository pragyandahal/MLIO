# MLIO — Multi-LiDAR Inertial Odometry

Real-time state estimation via GTSAM factor graphs, fusing multiple LiDARs,
IMU, and optional GNSS. Paper implementation of **MLIO**, with a multi-LiDAR
variant of [KISS-ICP](https://github.com/PRBonn/kiss-icp) as the front-end.

Standalone C++ core (`mlio_core`) + Python interface (`mlio_py`) for offline
replay from CSV/PCD — no ROS.

---

## Quick Start

```bash
./run.sh              # build + smoke data + Open3D visualizer
./run.sh replay        # offline replay (no GUI)
./run.sh viz --rate 2  # visualizer
./run.sh build         # rebuild mlio_core
./run.sh smoke-data    # regenerate synthetic dataset

./run.sh docker-build
./run.sh docker-replay
./run.sh docker-viz    # needs `xhost +local:docker` on Linux
```

Defaults to `data/smoke_seq` + `config/mlio_params.yaml` /
`config/calibration.yaml` when `--data` / `--params` / `--calib` are omitted.
Python deps install into `.venv/` from `requirements.txt` on first use.

---

## Overview

| Sensor | Role |
|---|---|
| **IMU** | High-rate preintegration (GTSAM) |
| **Multiple LiDARs** | Scan-to-map odometry via `kiss_multi` |
| **GNSS** *(optional)* | Position / heading / pitch factors (GeographicLib ENU) |
| **Kinematic** *(optional)* | Wheel-speed / steering factors |

Backend: GTSAM `IncrementalFixedLagSmoother` (or ISAM2) on a background thread.
Sensor modes are switched via YAML — no code changes.

---

## Architecture

```
CSV/PCD  →  DataLoader  →  MLIOEstimator (feedImu / feedLidar / feedGnss)
                              │
                              ├─ kiss_multi (per-lidar registration + local map)
                              └─ factor_fusion (GTSAM fixed-lag graph)
                                    │
                                    └─ onState / onLocalMap / onScan  →  Python
```

```
mlio::MLIOEstimator  →  factor_fusion::CoreInterface  →  Core
```

---

## Repository Structure

```
MLIO/
├── CMakeLists.txt / run.sh / Dockerfile / requirements.txt
├── config/
│   ├── mlio_params.yaml      # sensors, IMU, graph, KISS-ICP, GNSS
│   └── calibration.yaml      # static extrinsics
├── scripts/generate_smoke_data.py
├── mlio_core/                # C++ estimator (DataTypes, MLIOEstimator, …)
├── factor_fusion/            # GTSAM core + vendored kiss_multi
└── mlio_py/
    ├── bindings/             # pybind11 → mlio_core.*.so
    └── python/
        ├── data_loader.py / sensor_buffers.py / mlio_node.py / mlio_runner.py
        └── viz/              # Open3D visualizer
```

---

## Dependencies

**System (Ubuntu):** CMake ≥ 3.16, Eigen3, PCL, GeographicLib, yaml-cpp, Boost,
pybind11. GTSAM 4.2 is auto-fetched if missing. TBB is vendored by default
(`-DUSE_SYSTEM_TBB=ON` to override).

**Python** (`requirements.txt`): `numpy`, `scipy`, `PyYAML`, `open3d`, plus
`scikit-learn` / `numexpr` for Open3D.ml compatibility.

```bash
sudo apt install build-essential cmake git \
  libeigen3-dev libboost-all-dev libpcl-dev \
  libgeographic-dev libyaml-cpp-dev libtbb-dev
pip install "pybind11[global]"   # or: apt install python3-pybind11

cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
# or simply: ./run.sh build
```

**Docker:** `docker build -t mlio:latest .` — isolated Ubuntu 22.04 + GTSAM.
See `./run.sh docker-*` or `docker-compose.yml`.

---

## Configuration

### `config/mlio_params.yaml`

Sensor flags (`using_gnss`, `using_lidar_odo`, `using_kine`), IMU noise,
GTSAM smoother settings, LiDAR / GNSS / KISS-ICP parameters. See comments in
the file.

### `config/calibration.yaml`

Extrinsics as `[x, y, z, roll, pitch, yaw]` (m, rad) — sensor → IMU:

```yaml
lidars:
  - frame: lidar_front
    T_imu_lidar: [1.925, 0.0, 0.55,  0.0, 0.139, 0.0]
gnss:
  frame: gnss
  T_imu_gnss: [0.0, 0.0, 2.6,  0.0, 0.0, 0.0]
```

Set `kiss.num_lidars` to match the number of lidar entries.

---

## Running

### Dataset layout

```
dataset/
├── imu.csv                   # timestamp_s, ax, ay, az, wx, wy, wz
├── gt_poses.csv              # optional: timestamp_s, x, y, z, qw, qx, qy, qz
├── gnss.csv                  # optional
├── lidar_front/
│   ├── timestamps.csv
│   └── 000000.pcd …
└── lidar_rear/ …
```

```bash
./run.sh replay --data /path/to/dataset --save results/traj.csv
# or:
cd mlio_py/python && python mlio_runner.py \
  --data /path/to/dataset \
  --params ../../config/mlio_params.yaml \
  --calib  ../../config/calibration.yaml \
  --save   ../../results/traj.csv
```

### Python API

```python
from mlio_runner import MLIORunner

runner = MLIORunner("data/", "config/mlio_params.yaml", "config/calibration.yaml")
runner.register_state_callback(lambda s: print(s["timestamp"], s["T_odom_imu"][:3, 3]))
runner.run()
runner.save_trajectory("results/traj.csv")
```

### Open3D visualizer

Shows local map, registered scan, IMU-predicted vs GTSAM-optimized poses,
and ground-truth trajectory (magenta) when `gt_poses.csv` is present.
Mouse: drag rotate, scroll zoom, ctrl+drag pan.

```bash
./run.sh viz --rate 2.0
```

---

## Extending

- **Extra LiDAR:** add an entry under `lidars:` in `calibration.yaml` and set
  `kiss.num_lidars`.
- **GNSS:** `sensors.using_gnss: true`, set ENU origin, provide `gnss.csv`.
- **Custom factors:** add under `factor_fusion/include/factor_fusion/factors/`.

---

## License

Core: **BSD**. Vendored `kiss_multi`: **MIT** (Vizzo et al., 2023).
