# syntax=docker/dockerfile:1
#
# MLIO — Multi-LiDAR Inertial Odometry
# =====================================
# Reproducible, dependency-isolated build environment.
#
# All native dependencies that are fiddly to get right on a bare host
# (GTSAM 4.2 + GTSAM_UNSTABLE, an ABI-compatible TBB, PCL, GeographicLib,
# yaml-cpp, pybind11) are pinned and installed here, so `docker build` always
# produces a working image regardless of what is (or isn't) installed on the
# host system. See CMakeLists.txt for the automatic-fallback logic this image
# exercises (GTSAM FetchContent, vendored TBB, etc).
#
# Build:
#   docker build -t mlio:latest .
#
# Run the offline replay CLI against a dataset mounted from the host:
#   docker run --rm \
#       -v /path/to/dataset:/data:ro \
#       -v "$(pwd)/results:/results" \
#       mlio:latest --data /data --save /results/trajectory.csv
#
# Drop into a shell for interactive use:
#   docker run --rm -it --entrypoint bash mlio:latest

ARG UBUNTU_VERSION=22.04
FROM ubuntu:${UBUNTU_VERSION} AS base

ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    PYTHONUNBUFFERED=1 \
    PYTHONDONTWRITEBYTECODE=1

# ---------------------------------------------------------------------------
# System + build dependencies
#
# libgtsam-dev is deliberately NOT installed: Ubuntu 22.04 does not ship a
# GTSAM package at all, and even where a system GTSAM is available it is
# often ABI-mismatched. CMakeLists.txt detects its absence and automatically
# fetches + builds GTSAM 4.2.0 from source instead — this image just needs
# git + a compiler for that to work.
# ---------------------------------------------------------------------------
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update && apt-get install -y --no-install-recommends \
        build-essential \
        cmake \
        ninja-build \
        ccache \
        git \
        ca-certificates \
        pkg-config \
        libeigen3-dev \
        libboost-all-dev \
        libpcl-dev \
        libgeographic-dev \
        libyaml-cpp-dev \
        libtbb-dev \
        python3 \
        python3-dev \
        python3-pip \
        python3-venv \
    && rm -rf /var/lib/apt/lists/*

# pybind11 (headers only) — installed via pip so the exact version is pinned
# independent of the distro's python3-pybind11 package, which can lag.
RUN --mount=type=cache,target=/root/.cache/pip \
    pip3 install --no-cache-dir "pybind11[global]>=2.11"

# ---------------------------------------------------------------------------
# Build the C++ core + Python bindings
#
# Copy just the CMake/C++ sources first (not the pure-Python files below) so
# that editing Python-only code doesn't invalidate this expensive layer
# (GTSAM alone takes several minutes to build from source the first time).
# ---------------------------------------------------------------------------
WORKDIR /opt/mlio

COPY CMakeLists.txt ./
COPY factor_fusion/ ./factor_fusion/
COPY mlio_core/ ./mlio_core/
COPY mlio_py/CMakeLists.txt ./mlio_py/CMakeLists.txt
COPY mlio_py/bindings/ ./mlio_py/bindings/

# The pybind11 extension is emitted straight into mlio_py/python/ (see
# mlio_py/CMakeLists.txt's LIBRARY_OUTPUT_DIRECTORY), i.e. right next to the
# pure-Python files copied below — no install step needed.
#
# NOTE: only /root/.ccache is a cache mount here. build/_deps (GTSAM's
# fetched source + the libgtsam*.so it produces) must NOT be a cache mount —
# cache mounts are not persisted into the final image layer, and this
# project's binaries are dynamically linked against those .so files at
# runtime. They are rebuilt fresh each time the C++ layer is invalidated,
# but ccache still makes that fast after the first build.
RUN --mount=type=cache,target=/root/.ccache \
    cmake -S . -B build -G Ninja \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_C_COMPILER_LAUNCHER=ccache \
        -DCMAKE_CXX_COMPILER_LAUNCHER=ccache \
    && cmake --build build -j"$(nproc)"

# Pure-Python layer + runtime config. Copied after the C++ build so changes
# here don't trigger a GTSAM/factor_fusion rebuild.
COPY mlio_py/python/ ./mlio_py/python/
COPY config/ ./config/
COPY requirements.txt ./

# Open3D / GLFW X11 runtime libs for the native visualizer window.
RUN --mount=type=cache,target=/root/.cache/pip \
    pip3 install --no-cache-dir -r requirements.txt \
    && apt-get update && apt-get install -y --no-install-recommends \
        libgl1 libglu1-mesa \
        libx11-6 libxrandr2 libxinerama1 libxcursor1 libxi6 libxxf86vm1 \
    && rm -rf /var/lib/apt/lists/*

# Make the freshly-built pybind11 extension importable.
ENV PYTHONPATH=/opt/mlio/mlio_py/python

WORKDIR /opt/mlio/mlio_py/python

RUN useradd --create-home --shell /bin/bash mlio && \
    chown -R mlio:mlio /opt/mlio
USER mlio

ENTRYPOINT ["python3", "mlio_runner.py"]
CMD ["--help"]
