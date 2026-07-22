#!/usr/bin/env bash
# MLIO — single entry point for build / replay / visualize, native or Docker.
#
#   ./run.sh              # = ./run.sh viz: build + smoke data + Open3D viz
#   ./run.sh build         # (re)build mlio_core
#   ./run.sh smoke-data     # generate synthetic test dataset
#   ./run.sh replay [args...]  # offline replay (no GUI)
#   ./run.sh viz    [args...]  # Open3D visualizer
#   ./run.sh docker-build
#   ./run.sh docker-replay [args...]
#   ./run.sh docker-viz    [args...]  # needs X11 (`xhost +local:docker`)
#
# Python deps go into .venv/ via `pip install -r requirements.txt` on first use.
# See README.md for configuration and dataset layout.

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="${ROOT_DIR}/build"
PY_DIR="${ROOT_DIR}/mlio_py/python"
VENV_DIR="${ROOT_DIR}/.venv"
SMOKE_DATA_DIR="${ROOT_DIR}/data/smoke_seq"
DEFAULT_PARAMS="${ROOT_DIR}/config/mlio_params.yaml"
DEFAULT_CALIB="${ROOT_DIR}/config/calibration.yaml"
IMAGE_NAME="mlio:latest"

log()  { printf '\033[1;34m[run.sh]\033[0m %s\n' "$*"; }
warn() { printf '\033[1;33m[run.sh]\033[0m %s\n' "$*" >&2; }
die()  { printf '\033[1;31m[run.sh] error:\033[0m %s\n' "$*" >&2; exit 1; }

usage() {
    sed -n '2,14p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
}

PY_BIN="${VENV_DIR}/bin/python3"
PIP_BIN="${VENV_DIR}/bin/pip"

ensure_venv() {
    if [[ ! -x "${PY_BIN}" ]]; then
        log "Creating project-local virtualenv at ${VENV_DIR}"
        python3 -m venv "${VENV_DIR}"
        "${PIP_BIN}" install --quiet --upgrade pip
    fi
}

ensure_python_deps() {
    ensure_venv
    local req="${ROOT_DIR}/requirements.txt"
    local stamp="${VENV_DIR}/.reqs.sha256"
    local current
    current="$(sha256sum "${req}" | cut -d' ' -f1)"
    if [[ ! -f "${stamp}" ]] || [[ "$(cat "${stamp}")" != "${current}" ]]; then
        log "Installing Python deps into .venv/ from requirements.txt"
        "${PIP_BIN}" install --quiet -r "${req}"
        echo "${current}" > "${stamp}"
    fi
}

is_built() {
    compgen -G "${PY_DIR}/mlio_core*.so" > /dev/null 2>&1
}

do_build() {
    log "Configuring + building mlio_core (first run may fetch/build GTSAM)."
    cmake -S "${ROOT_DIR}" -B "${BUILD_DIR}" -DCMAKE_BUILD_TYPE=Release
    cmake --build "${BUILD_DIR}" -j"$(nproc)"
    log "Build complete: $(compgen -G "${PY_DIR}"/mlio_core*.so | head -1)"
}

ensure_built() {
    if ! is_built; then
        log "mlio_core extension not found — building first."
        do_build
    fi
}

ensure_smoke_data() {
    if [[ ! -d "${SMOKE_DATA_DIR}" ]]; then
        log "No smoke-test dataset at ${SMOKE_DATA_DIR} — generating one."
        do_smoke_data
    fi
}

do_smoke_data() {
    ensure_python_deps
    "${PY_BIN}" "${ROOT_DIR}/scripts/generate_smoke_data.py" --out "${SMOKE_DATA_DIR}"
}

default_replay_args() {
    local args=("$@")
    local has_data=0 has_params=0 has_calib=0
    for a in "${args[@]}"; do
        case "$a" in
            --data)   has_data=1 ;;
            --params) has_params=1 ;;
            --calib)  has_calib=1 ;;
        esac
    done
    if [[ $has_data -eq 0 ]]; then
        ensure_smoke_data
        args=(--data "${SMOKE_DATA_DIR}" "${args[@]}")
    fi
    if [[ $has_params -eq 0 ]]; then
        args=(--params "${DEFAULT_PARAMS}" "${args[@]}")
    fi
    if [[ $has_calib -eq 0 ]]; then
        args=(--calib "${DEFAULT_CALIB}" "${args[@]}")
    fi
    printf '%s\n' "${args[@]}"
}

run_replay() {
    ensure_built
    ensure_python_deps
    mapfile -t args < <(default_replay_args "$@")
    log "Running offline replay: ${args[*]}"
    (cd "${PY_DIR}" && "${PY_BIN}" mlio_runner.py "${args[@]}")
}

run_viz() {
    ensure_built
    ensure_python_deps
    mapfile -t args < <(default_replay_args "$@")
    log "Launching Open3D visualizer: ${args[*]}"
    (cd "${PY_DIR}" && "${PY_BIN}" mlio_runner.py --viz "${args[@]}")
}

docker_build() {
    log "Building Docker image ${IMAGE_NAME}"
    docker build -t "${IMAGE_NAME}" "${ROOT_DIR}"
}

ensure_docker_image() {
    if ! docker image inspect "${IMAGE_NAME}" > /dev/null 2>&1; then
        docker_build
    fi
}

docker_replay() {
    ensure_docker_image
    ensure_smoke_data
    mkdir -p "${ROOT_DIR}/results"
    log "Running replay in Docker."
    docker run --rm --user "$(id -u):$(id -g)" \
        -v "${SMOKE_DATA_DIR}:/data:ro" \
        -v "${ROOT_DIR}/results:/results" \
        "${IMAGE_NAME}" --data /data \
            --params /opt/mlio/config/mlio_params.yaml \
            --calib  /opt/mlio/config/calibration.yaml \
            --save   /results/trajectory.csv \
            "$@"
}

docker_viz() {
    ensure_docker_image
    ensure_smoke_data
    [[ -n "${DISPLAY:-}" ]] || die "DISPLAY is not set — run 'xhost +local:docker' first (Linux)."
    log "Running Open3D visualizer in Docker (DISPLAY=${DISPLAY})."
    docker run --rm -e DISPLAY="${DISPLAY}" \
        -v /tmp/.X11-unix:/tmp/.X11-unix \
        -v "${SMOKE_DATA_DIR}:/data:ro" \
        -v "${ROOT_DIR}/config:/opt/mlio/config:ro" \
        "${IMAGE_NAME}" --viz --data /data \
            --params /opt/mlio/config/mlio_params.yaml \
            --calib  /opt/mlio/config/calibration.yaml \
            "$@"
}

cmd="${1:-viz}"
[[ $# -gt 0 ]] && shift || true

case "$cmd" in
    build)          do_build ;;
    smoke-data)     do_smoke_data ;;
    replay)         run_replay "$@" ;;
    viz)            run_viz "$@" ;;
    docker-build)   docker_build ;;
    docker-replay)  docker_replay "$@" ;;
    docker-viz)     docker_viz "$@" ;;
    -h|--help|help) usage ;;
    *) die "unknown command '${cmd}' — run './run.sh help' for usage." ;;
esac
