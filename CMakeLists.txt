cmake_minimum_required(VERSION 3.16)
project(mlio_system VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# ---------------------------------------------------------------------------
# System dependencies
# ---------------------------------------------------------------------------
find_package(Eigen3 REQUIRED NO_MODULE)
message(STATUS "Eigen3 version: ${EIGEN3_VERSION_STRING}")

# ---------------------------------------------------------------------------
# GTSAM + GTSAM_UNSTABLE
#
# Prefer a working system install (apt: libgtsam-dev libgtsam-unstable-dev).
# If none is found — or the installed CMake config is broken/incomplete, as
# can happen with stale/partial installs — automatically download and build
# GTSAM from source instead, so `cmake .. && make` works out of the box with
# no manual GTSAM setup required. This only runs once; the build is cached
# under build/_deps/gtsam-*.
# ---------------------------------------------------------------------------
option(MLIO_FORCE_FETCH_GTSAM "Always build GTSAM from source instead of using a system install" OFF)

set(GTSAM_READY FALSE)
if(NOT MLIO_FORCE_FETCH_GTSAM)
    find_package(GTSAM CONFIG QUIET)
    find_package(GTSAM_UNSTABLE CONFIG QUIET)
    if(GTSAM_FOUND AND GTSAM_UNSTABLE_FOUND AND TARGET gtsam AND TARGET gtsam_unstable)
        set(GTSAM_READY TRUE)
        message(STATUS "Using system GTSAM ${GTSAM_VERSION} (found via find_package)")
    else()
        message(STATUS "System GTSAM not found (or incomplete) — will fetch and build from source")
    endif()
endif()

if(NOT GTSAM_READY)
    include(FetchContent)

    # Configure GTSAM's own build options before pulling it in.
    set(GTSAM_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(GTSAM_BUILD_EXAMPLES_ALWAYS OFF CACHE BOOL "" FORCE)
    set(GTSAM_BUILD_TIMING_ALWAYS OFF CACHE BOOL "" FORCE)
    set(GTSAM_BUILD_DOCS OFF CACHE BOOL "" FORCE)
    set(GTSAM_BUILD_PYTHON OFF CACHE BOOL "" FORCE)
    set(GTSAM_INSTALL_MATLAB_TOOLBOX OFF CACHE BOOL "" FORCE)
    set(GTSAM_BUILD_UNSTABLE ON CACHE BOOL "" FORCE)
    set(GTSAM_UNSTABLE_AVAILABLE ON CACHE BOOL "" FORCE)
    set(GTSAM_USE_SYSTEM_EIGEN ON CACHE BOOL "" FORCE)
    set(GTSAM_BUILD_WITH_MARCH_NATIVE OFF CACHE BOOL "" FORCE)
    # Modern oneTBB (2021+) removed the tbb::task API that older GTSAM
    # releases use for its optional TBB-based allocator, which causes
    # "undefined symbol" failures at runtime. Building GTSAM without TBB
    # avoids that ABI mismatch entirely; it only disables an optional
    # internal allocator optimization, not any functionality this project uses.
    set(GTSAM_WITH_TBB OFF CACHE BOOL "" FORCE)

    FetchContent_Declare(
        gtsam
        GIT_REPOSITORY https://github.com/borglab/gtsam.git
        GIT_TAG        4.2.0
        GIT_SHALLOW    TRUE
    )

    message(STATUS "Fetching GTSAM 4.2.0 from source — this can take several minutes the first time.")
    FetchContent_MakeAvailable(gtsam)

    # gtsam/gtsam_unstable are now real in-tree targets; downstream
    # CMakeLists.txt files just link against them like any other target.
    set(GTSAM_INCLUDE_DIR "${gtsam_SOURCE_DIR}" "${gtsam_BINARY_DIR}")
    set(GTSAM_VERSION "4.2.0 (built from source)")
    set(GTSAM_READY TRUE)
endif()
message(STATUS "GTSAM version: ${GTSAM_VERSION}")

# NOTE: PCL, GeographicLib, and yaml-cpp are intentionally *not* resolved
# here. factor_fusion/CMakeLists.txt and mlio_core/CMakeLists.txt each
# resolve what they need themselves (so they also build standalone). Finding
# PCL at this level would be redundant and, worse, actively harmful: PCL
# pulls in VTK, which does its own find_package(TBB) — see the TBB note in
# factor_fusion/CMakeLists.txt for why that ordering matters.

# ---------------------------------------------------------------------------
# TBB
#
# kiss_multi (pulled in by factor_fusion) resolves its own TBB dependency
# (see factor_fusion/3rdparty/find_dependencies.cmake) and defaults to
# USE_SYSTEM_TBB=ON. Modern oneTBB (2021+, what ships on current
# Ubuntu/Debian) dropped the internal tbb::task-based implementation that
# kiss_multi's range-based parallel_for / parallel_reduce calls rely on. It
# links fine but fails at *import* time with "undefined symbol:
# _ZN3tbb4task13note_affinityEt". Default to the project's own
# vendored/bundled TBB instead, which remains ABI-compatible. Pass
# -DUSE_SYSTEM_TBB=ON explicitly if your system TBB is known to work (e.g. an
# older TBB 2020.x release).
# ---------------------------------------------------------------------------
set(USE_SYSTEM_TBB OFF CACHE BOOL "Use system pre-installed oneAPI/TBB")

# ---------------------------------------------------------------------------
# Sub-projects
# ---------------------------------------------------------------------------
add_subdirectory(factor_fusion)
add_subdirectory(mlio_core)

# pybind11 bindings are optional
find_package(pybind11 QUIET)
if(pybind11_FOUND)
    message(STATUS "pybind11 found — building Python bindings (mlio_py)")
    add_subdirectory(mlio_py)
else()
    message(WARNING
        "pybind11 not found — mlio_py Python bindings will NOT be built.\n"
        "Install with:  pip install pybind11   or   apt install python3-pybind11")
endif()
