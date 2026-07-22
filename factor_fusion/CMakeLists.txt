cmake_minimum_required(VERSION 3.16)
project(factor_fusion VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# ---------------------------------------------------------------------------
# Dependencies (all found by top-level or re-found here when built standalone)
# ---------------------------------------------------------------------------
find_package(Eigen3 REQUIRED NO_MODULE)

# When built as part of the top-level mlio_system project, GTSAM is already
# resolved there (either via find_package or FetchContent) and the `gtsam` /
# `gtsam_unstable` targets already exist. Only resolve it here when building
# this sub-project standalone.
if(NOT TARGET gtsam OR NOT TARGET gtsam_unstable)
    find_package(GTSAM REQUIRED)
    find_package(GTSAM_UNSTABLE REQUIRED)
endif()

# Third-party headers bundled in the repo (tsl::robin_map, TBB, Eigen fallback).
# This MUST run before find_package(PCL) below: PCL pulls in VTK, which does
# its own find_package(TBB) internally. If that runs first, it silently
# claims the TBB::tbb target using the system TBB before kiss_multi's own
# (ABI-compatible) vendored TBB gets a chance to register — see
# 3rdparty/tbb/tbb.cmake for the full explanation.
include(3rdparty/find_dependencies.cmake)

# kiss_multi compiler feature flags
include(kiss_multi/cmake/CompilerOptions.cmake)

# ---------------------------------------------------------------------------
# kiss_multi sub-library (vendored KISS-ICP, MIT licensed)
# ---------------------------------------------------------------------------
add_subdirectory(kiss_multi)

find_package(PCL REQUIRED COMPONENTS common)

# See top-level CMakeLists.txt for why this is needed on some distros.
find_path(GeographicLib_CMAKE_MODULE_DIR FindGeographicLib.cmake
    PATHS /usr/share/cmake/geographiclib
          /usr/lib/cmake/GeographicLib
          /usr/local/share/cmake/geographiclib
)
if(GeographicLib_CMAKE_MODULE_DIR)
    list(APPEND CMAKE_MODULE_PATH ${GeographicLib_CMAKE_MODULE_DIR})
endif()
find_package(GeographicLib REQUIRED)

# See top-level CMakeLists.txt: synthesize the imported target if the distro
# package only ships the legacy Find module.
if(NOT TARGET GeographicLib::GeographicLib)
    add_library(GeographicLib::GeographicLib UNKNOWN IMPORTED)
    set_target_properties(GeographicLib::GeographicLib PROPERTIES
        IMPORTED_LOCATION "${GeographicLib_LIBRARIES}"
        INTERFACE_INCLUDE_DIRECTORIES "${GeographicLib_INCLUDE_DIRS}"
    )
endif()

# ---------------------------------------------------------------------------
# factor_fusion library
# ---------------------------------------------------------------------------
file(GLOB common_lib "lib/*.cpp")

add_library(factor_fusion STATIC
    src/lib/CoreInterface.cpp
    src/lib/Core.cpp
    src/lib/ImuAnalyzer.cpp
    src/lib/UseGnss.cpp
    src/lib/GnssUtils.cpp
    src/lib/DynaCore.cpp
    src/lib/DynaCore5.cpp
    ${common_lib}
)

target_include_directories(factor_fusion
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/lib>
        $<INSTALL_INTERFACE:include>
    PRIVATE
        ${GTSAM_INCLUDE_DIR}
        ${PCL_INCLUDE_DIRS}
)

target_link_libraries(factor_fusion
    PUBLIC
        Eigen3::Eigen
        gtsam
        gtsam_unstable
        kiss_multi::pipeline
        ${PCL_LIBRARIES}
        GeographicLib::GeographicLib
)

# ---------------------------------------------------------------------------
# Install rules
# ---------------------------------------------------------------------------
install(TARGETS factor_fusion
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
)

install(DIRECTORY include/
    DESTINATION include
)
