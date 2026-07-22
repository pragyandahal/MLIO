cmake_minimum_required(VERSION 3.16)
project(mlio_core VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# ---------------------------------------------------------------------------
# Dependencies
# ---------------------------------------------------------------------------
find_package(Eigen3 REQUIRED NO_MODULE)

# See factor_fusion/CMakeLists.txt for why this is guarded: when built as
# part of the top-level project, GTSAM has already been resolved there.
if(NOT TARGET gtsam)
    find_package(GTSAM REQUIRED)
endif()

find_package(PCL REQUIRED COMPONENTS common io)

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

find_package(yaml-cpp REQUIRED)

# factor_fusion must have been configured before this target
# (guaranteed by top-level CMakeLists.txt ordering)

# ---------------------------------------------------------------------------
# Library
# ---------------------------------------------------------------------------
add_library(mlio_core_lib STATIC
    src/CalibLoader.cpp
    src/MLIOConfig.cpp
    src/MLIOEstimator.cpp
)

target_include_directories(mlio_core_lib
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
    PRIVATE
        ${GTSAM_INCLUDE_DIR}
        ${PCL_INCLUDE_DIRS}
)

target_link_libraries(mlio_core_lib
    PUBLIC
        factor_fusion
        Eigen3::Eigen
        gtsam
        gtsam_unstable
        yaml-cpp
        ${PCL_LIBRARIES}
        GeographicLib::GeographicLib
)

# ---------------------------------------------------------------------------
# Install
# ---------------------------------------------------------------------------
install(TARGETS mlio_core_lib
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
)

install(DIRECTORY include/
    DESTINATION include
)
