cmake_minimum_required(VERSION 3.16)
project(mlio_py VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(pybind11 REQUIRED)
find_package(Eigen3   REQUIRED NO_MODULE)

# pybind11 module named "mlio_core" → Python: import mlio_core
# The C++ static library is "mlio_core_lib" (defined in ../mlio_core)
pybind11_add_module(mlio_core bindings/mlio_bindings.cpp)

target_include_directories(mlio_core PRIVATE
    ${CMAKE_SOURCE_DIR}/mlio_core/include
    ${CMAKE_SOURCE_DIR}/factor_fusion/include
    ${CMAKE_SOURCE_DIR}/factor_fusion/kiss_multi
)

target_link_libraries(mlio_core PRIVATE
    mlio_core_lib
    Eigen3::Eigen
)

# Place the .so next to the Python files for easy import during development
set_target_properties(mlio_core PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/mlio_py/python
)
