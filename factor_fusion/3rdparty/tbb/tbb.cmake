# MIT License
#
# Copyright (c) 2022 Ignacio Vizzo, Tiziano Guadagnino, Benedikt Mersch, Cyrill
# Stachniss.
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.
# TODO(Nacho): Use mainstream repo from OneAPI instead of my own fork
include(ExternalProject)

ExternalProject_Add(
  external_tbb
  PREFIX tbb
  URL https://github.com/nachovizzo/tbb/archive/refs/tags/tbbstatic.tar.gz
  URL_HASH SHA256=db5ede77c4bd10ad12fab11ed38b7e8cf80aba85db16a57514073c383e6c8630
  UPDATE_COMMAND ""
  CMAKE_ARGS -DCMAKE_INSTALL_PREFIX=<INSTALL_DIR>
             ${ExternalProject_CMAKE_ARGS}
             ${ExternalProject_CMAKE_CXX_FLAGS}
             # custom flags
             -DTBB_BUILD_TBBMALLOC=ON
             -DTBB_BUILD_SHARED=OFF
             -DTBB_BUILD_STATIC=ON
             -DTBB_BUILD_TESTS=OFF)

# Simulate importing TBB::tbb for OpenVDBHelper target
ExternalProject_Get_Property(external_tbb INSTALL_DIR)
set(TBB_ROOT ${INSTALL_DIR} CACHE INTERNAL "TBB_ROOT Install directory")
add_library(TBBHelper INTERFACE)
add_dependencies(TBBHelper external_tbb)
target_include_directories(TBBHelper INTERFACE ${INSTALL_DIR}/include)
target_link_directories(TBBHelper INTERFACE ${INSTALL_DIR}/lib)
target_link_libraries(TBBHelper INTERFACE tbb)
add_library(TBB::tbb ALIAS TBBHelper)

# Some downstream find_package(TBB) calls (e.g. VTK's, pulled in transitively
# through PCL) hard-error with "Some (but not all) targets in this export set
# were already defined" unless TBB::tbb, TBB::tbbmalloc, and
# TBB::tbbmalloc_proxy are *all* pre-defined together. Provide the other two
# as well so those downstream lookups silently reuse this vendored TBB instead
# of trying to (re-)resolve a possibly ABI-incompatible system TBB.
add_library(TBBMallocHelper INTERFACE)
add_dependencies(TBBMallocHelper external_tbb)
target_include_directories(TBBMallocHelper INTERFACE ${INSTALL_DIR}/include)
target_link_directories(TBBMallocHelper INTERFACE ${INSTALL_DIR}/lib)
target_link_libraries(TBBMallocHelper INTERFACE tbbmalloc)
add_library(TBB::tbbmalloc ALIAS TBBMallocHelper)

add_library(TBBMallocProxyHelper INTERFACE)
add_dependencies(TBBMallocProxyHelper external_tbb)
target_include_directories(TBBMallocProxyHelper INTERFACE ${INSTALL_DIR}/include)
target_link_directories(TBBMallocProxyHelper INTERFACE ${INSTALL_DIR}/lib)
target_link_libraries(TBBMallocProxyHelper INTERFACE tbbmalloc_proxy tbbmalloc)
add_library(TBB::tbbmalloc_proxy ALIAS TBBMallocProxyHelper)
