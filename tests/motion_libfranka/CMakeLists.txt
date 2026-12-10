# The joint motion generators' published commands against libfranka 0.9.2's own rate limiter and
# low-pass filter (docs/motion.md, issue #27), on the installed package:
#   cmake -S tests/motion_libfranka -B build-ml -DCMAKE_PREFIX_PATH=<install prefix>
#   build-ml/motion_libfranka
# It compiles only libfranka's src/rate_limiting.cpp and src/lowpass_filter.cpp, from the release
# tarball pinned below (or from an existing checkout: -DFETCHCONTENT_SOURCE_DIR_LIBFRANKA=<dir>).
cmake_minimum_required(VERSION 3.24)
project(mj_franka_motion_libfranka LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
find_package(mj_franka 0.1 REQUIRED)
include(${CMAKE_CURRENT_LIST_DIR}/../../cmake/eigen.cmake)

include(FetchContent)
FetchContent_Declare(libfranka
  URL https://github.com/frankaemika/libfranka/archive/refs/tags/0.9.2.tar.gz
  URL_HASH SHA256=5ddce13810c31b6365c43b22a08c84f4f8ad1c4d778701586e37f8810902a92a
  SOURCE_SUBDIR none)  # sources only: do not run libfranka's own CMake
FetchContent_MakeAvailable(libfranka)

add_executable(motion_libfranka main.cpp ${libfranka_SOURCE_DIR}/src/rate_limiting.cpp
  ${libfranka_SOURCE_DIR}/src/lowpass_filter.cpp)
target_include_directories(motion_libfranka PRIVATE ${libfranka_SOURCE_DIR}/include)
target_link_libraries(motion_libfranka PRIVATE mj_franka::mj_franka Eigen3::Eigen)
target_compile_definitions(motion_libfranka PRIVATE MJF_PANDA_XML="${mj_franka_PANDA_XML}")
# As the library itself is built: no fused multiply-add, here or in libfranka's two files.
target_compile_options(motion_libfranka PRIVATE -ffp-contract=off -fno-fast-math)
mjf_link_mujoco(motion_libfranka)
