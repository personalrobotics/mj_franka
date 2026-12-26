# The Python/native gap study's native side (bench/pygap/README.md), linked against an installed
# wheel's libmj_franka.a, as bench/wheel is, so that both sides run the wheel's objects. #100's
# qualification (Q2) builds only gap_bench; #153's other programs (embed_bench, gap_frozen,
# dl_bench, gap_mxcsr) are at 407a6a3.
#
#   cmake -S bench/pygap -B build-pygap -DCMAKE_BUILD_TYPE=Release -DEIGEN3_INCLUDE_DIR=... \
#     -DCMAKE_PREFIX_PATH="$(python -c 'import mj_franka; print(mj_franka.get_cmake_dir())')"
cmake_minimum_required(VERSION 3.24)
project(mj_franka_pygap LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(mj_franka 0.5 CONFIG REQUIRED)
include(${CMAKE_CURRENT_LIST_DIR}/../../cmake/eigen.cmake)

add_executable(gap_bench gap_bench.cpp)
target_link_libraries(gap_bench PRIVATE mj_franka::mj_franka Eigen3::Eigen)
target_compile_options(gap_bench PRIVATE -ffp-contract=off)
mjf_link_mujoco(gap_bench)
