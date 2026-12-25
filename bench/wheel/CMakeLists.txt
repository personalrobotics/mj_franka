# bench/core_bench.cpp linked against an installed wheel's libmj_franka.a instead of the source
# build (#61): the same program and compiler, only the library's objects differ.
#
#   cmake -S bench/wheel -B build-wheel-bench -DCMAKE_BUILD_TYPE=Release \
#     -DCMAKE_PREFIX_PATH="$(python -c 'import mj_franka; print(mj_franka.get_cmake_dir())')"
cmake_minimum_required(VERSION 3.24)
project(mj_franka_wheel_bench LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(mj_franka 0.5 CONFIG REQUIRED)
include(${CMAKE_CURRENT_LIST_DIR}/../../cmake/eigen.cmake)  # Eigen3::Eigen, as tests/ uses it
add_executable(core_bench ${CMAKE_CURRENT_LIST_DIR}/../core_bench.cpp)
target_link_libraries(core_bench PRIVATE mj_franka::mj_franka Eigen3::Eigen)
target_compile_options(core_bench PRIVATE -ffp-contract=off)
mjf_link_mujoco(core_bench)
# #105's rollout instrument (bench/RELEASE_0_5.md), against the same archive: the native side of
# the Python comparison, so that both sides run the wheel's own library.
add_executable(rollout_bench ${CMAKE_CURRENT_LIST_DIR}/../rollout_bench.cpp)
target_link_libraries(rollout_bench PRIVATE mj_franka::mj_franka Eigen3::Eigen)
target_compile_options(rollout_bench PRIVATE -ffp-contract=off)
mjf_link_mujoco(rollout_bench)
# The task-independent Mpc on the wall clock (bench/mpc_timing.cpp, #102), against the same
# archive: the release candidate's own library, as bench/siddh-final-0-5.sh times it.
add_executable(mpc_timing ${CMAKE_CURRENT_LIST_DIR}/../mpc_timing.cpp)
target_link_libraries(mpc_timing PRIVATE mj_franka::mj_franka)
target_compile_definitions(mpc_timing PRIVATE MJF_PANDA_XML="${mj_franka_PANDA_XML}")
mjf_link_mujoco(mpc_timing)
