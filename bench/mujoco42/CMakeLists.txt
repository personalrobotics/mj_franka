# #154: #105's rollout instrument and this study's added units, linked against an installed
# mj-franka wheel's own archive and the MuJoCo wheel beside it (bench/mujoco42/PROTOCOL.md). One
# source for both arms; only the wheel differs.
#
#   cmake -S bench/mujoco42 -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
#     -DCMAKE_PREFIX_PATH="$(python -I -c 'import mj_franka; print(mj_franka.get_cmake_dir())')"
cmake_minimum_required(VERSION 3.24)
project(mj_franka_mujoco42_study LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(mj_franka 0.4 CONFIG REQUIRED)
include(${CMAKE_CURRENT_LIST_DIR}/../../cmake/eigen.cmake)
foreach(t rollout_bench study_bench)
  if(t STREQUAL rollout_bench)
    add_executable(${t} ${CMAKE_CURRENT_LIST_DIR}/../rollout_bench.cpp)
  else()
    add_executable(${t} ${CMAKE_CURRENT_LIST_DIR}/study_bench.cpp)
  endif()
  target_link_libraries(${t} PRIVATE mj_franka::mj_franka Eigen3::Eigen)
  target_compile_options(${t} PRIVATE -ffp-contract=off)
  mjf_link_mujoco(${t})
endforeach()
