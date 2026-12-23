# The Python/native gap study's native programs (bench/pygap/README.md), linked against an
# installed wheel's libmj_franka.a, as bench/wheel is, so that every side runs the wheel's objects.
#
#   cmake -S bench/pygap -B build-pygap -DCMAKE_BUILD_TYPE=Release -DEIGEN3_INCLUDE_DIR=... \
#     -DCMAKE_PREFIX_PATH="$(python -c 'import mj_franka; print(mj_franka.get_cmake_dir())')" \
#     -DPython_ROOT_DIR=<the venv's base Python>
#
# - gap_bench: the sweep's native side.
# - embed_bench: bench/rollout_bench.cpp (main renamed) behind a main that first starts an
#   embedded interpreter and imports the modules MJF_EMBED names (unset: no interpreter).
# - libgap_frozen.so: the same instrument as a shared object, and dl_bench, which loads it with
#   dlopen and runs it; bench/pygap/py_dl.py runs it from a Python process instead.
# - libgap_mxcsr.so: the MXCSR probe for gap_bench.py.
cmake_minimum_required(VERSION 3.24)
project(mj_franka_pygap LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(mj_franka 0.4 CONFIG REQUIRED)
find_package(Python 3.12 COMPONENTS Interpreter Development.Embed REQUIRED)
include(${CMAKE_CURRENT_LIST_DIR}/../../cmake/eigen.cmake)
set(FROZEN ${CMAKE_CURRENT_LIST_DIR}/../rollout_bench.cpp)

add_executable(gap_bench gap_bench.cpp)
target_link_libraries(gap_bench PRIVATE mj_franka::mj_franka Eigen3::Eigen)
target_compile_options(gap_bench PRIVATE -ffp-contract=off)
mjf_link_mujoco(gap_bench)

add_executable(embed_bench embed_main.cpp ${FROZEN})
set_source_files_properties(${FROZEN} PROPERTIES COMPILE_DEFINITIONS main=frozen_main)
target_link_libraries(embed_bench PRIVATE mj_franka::mj_franka Eigen3::Eigen Python::Python)
target_compile_options(embed_bench PRIVATE -ffp-contract=off)
mjf_link_mujoco(embed_bench)

add_library(gap_frozen SHARED ${FROZEN})
target_link_libraries(gap_frozen PRIVATE mj_franka::mj_franka Eigen3::Eigen)
target_compile_options(gap_frozen PRIVATE -ffp-contract=off)
mjf_link_mujoco(gap_frozen)

add_executable(dl_bench dl_main.c)
target_link_libraries(dl_bench PRIVATE ${CMAKE_DL_LIBS})

add_library(gap_mxcsr SHARED mxcsr.c)
