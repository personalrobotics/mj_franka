# A program outside this repository's build that uses the installed library:
#   cmake -S examples/downstream -B build-downstream -DCMAKE_PREFIX_PATH=<install prefix>
cmake_minimum_required(VERSION 3.24)
project(mj_franka_downstream LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
find_package(mj_franka 0.1 REQUIRED)
add_executable(hold_and_step main.cpp)
target_link_libraries(hold_and_step PRIVATE mj_franka::mj_franka)
mjf_link_mujoco(hold_and_step)
