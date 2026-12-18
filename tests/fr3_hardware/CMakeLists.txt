# A program outside this repository's build that uses the installed libfranka backend
# (docs/hardware.md, "The FR3 (libfranka 0.21.3)", issue #95). Linux, with libfranka installed:
#   cmake -S . -B build -DMJF_LIBFRANKA=ON -DCMAKE_INSTALL_PREFIX=<prefix>   # then build, install
#   cmake -S tests/fr3_hardware -B build-fr3 -DCMAKE_PREFIX_PATH=<prefix>
#   build-fr3/fr3_consumer <report.json>
cmake_minimum_required(VERSION 3.24)
project(mj_franka_fr3_hardware LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
find_package(mj_franka 0.3 REQUIRED COMPONENTS hardware)

add_executable(fr3_consumer consumer.cpp)
target_link_libraries(fr3_consumer PRIVATE mj_franka::mj_franka_hardware)
# The libfranka this program links, as the package found it: the oracle for the version compiled
# into mj_franka_hardware.
target_compile_definitions(fr3_consumer PRIVATE MJF_LINKED_LIBFRANKA="${Franka_VERSION}")
mjf_link_mujoco(fr3_consumer)
