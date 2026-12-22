# A program outside this repository's build that uses the installed libfranka backend
# (docs/hardware.md, "The FR3 (libfranka 0.21.3)", issue #95). Linux, with libfranka installed:
#   cmake -S . -B build -DMJF_LIBFRANKA=ON -DCMAKE_INSTALL_PREFIX=<prefix>   # then build, install
#   cmake -S tests/fr3_hardware -B build-fr3 -DCMAKE_PREFIX_PATH=<prefix>
#   build-fr3/fr3_consumer <report.json>
cmake_minimum_required(VERSION 3.24)
project(mj_franka_fr3_hardware LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
find_package(mj_franka 0.4 REQUIRED COMPONENTS hardware)

add_executable(fr3_consumer consumer.cpp)
target_link_libraries(fr3_consumer PRIVATE mj_franka::mj_franka_hardware)
# The libfranka this program links, as the package found it: the oracle for the version compiled
# into mj_franka_hardware.
target_compile_definitions(fr3_consumer PRIVATE MJF_LINKED_LIBFRANKA="${Franka_VERSION}")
mjf_link_mujoco(fr3_consumer)

# The FR3 fixtures (tests/data/fr3_hw) replayed with libfranka's own franka::Model, built from the
# pinned release's test/fr3.urdf (P2):
#   build-fr3/fr3_model tests/data/fr3_hw build-fr3/_deps/libfranka_src-src/test/fr3.urdf <report.json>
include(${CMAKE_CURRENT_LIST_DIR}/../../cmake/eigen.cmake)
include(FetchContent)
FetchContent_Declare(libfranka_src
  URL https://github.com/frankarobotics/libfranka/archive/refs/tags/0.21.3.tar.gz
  URL_HASH SHA256=6c89ecae9809afb5d4fe932a54bc24c8c9ce673c4c85186bd8d56e7ce1ebf4c0
  SOURCE_SUBDIR none)  # test/fr3.urdf only
FetchContent_MakeAvailable(libfranka_src)
add_executable(fr3_model model.cpp)
target_include_directories(fr3_model PRIVATE ${CMAKE_CURRENT_LIST_DIR}/../../src
  ${CMAKE_CURRENT_LIST_DIR}/../franka_adapters)
target_link_libraries(fr3_model PRIVATE mj_franka::mj_franka Franka::Franka Eigen3::Eigen)
target_compile_options(fr3_model PRIVATE -ffp-contract=off -fno-fast-math)
mjf_link_mujoco(fr3_model)

# The end-to-end client (P3): FrankaRobot against an FR3 served by mj_franka.fci_franky_sim,
# driven by e2e.py:
#   python tests/fr3_hardware/e2e.py build-fr3/fr3_e2e <report.json>
add_executable(fr3_e2e e2e.cpp)
target_include_directories(fr3_e2e PRIVATE ${CMAKE_CURRENT_LIST_DIR}/../../src
  ${CMAKE_CURRENT_LIST_DIR}/../franka_adapters)
target_link_libraries(fr3_e2e PRIVATE mj_franka::mj_franka_hardware Eigen3::Eigen)
target_compile_options(fr3_e2e PRIVATE -ffp-contract=off -fno-fast-math)
mjf_link_mujoco(fr3_e2e)

# A motion generator with an external torque through libfranka 0.21.3's public API alone (#97),
# against an FR3 served by mj_franka.fci_franky_sim, driven by tests/test_fci_franky_sim_combined.py:
#   build-fr3/fci_combined_client <host> <out.json> fr3
add_executable(fci_combined_client ${CMAKE_CURRENT_LIST_DIR}/../fci_combined_client.cpp)
target_link_libraries(fci_combined_client PRIVATE Franka::Franka)
