cmake_minimum_required(VERSION 3.24)
project(mj_franka VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(MJF_TESTS "Build the tests and benchmarks" ON)
option(MJF_PYTHON "Build the Python extension" OFF)
option(MJF_LIBFRANKA "Build the libfranka backend (mj_franka_hardware); needs libfranka" OFF)

include(cmake/mujoco.cmake)  # mujoco::mujoco
include(cmake/eigen.cmake)   # Eigen3::Eigen (build only)

add_library(mj_franka src/model.cpp src/controller.cpp src/pool.cpp src/checkpoint.cpp
  src/hardware.cpp src/motion.cpp src/motion_session.cpp src/cartesian_motion.cpp
  src/cartesian_session.cpp src/torque.cpp src/impedance.cpp src/torque_law.cpp src/mpc.cpp
  src/torque_session.cpp)
add_library(mj_franka::mj_franka ALIAS mj_franka)
target_include_directories(mj_franka PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(mj_franka PUBLIC mujoco::mujoco PRIVATE $<BUILD_INTERFACE:Eigen3::Eigen>)
find_package(Threads REQUIRED)
target_link_libraries(mj_franka PUBLIC Threads::Threads)
# Bitwise reproducibility of the controller's arithmetic (docs/contract.md): never contract a*b+c
# into a fused multiply-add, never reassociate. Private: it governs this library's own code.
target_compile_options(mj_franka PRIVATE -ffp-contract=off -fno-fast-math)
set_target_properties(mj_franka PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The C++ package (headers, library, CMake config); a Python wheel ships only the extension.
if(NOT SKBUILD)
  include(GNUInstallDirs)
  include(CMakePackageConfigHelpers)
  install(TARGETS mj_franka EXPORT mj_franka-targets)
  install(DIRECTORY include/mj_franka DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
  # The packaged robot models (python/mj_franka/models), for C++ programs: mj_franka_PANDA_XML
  # and mj_franka_FR3_XML.
  set(MJF_MODELS_DIR ${CMAKE_INSTALL_DATADIR}/mj_franka/models)
  install(DIRECTORY python/mj_franka/models/panda python/mj_franka/models/fr3
    DESTINATION ${MJF_MODELS_DIR})
  install(EXPORT mj_franka-targets NAMESPACE mj_franka:: DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/mj_franka)
  configure_package_config_file(cmake/mj_franka-config.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/mj_franka-config.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/mj_franka
    PATH_VARS MJF_MODELS_DIR)
  write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/mj_franka-config-version.cmake
    COMPATIBILITY SameMinorVersion)
  install(FILES ${CMAKE_CURRENT_BINARY_DIR}/mj_franka-config.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/mj_franka-config-version.cmake
    cmake/mujoco.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/mj_franka)
endif()

# The real robot (docs/hardware.md): a separate library, so mj_franka never needs libfranka.
if(MJF_LIBFRANKA)
  find_package(Franka 0.9 REQUIRED)
  add_library(mj_franka_hardware src/franka_io.cpp)
  add_library(mj_franka::mj_franka_hardware ALIAS mj_franka_hardware)
  target_link_libraries(mj_franka_hardware PUBLIC mj_franka Franka::Franka)
  target_compile_definitions(mj_franka_hardware PRIVATE MJF_LIBFRANKA_VERSION="${Franka_VERSION}")
  target_compile_options(mj_franka_hardware PRIVATE -ffp-contract=off -fno-fast-math)
  message(STATUS "mj_franka_hardware: libfranka ${Franka_VERSION}")
  # The guide's timed-target example with --hardware (docs/guide.md); never run by the build.
  add_executable(timed_targets_franka examples/downstream/timed_targets.cpp)
  target_link_libraries(timed_targets_franka PRIVATE mj_franka_hardware)
  target_compile_definitions(timed_targets_franka PRIVATE MJF_WITH_FRANKA
    MJF_PANDA_XML="${CMAKE_CURRENT_SOURCE_DIR}/python/mj_franka/models/panda/panda.xml")
  mjf_link_mujoco(timed_targets_franka)
  # The guide's joint motion example with --hardware (docs/guide.md); never run by the build.
  add_executable(joint_motion_franka examples/downstream/joint_motion.cpp)
  target_link_libraries(joint_motion_franka PRIVATE mj_franka_hardware)
  target_compile_definitions(joint_motion_franka PRIVATE MJF_WITH_FRANKA
    MJF_PANDA_XML="${CMAKE_CURRENT_SOURCE_DIR}/python/mj_franka/models/panda/panda.xml")
  mjf_link_mujoco(joint_motion_franka)
  # The Cartesian motion example with --hardware (docs/hardware.md); never run by the build.
  add_executable(cartesian_motion_franka examples/downstream/cartesian_motion.cpp)
  target_link_libraries(cartesian_motion_franka PRIVATE mj_franka_hardware)
  target_compile_definitions(cartesian_motion_franka PRIVATE MJF_WITH_FRANKA
    MJF_PANDA_XML="${CMAKE_CURRENT_SOURCE_DIR}/python/mj_franka/models/panda/panda.xml")
  mjf_link_mujoco(cartesian_motion_franka)
  # The torque law example with --hardware (docs/hardware.md); never run by the build.
  add_executable(torque_law_franka examples/downstream/torque_law.cpp)
  target_link_libraries(torque_law_franka PRIVATE mj_franka_hardware)
  target_compile_definitions(torque_law_franka PRIVATE MJF_WITH_FRANKA
    MJF_PANDA_XML="${CMAKE_CURRENT_SOURCE_DIR}/python/mj_franka/models/panda/panda.xml")
  mjf_link_mujoco(torque_law_franka)
endif()

if(MJF_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
if(MJF_PYTHON)
  add_subdirectory(python)
endif()
