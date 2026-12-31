cmake_minimum_required(VERSION 3.24)
project(mj_franka VERSION 0.6.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(MJF_TESTS "Build the tests and benchmarks" ON)
option(MJF_PYTHON "Build the Python extension" OFF)
option(MJF_LIBFRANKA "Build the libfranka backend (mj_franka_hardware); needs libfranka" OFF)

# Where the headers install: the prefix's include/, or the wheel's mj_franka/cpp/include.
if(SKBUILD)
  set(MJF_INSTALL_INCLUDEDIR mj_franka/cpp/include)
else()
  set(MJF_INSTALL_INCLUDEDIR include)
endif()

include(cmake/mujoco.cmake)  # mujoco::mujoco
include(cmake/eigen.cmake)   # Eigen3::Eigen (build only)

# Static, whatever BUILD_SHARED_LIBS says: the wheel ships this archive beside the Python
# extension built from the same objects (docs/cpp.md), and each consumer links its own copy.
add_library(mj_franka STATIC src/model.cpp src/controller.cpp src/pool.cpp src/checkpoint.cpp
  src/hardware.cpp src/motion.cpp src/motion_session.cpp src/cartesian_motion.cpp
  src/cartesian_session.cpp src/torque.cpp src/impedance.cpp src/torque_law.cpp src/mpc.cpp
  src/mpc_loop.cpp src/torque_session.cpp src/joint_impedance.cpp src/internal_impedance.cpp
  src/kernels.cpp src/outcome.cpp src/select.cpp src/terminate.cpp src/trace_rows.cpp
  src/config_checks.cpp)
add_library(mj_franka::mj_franka ALIAS mj_franka)
target_include_directories(mj_franka PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/include>
  $<INSTALL_INTERFACE:${MJF_INSTALL_INCLUDEDIR}>)
target_link_libraries(mj_franka PUBLIC mujoco::mujoco PRIVATE $<BUILD_INTERFACE:Eigen3::Eigen>)
find_package(Threads REQUIRED)
target_link_libraries(mj_franka PUBLIC Threads::Threads)
# Bitwise reproducibility of the controller's arithmetic (docs/contract.md): never contract a*b+c
# into a fused multiply-add, never reassociate. Private: it governs this library's own code.
target_compile_options(mj_franka PRIVATE -ffp-contract=off -fno-fast-math)
set_target_properties(mj_franka PROPERTIES POSITION_INDEPENDENT_CODE ON)

# mj_franka/build_config.hpp: how the library was built, and the standard library ABI that
# mj_franka/abi.hpp holds every program that includes the headers to (docs/cpp.md).
include(CheckCXXSourceCompiles)
check_cxx_source_compiles("#include <cstddef>
#if !defined(__GLIBCXX__) || _GLIBCXX_USE_CXX11_ABI != 1
#error not libstdc++ with the new ABI
#endif
int main() {}" MJF_GLIBCXX_ABI_1)
check_cxx_source_compiles("#include <cstddef>
#if !defined(__GLIBCXX__) || _GLIBCXX_USE_CXX11_ABI != 0
#error not libstdc++ with the old ABI
#endif
int main() {}" MJF_GLIBCXX_ABI_0)
if(MJF_GLIBCXX_ABI_1)
  set(MJF_GLIBCXX_ABI 1)
elseif(MJF_GLIBCXX_ABI_0)
  set(MJF_GLIBCXX_ABI 0)
else()
  set(MJF_GLIBCXX_ABI -1)
endif()
string(TOUPPER "${CMAKE_BUILD_TYPE}" _mjf_bt)
string(STRIP "${CMAKE_CXX_FLAGS} ${CMAKE_CXX_FLAGS_${_mjf_bt}} -ffp-contract=off -fno-fast-math"
  MJF_BUILD_CXX_FLAGS)
configure_file(cmake/build_config.hpp.in
  ${CMAKE_CURRENT_BINARY_DIR}/include/mj_franka/build_config.hpp @ONLY)

# libfranka, for the hardware backend below; found here so the package config can name it.
if(MJF_LIBFRANKA)
  # Exactly the libfranka releases the backend is qualified against (docs/hardware.md, "The FR3
  # (libfranka 0.21.3)"): 0.9.2 for the Panda (robot server 5), 0.21.3 for the FR3 (robot server
  # 10). Franka's own version file accepts any 0.x release for a 0.x request, so check here.
  find_package(Franka REQUIRED)
  set(MJF_LIBFRANKA_SUPPORTED 0.9.2 0.21.3)
  if(NOT Franka_VERSION IN_LIST MJF_LIBFRANKA_SUPPORTED)
    message(FATAL_ERROR "mj_franka_hardware: libfranka ${Franka_VERSION} (Franka_DIR=${Franka_DIR}) "
      "is not supported; it builds only against libfranka 0.9.2 (the Panda) or 0.21.3 (the FR3)")
  endif()
endif()

# The C++ package: headers, the static library, the CMake config and the robot models. A standalone
# `cmake --install` puts it under the prefix; a wheel (scikit-build) puts it in the package,
# mj_franka/cpp/, beside the models the package already holds, and its config resolves MuJoCo
# from the mujoco wheel next to it (docs/cpp.md).
include(CMakePackageConfigHelpers)
if(SKBUILD)
  set(MJF_WHEEL ON)
  set(MJF_INSTALL_LIBDIR mj_franka/cpp/lib)
  set(MJF_MODELS_DIR mj_franka/models)
else()
  include(GNUInstallDirs)
  set(MJF_WHEEL OFF)
  set(MJF_INSTALL_LIBDIR ${CMAKE_INSTALL_LIBDIR})
  set(MJF_MODELS_DIR ${CMAKE_INSTALL_DATADIR}/mj_franka/models)
  install(DIRECTORY python/mj_franka/models/panda python/mj_franka/models/fr3
    DESTINATION ${MJF_MODELS_DIR})
endif()
set(MJF_CMAKE_DIR ${MJF_INSTALL_LIBDIR}/cmake/mj_franka)
install(TARGETS mj_franka EXPORT mj_franka-targets ARCHIVE DESTINATION ${MJF_INSTALL_LIBDIR})
install(DIRECTORY include/mj_franka ${CMAKE_CURRENT_BINARY_DIR}/include/mj_franka
  DESTINATION ${MJF_INSTALL_INCLUDEDIR})
install(EXPORT mj_franka-targets NAMESPACE mj_franka:: DESTINATION ${MJF_CMAKE_DIR})
configure_package_config_file(cmake/mj_franka-config.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/mj_franka-config.cmake
  INSTALL_DESTINATION ${MJF_CMAKE_DIR}
  PATH_VARS MJF_MODELS_DIR)
write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/mj_franka-config-version.cmake
  COMPATIBILITY SameMinorVersion)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/mj_franka-config.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/mj_franka-config-version.cmake
  cmake/mujoco.cmake
  DESTINATION ${MJF_CMAKE_DIR})

# The real robot (docs/hardware.md): a separate library, so mj_franka never needs libfranka.
if(MJF_LIBFRANKA)
  add_library(mj_franka_hardware src/franka_io.cpp)
  add_library(mj_franka::mj_franka_hardware ALIAS mj_franka_hardware)
  target_link_libraries(mj_franka_hardware PUBLIC mj_franka Franka::Franka)
  target_compile_definitions(mj_franka_hardware PRIVATE MJF_LIBFRANKA_VERSION="${Franka_VERSION}")
  if(Franka_VERSION VERSION_GREATER_EQUAL 0.18)  # Robot::getRobotModel(), the served URDF
    target_compile_definitions(mj_franka_hardware PRIVATE MJF_LIBFRANKA_ROBOT_MODEL)
  endif()
  target_compile_options(mj_franka_hardware PRIVATE -ffp-contract=off -fno-fast-math)
  message(STATUS "mj_franka_hardware: libfranka ${Franka_VERSION}")
  # Installed as the package's optional component (find_package(mj_franka COMPONENTS hardware)),
  # in an export set of its own, so that a consumer of mj_franka alone never needs libfranka.
  install(TARGETS mj_franka_hardware EXPORT mj_franka_hardware-targets
    ARCHIVE DESTINATION ${MJF_INSTALL_LIBDIR} LIBRARY DESTINATION ${MJF_INSTALL_LIBDIR})
  install(EXPORT mj_franka_hardware-targets NAMESPACE mj_franka:: DESTINATION ${MJF_CMAKE_DIR})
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
