# The adapters FrankaRobot runs each control period (src/franka_adapters.hpp) against libfranka
# 0.9.2's own types, without a robot (docs/hardware.md, issue #50), on the installed package:
#   cmake -S tests/franka_adapters -B build-fa -DCMAKE_PREFIX_PATH=<install prefix>
#   build-fa/franka_adapters
# It compiles only libfranka's src/control_types.cpp, src/duration.cpp and src/errors.cpp, from the
# release tarball pinned below (or from an existing checkout:
# -DFETCHCONTENT_SOURCE_DIR_LIBFRANKA=<dir>).
cmake_minimum_required(VERSION 3.24)
project(mj_franka_franka_adapters LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
find_package(mj_franka 0.5 REQUIRED)
include(${CMAKE_CURRENT_LIST_DIR}/../../cmake/eigen.cmake)

include(FetchContent)
FetchContent_Declare(libfranka
  URL https://github.com/frankaemika/libfranka/archive/refs/tags/0.9.2.tar.gz
  URL_HASH SHA256=5ddce13810c31b6365c43b22a08c84f4f8ad1c4d778701586e37f8810902a92a
  SOURCE_SUBDIR none)  # sources only: do not run libfranka's own CMake
FetchContent_MakeAvailable(libfranka)

# franka::RobotState holds a franka::Errors, whose src/errors.cpp indexes its flags by an enum from
# libfranka's common submodule, which the release tarball leaves out. The enum is generated here
# from the names errors.cpp uses, numbered in order: the adapters never read the errors.
file(READ ${libfranka_SOURCE_DIR}/src/errors.cpp errors_cpp)
string(REGEX MATCHALL "Error::k[A-Za-z0-9]+" error_names "${errors_cpp}")
list(REMOVE_DUPLICATES error_names)
list(TRANSFORM error_names REPLACE "Error::" "")
list(JOIN error_names ",\n  " error_enum)
set(stub ${CMAKE_CURRENT_BINARY_DIR}/stub/research_interface/robot/error.h)
file(WRITE ${stub} "#pragma once\n#include <cstddef>\nnamespace research_interface::robot {\n"
  "enum class Error : std::size_t {\n  ${error_enum}\n};\n"
  "inline const char *getErrorName(Error) { return \"(stub)\"; }\n}\n")

add_executable(franka_adapters main.cpp ${libfranka_SOURCE_DIR}/src/control_types.cpp
  ${libfranka_SOURCE_DIR}/src/duration.cpp ${libfranka_SOURCE_DIR}/src/errors.cpp)
target_include_directories(franka_adapters PRIVATE ${libfranka_SOURCE_DIR}/include
  ${CMAKE_CURRENT_BINARY_DIR}/stub ${CMAKE_CURRENT_LIST_DIR}/../../src)
target_link_libraries(franka_adapters PRIVATE mj_franka::mj_franka Eigen3::Eigen)
target_compile_definitions(franka_adapters PRIVATE MJF_PANDA_XML="${mj_franka_PANDA_XML}")
target_compile_options(franka_adapters PRIVATE -ffp-contract=off -fno-fast-math)
mjf_link_mujoco(franka_adapters)

# The FR3 (issue #95, P2): the same adapters against libfranka 0.21.3's own types, every session
# type, on the packaged FR3; with 0.21.3's torque rate limiter and low-pass filter, as its control
# loop shapes a torque command (docs/hardware.md, "The FR3 (libfranka 0.21.3)"):
#   build-fa/franka_adapters_fr3 <report.json> [--fixtures <dir>]
FetchContent_Declare(libfranka_fr3
  URL https://github.com/frankarobotics/libfranka/archive/refs/tags/0.21.3.tar.gz
  URL_HASH SHA256=6c89ecae9809afb5d4fe932a54bc24c8c9ce673c4c85186bd8d56e7ce1ebf4c0
  SOURCE_SUBDIR none)
# 0.21.3's robot.h, which model.h includes, needs libfranka-common's headers: the submodule's
# commit at the 0.21.3 tag, which the release tarball leaves out.
FetchContent_Declare(libfranka_common
  URL https://github.com/frankarobotics/libfranka-common/archive/2e090a65e51c94a98f9fc82b6ec3d1aa54d0f85f.tar.gz
  URL_HASH SHA256=25a9d7f1203f7452425f266551b47d30ce043a408feee280403dd7d56d6d6772
  SOURCE_SUBDIR none)
FetchContent_MakeAvailable(libfranka_fr3 libfranka_common)
add_executable(franka_adapters_fr3 fr3.cpp ${libfranka_fr3_SOURCE_DIR}/src/control_types.cpp
  ${libfranka_fr3_SOURCE_DIR}/src/duration.cpp ${libfranka_fr3_SOURCE_DIR}/src/errors.cpp
  ${libfranka_fr3_SOURCE_DIR}/src/rate_limiting.cpp ${libfranka_fr3_SOURCE_DIR}/src/lowpass_filter.cpp)
target_include_directories(franka_adapters_fr3 PRIVATE ${libfranka_fr3_SOURCE_DIR}/include
  ${libfranka_common_SOURCE_DIR}/include ${CMAKE_CURRENT_LIST_DIR}/../../src)
target_link_libraries(franka_adapters_fr3 PRIVATE mj_franka::mj_franka Eigen3::Eigen)
target_compile_definitions(franka_adapters_fr3 PRIVATE MJF_FR3_XML="${mj_franka_FR3_XML}")
target_compile_options(franka_adapters_fr3 PRIVATE -ffp-contract=off -fno-fast-math)
mjf_link_mujoco(franka_adapters_fr3)
