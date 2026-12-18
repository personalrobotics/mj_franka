# The motion generators' and torque control's published commands against libfranka's own rate
# limiters and low-pass filters, on the installed package (docs/motion.md, issue #27; docs/fr3.md,
# issue #17):
#   cmake -S tests/motion_libfranka -B build-ml -DCMAKE_PREFIX_PATH=<install prefix>
#   build-ml/motion_libfranka       # the Panda against libfranka 0.9.2
#   build-ml/motion_libfranka_fr3   # the FR3 against libfranka 0.21.3
#   build-ml/combined_libfranka      # a motion with an external torque against libfranka 0.9.2's
#   build-ml/combined_libfranka_fr3  # own control loop, and 0.21.3's (docs/motion.md, issue #97)
#   build-ml/v5_velocity             # the FCI shim's Panda torque control check against
#                                    # libfranka 0.9.2's filter and limiter (docs/fci.md, #97)
# Each compiles only libfranka's src/rate_limiting.cpp and src/lowpass_filter.cpp (0.21.3 also
# src/joint_velocity_limits.cpp, with tinyxml2 to read the FR3's limits), from the release
# tarballs pinned below. The FR3's position-based velocity limits come from franka_description's
# robots/fr3/joint_limits.yaml, the values the robot serves in its URDF, pinned below too.
# The combined_libfranka targets also compile libfranka's src/control_loop.cpp and what it needs,
# as C++17 (as libfranka builds them), with libfranka-common's headers at each tag's submodule
# commit and, for 0.21.3's logging, fmt 9.1.0 header-only (Ubuntu 24.04's major), all pinned.
cmake_minimum_required(VERSION 3.24)
project(mj_franka_motion_libfranka LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
find_package(mj_franka 0.3 REQUIRED)
include(${CMAKE_CURRENT_LIST_DIR}/../../cmake/eigen.cmake)

include(FetchContent)
FetchContent_Declare(libfranka
  URL https://github.com/frankaemika/libfranka/archive/refs/tags/0.9.2.tar.gz
  URL_HASH SHA256=5ddce13810c31b6365c43b22a08c84f4f8ad1c4d778701586e37f8810902a92a
  SOURCE_SUBDIR none)  # sources only: do not run libfranka's own CMake
FetchContent_Declare(libfranka_fr3
  URL https://github.com/frankarobotics/libfranka/archive/refs/tags/0.21.3.tar.gz
  URL_HASH SHA256=6c89ecae9809afb5d4fe932a54bc24c8c9ce673c4c85186bd8d56e7ce1ebf4c0
  SOURCE_SUBDIR none)
FetchContent_Declare(franka_description
  URL https://github.com/frankarobotics/franka_description/archive/refs/tags/2.9.0.tar.gz
  URL_HASH SHA256=0667dd69e126c18c4af7ba6f7996a1b8178516e7a6af4a8cfef57607838ca3b0
  SOURCE_SUBDIR none)
FetchContent_Declare(tinyxml2
  URL https://github.com/leethomason/tinyxml2/archive/refs/tags/11.0.0.tar.gz
  URL_HASH SHA256=5556deb5081fb246ee92afae73efd943c889cef0cafea92b0b82422d6a18f289
  SOURCE_SUBDIR none)
FetchContent_Declare(libfranka_common
  URL https://github.com/frankaemika/libfranka-common/archive/e6aa0fc210d93fe618bfd8956829a264d5476ba8.tar.gz
  URL_HASH SHA256=721fffe11c5dec6735e191c2f08e58de3828d05ea25c3901c1940cd30a226509
  SOURCE_SUBDIR none)
FetchContent_Declare(libfranka_common_fr3
  URL https://github.com/frankarobotics/libfranka-common/archive/2e090a65e51c94a98f9fc82b6ec3d1aa54d0f85f.tar.gz
  URL_HASH SHA256=25a9d7f1203f7452425f266551b47d30ce043a408feee280403dd7d56d6d6772
  SOURCE_SUBDIR none)
FetchContent_Declare(fmt
  URL https://github.com/fmtlib/fmt/archive/refs/tags/9.1.0.tar.gz
  URL_HASH SHA256=5dea48d1fcddc3ec571ce2058e13910a0d4a6bab4cc09a809d8b1dd1c88ae6f2
  SOURCE_SUBDIR none)
FetchContent_MakeAvailable(libfranka libfranka_fr3 franka_description tinyxml2 libfranka_common
  libfranka_common_fr3 fmt)
find_package(Threads REQUIRED)

add_executable(motion_libfranka main.cpp ${libfranka_SOURCE_DIR}/src/rate_limiting.cpp
  ${libfranka_SOURCE_DIR}/src/lowpass_filter.cpp)
target_include_directories(motion_libfranka PRIVATE ${libfranka_SOURCE_DIR}/include)
target_compile_definitions(motion_libfranka PRIVATE MJF_PANDA_XML="${mj_franka_PANDA_XML}")

add_executable(motion_libfranka_fr3 main.cpp ${libfranka_fr3_SOURCE_DIR}/src/rate_limiting.cpp
  ${libfranka_fr3_SOURCE_DIR}/src/lowpass_filter.cpp
  ${libfranka_fr3_SOURCE_DIR}/src/joint_velocity_limits.cpp ${tinyxml2_SOURCE_DIR}/tinyxml2.cpp)
target_include_directories(motion_libfranka_fr3 PRIVATE ${libfranka_fr3_SOURCE_DIR}/include
  ${tinyxml2_SOURCE_DIR})
target_compile_definitions(motion_libfranka_fr3 PRIVATE MJF_FR3
  MJF_FR3_XML="${mj_franka_FR3_XML}"
  MJF_FR3_JOINT_LIMITS="${franka_description_SOURCE_DIR}/robots/fr3/joint_limits.yaml")

foreach(t motion_libfranka motion_libfranka_fr3)
  target_link_libraries(${t} PRIVATE mj_franka::mj_franka Eigen3::Eigen)
  # As the library itself is built: no fused multiply-add, here or in libfranka's files.
  target_compile_options(${t} PRIVATE -ffp-contract=off -fno-fast-math)
  mjf_link_mujoco(${t})
endforeach()

# libfranka's control loop, as C++17 object libraries (#97).
set(loop_sources control_loop.cpp control_types.cpp duration.cpp control_tools.cpp
  rate_limiting.cpp lowpass_filter.cpp errors.cpp)
list(TRANSFORM loop_sources PREPEND ${libfranka_SOURCE_DIR}/src/ OUTPUT_VARIABLE loop_092)
list(TRANSFORM loop_sources PREPEND ${libfranka_fr3_SOURCE_DIR}/src/ OUTPUT_VARIABLE loop_0213)
add_library(control_loop_092 OBJECT ${loop_092})
target_include_directories(control_loop_092 PUBLIC ${libfranka_SOURCE_DIR}/include
  ${libfranka_SOURCE_DIR}/src ${libfranka_common_SOURCE_DIR}/include)
add_library(control_loop_0213 OBJECT ${loop_0213}
  ${libfranka_fr3_SOURCE_DIR}/src/logging/logger.cpp)
target_include_directories(control_loop_0213 PUBLIC ${libfranka_fr3_SOURCE_DIR}/include
  ${libfranka_fr3_SOURCE_DIR}/src ${libfranka_common_fr3_SOURCE_DIR}/include
  ${fmt_SOURCE_DIR}/include)
target_compile_definitions(control_loop_0213 PUBLIC FMT_HEADER_ONLY)
foreach(t control_loop_092 control_loop_0213)
  set_target_properties(${t} PROPERTIES CXX_STANDARD 17 POSITION_INDEPENDENT_CODE ON)
  target_link_libraries(${t} PUBLIC Eigen3::Eigen Threads::Threads)
  target_compile_options(${t} PRIVATE -ffp-contract=off -fno-fast-math)
endforeach()

add_executable(combined_libfranka combined.cpp)
target_link_libraries(combined_libfranka PRIVATE control_loop_092)
target_compile_definitions(combined_libfranka PRIVATE MJF_PANDA_XML="${mj_franka_PANDA_XML}")
add_executable(combined_libfranka_fr3 combined.cpp
  ${libfranka_fr3_SOURCE_DIR}/src/joint_velocity_limits.cpp ${tinyxml2_SOURCE_DIR}/tinyxml2.cpp)
target_include_directories(combined_libfranka_fr3 PRIVATE ${tinyxml2_SOURCE_DIR})
target_link_libraries(combined_libfranka_fr3 PRIVATE control_loop_0213)
target_compile_definitions(combined_libfranka_fr3 PRIVATE MJF_FR3
  MJF_FR3_XML="${mj_franka_FR3_XML}"
  MJF_FR3_JOINT_LIMITS="${franka_description_SOURCE_DIR}/robots/fr3/joint_limits.yaml")
foreach(t combined_libfranka combined_libfranka_fr3)
  target_link_libraries(${t} PRIVATE mj_franka::mj_franka Eigen3::Eigen)
  target_compile_options(${t} PRIVATE -ffp-contract=off -fno-fast-math)
  mjf_link_mujoco(${t})
endforeach()

# The FCI shim's Panda torque control check (src/v5_velocity.hpp, internal: from the source tree)
# against libfranka 0.9.2's own filter and limiter (#97).
add_executable(v5_velocity v5_velocity.cpp ${libfranka_SOURCE_DIR}/src/rate_limiting.cpp
  ${libfranka_SOURCE_DIR}/src/lowpass_filter.cpp)
target_include_directories(v5_velocity PRIVATE ${libfranka_SOURCE_DIR}/include)
target_link_libraries(v5_velocity PRIVATE mj_franka::mj_franka Eigen3::Eigen)
target_compile_options(v5_velocity PRIVATE -ffp-contract=off -fno-fast-math)
mjf_link_mujoco(v5_velocity)
