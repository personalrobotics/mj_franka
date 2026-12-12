# The motion generators' and torque control's published commands against libfranka's own rate
# limiters and low-pass filters, on the installed package (docs/motion.md, issue #27; docs/fr3.md,
# issue #17):
#   cmake -S tests/motion_libfranka -B build-ml -DCMAKE_PREFIX_PATH=<install prefix>
#   build-ml/motion_libfranka       # the Panda against libfranka 0.9.2
#   build-ml/motion_libfranka_fr3   # the FR3 against libfranka 0.21.3
# Each compiles only libfranka's src/rate_limiting.cpp and src/lowpass_filter.cpp (0.21.3 also
# src/joint_velocity_limits.cpp, with tinyxml2 to read the FR3's limits), from the release
# tarballs pinned below. The FR3's position-based velocity limits come from franka_description's
# robots/fr3/joint_limits.yaml, the values the robot serves in its URDF, pinned below too.
cmake_minimum_required(VERSION 3.24)
project(mj_franka_motion_libfranka LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
find_package(mj_franka 0.2 REQUIRED)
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
FetchContent_MakeAvailable(libfranka libfranka_fr3 franka_description tinyxml2)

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
