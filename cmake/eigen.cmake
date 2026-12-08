# Eigen 3.4.0 (header-only, build-time only): EIGEN3_INCLUDE_DIR, or the pinned tarball.
if(NOT TARGET Eigen3::Eigen)
  if(NOT EIGEN3_INCLUDE_DIR)
    include(FetchContent)
    FetchContent_Declare(eigen
      URL https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz
      URL_HASH SHA256=8586084f71f9bde545ee7fa6d00288b264a2b7ac3607b974e54d13e7162c1c72
      SOURCE_SUBDIR none)  # headers only: do not run Eigen's own CMake
    FetchContent_MakeAvailable(eigen)
    set(EIGEN3_INCLUDE_DIR ${eigen_SOURCE_DIR})
  endif()
  add_library(Eigen3::Eigen INTERFACE IMPORTED)
  set_target_properties(Eigen3::Eigen PROPERTIES INTERFACE_INCLUDE_DIRECTORIES ${EIGEN3_INCLUDE_DIR})
endif()
