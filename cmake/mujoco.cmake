# MuJoCo: MUJOCO_INCLUDE_DIR and MUJOCO_LIBRARY, or else the `mujoco` Python wheel of
# MJF_PYTHON_EXECUTABLE (default: Python_EXECUTABLE, else python3 on PATH), which must be the pinned 3.14.0.
#
# From an installed mj-franka wheel (MJF_SITE_PACKAGES, set by its config), MuJoCo is only the
# mujoco 3.14.0 wheel in that site-packages: the library `import mujoco` loads in the same
# environment. Another MuJoCo there would put two runtimes in one process, so it is refused.
set(_mjf_pinned 3.14.0)
if(MJF_SITE_PACKAGES)
  set(_mjf_dir "${MJF_SITE_PACKAGES}/mujoco")
  if(NOT EXISTS "${MJF_SITE_PACKAGES}/mujoco-${_mjf_pinned}.dist-info")
    message(FATAL_ERROR "mj_franka's wheel needs the mujoco ${_mjf_pinned} wheel beside it in "
      "${MJF_SITE_PACKAGES}: pip install mujoco==${_mjf_pinned}")
  endif()
  file(GLOB _mjf_lib "${_mjf_dir}/libmujoco.*.dylib" "${_mjf_dir}/libmujoco.so.*")
  list(LENGTH _mjf_lib _mjf_n)
  if(NOT _mjf_n EQUAL 1)
    message(FATAL_ERROR "expected one libmujoco in ${_mjf_dir}, found: ${_mjf_lib}")
  endif()
  set(_mjf_inc "${_mjf_dir}/include")
  if(TARGET mujoco::mujoco)
    get_target_property(_mjf_have mujoco::mujoco IMPORTED_LOCATION)
    file(REAL_PATH "${_mjf_have}" _mjf_have)
    file(REAL_PATH "${_mjf_lib}" _mjf_want)
    if(NOT _mjf_have STREQUAL _mjf_want)
      message(FATAL_ERROR "mujoco::mujoco is ${_mjf_have}; mj_franka's wheel links ${_mjf_want}, "
        "the library `import mujoco` loads (docs/cpp.md)")
    endif()
  endif()
  foreach(_v MUJOCO_LIBRARY MUJOCO_INCLUDE_DIR)
    if(_v STREQUAL MUJOCO_LIBRARY)
      set(_mjf_want "${_mjf_lib}")
    else()
      set(_mjf_want "${_mjf_inc}")
    endif()
    if(${_v})
      file(REAL_PATH "${${_v}}" _mjf_a)
      file(REAL_PATH "${_mjf_want}" _mjf_b)
      if(NOT _mjf_a STREQUAL _mjf_b)
        message(FATAL_ERROR "${_v} is ${${_v}}; mj_franka's wheel uses ${_mjf_want}, the mujoco "
          "wheel beside it, so that C++ and Python share one MuJoCo runtime (docs/cpp.md)")
      endif()
    endif()
  endforeach()
  set(MUJOCO_LIBRARY "${_mjf_lib}")
  set(MUJOCO_INCLUDE_DIR "${_mjf_inc}")
  get_filename_component(MJF_MUJOCO_RPATH "${_mjf_lib}" DIRECTORY)
endif()
if(NOT TARGET mujoco::mujoco)
  if(NOT MUJOCO_INCLUDE_DIR OR NOT MUJOCO_LIBRARY)
    if(NOT MJF_PYTHON_EXECUTABLE AND Python_EXECUTABLE)  # e.g. scikit-build-core's build env
      set(MJF_PYTHON_EXECUTABLE ${Python_EXECUTABLE})
    endif()
    if(NOT MJF_PYTHON_EXECUTABLE)
      find_program(MJF_PYTHON_EXECUTABLE python3 REQUIRED)
    endif()
    execute_process(
      COMMAND ${MJF_PYTHON_EXECUTABLE} -c
        "import mujoco, os, glob; d = os.path.dirname(mujoco.__file__); print(mujoco.__version__); print(os.path.join(d, 'include')); print(sorted(glob.glob(os.path.join(d, 'libmujoco.*.dylib')) + glob.glob(os.path.join(d, 'libmujoco.so.*')))[0])"
      OUTPUT_VARIABLE _mjf_out RESULT_VARIABLE _mjf_rc OUTPUT_STRIP_TRAILING_WHITESPACE)
    if(NOT _mjf_rc EQUAL 0)
      message(FATAL_ERROR "set MUJOCO_INCLUDE_DIR and MUJOCO_LIBRARY, or MJF_PYTHON_EXECUTABLE to a Python with mujoco")
    endif()
    string(REPLACE "\n" ";" _mjf_out "${_mjf_out}")
    list(GET _mjf_out 0 MUJOCO_VERSION)
    list(GET _mjf_out 1 MUJOCO_INCLUDE_DIR)
    list(GET _mjf_out 2 MUJOCO_LIBRARY)
    if(NOT MUJOCO_VERSION STREQUAL _mjf_pinned)
      message(FATAL_ERROR "mujoco ${MUJOCO_VERSION}; mj_franka is pinned to ${_mjf_pinned}")
    endif()
  endif()
  add_library(mujoco::mujoco SHARED IMPORTED)
  set_target_properties(mujoco::mujoco PROPERTIES
    IMPORTED_LOCATION ${MUJOCO_LIBRARY}
    INTERFACE_INCLUDE_DIRECTORIES ${MUJOCO_INCLUDE_DIR})
  get_filename_component(MJF_MUJOCO_RPATH ${MUJOCO_LIBRARY} DIRECTORY)
endif()

# mjf_link_mujoco(<target> [<rpath>]): give an executable or module that links mujoco::mujoco a
# runtime path to it (default: the library's directory). On macOS the wheel's dylib carries the
# install name @rpath/mujoco.framework/...; rewrite the reference to @rpath/<file>, as the wheel's
# own extension modules have it, so that the binary finds the very file `import mujoco` loads.
function(mjf_link_mujoco target)
  set(rpath ${MJF_MUJOCO_RPATH})
  if(ARGC GREATER 1)
    set(rpath ${ARGV1})
  endif()
  set_target_properties(${target} PROPERTIES BUILD_RPATH "${rpath}" INSTALL_RPATH "${rpath}")
  if(APPLE)
    get_filename_component(name ${MUJOCO_LIBRARY} NAME)
    add_custom_command(TARGET ${target} POST_BUILD
      COMMAND install_name_tool -change @rpath/mujoco.framework/Versions/A/${name} @rpath/${name}
              $<TARGET_FILE:${target}>
      VERBATIM)
  endif()
endfunction()
