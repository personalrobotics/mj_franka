# MuJoCo: MUJOCO_INCLUDE_DIR and MUJOCO_LIBRARY, or else the `mujoco` Python wheel of
# MJF_PYTHON_EXECUTABLE (default: Python_EXECUTABLE, else python3 on PATH), which must be the pinned 3.14.0.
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
    if(NOT MUJOCO_VERSION STREQUAL "3.14.0")
      message(FATAL_ERROR "mujoco ${MUJOCO_VERSION}; mj_franka is pinned to 3.14.0")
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
