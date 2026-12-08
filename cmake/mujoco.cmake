# MuJoCo: MUJOCO_INCLUDE_DIR and MUJOCO_LIBRARY, or else the `mujoco` Python wheel of
# MJF_PYTHON_EXECUTABLE (default: python3 on PATH), which must be the pinned 3.14.0.
if(NOT TARGET mujoco::mujoco)
  if(NOT MUJOCO_INCLUDE_DIR OR NOT MUJOCO_LIBRARY)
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
  if(APPLE)
    # The wheel's dylib has the install name @rpath/mujoco.framework/Versions/A/<lib>: link it
    # through a framework-shaped symlink and put that on the rpath.
    get_filename_component(_mjf_name ${MUJOCO_LIBRARY} NAME)
    set(_mjf_fw ${CMAKE_BINARY_DIR}/mujoco-rpath/mujoco.framework/Versions/A)
    file(MAKE_DIRECTORY ${_mjf_fw})
    file(CREATE_LINK ${MUJOCO_LIBRARY} ${_mjf_fw}/${_mjf_name} SYMBOLIC)
    set_target_properties(mujoco::mujoco PROPERTIES IMPORTED_SONAME "@rpath/mujoco.framework/Versions/A/${_mjf_name}")
    set(MJF_MUJOCO_RPATH ${CMAKE_BINARY_DIR}/mujoco-rpath)
  else()
    get_filename_component(MJF_MUJOCO_RPATH ${MUJOCO_LIBRARY} DIRECTORY)
  endif()
endif()
