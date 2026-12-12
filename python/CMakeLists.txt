find_package(Python 3.10 COMPONENTS Interpreter Development.Module REQUIRED)
execute_process(COMMAND ${Python_EXECUTABLE} -m nanobind --cmake_dir
  OUTPUT_VARIABLE nanobind_ROOT OUTPUT_STRIP_TRAILING_WHITESPACE)
find_package(nanobind CONFIG REQUIRED)

nanobind_add_module(_core NB_STATIC bindings.cpp)
target_link_libraries(_core PRIVATE mj_franka ${CMAKE_DL_LIBS})  # dladdr: _mujoco_library
# The extension sits in site-packages/mj_franka/, the mujoco wheel's library in
# site-packages/mujoco/: resolve it relative to the extension, so it is the file `import mujoco`
# already loaded.
if(APPLE)
  mjf_link_mujoco(_core "@loader_path/../mujoco")
else()
  mjf_link_mujoco(_core "$ORIGIN/../mujoco")
endif()
install(TARGETS _core LIBRARY DESTINATION mj_franka)
