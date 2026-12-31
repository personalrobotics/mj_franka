# Programs outside this repository's build that use the installed library:
#   cmake -S examples/downstream -B build-downstream -DCMAKE_PREFIX_PATH=<install prefix>
cmake_minimum_required(VERSION 3.24)
project(mj_franka_downstream LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
find_package(mj_franka 0.6 REQUIRED)

add_executable(hold_and_step main.cpp)
target_link_libraries(hold_and_step PRIVATE mj_franka::mj_franka)
mjf_link_mujoco(hold_and_step)

# examples/press.py in C++ (docs/guide.md), on the installed package's Panda by default.
add_executable(press press.cpp)
target_link_libraries(press PRIVATE mj_franka::mj_franka)
target_compile_definitions(press PRIVATE MJF_PANDA_XML="${mj_franka_PANDA_XML}"
  MJF_FR3_XML="${mj_franka_FR3_XML}")
mjf_link_mujoco(press)

# One timed target sequence natively and through the hardware Session (docs/guide.md); offline.
add_executable(timed_targets timed_targets.cpp)
target_link_libraries(timed_targets PRIVATE mj_franka::mj_franka)
target_compile_definitions(timed_targets PRIVATE MJF_PANDA_XML="${mj_franka_PANDA_XML}")
mjf_link_mujoco(timed_targets)

# examples/joint_motion.py's position and velocity cases natively and through the MotionSession
# (docs/guide.md); offline.
add_executable(joint_motion joint_motion.cpp)
target_link_libraries(joint_motion PRIVATE mj_franka::mj_franka)
target_compile_definitions(joint_motion PRIVATE MJF_PANDA_XML="${mj_franka_PANDA_XML}")
mjf_link_mujoco(joint_motion)

# examples/cartesian_motion.py's kind of pose and velocity motion natively and through the
# CartesianSession (docs/hardware.md); offline.
add_executable(cartesian_motion cartesian_motion.cpp)
target_link_libraries(cartesian_motion PRIVATE mj_franka::mj_franka)
target_compile_definitions(cartesian_motion PRIVATE MJF_PANDA_XML="${mj_franka_PANDA_XML}")
mjf_link_mujoco(cartesian_motion)

# A user's own torque law (JointHoldLaw) natively and through the TorqueSession (docs/hardware.md);
# offline.
add_executable(torque_law torque_law.cpp)
target_link_libraries(torque_law PRIVATE mj_franka::mj_franka)
target_compile_definitions(torque_law PRIVATE MJF_PANDA_XML="${mj_franka_PANDA_XML}")
mjf_link_mujoco(torque_law)

# Planning while the arm moves (docs/mpc.md, issue #52): SphereMpc's handoff rules under the
# deterministic clock; offline.
add_executable(mpc_handoff mpc_handoff.cpp)
target_link_libraries(mpc_handoff PRIVATE mj_franka::mj_franka)
target_compile_definitions(mpc_handoff PRIVATE MJF_PANDA_XML="${mj_franka_PANDA_XML}")
mjf_link_mujoco(mpc_handoff)

# The task-independent Mpc (docs/async_mpc.md, #102): #38's sphere as an application on its own
# planning thread, against SphereMpc tick for tick; and the executor's rules on a cheap planner
# (schedule, fallbacks, shutdown, the final checkpoint); offline.
# No fused multiply-add, so that its targets round as SphereMpc's do.
add_executable(mpc_sphere mpc_sphere.cpp)
target_link_libraries(mpc_sphere PRIVATE mj_franka::mj_franka)
target_compile_options(mpc_sphere PRIVATE -ffp-contract=off)
target_compile_definitions(mpc_sphere PRIVATE MJF_PANDA_XML="${mj_franka_PANDA_XML}")
mjf_link_mujoco(mpc_sphere)
add_executable(mpc_checks mpc_checks.cpp)
target_link_libraries(mpc_checks PRIVATE mj_franka::mj_franka)
target_compile_definitions(mpc_checks PRIVATE MJF_PANDA_XML="${mj_franka_PANDA_XML}")
mjf_link_mujoco(mpc_checks)
# Observation mode's schedule rules (docs/observations.md, #103), with a scripted planner.
add_executable(mpc_observe mpc_observe.cpp)
target_link_libraries(mpc_observe PRIVATE mj_franka::mj_franka)
target_compile_definitions(mpc_observe PRIVATE MJF_PANDA_XML="${mj_franka_PANDA_XML}")
mjf_link_mujoco(mpc_observe)
# The same executor on every control and both arms, against the controls' rollout kernels, with a
# scene body in the handoff check (docs/async_mpc.md, PR 4); offline.
add_executable(mpc_controls mpc_controls.cpp)
target_link_libraries(mpc_controls PRIVATE mj_franka::mj_franka)
target_compile_definitions(mpc_controls PRIVATE MJF_PANDA_XML="${mj_franka_PANDA_XML}"
  MJF_FR3_XML="${mj_franka_FR3_XML}")
mjf_link_mujoco(mpc_controls)

# A packaged model edited with MuJoCo's mjSpec API before compiling (docs/api.md, issue #119);
# offline. tests/test_model_editing.py checks it against mj_franka.models.spec().
add_executable(spec_edit spec_edit.cpp)
target_link_libraries(spec_edit PRIVATE mj_franka::mj_franka)
mjf_link_mujoco(spec_edit)

# libfranka's joint_impedance_control example natively: a motion generator and a torque law in one
# motion (docs/motion.md, issue #97); offline. tests/test_combined_motion.py compares its traces
# with Python's.
# No fused multiply-add, so that its commands round as Python's do.
add_executable(combined_motion combined_motion.cpp)
target_link_libraries(combined_motion PRIVATE mj_franka::mj_franka)
target_compile_options(combined_motion PRIVATE -ffp-contract=off)
target_compile_definitions(combined_motion PRIVATE MJF_PANDA_XML="${mj_franka_PANDA_XML}"
  MJF_FR3_XML="${mj_franka_FR3_XML}")
mjf_link_mujoco(combined_motion)

# A torque law with state of its own (an integral term) in a batch, and the restored vs
# uninterrupted, batch vs standalone and A, B, A checks its author runs (docs/outcomes.md,
# "Stateful native laws", #101); offline.
add_executable(stateful_law stateful_law.cpp)
target_link_libraries(stateful_law PRIVATE mj_franka::mj_franka)
target_compile_definitions(stateful_law PRIVATE MJF_PANDA_XML="${mj_franka_PANDA_XML}")
mjf_link_mujoco(stateful_law)

# A deliberately faulty law whose torque is NaN in a batch, on both arms: the candidate's cause is
# FAULT_NON_FINITE (docs/outcomes.md, "Tests"; #174, #177); offline.
add_executable(faulty_law faulty_law.cpp)
target_link_libraries(faulty_law PRIVATE mj_franka::mj_franka)
target_compile_definitions(faulty_law PRIVATE MJF_PANDA_XML="${mj_franka_PANDA_XML}"
  MJF_FR3_XML="${mj_franka_FR3_XML}")
mjf_link_mujoco(faulty_law)

# examples/branch_again.py in C++ (docs/rollout.md): branch, choose and branch again with Pool and
# ImpedancePool behind one contract; offline.
add_executable(branch_again branch_again.cpp)
target_link_libraries(branch_again PRIVATE mj_franka::mj_franka)
target_compile_definitions(branch_again PRIVATE MJF_PANDA_XML="${mj_franka_PANDA_XML}")
mjf_link_mujoco(branch_again)

# Selection natively (docs/outcomes.md, "Selection", #101) on cases from stdin;
# tests/test_selection.py compares its lines with Python's RolloutBatch.rank and select.
add_executable(select_cases select_cases.cpp)
target_link_libraries(select_cases PRIVATE mj_franka::mj_franka)
mjf_link_mujoco(select_cases)

# A downstream application stop (docs/outcomes.md, "Application termination", #101): a C++
# Terminate as a plain CPython extension module, terminate_example, that hands Python the
# "mj_franka.terminate.v1" capsule; tests/test_batch_kernels.py --terminate-module imports it from
# this build directory. Needs Python's development headers (MJF_PYTHON_EXECUTABLE's Python, else
# the first found); without them it is skipped with a message.
if(MJF_PYTHON_EXECUTABLE AND NOT Python_EXECUTABLE)
  set(Python_EXECUTABLE ${MJF_PYTHON_EXECUTABLE})
endif()
find_package(Python 3.11 COMPONENTS Interpreter Development.Module)
if(Python_Development.Module_FOUND)
  Python_add_library(terminate_example MODULE WITH_SOABI terminate.cpp)
  target_link_libraries(terminate_example PRIVATE mj_franka::mj_franka)
  mjf_link_mujoco(terminate_example)
else()
  message(STATUS "terminate_example: no Python development headers; not built")
endif()

# The sprung-plate task (docs/plate.md, issue #104) through Mpc<CartesianImpedance>: the scene,
# candidates, objective and rollout termination are the application's; both arms; offline.
# No fused multiply-add, so that its candidates round as examples/plate_slide.py's do.
add_executable(plate_mpc plate_mpc.cpp)
target_link_libraries(plate_mpc PRIVATE mj_franka::mj_franka)
target_compile_options(plate_mpc PRIVATE -ffp-contract=off)
target_compile_definitions(plate_mpc PRIVATE MJF_PANDA_XML="${mj_franka_PANDA_XML}"
  MJF_FR3_XML="${mj_franka_FR3_XML}")
mjf_link_mujoco(plate_mpc)
