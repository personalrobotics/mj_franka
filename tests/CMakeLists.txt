# MJF_REFERENCE_DIR: a regenerated reference (reference/out/<label>, with scene/ and reference/),
# or MJF_SCENE_DIR plus MJF_REFERENCE_DATA (e.g. reference/data/siddh) for the committed one.
set(MJF_REFERENCE_DIR "" CACHE PATH "reference/out/<label> from reference/regenerate.sh")
set(MJF_SCENE_DIR "${MJF_REFERENCE_DIR}/scene" CACHE PATH "assembly.mjb and assembly.scene")
set(MJF_REFERENCE_DATA "${MJF_REFERENCE_DIR}/reference" CACHE PATH "corpus and traces")

add_executable(equivalence equivalence.cpp)
target_link_libraries(equivalence PRIVATE mj_franka Eigen3::Eigen)
target_compile_options(equivalence PRIVATE -ffp-contract=off)
mjf_link_mujoco(equivalence)
if(MJF_REFERENCE_DIR OR MJF_REFERENCE_DATA)
  add_test(NAME equivalence COMMAND equivalence ${MJF_SCENE_DIR} ${MJF_REFERENCE_DATA})
endif()

add_executable(core_bench ${PROJECT_SOURCE_DIR}/bench/core_bench.cpp)
target_link_libraries(core_bench PRIVATE mj_franka Eigen3::Eigen)
target_compile_options(core_bench PRIVATE -ffp-contract=off)
mjf_link_mujoco(core_bench)

add_executable(alloc alloc.cpp)
target_link_libraries(alloc PRIVATE mj_franka Eigen3::Eigen)
target_compile_options(alloc PRIVATE -ffp-contract=off)
target_compile_definitions(alloc PRIVATE
  MJF_PANDA_XML="${PROJECT_SOURCE_DIR}/python/mj_franka/models/panda/panda.xml")
mjf_link_mujoco(alloc)
if(MJF_REFERENCE_DIR OR MJF_REFERENCE_DATA)
  add_test(NAME alloc COMMAND alloc ${MJF_SCENE_DIR} ${MJF_REFERENCE_DATA})
endif()

add_executable(profile ${PROJECT_SOURCE_DIR}/bench/profile.cpp)
target_link_libraries(profile PRIVATE mj_franka Eigen3::Eigen)
target_compile_options(profile PRIVATE -ffp-contract=off)
mjf_link_mujoco(profile)

add_executable(hardware hardware.cpp)
target_link_libraries(hardware PRIVATE mj_franka Eigen3::Eigen)
target_compile_options(hardware PRIVATE -ffp-contract=off)
mjf_link_mujoco(hardware)
if(MJF_REFERENCE_DIR OR MJF_REFERENCE_DATA)
  add_test(NAME hardware COMMAND hardware ${MJF_SCENE_DIR} ${MJF_REFERENCE_DATA}
           ${CMAKE_CURRENT_BINARY_DIR}/hardware.json)
endif()

# Cartesian against joint motion, native rollout cost (docs/cartesian.md); timing, never a test.
add_executable(motion_bench ${PROJECT_SOURCE_DIR}/bench/motion_bench.cpp)
target_link_libraries(motion_bench PRIVATE mj_franka Eigen3::Eigen)
target_compile_options(motion_bench PRIVATE -ffp-contract=off)
target_compile_definitions(motion_bench PRIVATE
  MJF_PANDA_XML="${PROJECT_SOURCE_DIR}/python/mj_franka/models/panda/panda.xml")
mjf_link_mujoco(motion_bench)

# Motions with an external torque against Motion, CartesianMotion and TorqueControl (#97); timing.
add_executable(combined_bench ${PROJECT_SOURCE_DIR}/bench/combined_bench.cpp)
target_link_libraries(combined_bench PRIVATE mj_franka)
target_compile_options(combined_bench PRIVATE -ffp-contract=off)
target_compile_definitions(combined_bench PRIVATE
  MJF_PANDA_XML="${PROJECT_SOURCE_DIR}/python/mj_franka/models/panda/panda.xml")
mjf_link_mujoco(combined_bench)

# Native Cartesian impedance batches against joint-target batches (docs/impedance.md); timing.
add_executable(impedance_bench ${PROJECT_SOURCE_DIR}/bench/impedance_bench.cpp)
target_link_libraries(impedance_bench PRIVATE mj_franka Eigen3::Eigen)
target_compile_options(impedance_bench PRIVATE -ffp-contract=off)
target_compile_definitions(impedance_bench PRIVATE
  MJF_PANDA_XML="${PROJECT_SOURCE_DIR}/python/mj_franka/models/panda/panda.xml")
mjf_link_mujoco(impedance_bench)

# #105's frozen rollout instrument (bench/RELEASE_0_5.md): Pool and ImpedancePool batches,
# capture and restore, with output digests; timing.
add_executable(rollout_bench ${PROJECT_SOURCE_DIR}/bench/rollout_bench.cpp)
target_link_libraries(rollout_bench PRIVATE mj_franka Eigen3::Eigen)
target_compile_options(rollout_bench PRIVATE -ffp-contract=off)
mjf_link_mujoco(rollout_bench)

# #105's amended G3 instrument (bench/RELEASE_0_5.md, "G3 amended"): bytes allocated and
# retained by phase; memory, never timing.
add_executable(rollout_memory ${PROJECT_SOURCE_DIR}/bench/rollout_memory.cpp)
target_link_libraries(rollout_memory PRIVATE mj_franka Eigen3::Eigen)
target_compile_options(rollout_memory PRIVATE -ffp-contract=off)
mjf_link_mujoco(rollout_memory)

# ImpedancePool's parallel-check threshold: one worker hand-off against the per-value check
# (bench/impedance_prep.md, #153); timing.
add_executable(impedance_prep ${PROJECT_SOURCE_DIR}/bench/impedance_prep.cpp)
target_link_libraries(impedance_prep PRIVATE mj_franka)
target_compile_options(impedance_prep PRIVATE -ffp-contract=off)
target_compile_definitions(impedance_prep PRIVATE
  MJF_PANDA_XML="${PROJECT_SOURCE_DIR}/python/mj_franka/models/panda/panda.xml")
mjf_link_mujoco(impedance_prep)

# Mpc with the C++ sphere planner on the wall clock: prediction, planning and submission latency,
# deadline slack, executor tick lateness (docs/benchmark.md, #102); timing.
add_executable(mpc_timing ${PROJECT_SOURCE_DIR}/bench/mpc_timing.cpp)
target_link_libraries(mpc_timing PRIVATE mj_franka)
target_compile_definitions(mpc_timing PRIVATE
  MJF_PANDA_XML="${PROJECT_SOURCE_DIR}/python/mj_franka/models/panda/panda.xml")
mjf_link_mujoco(mpc_timing)

# The Panda and FR3 profiles on one contact workload, per physics step (docs/fr3.md); timing.
add_executable(profile_bench ${PROJECT_SOURCE_DIR}/bench/profile_bench.cpp)
target_link_libraries(profile_bench PRIVATE mj_franka)
target_compile_definitions(profile_bench PRIVATE
  MJF_PANDA_XML="${PROJECT_SOURCE_DIR}/python/mj_franka/models/panda/panda.xml"
  MJF_FR3_XML="${PROJECT_SOURCE_DIR}/python/mj_franka/models/fr3/fr3.xml")
mjf_link_mujoco(profile_bench)

# MuJoCo's stage costs on a frozen physics corpus, no controller (docs/benchmark.md, #106); timing.
add_executable(step_profile ${PROJECT_SOURCE_DIR}/bench/step_profile.cpp)
target_link_libraries(step_profile PRIVATE mujoco::mujoco)
mjf_link_mujoco(step_profile)
add_executable(collision_profile ${PROJECT_SOURCE_DIR}/bench/collision_profile.cpp)
target_link_libraries(collision_profile PRIVATE mujoco::mujoco)
mjf_link_mujoco(collision_profile)
# Batched rollouts against worker count, physics only and through Pool (#106 stage 2); timing.
add_executable(scale_bench ${PROJECT_SOURCE_DIR}/bench/scale_bench.cpp)
target_link_libraries(scale_bench PRIVATE mj_franka)
mjf_link_mujoco(scale_bench)

# The library again, with defects that the kernels' tests must detect planted in their restore of
# a parent (src/kernels.cpp, MJF_TEST_PLANTS); for tests/batch_kernels.cpp only, never installed.
get_target_property(_mjf_sources mj_franka SOURCES)
list(TRANSFORM _mjf_sources PREPEND ${PROJECT_SOURCE_DIR}/)
add_library(mj_franka_planted STATIC ${_mjf_sources})
target_include_directories(mj_franka_planted PUBLIC ${PROJECT_SOURCE_DIR}/include
  ${PROJECT_BINARY_DIR}/include)
target_link_libraries(mj_franka_planted PUBLIC mujoco::mujoco Threads::Threads
  PRIVATE Eigen3::Eigen)
target_compile_options(mj_franka_planted PRIVATE -ffp-contract=off -fno-fast-math)
target_compile_definitions(mj_franka_planted PRIVATE MJF_TEST_PLANTS)

# TorquePool and JointImpedancePool on both arms, and the planted defects (docs/rollout.md, #100).
add_executable(batch_kernels batch_kernels.cpp)
target_link_libraries(batch_kernels PRIVATE mj_franka_planted)
target_compile_options(batch_kernels PRIVATE -ffp-contract=off)
target_compile_definitions(batch_kernels PRIVATE
  MJF_PANDA_XML="${PROJECT_SOURCE_DIR}/python/mj_franka/models/panda/panda.xml"
  MJF_FR3_XML="${PROJECT_SOURCE_DIR}/python/mj_franka/models/fr3/fr3.xml")
mjf_link_mujoco(batch_kernels)
add_test(NAME batch_kernels COMMAND batch_kernels ${CMAKE_CURRENT_BINARY_DIR}/batch_kernels.json)

# Stateful native laws in MotionPool and CartesianMotionPool on both arms, and their planted defects
# (docs/outcomes.md, "Stateful native laws", #101).
add_executable(law_state law_state.cpp)
target_link_libraries(law_state PRIVATE mj_franka_planted)
target_compile_options(law_state PRIVATE -ffp-contract=off)
target_compile_definitions(law_state PRIVATE
  MJF_PANDA_XML="${PROJECT_SOURCE_DIR}/python/mj_franka/models/panda/panda.xml"
  MJF_FR3_XML="${PROJECT_SOURCE_DIR}/python/mj_franka/models/fr3/fr3.xml")
mjf_link_mujoco(law_state)
add_test(NAME law_state COMMAND law_state ${CMAKE_CURRENT_BINARY_DIR}/law_state.json)

# The shipped controls', sessions' and laws' gains and limits refused where they are given
# (docs/api.md, "What each configuration accepts", #177).
add_executable(gain_refusals gain_refusals.cpp)
target_link_libraries(gain_refusals PRIVATE mj_franka)
target_compile_definitions(gain_refusals PRIVATE
  MJF_PANDA_XML="${PROJECT_SOURCE_DIR}/python/mj_franka/models/panda/panda.xml")
mjf_link_mujoco(gain_refusals)
add_test(NAME gain_refusals COMMAND gain_refusals ${CMAKE_CURRENT_BINARY_DIR}/gain_refusals.json)

# The task-independent Mpc's executor rules on a scripted planner (docs/mpc.md, #102); CI runs the
# same program built against the installed package.
add_executable(mpc_checks ${PROJECT_SOURCE_DIR}/examples/downstream/mpc_checks.cpp)
target_link_libraries(mpc_checks PRIVATE mj_franka)
target_compile_definitions(mpc_checks PRIVATE
  MJF_PANDA_XML="${PROJECT_SOURCE_DIR}/python/mj_franka/models/panda/panda.xml")
mjf_link_mujoco(mpc_checks)
add_test(NAME mpc_checks COMMAND mpc_checks --out ${CMAKE_CURRENT_BINARY_DIR}/mpc_checks.json)

# Pool, checkpoints and the hardware path on the packaged arms pressing on a table
# (packaged_scene.hpp): exact branching (#3), zero steady-state allocation (#2) and the Session's
# law on recorded edges (#6), each with the planted defects it must catch (src/test_plants.hpp).
foreach(_t branching)
  add_executable(${_t} ${_t}.cpp)
  target_link_libraries(${_t} PRIVATE mj_franka_planted Eigen3::Eigen)
  target_compile_options(${_t} PRIVATE -ffp-contract=off)
  target_compile_definitions(${_t} PRIVATE
    MJF_PANDA_XML="${PROJECT_SOURCE_DIR}/python/mj_franka/models/panda/panda.xml"
    MJF_FR3_XML="${PROJECT_SOURCE_DIR}/python/mj_franka/models/fr3/fr3.xml")
  mjf_link_mujoco(${_t})
  add_test(NAME ${_t} COMMAND ${_t} ${CMAKE_CURRENT_BINARY_DIR}/${_t}.json)
endforeach()
