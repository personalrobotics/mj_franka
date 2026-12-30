// Defects planted in a test build only (MJF_TEST_PLANTS: tests/CMakeLists.txt's
// mj_franka_planted); the library proper has none of this code. A test sets defect, runs the check
// that must detect it, and sets it back to kNone.
#pragma once

#ifdef MJF_TEST_PLANTS
namespace mj_franka::test_plants {
enum : int {
  kNone = 0,
  // The kernels' restore of a parent (src/kernels.cpp; tests/batch_kernels.cpp, law_state.cpp):
  // each skips or damages one part of the parent, which the A, B, A and restored-vs-uninterrupted
  // checks must detect, or (kShareLaw, read at construction) makes every worker's motion use law
  // 0, or (kSkipLawState) leaves a worker's law with the state its previous candidate left, as a
  // restore that skips TorqueLaw::restore_state would.
  kSkipController = 1,
  kSkipControl = 2,
  kSkipWarmstart = 3,
  kZeroHistory = 4,
  kShareLaw = 5,
  kSkipLawState = 6,
  // Pool's per-candidate restore (src/pool.cpp; tests/alloc.cpp, branching.cpp): one allocation
  // per candidate; the solver warmstart, or the controller block, the previous candidate on the
  // worker left instead of the parent's.
  kPoolAllocate = 7,
  kPoolKeepWarmstart = 8,
  kPoolKeepController = 9,
  // restore_state (src/checkpoint.cpp; tests/branching.cpp): the restored world's first joint
  // velocity with its lowest byte flipped; or the solver warmstart the mjData held before, not
  // the checkpoint's.
  kRestoreFlipByte = 10,
  kRestoreKeepWarmstart = 11,
  // Session's law (src/hardware.cpp; tests/hardware.cpp): joint 4's torque 1e-9 N m off at step
  // 25 of the session's clock.
  kSessionTorque = 12
};
extern int defect;  // src/kernels.cpp
}  // namespace mj_franka::test_plants
#endif
