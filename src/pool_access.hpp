// The batch kernels' access to their Pool's scratch data (src/kernels.cpp's shared loop). Internal
// to the library; not installed.
#pragma once

#include "mj_franka/pool.hpp"

namespace mj_franka::detail {

struct PoolAccess {
  // A batch's worker copies of its Terminate (docs/outcomes.md), released when it ends.
  using TerminateCopies = Pool::TerminateCopies;
  static void check_terminate(const Pool &pool, const Terminate *t,
                              std::span<const std::int64_t> ids, int n) {
    pool.check_terminate(t, ids, n);
  }
  static Terminate *terminate(const Pool &pool, int worker) { return pool.terminate(worker); }
  static void prepare_kinematics(Pool &pool) { pool.prepare_kinematics(); }
  static mjData *kinematics(const Pool &pool, int worker) { return pool.kinematics(worker); }
  static mjData *scratch(Pool &pool) { return pool.scratch(); }
};

}  // namespace mj_franka::detail
