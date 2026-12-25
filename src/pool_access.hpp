// The batch kernels' access to their Pool's scratch data (src/kernels.cpp's shared loop). Internal
// to the library; not installed.
#pragma once

#include "mj_franka/pool.hpp"

namespace mj_franka::detail {

struct PoolAccess {
  static void prepare_kinematics(Pool &pool) { pool.prepare_kinematics(); }
  static mjData *kinematics(const Pool &pool, int worker) { return pool.kinematics(worker); }
  static mjData *scratch(Pool &pool) { return pool.scratch(); }
};

}  // namespace mj_franka::detail
