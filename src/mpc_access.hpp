// Library-internal access to Mpc<CartesianImpedance> (src/mpc_loop.cpp), for SphereMpc's wrapper
// (src/mpc.cpp). Not installed.
#pragma once

#include <cstdint>

#include "mj_franka/mpc.hpp"

namespace mj_franka::detail {

struct MpcAccess {
  // A request whose observation the executor issued is returned, and predicted whole, even if
  // the run ends meanwhile (its answer is then kEnded): SphereMpc records every decision it
  // observed. Before start().
  static void plan_after_end(Mpc<CartesianImpedance> &mpc);
  // Wall time since start(), as the logs record it; and the handed request's snapshot time.
  static std::int64_t now_ns(const Mpc<CartesianImpedance> &mpc);
  static std::int64_t snapshot_wall_ns(const Mpc<CartesianImpedance> &mpc);
  // Entries dropped from the full tick and event logs, apart.
  static std::int64_t dropped_ticks(const Mpc<CartesianImpedance> &mpc);
  static std::int64_t dropped_events(const Mpc<CartesianImpedance> &mpc);
};

}  // namespace mj_franka::detail
