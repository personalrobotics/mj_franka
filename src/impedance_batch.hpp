// ImpedancePool's batch in the Python binding's form: targets 4 x 4 row-major per period, as NumPy
// gives them, read in place, and trace rows past each candidate's end set to NaN by its worker, so
// the calling thread does no per-period work (docs/rollout.md, "The calling thread"). Internal to
// the library; not installed.
#pragma once

#include "mj_franka/impedance.hpp"

namespace mj_franka::detail {

struct ImpedancePoolAccess {
  // As ImpedancePool::rollout, but targets + i * targets_stride holds periods 4 x 4 row-major, and
  // trace (if given) holds trace_rows rows per candidate, and outcomes as rollout's.
  static void rollout_row_major(ImpedancePool &pool, const Checkpoint &parent,
                                const double *targets, size_t targets_stride, const int *periods,
                                int n, std::span<Checkpoint> children, RolloutResult *results,
                                const ImpedanceGains *gains, double *trace, int trace_rows,
                                RolloutOutcome *outcomes) {
    pool.run(parent, targets, targets_stride, periods, n, children, results, nullptr, gains, trace,
             size_t(trace_rows) * kImpedanceTraceWidth, outcomes, {true, trace ? trace_rows : 0});
  }
};

}  // namespace mj_franka::detail
