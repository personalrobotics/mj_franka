// TorquePool's and JointImpedancePool's batches in the Python binding's form: the commands read in
// place as NumPy gives them (n x T x 7, which is already the C++ layout), and trace rows past each
// candidate's end set to NaN by its worker, so the calling thread does no per-period work
// (docs/rollout.md, "The calling thread"). Internal to the library; not installed.
#pragma once

#include "mj_franka/joint_impedance.hpp"
#include "mj_franka/torque.hpp"

namespace mj_franka::detail {

struct KernelAccess {
  // As TorquePool::rollout, with trace (if given) holding trace_rows rows per candidate, every one
  // written.
  static void rollout(TorquePool &pool, const Checkpoint &parent, const double *torques,
                      size_t torques_stride, const int *periods, int n,
                      std::span<Checkpoint> children, RolloutResult *results, double *trace,
                      int trace_rows) {
    pool.run(parent, torques, torques_stride, periods, n, children, results, trace,
             size_t(trace_rows) * TorquePool::trace_columns().size(), trace_rows);
  }
  // As JointImpedancePool::rollout, with the trace as above.
  static void rollout(JointImpedancePool &pool, const Checkpoint &parent, const double *q_d,
                      size_t q_d_stride, const double *dq_d, size_t dq_d_stride,
                      const int *periods, int n, std::span<Checkpoint> children,
                      RolloutResult *results, double *trace, int trace_rows) {
    pool.run(parent, q_d, q_d_stride, dq_d, dq_d_stride, periods, n, children, results, trace,
             size_t(trace_rows) * JointImpedancePool::trace_columns().size(), trace_rows);
  }
};

}  // namespace mj_franka::detail
