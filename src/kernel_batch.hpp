// The 1 ms kernels' batches in the Python binding's form: the commands read in place as NumPy
// gives them (n x T x 7, which is already the C++ layout; CartesianMotionPool's poses 4 x 4
// row-major, transposed by the worker), and trace rows past each candidate's end set to NaN by its
// worker, so the calling thread does no per-period work (docs/rollout.md, "The calling thread").
// Internal to the library; not installed.
#pragma once

#include "mj_franka/cartesian_motion.hpp"
#include "mj_franka/joint_impedance.hpp"
#include "mj_franka/motion.hpp"
#include "mj_franka/torque.hpp"

namespace mj_franka::detail {

struct KernelAccess {
  // As TorquePool::rollout, with trace (if given) holding trace_rows rows per candidate, every one
  // written, and outcomes as rollout's.
  static void rollout(TorquePool &pool, const Checkpoint &parent, const double *torques,
                      size_t torques_stride, const int *periods, int n,
                      std::span<Checkpoint> children, RolloutResult *results, double *trace,
                      int trace_rows, RolloutOutcome *outcomes) {
    pool.run(parent, torques, torques_stride, periods, n, children, results, trace,
             size_t(trace_rows) * TorquePool::trace_columns().size(), trace_rows, outcomes);
  }
  // As JointImpedancePool::rollout, with the trace as above.
  static void rollout(JointImpedancePool &pool, const Checkpoint &parent, const double *q_d,
                      size_t q_d_stride, const double *dq_d, size_t dq_d_stride,
                      const int *periods, int n, std::span<Checkpoint> children,
                      RolloutResult *results, double *trace, int trace_rows,
                      RolloutOutcome *outcomes) {
    pool.run(parent, q_d, q_d_stride, dq_d, dq_d_stride, periods, n, children, results, trace,
             size_t(trace_rows) * JointImpedancePool::trace_columns().size(), trace_rows,
             outcomes);
  }
  // As MotionPool::rollout, with the trace as above.
  static void rollout(MotionPool &pool, const Checkpoint &parent, const double *commands,
                      size_t commands_stride, const int *periods, int n,
                      std::span<Checkpoint> children, RolloutResult *results,
                      const double *law_targets, size_t law_stride, const bool *finish,
                      double *trace, int trace_rows, RolloutOutcome *outcomes) {
    pool.run(parent, commands, commands_stride, periods, n, children, results, law_targets,
             law_stride, finish, trace, size_t(trace_rows) * MotionPool::trace_columns().size(),
             trace_rows, outcomes);
  }
  // As CartesianMotionPool::rollout, with the trace as above, and poses (when pose) 4 x 4
  // row-major per period, as NumPy gives them: the worker transposes each period. Law targets
  // are as the law takes them (target_width values per period).
  static void rollout(CartesianMotionPool &pool, const Checkpoint &parent, const double *commands,
                      size_t commands_stride, const double *elbows, size_t elbows_stride,
                      const int *periods, int n, std::span<Checkpoint> children,
                      RolloutResult *results, const double *law_targets, size_t law_stride,
                      const bool *finish, double *trace, int trace_rows,
                      RolloutOutcome *outcomes) {
    pool.run(parent, commands, commands_stride, true, elbows, elbows_stride, periods, n,
             children, results, law_targets, law_stride, finish, trace,
             size_t(trace_rows) * CartesianMotionPool::trace_columns().size(), trace_rows,
             outcomes);
  }
  // A motion's reflex load at its last period's physics step (MotionPeriod and CartesianPeriod
  // carry none).
  static const std::array<double, 13> &load(const Motion &m);
  static const std::array<double, 13> &load(const CartesianMotion &m);
};

}  // namespace mj_franka::detail
