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
  // A candidate's trace stride: spec.rows rows of spec's layout.
  template <class Kernel>
  static size_t stride(const Kernel &pool, const TraceSpec &spec) {
    return size_t(spec.rows) * size_t(pool.trace_layout(spec.columns, int(spec.bodies.size())).row);
  }
  // As TorquePool::rollout, with trace (if given) holding spec.rows rows per candidate of spec's
  // layout, every one written, and outcomes as rollout's.
  static void rollout(TorquePool &pool, const Checkpoint &parent, const double *torques,
                      size_t torques_stride, const int *periods, int n,
                      std::span<Checkpoint> children, RolloutResult *results, double *trace,
                      RolloutOutcome *outcomes, const TraceSpec &spec,
                      const Terminate *terminate = nullptr,
                      std::span<const std::int64_t> ids = {}) {
    pool.run(parent, torques, torques_stride, periods, n, children, results, trace,
             stride(pool, spec), outcomes, spec, terminate, ids);
  }
  // As JointImpedancePool::rollout, with the trace as above.
  static void rollout(JointImpedancePool &pool, const Checkpoint &parent, const double *q_d,
                      size_t q_d_stride, const double *dq_d, size_t dq_d_stride,
                      const int *periods, int n, std::span<Checkpoint> children,
                      RolloutResult *results, double *trace, RolloutOutcome *outcomes,
                      const TraceSpec &spec, const Terminate *terminate = nullptr,
                      std::span<const std::int64_t> ids = {}) {
    pool.run(parent, q_d, q_d_stride, dq_d, dq_d_stride, periods, n, children, results, trace,
             stride(pool, spec), outcomes, spec, terminate, ids);
  }
  // As MotionPool::rollout, with the trace as above.
  static void rollout(MotionPool &pool, const Checkpoint &parent, const double *commands,
                      size_t commands_stride, const int *periods, int n,
                      std::span<Checkpoint> children, RolloutResult *results,
                      const double *law_targets, size_t law_stride, const bool *finish,
                      double *trace, RolloutOutcome *outcomes, const TraceSpec &spec,
                      const Terminate *terminate = nullptr,
                      std::span<const std::int64_t> ids = {}) {
    pool.run(parent, commands, commands_stride, periods, n, children, results, law_targets,
             law_stride, finish, trace, stride(pool, spec), outcomes, spec, terminate, ids);
  }
  // As CartesianMotionPool::rollout, with the trace as above, and poses (when pose) 4 x 4
  // row-major per period, as NumPy gives them: the worker transposes each period. Law targets
  // are as the law takes them (target_width values per period).
  static void rollout(CartesianMotionPool &pool, const Checkpoint &parent, const double *commands,
                      size_t commands_stride, const double *elbows, size_t elbows_stride,
                      const int *periods, int n, std::span<Checkpoint> children,
                      RolloutResult *results, const double *law_targets, size_t law_stride,
                      const bool *finish, double *trace, RolloutOutcome *outcomes,
                      const TraceSpec &spec, const Terminate *terminate = nullptr,
                      std::span<const std::int64_t> ids = {}) {
    pool.run(parent, commands, commands_stride, true, elbows, elbows_stride, periods, n,
             children, results, law_targets, law_stride, finish, trace, stride(pool, spec),
             outcomes, spec, terminate, ids);
  }
  // A motion's reflex load at its last period's physics step (MotionPeriod and CartesianPeriod
  // carry none).
  static const std::array<double, 13> &load(const Motion &m);
  static const std::array<double, 13> &load(const CartesianMotion &m);
  // The law block of a motion's checkpoints (docs/outcomes.md, "Stateful native laws"): its
  // size and law_id, both 0 without an external torque's law that declares state.
  static int law_size(const Motion &m);
  static int law_size(const CartesianMotion &m);
  static std::uint64_t law_id(const Motion &m);
  static std::uint64_t law_id(const CartesianMotion &m);
  // A motion's external torque law, or null (none, or the internal Cartesian controller's).
  static TorqueLaw *law(Motion &m);
  static TorqueLaw *law(CartesianMotion &m);
};

}  // namespace mj_franka::detail
