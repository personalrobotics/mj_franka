// An external Cartesian impedance controller on the torque step (docs/impedance.md, issue #29).
//
// CartesianImpedance is libfranka 0.9.2's examples/cartesian_impedance_control.cpp, without its
// nullspace term, computed natively each 1 ms period from the arm's own state:
//   tau = J^T (-K e - D J dq) + coriolis,   e = [p - p_d; -R vec(q^-1 * q_d)]
// with the end effector pose and Jacobian of the robot model's kinematics (as franka::Model gives
// them) and Coriolis from TorqueControl::coriolis, then sent through TorqueControl::step. It is a
// client-side controller sending torques, as on a robot: not the robot's internal Cartesian
// impedance controller, which is not modeled.
//
// ImpedancePool runs batches of candidate target sequences from one checkpoint on a worker pool:
// every candidate computes its own feedback from its own state, period by period, so candidates
// that meet an obstacle at different times each respond to their own contact.
#pragma once

#include <mujoco/mujoco.h>

#include <array>
#include <cstdint>
#include <limits>
#include <memory>
#include <span>
#include <string>
#include <type_traits>
#include <vector>

#include "mj_franka/cartesian_motion.hpp"
#include "mj_franka/checkpoint.hpp"
#include "mj_franka/pool.hpp"
#include "mj_franka/rollout.hpp"
#include "mj_franka/torque.hpp"

namespace mj_franka {

// Stiffness K (N/m, N m/rad) and damping D, 6 x 6 in the base frame, column-major, acting on the
// error [translation; rotation].
struct ImpedanceGains {
  std::array<double, 36> stiffness{}, damping{};
};

// K = R diag(translational, rotational) R^T per block, D = R diag(2 sqrt(k)) R^T: diagonal
// stiffness in a compliance frame C (O_R_C, 9 values column-major; identity when null), with
// libfranka's example's damping, 2 sqrt(k) per axis.
ImpedanceGains compliance_gains(const std::array<double, 3> &translational,
                                const std::array<double, 3> &rotational,
                                const double *O_R_C = nullptr);

struct ImpedanceConfig {
  TorqueConfig torque;  // libfranka's control() arguments (its defaults: filter and limiter on)
  // The robot's torque rate check (TorqueControl's check_rate, #134): on, as on the robot.
  bool check_rate = true;
  // The example's gains: 150 N/m and 10 N m/rad, damping 2 sqrt(k).
  ImpedanceGains gains = compliance_gains({150, 150, 150}, {10, 10, 10});
  // The end effector, as CartesianConfig's: EE = F * F_T_NE * NE_T_EE.
  std::array<double, 16> F_T_NE = kFrankaHandF_T_NE;
  std::array<double, 16> NE_T_EE = kIdentityTransform;
  // A declared stop, not the robot's: the control ends (status stopped, TorqueControl::halt)
  // after the first period whose estimated external force (the reflex's wrench estimate) has a
  // norm above this (N).
  double stop_force = std::numeric_limits<double>::infinity();
};

// One period: the target, the measured pose the torque was computed from (as the period began),
// the task torque (without Coriolis), and the torque step's row.
struct ImpedanceStep {
  std::array<double, 16> target{}, O_T_EE{};
  std::array<double, 7> tau_task{};
  TorqueStep torque;
};

class CartesianImpedance {
 public:
  // Throws std::invalid_argument as TorqueControl does, for an F_T_NE or NE_T_EE that is not a
  // homogeneous transform, or for a gain or stop_force outside its range (docs/api.md, "What
  // each configuration accepts").
  // The PandaModel's mjModel must outlive the object.
  CartesianImpedance(const PandaModel &panda, ImpedanceConfig config = {});
  CartesianImpedance(const CartesianImpedance &) = delete;
  CartesianImpedance &operator=(const CartesianImpedance &) = delete;

  const ImpedanceConfig &config() const { return c_; }
  // Change the gains between periods (configuration, not state: a checkpoint does not hold them).
  // Throws std::invalid_argument, the gains unchanged, for a value that is not finite.
  void set_gains(const ImpedanceGains &gains);

  void start(mjData *d) { torque_.start(d); }
  // One period toward target (O_T_EE_d, 16 values column-major). Throws std::logic_error unless
  // running.
  const ImpedanceStep &step(mjData *d, const double *target);
  // Step through n targets (n x 16) until the control ends.
  MotionStatus run(mjData *d, const double *targets, int n,
                   std::vector<ImpedanceStep> *trace = nullptr);

  // The task torque (without Coriolis) at joints q, velocities dq and target: the law alone.
  std::array<double, 7> torque(const std::array<double, 7> &q, const std::array<double, 7> &dq,
                               const double *target, std::array<double, 16> *O_T_EE = nullptr) const;
  std::array<double, 16> forward(const std::array<double, 7> &q) const;

  // TorqueControl's checkpoints: the same layout, interchangeable with its.
  Checkpoint capture(const mjData *d) const { return torque_.capture(d); }
  void capture_into(const mjData *d, Checkpoint &out) const { torque_.capture_into(d, out); }
  void restore(mjData *d, const Checkpoint &checkpoint) { torque_.restore(d, checkpoint); }

  // End the running control with status stopped and this reason, as TorqueControl::halt: the
  // robot is left as the last period left it (Mpc's stop fallback). Throws std::logic_error
  // unless running.
  void halt(const char *reason) { torque_.halt(reason); }
  MotionStatus status() const { return torque_.status(); }
  const std::string &reason() const { return torque_.reason(); }
  const ImpedanceStep &last() const { return p_; }
  const TorqueControl &torque_control() const { return torque_; }

 private:
  const PandaModel &panda_;
  ImpedanceConfig c_;
  TorqueControl torque_;
  std::array<double, 16> F_T_EE_{};
  ImpedanceStep p_;
};

// One item's outcome: its final status (running: it ran every period) and periods run.
struct ImpedanceResult {
  MotionStatus status = MotionStatus::kRunning;
  int periods = 0;
};

// The trace's row, per item and period (kImpedanceTraceWidth doubles): time, q (7), the end
// effector's position after the period (3), whether a contact touches the arm (0 or 1), and the
// reflex's load (13).
constexpr int kImpedanceTraceWidth = 1 + 7 + 3 + 1 + 13;

namespace detail {
struct ImpedancePoolAccess;  // the Python binding's batch form (src/impedance_batch.hpp)
}

class ImpedancePool {
 public:
  // workers and pin as Pool's. Every worker runs the same configuration, checked as
  // CartesianImpedance's before any worker is built; a batch may give each item its own gains.
  ImpedancePool(const PandaModel &panda, ImpedanceConfig config, int workers, bool pin = true);

  int workers() const { return pool_.workers(); }

  // Item i restores parent (a TorqueControl or CartesianImpedance checkpoint of this model,
  // running) and runs periods[i] targets from targets + i * targets_stride (16 values each,
  // column-major), each period its own feedback from its own state, until they end or the control
  // does. It writes children[i] (reshaped if needed, else reused: no allocation), results[i] if
  // given, and, if trace is given, periods[i] rows of kImpedanceTraceWidth from
  // trace + i * trace_stride. gains, if given, holds one ImpedanceGains per item.
  //
  // The contract (docs/rollout.md): before any worker is touched it throws std::invalid_argument
  // unless the parent is a torque checkpoint of this pool's control configuration that may be
  // branched from (running), there are enough children, every periods[i] is >= 0 and every target
  // row to be run and every gain is finite; the pool is then unchanged. A candidate of 0 periods
  // is an identity rollout: its child is the parent, bit for bit.
  //
  // An empty children span asks for none (docs/outcomes.md, children=False). outcomes, if given,
  // gets each candidate's terminal record (docs/outcomes.md), its end effector the configuration's
  // F_T_NE * NE_T_EE; a zero-period candidate's is the parent's (parent_outcome()). spec as
  // TorquePool's: tau the applied torque, command the period's target (16, as the call lays it
  // out); no desired.
  // terminate and ids (docs/outcomes.md, "Application termination"): as Pool's. The callback is
  // checked after each period's physics step, after the control's own checks; one physics step
  // per period, so its stop is always judge (stop_step 1), whose child may be branched from.
  void rollout(const Checkpoint &parent, const double *targets, size_t targets_stride,
               const int *periods, int n, std::span<Checkpoint> children,
               RolloutResult *results = nullptr, const ImpedanceGains *gains = nullptr,
               double *trace = nullptr, size_t trace_stride = 0,
               RolloutOutcome *outcomes = nullptr, const TraceSpec *spec = nullptr,
               const Terminate *terminate = nullptr, std::span<const std::int64_t> ids = {});
  // 0.4's form, with ImpedanceResult (deprecated; removal targeted for 0.6, docs/rollout.md). R is
  // deduced, so a literal nullptr picks the RolloutResult form above.
  template <class R, std::enable_if_t<std::is_same_v<R, ImpedanceResult>, int> = 0>
  [[deprecated("use RolloutResult (docs/rollout.md)")]] void rollout(
      const Checkpoint &parent, const double *targets, size_t targets_stride, const int *periods,
      int n, std::span<Checkpoint> children, R *results, const ImpedanceGains *gains = nullptr,
      double *trace = nullptr, size_t trace_stride = 0) {
    run(parent, targets, targets_stride, periods, n, children, nullptr, results, gains, trace,
        trace_stride, nullptr, TraceSpec{});
  }

  // The command period: 1 ms, one physics step.
  double period_s() const { return panda_.model()->opt.timestep; }
  int steps_per_period() const { return 1; }
  // The trace's columns, kImpedanceTraceWidth of them.
  static std::span<const char *const> trace_columns();
  // The parent's terminal record (docs/outcomes.md, batch.start), as Pool::parent_outcome: on
  // the calling thread, between batches; std::invalid_argument for a parent rollout refuses by
  // its identity.
  // With bodies and body_block, also body_block (bodies.size() x kBodyValues) := the parent's
  // bodies, as TraceSpec::terminal_bodies.
  RolloutOutcome parent_outcome(const Checkpoint &parent, std::span<const int> bodies = {},
                                double *body_block = nullptr);
  // The trace's layout for columns, following bodies bodies (TraceSpec, docs/outcomes.md): each
  // group's offset and the row's width. std::invalid_argument for a group it has not.
  TraceLayout trace_layout(TraceColumns columns, int bodies = 0) const;

 private:
  friend struct detail::ImpedancePoolAccess;
  // How a batch's arrays are laid out. The C++ form: column-major targets. The Python binding's:
  // row-major 4 x 4 targets (row_major), and spec.rows set, so that every row from a candidate's
  // end is NaN, set by its worker.
  void run(const Checkpoint &parent, const double *targets, size_t targets_stride,
           const int *periods, int n, std::span<Checkpoint> children, RolloutResult *results,
           ImpedanceResult *legacy, const ImpedanceGains *gains, double *trace,
           size_t trace_stride, RolloutOutcome *outcomes, const TraceSpec &spec,
           bool row_major = false, const Terminate *terminate = nullptr,
           std::span<const std::int64_t> ids = {});

  const PandaModel &panda_;
  ImpedanceConfig c_;
  Pool pool_;
  std::vector<std::unique_ptr<CartesianImpedance>> ctl_;  // one per worker
  std::vector<char> arm_;  // per body: whether it belongs to the arm (contact flag)
  std::array<double, 16> F_T_EE_{};  // the configuration's end effector, F_T_NE * NE_T_EE
};

}  // namespace mj_franka
