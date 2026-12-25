// The robot's internal joint impedance controller, driven by a desired state (docs/motion.md,
// step 4; issue #58).
//
// A Motion turns a client's command into the robot's desired state (q_d, dq_d), checks it, and
// tracks it with the robot's internal joint impedance controller. A JointImpedance is that last
// part alone: per 1 ms period it tracks a desired state the caller supplies, for one physics step,
// then runs the collision reflex. It is the arithmetic Motion and CartesianMotion use, so the same
// desired states give bitwise the same arm. It applies no filter, rate limiter or command checks:
// whoever produced the desired state owns them (an FCI server, for instance).
//
// Per period: the packaged servo, driven at q_d + (D / K) dq_d, applies
// clamp(K (q_d - q) + D (dq_d - dq), forcerange); the Coriolis feedforward is added; one physics
// step runs; then the reflex. Between periods d is current (positions, velocities, kinematics and
// qfrc_bias describe the arm the next period acts on), as with TorqueControl.
#pragma once

#include <mujoco/mujoco.h>

#include <array>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include "mj_franka/checkpoint.hpp"
#include "mj_franka/controller.hpp"
#include "mj_franka/model.hpp"
#include "mj_franka/motion.hpp"
#include "mj_franka/pool.hpp"
#include "mj_franka/rollout.hpp"

namespace mj_franka {

// One control period.
struct JointImpedanceStep {
  std::int64_t period = 0;  // index from start(), 0-based
  double time = 0.0;        // mjData time after the period's physics step (s)
  MotionStatus status = MotionStatus::kRunning;  // after this period
  // The desired state tracked (rad, rad/s).
  std::array<double, 7> q_d{}, dq_d{};
  // Measured after the physics step: joint positions, velocities, and the joint torque the
  // controller applied (servo force plus the Coriolis feedforward; N m). Gravity compensation is
  // not in it.
  std::array<double, 7> q{}, dq{}, tau{};
  // The reflex's external load at the physics step (tau_ext, then the wrench at the reflex site,
  // as Controller::external) and its largest fraction of a threshold.
  std::array<double, 13> load{};
  double reflex_use = 0.0;
};

class JointImpedance {
 public:
  // Throws std::invalid_argument for a model timestep other than 1 ms or a non-direct target
  // mapping, as a Motion does. The PandaModel's mjModel must outlive the object.
  explicit JointImpedance(const PandaModel &panda);
  JointImpedance(const JointImpedance &) = delete;
  JointImpedance &operator=(const JointImpedance &) = delete;

  const PandaModel &panda() const { return panda_; }

  // Start at d's state, holding its joints, and make d current (mj_forward). Allowed when idle or
  // after the previous control ended (after a reflex, this is error recovery).
  void start(mjData *d);
  // One control period tracking (q_d, dq_d), each 7 values. A non-finite value faults before the
  // physics step. d must be as start(), restore() or the last step left it: call mj_forward after
  // changing it. Throws std::logic_error unless running.
  const JointImpedanceStep &step(mjData *d, const double *q_d, const double *dq_d);
  // End the control now, before the next period, with status stopped and this reason (an Mpc's
  // stop fallback, as TorqueControl::halt). Throws std::logic_error unless running.
  void halt(const char *reason);

  // The control's whole state with d's, and its restoration, which leaves d current: continuing
  // from a restored checkpoint is bitwise the same as continuing from the captured state.
  Checkpoint capture(const mjData *d) const;
  void capture_into(const mjData *d, Checkpoint &out) const;
  void restore(mjData *d, const Checkpoint &checkpoint);

  MotionStatus status() const { return status_; }
  const std::string &reason() const { return reason_; }
  // The check a fault ended the control with (RolloutCause, its joint and value); else none.
  const StopCause &fault_cause() const { return cause_; }
  const JointImpedanceStep &last() const { return p_; }

 private:
  friend struct detail::CheckpointAccess;
  void end(MotionStatus status, const char *reason, StopCause cause = {});

  const PandaModel &panda_;
  PandaModel one_;  // the arm with a one-period tick: the internal controller's physics step
  Controller controller_;
  std::array<double, 7> stiffness_{}, damping_{};  // the servo's K and D, per joint
  MotionStatus status_ = MotionStatus::kIdle;
  std::string reason_;
  StopCause cause_;
  JointImpedanceStep p_;
};

namespace detail {
struct KernelAccess;  // the Python binding's batch form (src/kernel_batch.hpp)
}

// Batches of JointImpedance rollouts from one checkpoint on a worker pool (docs/rollout.md,
// #100): every candidate tracks its own desired states, period by period, from its own state.
class JointImpedancePool {
 public:
  // workers and pin as Pool's.
  JointImpedancePool(const PandaModel &panda, int workers, bool pin = true);

  int workers() const { return pool_.workers(); }

  // Item i restores parent (a JointImpedance checkpoint of this model, running) and tracks
  // periods[i] desired states, q_d from q_d + i * q_d_stride and dq_d from dq_d + i * dq_d_stride
  // (7 values each per period, rad and rad/s, as JointImpedance::step takes them), until they end
  // or the control does. Children, results, trace and outcomes as TorquePool's.
  //
  // The contract (docs/rollout.md): before any worker is touched it throws std::invalid_argument
  // unless the parent is a joint_impedance checkpoint of this model that may be branched from
  // (running), there are enough children, every periods[i] is >= 0 and every q_d and dq_d to be
  // run is finite; the pool is then unchanged. A candidate of 0 periods is an identity rollout.
  // Status: complete or reflex; stop_step 1 if it stopped, else 0.
  // terminate and ids (docs/outcomes.md, "Application termination"): as Pool's. The callback is
  // checked after each period's physics step, after the control's own checks; one physics step
  // per period, so its stop is always judge (stop_step 1), whose child may be branched from.
  void rollout(const Checkpoint &parent, const double *q_d, size_t q_d_stride, const double *dq_d,
               size_t dq_d_stride, const int *periods, int n, std::span<Checkpoint> children,
               RolloutResult *results = nullptr, double *trace = nullptr,
               size_t trace_stride = 0, RolloutOutcome *outcomes = nullptr,
               const TraceSpec *spec = nullptr,
               const Terminate *terminate = nullptr, std::span<const std::int64_t> ids = {});

  // The command period: 1 ms, one physics step.
  double period_s() const { return panda_.model()->opt.timestep; }
  int steps_per_period() const { return 1; }
  // The trace's columns: TorquePool's (ImpedancePool's 25).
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
  friend struct detail::KernelAccess;
  void run(const Checkpoint &parent, const double *q_d, size_t q_d_stride, const double *dq_d,
           size_t dq_d_stride, const int *periods, int n, std::span<Checkpoint> children,
           RolloutResult *results, double *trace, size_t trace_stride, RolloutOutcome *outcomes,
           const TraceSpec &spec,
           const Terminate *terminate, std::span<const std::int64_t> ids);

  const PandaModel &panda_;
  Pool pool_;
  std::vector<std::unique_ptr<JointImpedance>> ctl_;  // one per worker
  std::vector<char> arm_;  // per body: whether it belongs to the arm (contact flag)
  std::array<double, 16> F_T_EE_{};
};

}  // namespace mj_franka
