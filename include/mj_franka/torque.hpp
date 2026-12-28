// The Panda's external torque control in simulation (docs/torque.md, issue #29).
//
// A TorqueControl runs libfranka-style torque control (franka::Robot::control with a Torques
// callback) on a caller-owned mjData. Per 1 ms control period the caller's seven joint torques
// become the published torque exactly as libfranka 0.9.2 makes it: its low-pass filter, then its
// torque rate limiter, against the last published torque (the robot's tau_J_d). The simulated
// robot applies that torque, clamped to the joints' torque limits, for one physics step, then runs
// the collision reflex. The published torque is libfranka's, bitwise; everything the robot does
// with it is a simulation model (docs/torque.md says which parts and how), including the robot's
// torque rate check (controller_torque_discontinuity, #134), which refuses a published torque that
// changes faster than the profile's max_torque_rate before it is applied.
//
// The torque is libfranka's: link-side joint torque without gravity. The model compensates
// gravity, as the robot does; Coriolis is the caller's to add, as libfranka's examples do, and
// coriolis() gives it. Between periods d is current: its positions, velocities and every
// quantity derived from them (kinematics, Jacobians, qfrc_bias) describe the arm the next torque
// acts on.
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
#include "mj_franka/outcome.hpp"
#include "mj_franka/model.hpp"
#include "mj_franka/motion.hpp"
#include "mj_franka/pool.hpp"
#include "mj_franka/rollout.hpp"

namespace mj_franka {

// TorqueConfig: motion.hpp, which a motion with an external torque shares.

enum TorqueFlag : std::uint32_t {
  kTorqueFiltered = 1u << 0,   // the low-pass filter ran
  kTorqueLimited = 1u << 1,    // the rate limiter changed the torque
  kTorqueSaturated = 1u << 2,  // a joint's torque limit clamped the applied torque
};

// One control period.
struct TorqueStep {
  std::int64_t period = 0;  // index from start(), 0-based
  double time = 0.0;        // mjData time after the period's physics step (s)
  std::uint32_t flags = 0;
  MotionStatus status = MotionStatus::kRunning;  // after this period
  // The caller's torque, the published one (libfranka's tau_J_d), and the torque the arm
  // received: the published one clamped to the torque limits, as MuJoCo applied it (actuator
  // force plus qfrc_applied; N m). Gravity compensation is not in any of them.
  std::array<double, 7> requested{}, published{}, applied{};
  // coriolis() of the state the torque acted on, as the period began.
  std::array<double, 7> coriolis{};
  // Measured after the physics step.
  std::array<double, 7> q{}, dq{};
  // The reflex's external load at the physics step (tau_ext, then the wrench at the reflex site,
  // as Controller::external) and its largest fraction of a threshold.
  std::array<double, 13> load{};
  double reflex_use = 0.0;
};

class TorqueControl {
 public:
  // Throws std::invalid_argument for a model timestep other than 1 ms, a non-direct target
  // mapping, or a cutoff_frequency that is not finite and > 0. The PandaModel's mjModel must
  // outlive the object. check_rate is the robot's torque
  // rate check (rate_error), on as on the robot. Off, a torque is applied however fast it
  // changes: for the robot's own internal controllers, which the check does not cover, and for
  // callers that check it themselves or compare with a reference that did not (docs/torque.md).
  TorqueControl(const PandaModel &panda, TorqueConfig config = {}, bool check_rate = true);
  TorqueControl(const TorqueControl &) = delete;
  TorqueControl &operator=(const TorqueControl &) = delete;

  const TorqueConfig &config() const { return c_; }
  const PandaModel &panda() const { return panda_; }
  bool check_rate() const { return check_rate_; }

  // Start at d's state, with no published torque yet (tau_J_d = 0), and make d current
  // (mj_forward). Allowed when idle or after the previous control ended (after a reflex, this is
  // error recovery).
  void start(mjData *d);
  // The same, with tau_J_d the torque the robot last reported publishing (the state's tau_J_d the
  // first command answers): the filter, the limiter and the rate check start from it, as
  // libfranka's start from the state's (an FCI server's segment, #134).
  void start(mjData *d, const std::array<double, 7> &tau_J_d);
  // One control period: tau (7) through the filter and the rate limiter, then one physics step,
  // the collision reflex, and the position and velocity stages of the next state (mj_step1), so d
  // is current again. A non-finite torque, or with check_rate one rate_error refuses (status
  // fault, reason controller_torque_discontinuity), faults before the physics step: d and
  // tau_J_d are left unchanged. d must be as start(),
  // restore() or the last step left it: call mj_forward after changing it. Throws
  // std::logic_error unless running.
  const TorqueStep &step(mjData *d, const double *tau);
  // End a running control with status stopped and this reason: a caller's own declared stop
  // (CartesianImpedance's stop_force). The robot is left as the last period left it.
  void halt(const char *reason);
  // Step through n torques (n x 7, row-major) until the control ends.
  MotionStatus run(mjData *d, const double *taus, int n, std::vector<TorqueStep> *trace = nullptr);

  // The robot's torque rate check (model, #97 and #134): "controller_torque_discontinuity" if a
  // published torque changes faster than the profile's max_torque_rate (1000 N m/s) from the
  // last published one (tau_J_d) on any joint, |published - tau_J_d| / 1 ms > max_torque_rate;
  // nullptr otherwise. Both are commanded torques, without gravity. libfranka's limiter, at
  // kMaxTorqueRate = 1000 - 1e-3 N m/s, keeps every torque it publishes inside it. A failing
  // check is recorded in cause, if given: the first joint past it and its rate.
  const char *rate_error(const std::array<double, 7> &published) const;
  // The same check from another last published torque: the one the robot reported, where it
  // differs from the one this control holds (an FCI server's state, published at another
  // precision than it received the torque).
  const char *rate_error(const std::array<double, 7> &published,
                         const std::array<double, 7> &tau_J_d, StopCause *cause = nullptr) const;

  // The model's Coriolis and centrifugal torque on the arm at d's state, qfrc_bias -
  // qfrc_gravcomp: franka::Model::coriolis's counterpart.
  std::array<double, 7> coriolis(const mjData *d) const;

  // The control's whole state with d's (world, the reflex's controller, and the last published
  // torque in extra), and its restoration, which leaves d current: continuing from a restored
  // checkpoint is bitwise the same as continuing from the captured state.
  Checkpoint capture(const mjData *d) const;
  // The same into out, reusing its buffer: allocates nothing when out already has this control's
  // shape (a batch's children).
  void capture_into(const mjData *d, Checkpoint &out) const;
  void restore(mjData *d, const Checkpoint &checkpoint);

  MotionStatus status() const { return status_; }
  const std::string &reason() const { return reason_; }
  // The check a fault ended the control with (RolloutCause, its joint and value); else none.
  const StopCause &fault_cause() const { return cause_; }
  const TorqueStep &last() const { return p_; }
  // The last published torque: the robot's tau_J_d.
  const std::array<double, 7> &tau_J_d() const { return tau_J_d_; }

 private:
  friend struct detail::CheckpointAccess;
  void end(MotionStatus status, const char *reason, StopCause cause = {});

  const PandaModel &panda_;
  TorqueConfig c_;
  bool check_rate_;
  std::uint64_t config_id_;  // control_config_id of its checkpoints (docs/rollout.md)
  PandaModel one_;  // the arm with a one-period tick: the reflex's controller
  Controller controller_;
  std::array<double, 7> kp_{}, kv_{}, ctrl_lo_{}, ctrl_hi_{}, force_lo_{}, force_hi_{};

  MotionStatus status_ = MotionStatus::kIdle;
  std::string reason_;
  StopCause cause_;
  std::array<double, 7> tau_J_d_{};
  TorqueStep p_;
};

namespace detail {
struct KernelAccess;  // the Python binding's batch form (src/kernel_batch.hpp)
}

// Batches of TorqueControl rollouts from one checkpoint on a worker pool (docs/rollout.md, #100):
// every candidate runs its own torque sequence, period by period, through its own filter, rate
// limiter, rate check and reflex.
class TorquePool {
 public:
  // config and check_rate as TorqueControl's; workers and pin as Pool's. Every worker runs the
  // same configuration.
  TorquePool(const PandaModel &panda, TorqueConfig config, bool check_rate, int workers,
             bool pin = true);

  int workers() const { return pool_.workers(); }
  const TorqueConfig &config() const { return c_; }
  bool check_rate() const { return check_rate_; }

  // Item i restores parent (a TorqueControl or CartesianImpedance checkpoint of this model and
  // control configuration, running) and runs periods[i] torques from torques + i * torques_stride
  // (7 values each, N m, without gravity, as TorqueControl::step takes them) until they end or the
  // control does. It writes children[i] (reshaped if needed, else reused: no allocation),
  // results[i] if given, and, if trace is given, periods[i] rows of trace_columns().size() from
  // trace + i * trace_stride (rows past a candidate's end are left as the caller wrote them).
  //
  // The contract (docs/rollout.md): before any worker is touched it throws std::invalid_argument
  // unless the parent is a torque checkpoint of this pool's control configuration that may be
  // branched from (running), there are enough children, every periods[i] is >= 0 and every torque
  // to be run is finite; the pool is then unchanged. A candidate of 0 periods is an identity
  // rollout: its child is the parent, bit for bit. Status: complete, reflex, or fault (a torque
  // the robot's rate check refuses, before its physics step: that period counts in periods, not
  // in steps, with stop_step 0, and its trace row's load is zero); stop_step 1 if it stopped at
  // a physics step (the reflex), else 0.
  //
  // An empty children span asks for none (docs/outcomes.md, children=False). outcomes, if given,
  // gets each candidate's terminal record (docs/outcomes.md), with the trace's end effector; a
  // zero-period candidate's is the parent's (parent_outcome()). spec, if given, chooses the
  // trace's column groups (trace_layout(spec->columns, bodies) gives a row's width and each
  // group's offset), the bodies it follows, the terminal body block and the NaN rows (TraceSpec,
  // docs/outcomes.md); without it a trace has trace_columns(). The groups: tau the applied torque,
  // command the caller's torque; no desired.
  // terminate and ids (docs/outcomes.md, "Application termination"): as Pool's. The callback is
  // checked after each period's physics step, after the control's own checks; one physics step
  // per period, so its stop is always judge (stop_step 1), whose child may be branched from.
  void rollout(const Checkpoint &parent, const double *torques, size_t torques_stride,
               const int *periods, int n, std::span<Checkpoint> children,
               RolloutResult *results = nullptr, double *trace = nullptr,
               size_t trace_stride = 0, RolloutOutcome *outcomes = nullptr,
               const TraceSpec *spec = nullptr,
               const Terminate *terminate = nullptr, std::span<const std::int64_t> ids = {});

  // The command period: 1 ms, one physics step.
  double period_s() const { return panda_.model()->opt.timestep; }
  int steps_per_period() const { return 1; }
  // The trace's columns: ImpedancePool's 25, with the same meaning (the end effector is the
  // Franka Hand's, F_T_NE = kFrankaHandF_T_NE, NE_T_EE the identity).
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
  void run(const Checkpoint &parent, const double *torques, size_t torques_stride,
           const int *periods, int n, std::span<Checkpoint> children, RolloutResult *results,
           double *trace, size_t trace_stride, RolloutOutcome *outcomes, const TraceSpec &spec,
           const Terminate *terminate, std::span<const std::int64_t> ids);

  const PandaModel &panda_;
  TorqueConfig c_;
  bool check_rate_;
  Pool pool_;
  std::vector<std::unique_ptr<TorqueControl>> ctl_;  // one per worker
  std::vector<char> arm_;  // per body: whether it belongs to the arm (contact flag)
  std::array<double, 16> F_T_EE_{};
};

}  // namespace mj_franka
