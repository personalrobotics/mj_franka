// The Panda's Cartesian pose and Cartesian velocity motion generators in simulation
// (docs/cartesian.md, issue #28).
//
// A CartesianMotion runs one libfranka-style franka::CartesianPose or franka::CartesianVelocities
// motion on a caller-owned mjData. Per 1 ms control period the caller's command (and optional
// elbow) becomes the published command exactly as libfranka 0.9.2 makes it: its low-pass filter,
// then its rate limiter, against the robot's desired Cartesian state. The simulated robot then
// updates that state, solves its inverse kinematics for the desired joints, checks the result,
// and tracks the desired joints with its internal joint impedance controller for one physics
// step, as Motion does (motion.hpp). The published command is libfranka's, bitwise; everything
// the robot does with it is a simulation model (docs/cartesian.md says which parts and how).
//
// Poses are 16 values, column-major, as libfranka's O_T_EE: the end effector frame EE in the
// robot base frame O (metres). Twists are [v, w]: the EE origin's linear velocity (m/s) and the
// angular velocity (rad/s), both in O. An elbow is [q3 (rad), the sign of q4 - q_elbow_flip].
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

namespace mj_franka {

enum class CartesianType : int {
  kPose = 0,      // the caller commands O_T_EE (franka::CartesianPose)
  kVelocity = 1,  // the caller commands O_dP_EE (franka::CartesianVelocities)
};

// kFrankaHandF_T_NE and kIdentityTransform: motion.hpp.

struct CartesianConfig {
  CartesianType type = CartesianType::kPose;
  InternalController controller = InternalController::kJointImpedance;
  // libfranka's control() arguments, with its defaults.
  bool limit_rate = true;
  double cutoff_frequency = 100.0;
  // At rest: the twist's translational and rotational norms, the elbow's velocity and every
  // |dq_d| at or below this (m/s, rad/s). A motion finishes, and a stop ends, at rest.
  double rest_velocity = 1e-3;
  // stop() (mj_franka's stop policy, docs/cartesian.md): the desired twist and elbow rate at the
  // stop fall to zero along cos^2 with these peak decelerations (m/s^2, rad/s^2, rad/s^2): its
  // translation, rotation and elbow. A stop that has not reached rest max_stop_periods after that
  // ends with a fault.
  std::array<double, 3> stop_deceleration{1.0, 2.0, 2.0};
  int max_stop_periods = 1000;
  // The end effector: EE = F * F_T_NE * NE_T_EE (F the flange). F_T_NE is set in Desk on a
  // robot; NE_T_EE is libfranka's Robot::setEE.
  std::array<double, 16> F_T_NE = kFrankaHandF_T_NE;
  std::array<double, 16> NE_T_EE = kIdentityTransform;
  // With an external torque, as MotionConfig's (motion.hpp); the law observes this end effector.
  bool external_torque = false;
  TorqueConfig torque{};
  bool add_coriolis = true;
  // Under the internal Cartesian impedance controller, as MotionConfig's (motion.hpp).
  std::array<double, 6> cartesian_stiffness = kDefaultCartesianStiffness;
  std::array<double, 16> EE_T_K = kIdentityTransform;
};

struct CartesianDesired;  // internal: a period's desired state (src/cartesian_desired.hpp)

// One control period. Flags and status are Motion's (motion.hpp).
struct CartesianPeriod {
  std::int64_t period = 0;
  double time = 0.0;
  std::uint32_t flags = 0;
  MotionStatus status = MotionStatus::kRunning;
  // The caller's command and the published one: a pose (16) or a twist (the first 6).
  std::array<double, 16> command{}, published{};
  bool elbow = false;                                    // an elbow was commanded
  std::array<double, 2> elbow_command{}, elbow_published{};
  // The robot's desired Cartesian state after this period.
  std::array<double, 16> O_T_EE_c{};
  std::array<double, 6> O_dP_EE_c{}, O_ddP_EE_c{};
  std::array<double, 2> elbow_c{};
  double delbow_c = 0.0, ddelbow_c = 0.0;
  // Its inverse kinematics: the desired joints, and the Newton steps that found them.
  std::array<double, 7> q_d{}, dq_d{}, ddq_d{};
  int ik_iterations = 0;
  double ik_residual = 0.0;
  // Measured after the physics step (or, for a period that faulted before it, as the period
  // began, with zero torque): joints, applied joint torque (N m), and the end effector pose of
  // the measured joints.
  std::array<double, 7> q{}, dq{}, tau{};
  std::array<double, 16> O_T_EE{};
  // With an external torque or under the internal Cartesian impedance controller, as
  // MotionPeriod's (tau: the torque the arm received).
  std::array<double, 7> tau_task{}, tau_requested{}, tau_published{}, coriolis{};
};

class CartesianMotion {
 public:
  // Throws std::invalid_argument for a model timestep other than 1 ms, a non-direct target
  // mapping, an F_T_NE or NE_T_EE that is not a homogeneous transform, a gain or limit outside
  // its range (docs/api.md, "What each configuration accepts"), or, under the internal Cartesian
  // impedance controller, as Motion's. The PandaModel's mjModel must outlive the motion.
  CartesianMotion(const PandaModel &panda, CartesianConfig config = {});
  // With an external torque (config.external_torque set), as Motion's.
  CartesianMotion(const PandaModel &panda, CartesianConfig config, TorqueLaw &law);
  ~CartesianMotion();
  CartesianMotion(const CartesianMotion &) = delete;
  CartesianMotion &operator=(const CartesianMotion &) = delete;

  const CartesianConfig &config() const { return c_; }
  const PandaModel &panda() const { return panda_; }

  // Start at d's state: q_d the measured joints, O_T_EE_c = forward(q_d), at rest, the elbow
  // (q3, the sign of q4). Allowed when idle or after the previous motion ended.
  void start(mjData *d);
  // One control period: command (16 or 6 values) and elbow (2 values, or null for none). finished
  // makes it the last period. Throws std::logic_error unless running.
  const CartesianPeriod &step(mjData *d, const double *command, const double *elbow = nullptr,
                              bool finished = false);
  // With an external torque, as Motion's: both streams in the robot's libfranka's order, the
  // law's target its target_width() values, finish as MotionFinish says.
  const CartesianPeriod &step(mjData *d, const double *command, const double *elbow,
                              const double *target, MotionFinish finish);
  // Interrupt: from the next period, ramp the desired twist and the elbow's rate down to zero
  // (config().stop_deceleration), then hold, until at rest.
  void stop() { stopping_ = true; }
  // Step through n commands (n x 16 or n x 6, row after row) and, if given, n elbows (n x 2)
  // until the motion ends; with finish, the last command finishes it. Returns the status.
  MotionStatus run(mjData *d, const double *commands, int n, const double *elbows, bool finish,
                   std::vector<CartesianPeriod> *trace = nullptr);
  // With an external torque: n commands, elbows (or null) and targets (n x target_width).
  MotionStatus run(mjData *d, const double *commands, int n, const double *elbows,
                   const double *targets, MotionFinish finish,
                   std::vector<CartesianPeriod> *trace = nullptr);

  // The motion's whole state with d's (world, internal controller, and the desired state in
  // extra), and its restoration: continuing from a restored checkpoint is bitwise the same as
  // continuing from the captured state. With an external torque or under the internal Cartesian
  // impedance controller, also the torque stream's state, and the law's in the law block if it
  // declares state (as Motion::capture), and restore leaves d current.
  Checkpoint capture(const mjData *d) const;
  // The same into out, reusing its buffer when it has the shape already (no allocation).
  void capture_into(const mjData *d, Checkpoint &out) const;
  void restore(mjData *d, const Checkpoint &checkpoint);

  // O_T_EE of joints q under this motion's end effector (the robot model's kinematics).
  std::array<double, 16> forward(const std::array<double, 7> &q) const;

  MotionStatus status() const { return status_; }
  const std::string &reason() const { return reason_; }
  // The check a fault ended the motion with (RolloutCause, its joint or axis and value); else none.
  const StopCause &fault_cause() const { return cause_; }
  const CartesianPeriod &last() const { return p_; }
  const std::array<double, 7> &q_d() const { return q_d_; }
  // The robot's desired state now: after start() or the last period.
  const std::array<double, 7> &dq_d() const { return dq_d_; }
  const std::array<double, 16> &O_T_EE_c() const { return O_T_EE_c_; }
  const std::array<double, 6> &O_dP_EE_c() const { return O_dP_EE_c_; }
  const std::array<double, 6> &O_ddP_EE_c() const { return O_ddP_EE_c_; }
  const std::array<double, 2> &elbow_c() const { return elbow_c_; }
  double delbow_c() const { return delbow_c_; }

 private:
  friend struct detail::CheckpointAccess;
  friend struct detail::KernelAccess;
  void end(MotionStatus status, const char *reason, StopCause cause = {});
  // A fault found before the period's physics step: the period records the arm as measured.
  const CartesianPeriod &fault(const mjData *d, const char *reason, StopCause cause = {});
  // Steps 1 to 5's command, desired state and checks for one command (null: re-send the last
  // published one, unconverted): the new desired state in n, or the fault's reason.
  const char *generate(const double *command, const double *elbow, CartesianDesired &n);
  // Commit a period's desired state n (after its checks).
  void commit(const CartesianDesired &n);
  void conclude(bool reflex, bool finished);

  const PandaModel &panda_;
  CartesianConfig c_;
  std::array<double, 16> F_T_EE_{};
  PandaModel one_;
  Controller controller_;
  std::array<double, 7> stiffness_{}, damping_{};

  MotionStatus status_ = MotionStatus::kIdle;
  std::string reason_;
  StopCause cause_;
  StopCause generated_;  // generate()'s failing check, for fault()
  bool stopping_ = false;
  int stop_periods_ = 0;
  // The last command sent through libfranka (a pose, or a twist in the first 6) and elbow: the
  // stop's ramp continues from them, as they are the filter's input.
  std::array<double, 16> last_command_{};
  std::array<double, 2> last_elbow_{};
  // The stop's ramp: its length (periods), the twist and elbow rate it starts from, and the pose
  // and elbow it commands.
  int stop_ramp_ = 0;
  std::array<double, 6> stop_twist_{};
  double stop_delbow_ = 0.0, stop_elbow_ = 0.0;
  std::array<double, 16> stop_pose_{};
  // The robot's desired state.
  std::array<double, 16> O_T_EE_c_{};
  std::array<double, 6> O_dP_EE_c_{}, O_ddP_EE_c_{};
  std::array<double, 2> elbow_c_{};
  double delbow_c_ = 0.0, ddelbow_c_ = 0.0;
  std::array<double, 7> q_d_{}, dq_d_{}, ddq_d_{};
  CartesianPeriod p_;
  // With an external torque: the last published command and elbow (re-sent when a finish skips
  // the generator), and the torque stream.
  std::array<double, 16> last_published_{};
  std::array<double, 2> last_elbow_published_{};
  bool last_had_elbow_ = false;
  std::unique_ptr<TorqueLaw> internal_law_;  // as Motion's
  std::unique_ptr<ExternalTorque> external_;
  bool internal_ = false;
};

// CartesianMotion's batch kernel (docs/rollout.md, #100), as MotionPool is Motion's: one
// CartesianMotion per worker, each candidate restored from the parent and stepped through
// CartesianMotion::step. It runs a pose or twist motion, with or without the elbow, under the
// internal joint impedance controller (layout cartesian_motion) or the internal Cartesian
// impedance controller (layout cartesian_motion_external), or with an external torque (#97;
// layout cartesian_motion_external), one law per worker.
class CartesianMotionPool {
 public:
  // workers and pin as Pool's; config as CartesianMotion's, which validates it.
  CartesianMotionPool(const PandaModel &panda, CartesianConfig config, int workers,
                      bool pin = true);
  // With an external torque, as MotionPool's (motion.hpp).
  CartesianMotionPool(const PandaModel &panda, CartesianConfig config,
                      std::span<TorqueLaw *const> laws, bool pin = true);

  int workers() const { return pool_.workers(); }
  const CartesianConfig &config() const { return c_; }

  // Item i restores parent (a CartesianMotion checkpoint of this model and configuration,
  // running) and steps periods[i] commands from commands + i * commands_stride (per period a pose,
  // 16 values column-major, or a twist, 6, as CartesianMotion::step takes them) and, with elbows,
  // the elbows from elbows + i * elbows_stride (2 per period; null: no elbow), until they end or
  // the motion does. finish, law_targets, children, results, trace, outcomes and the contract as
  // MotionPool's (motion.hpp).
  // terminate and ids (docs/outcomes.md, "Application termination"): as Pool's. The callback is
  // checked after each period's physics step, after the control's own checks; one physics step
  // per period, so its stop is always judge (stop_step 1), whose child may be branched from.
  void rollout(const Checkpoint &parent, const double *commands, size_t commands_stride,
               const double *elbows, size_t elbows_stride, const int *periods, int n,
               std::span<Checkpoint> children, RolloutResult *results = nullptr,
               const double *law_targets = nullptr, size_t law_stride = 0,
               const bool *finish = nullptr, double *trace = nullptr, size_t trace_stride = 0,
               RolloutOutcome *outcomes = nullptr, const TraceSpec *spec = nullptr,
               const Terminate *terminate = nullptr, std::span<const std::int64_t> ids = {});

  // The command period: 1 ms, one physics step.
  double period_s() const { return panda_.model()->opt.timestep; }
  int steps_per_period() const { return 1; }
  // The trace's columns: ImpedancePool's 25, the end effector the configuration's.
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
  // row_major: poses are 4 x 4 row-major (NumPy's), transposed by the worker per period.
  void run(const Checkpoint &parent, const double *commands, size_t commands_stride,
           bool row_major, const double *elbows, size_t elbows_stride, const int *periods, int n,
           std::span<Checkpoint> children, RolloutResult *results, const double *law_targets,
           size_t law_stride, const bool *finish, double *trace, size_t trace_stride,
           RolloutOutcome *outcomes, const TraceSpec &spec,
           const Terminate *terminate, std::span<const std::int64_t> ids);

  const PandaModel &panda_;
  CartesianConfig c_;
  std::vector<TorqueLaw *> laws_;  // as MotionPool's
  Pool pool_;
  std::vector<std::unique_ptr<CartesianMotion>> ctl_;  // one per worker
  std::vector<char> arm_;  // per body: whether it belongs to the arm (contact flag)
  std::array<double, 16> F_T_EE_{};
};

}  // namespace mj_franka
