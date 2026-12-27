// The Panda's joint motion generators in simulation (docs/motion.md, issue #27).
//
// A Motion runs one libfranka-style joint-position or joint-velocity motion on a caller-owned
// mjData: per 1 ms control period the caller's command becomes the published command exactly as
// libfranka 0.9.2 makes it (its low-pass filter, then its rate limiter against the robot's
// desired state), and the simulated robot then updates its desired state, checks the command's
// continuity, and tracks the desired state with its internal joint impedance controller for one
// physics step. The published command is libfranka's, bitwise; everything the robot does with it
// is a simulation model (docs/motion.md says which parts and how).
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
#include "mj_franka/pool.hpp"

namespace mj_franka {

class TorqueLaw;  // torque_law.hpp
class ExternalTorque;  // internal
namespace detail {
struct CheckpointAccess;
struct KernelAccess;
}  // namespace detail

// libfranka's default flange-to-nominal-end-effector transform for the Franka Hand: a rotation
// of -pi/4 about z, then 0.1034 m along z (column-major).
constexpr std::array<double, 16> kFrankaHandF_T_NE{
    0.7071067811865476, -0.7071067811865476, 0, 0, 0.7071067811865476, 0.7071067811865476, 0, 0,
    0, 0, 1, 0, 0, 0, 0.1034, 1};
constexpr std::array<double, 16> kIdentityTransform{1, 0, 0, 0, 0, 1, 0, 0,
                                                    0, 0, 1, 0, 0, 0, 0, 1};

// libfranka's torque path: the arguments of control() for a Torques callback, with its defaults:
// the torque rate limiter, and the low-pass filter's cutoff (Hz; 1000 or more turns the filter
// off). TorqueControl's (torque.hpp), and a motion's with an external torque.
struct TorqueConfig {
  bool limit_rate = true;
  double cutoff_frequency = 100.0;
};

enum class MotionType : int {
  kJointPosition = 0,  // the caller commands joint positions q_c (rad)
  kJointVelocity = 1,  // the caller commands joint velocities dq_c (rad/s)
};

// The robot's internal controller (libfranka's ControllerMode).
enum class InternalController : int {
  kJointImpedance = 0,
  // A declared model of the robot's closed controller (docs/motion.md, "Under the internal
  // Cartesian impedance controller"; #96): a Cartesian impedance law at the stiffness frame K
  // toward the desired pose, with the joint servo in its null space.
  kCartesianImpedance = 1,
};

// libfranka's setDefaultBehavior Cartesian stiffness K_x (examples/examples_common.cpp, 0.9.2 and
// 0.21.3): N/m along x, y, z, then N m/rad about them, in the stiffness frame K.
constexpr std::array<double, 6> kDefaultCartesianStiffness{3000, 3000, 3000, 300, 300, 300};

struct MotionConfig {
  MotionType type = MotionType::kJointPosition;
  InternalController controller = InternalController::kJointImpedance;
  // libfranka's control() arguments, with its defaults: the rate limiter, and the low-pass
  // filter's cutoff (Hz; 1000 or more turns the filter off).
  bool limit_rate = true;
  double cutoff_frequency = 100.0;
  // At rest: every |dq_d| at or below this (rad/s). A motion finishes, and a stop ends, at rest.
  double rest_velocity = 1e-3;
  // A stop that has not reached rest after this many periods ends with a fault.
  int max_stop_periods = 1000;
  // With an external torque (docs/motion.md, "With an external torque"; libfranka's
  // control(torque_callback, motion_callback)): the robot runs no internal controller and applies
  // a TorqueLaw's torque, which the motion is constructed with, published through libfranka's
  // torque path with these arguments; add_coriolis adds the observation's Coriolis to the law's
  // torque, as libfranka's examples do. The law observes the end effector EE = F * F_T_NE *
  // NE_T_EE (F the flange).
  bool external_torque = false;
  TorqueConfig torque{};
  bool add_coriolis = true;
  std::array<double, 16> F_T_NE = kFrankaHandF_T_NE;
  std::array<double, 16> NE_T_EE = kIdentityTransform;
  // Under the internal Cartesian impedance controller (controller = kCartesianImpedance; not with
  // an external torque): setCartesianImpedance's K_x, diagonal in the stiffness frame K, and
  // setK's EE_T_K (column-major). The end effector is F_T_NE and NE_T_EE's, as above.
  std::array<double, 6> cartesian_stiffness = kDefaultCartesianStiffness;
  std::array<double, 16> EE_T_K = kIdentityTransform;
};

// Which callback ends a motion with an external torque (step's finish). Each robot follows its own
// libfranka: on the Panda (0.9.2) the generator runs first, and a generator finish skips the law
// and re-sends the last published torque; on the FR3 (0.21.3) the law runs first, and a law finish
// skips the generator and re-sends the last published motion command.
enum class MotionFinish : int {
  kNone = 0,
  kGenerator = 1,   // the motion callback returned franka::MotionFinished
  kController = 2,  // the control callback did
};

enum class MotionStatus : int {
  kIdle = 0,      // not started
  kRunning = 1,
  kFinished = 2,  // the caller's finishing period, at rest
  kStopped = 3,   // stop() brought the arm to rest
  kReflex = 4,    // the collision reflex stopped the robot
  kFault = 5,     // a command the robot rejects (reason() says which), or finishing while moving
};
const char *to_string(MotionStatus s);

enum MotionFlag : std::uint32_t {
  kMotionFiltered = 1u << 0,  // the low-pass filter ran
  kMotionLimited = 1u << 1,   // the rate limiter changed the command
  kMotionStopping = 1u << 2,  // stop()'s deceleration, not the caller's command
  kMotionLast = 1u << 3,      // the motion's last period
  // With an external torque:
  kMotionTorqueFiltered = 1u << 4,   // libfranka's torque filter ran
  kMotionTorqueLimited = 1u << 5,    // its torque rate limiter changed the torque
  kMotionLawSkipped = 1u << 6,       // the law was not called: the last torque was re-sent
  kMotionGeneratorSkipped = 1u << 7, // the command was not used: the last one was re-sent
};

// One control period.
struct MotionPeriod {
  std::int64_t period = 0;  // index from start(), 0-based
  double time = 0.0;        // mjData time after the period's physics step (s)
  std::uint32_t flags = 0;
  MotionStatus status = MotionStatus::kRunning;  // after this period
  // The caller's command and the published one: positions (rad) or velocities (rad/s), by type.
  std::array<double, 7> command{}, published{};
  // The robot's desired state after this period (rad, rad/s, rad/s^2).
  std::array<double, 7> q_d{}, dq_d{}, ddq_d{};
  // Measured after the physics step: joint positions, velocities, and the joint torque the
  // internal controller applied (servo force plus the Coriolis feedforward; N m). With an
  // external torque or under the internal Cartesian impedance controller, tau is the torque the
  // arm received: the published one clamped to the torque limits (actuator force plus
  // qfrc_applied), as TorqueStep::applied.
  std::array<double, 7> q{}, dq{}, tau{};
  // With an external torque (else zero): the law's task torque, the requested torque (with
  // Coriolis if added), the published one (libfranka's tau_J_d), and the Coriolis the
  // observation carried (N m). Under the internal Cartesian impedance controller: its task and
  // null-space torque, that plus Coriolis, the same again (no filter or limiter), and Coriolis.
  std::array<double, 7> tau_task{}, tau_requested{}, tau_published{}, coriolis{};
};

class Motion {
 public:
  // Throws std::invalid_argument for a model timestep other than 1 ms, a non-direct target
  // mapping, a gain or limit outside its range (K_x included, under either controller)
  // (docs/api.md, "What each configuration accepts"), or, under the internal Cartesian impedance
  // controller, an F_T_NE, NE_T_EE or EE_T_K that is not a homogeneous transform, or an external
  // torque. The PandaModel's mjModel must outlive the Motion.
  Motion(const PandaModel &panda, MotionConfig config = {});
  // With an external torque: config.external_torque must be set. The law must outlive the
  // Motion. Throws std::invalid_argument as above, for a law's target width outside
  // 1..kMaxTargetWidth, for a law that declares state (TorqueLaw::state_size() > 0) with
  // state_id() 0, or for an F_T_NE or NE_T_EE that is not a homogeneous transform. The law's
  // state_size() and state_id() are read here, once: they shape the motion's checkpoints.
  Motion(const PandaModel &panda, MotionConfig config, TorqueLaw &law);
  ~Motion();
  Motion(const Motion &) = delete;
  Motion &operator=(const Motion &) = delete;

  const MotionConfig &config() const { return c_; }
  const PandaModel &panda() const { return panda_; }

  // Start a motion at d's current state: q_d = the measured joints, dq_d = ddq_d = 0. Allowed
  // when idle or after the previous motion ended (after a reflex, this is error recovery).
  void start(mjData *d);
  // One control period: command (7) through the filter and the rate limiter, the robot's checks
  // and desired-state update, then one physics step under the internal controller. finished
  // makes it the last period: the motion finishes if at rest, else faults. Throws
  // std::logic_error unless running.
  const MotionPeriod &step(mjData *d, const double *command, bool finished = false);
  // With an external torque: one period of both streams, in the robot's libfranka's order, on
  // the same observation: the command through Motion's steps 1 to 3, the law's torque for target
  // (the law's target_width() values) through libfranka's torque filter and rate limiter, the
  // robot's torque rate check, then one physics step under that torque and the collision reflex.
  // finish ends the motion as MotionFinish says; it finishes if at rest, else faults. Throws
  // std::logic_error unless running, std::invalid_argument without an external torque.
  const MotionPeriod &step(mjData *d, const double *command, const double *target,
                           MotionFinish finish);
  // Interrupt: from the next period, ignore commands and send the rest command instead (the
  // desired position held, or zero velocity) until the joints are at rest. With an external
  // torque, the law holds its rest target (TorqueLaw::rest_target) meanwhile.
  void stop() { stopping_ = true; }

  // Step through n commands (n x 7, row-major) until the motion ends; with finish, the last
  // command finishes it. A stop() before or during the run takes effect as in step(). Appends a
  // row per period to trace if given. Returns the status.
  MotionStatus run(mjData *d, const double *commands, int n, bool finish,
                   std::vector<MotionPeriod> *trace = nullptr);
  // With an external torque: n commands and n targets (n x target_width), the last period ending
  // the motion as finish says.
  MotionStatus run(mjData *d, const double *commands, const double *targets, int n,
                   MotionFinish finish, std::vector<MotionPeriod> *trace = nullptr);

  // The motion's whole state with d's (the world, the reflex, the internal controller's or the
  // published streams' state, and the desired state), and its restoration, which leaves d
  // current: continuing from a restored checkpoint is bitwise the same as continuing from the
  // captured state. Under the internal joint impedance controller its layout is
  // motion_joint_impedance, else motion. With a law that declares state, the checkpoint's law
  // block holds it (TorqueLaw::save_state at capture, restore_state at restore); an undeclared
  // law's state, if it has any, is the caller's. restore throws std::invalid_argument for another
  // motion's checkpoint (another layout, model or configuration, or another law's state: its
  // law_id or size), before anything is changed.
  Checkpoint capture(const mjData *d) const;
  // The same into out, reusing its buffer when it has the shape already (no allocation).
  void capture_into(const mjData *d, Checkpoint &out) const;
  void restore(mjData *d, const Checkpoint &checkpoint);

  // The robot's desired state: as start() set it, then after the last period.
  const std::array<double, 7> &q_d() const { return q_d_; }
  const std::array<double, 7> &dq_d() const { return dq_d_; }
  const std::array<double, 7> &ddq_d() const { return ddq_d_; }

  MotionStatus status() const { return status_; }
  const std::string &reason() const { return reason_; }
  // The check a fault ended the motion with (RolloutCause, its joint or axis and value); else none.
  const StopCause &fault_cause() const { return cause_; }
  const MotionPeriod &last() const { return p_; }

 private:
  friend struct detail::CheckpointAccess;
  friend struct detail::KernelAccess;
  void end(MotionStatus status, const char *reason, StopCause cause = {});
  // Steps 1 to 3 for one command (or stop()'s): the published command and the desired state it
  // gives (in q_d, dq_d, ddq_d), or the fault's reason.
  const char *generate(const double *command, std::array<double, 7> &q_d,
                       std::array<double, 7> &dq_d, std::array<double, 7> &ddq_d);
  // How a period ends the motion (step 5), after its physics step.
  void conclude(bool reflex, bool finished);

  const PandaModel &panda_;
  MotionConfig c_;
  PandaModel one_;  // the arm with a one-period tick: the internal controller's physics step
  Controller controller_;
  std::array<double, 7> stiffness_{}, damping_{};  // the servo's K and D, per joint

  MotionStatus status_ = MotionStatus::kIdle;
  std::string reason_;
  StopCause cause_;
  StopCause generated_;  // generate()'s failing check, for end()
  bool stopping_ = false;
  int stop_periods_ = 0;
  std::array<double, 7> q_d_{}, dq_d_{}, ddq_d_{};
  MotionPeriod p_;
  std::array<double, 7> last_published_{};  // with an external torque: the last sent command
  // With an external torque, or (internal_ set) under the internal Cartesian impedance
  // controller, whose model is internal_law_, applied by the same plumbing.
  std::unique_ptr<TorqueLaw> internal_law_;
  std::unique_ptr<ExternalTorque> external_;
  bool internal_ = false;
};

// Motion's batch kernel (docs/rollout.md, #100): one Motion per worker, each candidate restored
// from the parent and stepped through Motion::step, so that a candidate is bitwise the standalone
// motion's run. It runs a joint position or velocity motion under the internal joint impedance
// controller (layout motion_joint_impedance) or the internal Cartesian impedance controller
// (layout motion), or with an external torque (#97; layout motion), one law per worker.
class MotionPool {
 public:
  // workers and pin as Pool's; config as Motion's, which validates it (with an external torque
  // it throws std::invalid_argument here: such a motion needs laws).
  MotionPool(const PandaModel &panda, MotionConfig config, int workers, bool pin = true);
  // With an external torque (config.external_torque set): one worker per law, each worker's
  // Motion constructed with its own law, which the caller owns and which must outlive the pool.
  // Before any worker is built it throws std::invalid_argument unless config.external_torque is
  // set, there is at least one law, no law is null or given twice, every law has law 0's target
  // width, and every law declares its state (TorqueLaw::state_size() >= 0; D4), with law 0's
  // state_size() and state_id(), a law with state a state_id() other than 0 (docs/outcomes.md,
  // "Stateful native laws"). Each worker's law state then comes only from the parent's law block.
  MotionPool(const PandaModel &panda, MotionConfig config, std::span<TorqueLaw *const> laws,
             bool pin = true);

  int workers() const { return pool_.workers(); }
  const MotionConfig &config() const { return c_; }

  // Item i restores parent (a Motion checkpoint of this model and configuration, running) and
  // steps periods[i] commands from commands + i * commands_stride (7 values per period, as
  // Motion::step takes them) until they end or the motion does. With finish (n values), finish[i]
  // makes item i's last period its finishing one: it ends finished if at rest, else fault, as
  // step(..., finished) does. Children, results, trace and outcomes as TorquePool's (torque.hpp).
  //
  // The contract (docs/rollout.md): before any worker is touched it throws std::invalid_argument
  // unless the parent is a checkpoint of this model, layout and configuration that may be
  // branched from (running), there are enough children, every periods[i] is >= 0 and every
  // command to be run is finite; the pool is then unchanged. With laws, law_targets holds item
  // i's targets from law_targets + i * law_stride (the laws' target_width() values per period),
  // each finite and accepted by the law's check_target, and finish[i] finishes the generator
  // (MotionFinish::kGenerator); without laws law_targets must be null. A candidate of 0 periods
  // is an identity rollout. Status: complete, finished, reflex or fault; steps and stop_step as
  // docs/rollout.md defines them.
  // terminate and ids (docs/outcomes.md, "Application termination"): as Pool's. The callback is
  // checked after each period's physics step, after the control's own checks; one physics step
  // per period, so its stop is always judge (stop_step 1), whose child may be branched from.
  void rollout(const Checkpoint &parent, const double *commands, size_t commands_stride,
               const int *periods, int n, std::span<Checkpoint> children,
               RolloutResult *results = nullptr, const double *law_targets = nullptr,
               size_t law_stride = 0, const bool *finish = nullptr, double *trace = nullptr,
               size_t trace_stride = 0, RolloutOutcome *outcomes = nullptr,
               const TraceSpec *spec = nullptr,
               const Terminate *terminate = nullptr, std::span<const std::int64_t> ids = {});

  // The command period: 1 ms, one physics step.
  double period_s() const { return panda_.model()->opt.timestep; }
  int steps_per_period() const { return 1; }
  // The trace's columns: ImpedancePool's 25, the end effector config's F_T_NE * NE_T_EE.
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
  void run(const Checkpoint &parent, const double *commands, size_t commands_stride,
           const int *periods, int n, std::span<Checkpoint> children, RolloutResult *results,
           const double *law_targets, size_t law_stride, const bool *finish, double *trace,
           size_t trace_stride, RolloutOutcome *outcomes, const TraceSpec &spec,
           const Terminate *terminate, std::span<const std::int64_t> ids);

  const PandaModel &panda_;
  MotionConfig c_;
  std::vector<TorqueLaw *> laws_;  // one per worker, the caller's; empty without laws
  Pool pool_;
  std::vector<std::unique_ptr<Motion>> ctl_;  // one per worker
  std::vector<char> arm_;  // per body: whether it belongs to the arm (contact flag)
  std::array<double, 16> F_T_EE_{};
};

}  // namespace mj_franka
