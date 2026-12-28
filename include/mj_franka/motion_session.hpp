// Joint-position and joint-velocity motions on a robot (docs/hardware.md, issue #34): the
// hardware counterpart of Motion (motion.hpp), as Session is of the torque Controller.
//
// A MotionSession hands libfranka one command per control period from a queue the caller fills,
// and ends the motion at rest. libfranka itself filters and rate-limits each command (its
// ControlLoop) and the robot tracks it, so the session does no control arithmetic: it decides
// which command each period gets, when the motion ends, and records what the robot reports. A
// backend calls step() once per period inside the real-time loop: step() never allocates, locks
// or throws. Everything else is called from outside the loop, by one thread.
//
// Ending: when the queue runs out after finish(), or at any time after stop(), or when it runs
// out without finish() (an underrun), the session sends the rest command: the robot's desired
// position q_d (position motions) or zero (velocity motions). libfranka's filter and limiter
// bring the arm to rest within its limits; the session ends the motion (finished) in the first
// period whose desired velocity is at rest. Motion::stop() sends the same rest command, so a
// stop is the same computation in simulation and on the robot.
#pragma once

#include <mujoco/mujoco.h>

#include <array>
#include <atomic>
#include <cstdint>
#include <string>
#include <vector>

#include "mj_franka/hardware.hpp"
#include "mj_franka/motion.hpp"

namespace mj_franka {

struct MotionSessionConfig {
  // The motion: its type, and libfranka's limit_rate and cutoff_frequency for robot.control().
  // rest_velocity and max_stop_periods govern how the session ends it.
  MotionConfig motion{};
  // A position motion's first command may differ from the measured joints by at most this much
  // (rad), or the session is refused before any command.
  double alignment_tolerance = 0.01;
  // The robot's collision behavior (setCollisionBehavior upper thresholds): the simulated reflex.
  std::array<double, 7> joint_reflex_nm{20, 20, 20, 20, 20, 20, 20};
  std::array<double, 6> cartesian_reflex{20, 20, 20, 20, 20, 20};
  // The robot's internal joint impedance stiffness (setJointImpedance, N m/rad): the packaged
  // servo's K, which the simulated internal controller uses.
  std::array<double, 7> joint_impedance{600, 600, 600, 600, 250, 150, 50};
  int max_commands = 1 << 20;  // queued periods
  int trace_steps = 1 << 20;   // trace rows held until drained
};

// What the robot reports at one control period (from franka::RobotState).
struct MotionObservation {
  double time = 0.0;     // s, robot time
  int period_steps = 0;  // control periods since the previous call: 0 first, 1 normally
  std::array<double, 7> q{}, dq{};              // measured
  std::array<double, 7> q_d{}, dq_d{}, ddq_d{};  // the robot's desired state
  std::array<double, 7> tau_J{}, tau_ext{};      // measured joint torque, external torque
  std::array<double, 6> wrench_ext{};            // O_F_ext_hat_K
  int robot_mode = 0;
  bool joint_collision = false, cartesian_collision = false;
  double success_rate = 1.0;  // control_command_success_rate
};

struct MotionCommand {
  std::array<double, 7> values{};  // joint positions (rad) or velocities (rad/s), by type
  bool finished = false;           // the last command (franka::MotionFinished)
};

enum MotionTraceFlag : std::uint32_t {
  kMotionUnderrun = 1u << 0,    // the queue ran out without finish(): ending at rest
  kMotionRest = 1u << 1,        // the rest command, not a queued one
  kMotionPeriodGap = 1u << 2,   // more than one control period since the previous call
  kMotionTraceLast = 1u << 3,   // the session's last command
};

// One control period: the command sent and what the robot reported when it was asked for it.
struct MotionTraceRow {
  double time = 0.0;
  std::int64_t step = 0;     // control period index
  std::int64_t index = -1;   // the queued command sent (-1: the rest command)
  int period_steps = 0;
  std::uint32_t flags = 0;
  std::array<double, 7> values{};  // sent
  std::array<double, 7> q{}, dq{}, q_d{}, dq_d{}, ddq_d{}, tau_J{}, tau_ext{};  // reported
  std::array<double, 6> wrench_ext{};
  int robot_mode = 0;
  bool joint_collision = false, cartesian_collision = false;
  double success_rate = 1.0;
};

class MotionSession {
 public:
  // Throws std::invalid_argument for a Cartesian impedance controller, an external torque,
  // non-positive sizes, or a gain or limit outside its range (docs/api.md, "What each
  // configuration accepts").
  explicit MotionSession(const MotionSessionConfig &config = {});
  MotionSession(const MotionSession &) = delete;
  MotionSession &operator=(const MotionSession &) = delete;

  const MotionSessionConfig &config() const { return c_; }

  // ---- outside the real-time loop ---------------------------------------------------------
  // Queue n commands (n x 7, row-major), one per control period. False if the queue lacks room.
  // Throws std::invalid_argument on a non-finite command.
  bool submit(const double *commands, int n);
  // Check the queue (and, for a position motion, the first command against the measured joints
  // q) and start. Returns kRunning, or kRefused (the reason in reason()) without commanding.
  SessionStatus start(const double *q);
  // After the queued commands, end at rest.
  void finish() { finish_.store(true, std::memory_order_release); }
  // End at rest from the next control period.
  void stop() { stop_.store(true, std::memory_order_release); }
  // The backend's report of an error that ended control (an exception from the robot). An
  // earlier fault or reflex stands: a robot error that follows the session's own fault (a stop
  // that did not reach rest ends with a command finished while moving) keeps the session's.
  void fail(SessionStatus status, const std::string &reason);
  SessionStatus status() const { return status_.load(std::memory_order_acquire); }
  std::string reason() const;
  // Move up to max trace rows, oldest first, into out; returns how many. Rows not drained before
  // the trace is full are dropped and counted.
  int drain(MotionTraceRow *out, int max);
  std::int64_t dropped_rows() const { return dropped_.load(std::memory_order_acquire); }

  // ---- inside the real-time loop: one call per control period -----------------------------
  MotionCommand step(const MotionObservation &o);

 private:
  MotionSessionConfig c_;
  std::atomic<SessionStatus> status_{SessionStatus::kIdle};
  std::string reason_;                         // set outside the loop
  std::atomic<const char *> rt_reason_{nullptr};  // set by step(): static strings only
  std::atomic<bool> stop_{false}, finish_{false};

  std::vector<double> commands_;
  std::atomic<std::int64_t> submitted_{0}, consumed_{0};
  std::vector<MotionTraceRow> trace_;
  std::atomic<std::int64_t> written_{0}, read_{0}, dropped_{0};

  // Loop state (step only).
  bool begun_ = false, resting_ = false, underrun_ = false;
  SessionStatus end_ = SessionStatus::kFinished;
  std::int64_t step_ = 0;
  int rest_periods_ = 0;
};

// The robot operations a motion session needs. FrankaRobot implements them with libfranka. Each
// may throw std::runtime_error (franka::Exception is one) on a robot or communication error.
class MotionOps {
 public:
  virtual ~MotionOps() = default;
  virtual std::array<double, 7> joints() = 0;  // the measured joint positions
  virtual void set_collision_behavior(const MotionSessionConfig &config) = 0;
  virtual void set_joint_impedance(const MotionSessionConfig &config) = 0;
  // The control loop: session.step() once per control period until a command is finished.
  virtual void control(MotionSession &session) = 0;
  // After control() threw: whether the robot's last motion errors include a reflex.
  virtual bool reflex_stopped() = 0;
};

// Runs a motion session on a robot, as run_session does a torque session: read the joints; start
// (a refused start changes nothing on the robot); set the collision behavior and the joint
// impedance; run the control loop. A std::runtime_error from any of them ends the session with
// its message: status reflex if the control loop threw and reflex_stopped(), otherwise fault.
SessionStatus run_motion_session(MotionSession &session, MotionOps &robot);

// libfranka and the robot, simulated (docs/motion.md): each period the session is asked for a
// command with the observation from d and the motion's desired state, and motion.step() takes
// it, as libfranka's ControlLoop and the robot would. Starts the session at d's joints and the
// motion at d's state (both must be idle or ended). stop_at >= 0 calls session.stop() before
// that period. An error from the simulated robot (a fault or a reflex) ends the session with it.
// Returns the session's final status; the motion's periods are appended to trace if given.
SessionStatus run_simulated(MotionSession &session, Motion &motion, mjData *d, int stop_at = -1,
                            std::vector<MotionPeriod> *trace = nullptr);

}  // namespace mj_franka
