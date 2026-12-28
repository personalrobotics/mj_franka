// Torque laws on a robot (docs/hardware.md, issue #49): the hardware counterpart of TorqueControl
// (torque.hpp) driven by a TorqueLaw (torque_law.hpp), as CartesianSession is of CartesianMotion.
//
// A TorqueSession takes one target per control period from a queue the caller fills, asks the law
// for its task torque, adds Coriolis, and hands the result to libfranka: the requested torque.
// libfranka low-pass filters and rate-limits it (robot.control's limit_rate and cutoff_frequency,
// TorqueControl's model of them in simulation): the published torque, which the robot reports as
// tau_J_d the next period. The robot adds gravity and applies it: the applied torque, measured as
// tau_J. The payload is the robot's (Desk, setLoad); the session does not set it.
//
// A backend calls step() once per period inside the real-time loop: step() never allocates, locks
// or throws, and the law's torque() must not either. Everything else is called from outside the
// loop, by one thread.
//
// Ending: finish() then an empty queue, stop(), or an empty queue without finish() (an underrun)
// hold the law's rest target (TorqueLaw::rest_target) and end the control (franka::MotionFinished)
// in the first period in which every measured joint speed is at most rest_velocity: status
// finished after finish(), stopped after stop() or an underrun. Not at rest within
// max_stop_periods, or a non-finite torque from the law: status fault.
#pragma once

#include <mujoco/mujoco.h>

#include <array>
#include <atomic>
#include <cstdint>
#include <string>
#include <vector>

#include "mj_franka/cartesian_motion.hpp"
#include "mj_franka/hardware.hpp"
#include "mj_franka/motion_session.hpp"
#include "mj_franka/torque.hpp"
#include "mj_franka/torque_law.hpp"

namespace mj_franka {

struct TorqueSessionConfig {
  // libfranka's control() arguments: the torque rate limiter and the low-pass filter's cutoff (Hz;
  // 1000 or more turns it off). Its defaults, as TorqueControl's.
  TorqueConfig torque{};
  // Add the observation's Coriolis to the law's torque, as libfranka's examples do.
  bool add_coriolis = true;
  // The end at rest: every |dq| at most this (rad/s), within max_stop_periods of the ending.
  double rest_velocity = 0.01;
  int max_stop_periods = 3000;
  // The end effector: F_T_NE as set in Desk (checked at start), NE_T_EE set with setEE.
  std::array<double, 16> F_T_NE = kFrankaHandF_T_NE;
  std::array<double, 16> NE_T_EE = kIdentityTransform;
  // The robot's collision behavior, as MotionSessionConfig's.
  std::array<double, 7> joint_reflex_nm{20, 20, 20, 20, 20, 20, 20};
  std::array<double, 6> cartesian_reflex{20, 20, 20, 20, 20, 20};
  int max_commands = 1 << 20;  // queued periods
  int trace_steps = 1 << 20;   // trace rows held until drained
};

struct TorqueCommand {
  std::array<double, 7> tau{};  // requested (N m), without gravity
  bool finished = false;        // the last command (franka::MotionFinished)
};

// One control period: the target and torque, and what the robot reported when asked for it.
// Flags are MotionSession's (kMotionUnderrun, kMotionRest: the rest target, kMotionPeriodGap,
// kMotionTraceLast).
struct TorqueTraceRow {
  double time = 0.0;
  std::int64_t step = 0;    // control period index
  std::int64_t index = -1;  // the queued target used (-1: the rest target)
  int period_steps = 0;
  std::uint32_t flags = 0;
  std::array<double, kMaxTargetWidth> target{};  // the first target_width() values
  std::array<double, 7> tau_task{}, tau{};       // the law's, and requested (with Coriolis)
  // Reported.
  std::array<double, 7> q{}, dq{}, coriolis{}, tau_J{}, tau_J_d{}, tau_ext{};
  std::array<double, 16> O_T_EE{};
  std::array<double, 6> wrench_ext{};
  int robot_mode = 0;
  bool joint_collision = false, cartesian_collision = false;
  double success_rate = 1.0;
};

class TorqueSession {
 public:
  // The law must outlive the session. Throws std::invalid_argument for a target width outside
  // 1..kMaxTargetWidth, non-positive sizes, a negative max_stop_periods, an F_T_NE or NE_T_EE
  // that is not a homogeneous transform, or a gain or limit outside its range (rest_velocity
  // included; docs/api.md, "What each configuration accepts").
  TorqueSession(TorqueLaw &law, const TorqueSessionConfig &config = {});
  TorqueSession(const TorqueSession &) = delete;
  TorqueSession &operator=(const TorqueSession &) = delete;

  const TorqueSessionConfig &config() const { return c_; }
  const TorqueLaw &law() const { return law_; }

  // ---- outside the real-time loop ---------------------------------------------------------
  // Queue n targets of width values each (row-major), one per control period. False if the queue
  // lacks room. Throws std::invalid_argument, queueing nothing, for a width other than the law's,
  // a non-finite value, or a target the law rejects (check_target).
  bool submit(const double *targets, int width, int n);
  // Check the queue and the robot's state and start. Refused (the reason in reason()), without
  // commanding: no target queued, a non-finite observation, the robot's F_T_NE off the session's
  // by more than kFrameTolerance, or the law's check_start (the measured pose taken under the
  // session's NE_T_EE, which the backend sets after start).
  SessionStatus start(const TorqueObservation &o);
  void finish() { finish_.store(true, std::memory_order_release); }
  void stop() { stop_.store(true, std::memory_order_release); }
  // As MotionSession::fail: an earlier fault or reflex stands.
  void fail(SessionStatus status, const std::string &reason);
  SessionStatus status() const { return status_.load(std::memory_order_acquire); }
  std::string reason() const;
  int drain(TorqueTraceRow *out, int max);
  std::int64_t dropped_rows() const { return dropped_.load(std::memory_order_acquire); }

  // ---- inside the real-time loop: one call per control period -----------------------------
  TorqueCommand step(const TorqueObservation &o);

 private:
  TorqueLaw &law_;
  TorqueSessionConfig c_;
  int width_;
  std::atomic<SessionStatus> status_{SessionStatus::kIdle};
  std::string reason_;
  std::atomic<const char *> rt_reason_{nullptr};
  std::atomic<bool> stop_{false}, finish_{false};

  std::vector<double> targets_;  // max_commands x width
  std::atomic<std::int64_t> submitted_{0}, consumed_{0};
  std::vector<TorqueTraceRow> trace_;
  std::atomic<std::int64_t> written_{0}, read_{0}, dropped_{0};

  // Loop state (step only).
  bool begun_ = false, sent_ = false, ending_ = false, underrun_ = false;
  SessionStatus end_ = SessionStatus::kFinished;
  std::int64_t step_ = 0;
  int stop_periods_ = 0;
  std::array<double, kMaxTargetWidth> last_target_{}, rest_{};
  std::array<double, 7> last_tau_{};
};

// The robot operations a torque session needs. FrankaRobot implements them with libfranka. Each
// may throw std::runtime_error (franka::Exception is one) on a robot or communication error.
class TorqueOps {
 public:
  virtual ~TorqueOps() = default;
  virtual TorqueObservation state() = 0;  // one reading of the robot's state
  virtual void set_collision_behavior(const TorqueSessionConfig &config) = 0;
  virtual void set_ee(const TorqueSessionConfig &config) = 0;  // setEE(NE_T_EE)
  // The control loop: session.step() once per control period until a command is finished.
  virtual void control(TorqueSession &session) = 0;
  virtual bool reflex_stopped() = 0;
};

// Runs a torque session on a robot, as run_cartesian_session does: read the state; start (a
// refused start changes nothing on the robot); set the collision behavior and the end effector;
// run the control loop. A std::runtime_error from any of them ends the session with its message:
// status reflex if the control loop threw and reflex_stopped(), otherwise fault.
SessionStatus run_torque_session(TorqueSession &session, TorqueOps &robot);

// libfranka and the robot, simulated (docs/torque.md): each period the session is asked for a
// torque with the observation from d (O_T_EE and O_J_EE from the robot model's kinematics under
// the session's end effector, Coriolis from control.coriolis, tau_J_d from control.tau_J_d) and
// control.step() takes it. The control must have the session's filter and limiter. Starts the
// session at d's state and, unless refused, the control (idle or ended). stop_at >= 0 calls
// session.stop() before that period. An error from the simulated robot ends the session with it.
// Returns the session's final status; the control's periods are appended to trace if given.
SessionStatus run_simulated(TorqueSession &session, TorqueControl &control, mjData *d,
                            int stop_at = -1, std::vector<TorqueStep> *trace = nullptr);

}  // namespace mj_franka
