// The real Panda's command path, without libfranka (docs/hardware.md, issue #6).
//
// A Session turns slow, tick-indexed joint targets into the 1 kHz torque command of libfranka's
// torque callback, with the simulated controller's law and interpolation:
//
//   q_ref = the tick's interpolated target (the same ramp as PandaConfig::interpolate)
//   tau   = clamp(K q_ref + (-K q + -D dq), servo torque limits) + coriolis
//
// The robot adds gravity. The servo part is clamped like the simulated position servo's
// forcerange; the Coriolis feedforward is not. A backend (RecordedIO here, FrankaIO with
// libfranka) calls step() once per control period, inside the real-time loop: step() never
// allocates, locks or throws. Everything else (start, submit, finish, stop, drain) is called
// from outside the loop, by one thread.
#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <string>
#include <vector>

#include "mj_franka/abi.hpp"

namespace mj_franka {

struct HardwareConfig {
  // The joint impedance gains: the simulated servo's K and D (docs/contract.md).
  std::array<double, 7> stiffness{600, 600, 600, 600, 250, 150, 50};
  std::array<double, 7> damping{50, 50, 50, 50, 30, 25, 15};
  // The simulated servo's forcerange: the servo torque (not the feedforward) is clamped to it.
  std::array<double, 7> max_servo_torque{87, 87, 87, 87, 12, 12, 12};
  int steps_per_tick = 10;  // control periods of 1 ms per 10 ms target tick
  // The first target may differ from the measured joints by at most this much (rad), or the
  // session is refused before any command.
  double alignment_tolerance = 0.01;
  // The robot's collision behavior (setCollisionBehavior upper thresholds): the simulated reflex.
  std::array<double, 7> joint_reflex_nm{20, 20, 20, 20, 20, 20, 20};
  std::array<double, 6> cartesian_reflex{20, 20, 20, 20, 20, 20};
  int max_targets = 1 << 16;  // queued target ticks
  int trace_steps = 1 << 20;  // trace rows held until drained
};

// What the robot reports at one control period (from franka::RobotState).
struct Observation {
  double time = 0.0;     // s, robot time
  int period_steps = 0;  // control periods since the previous call: 0 first, 1 normally
  std::array<double, 7> q{}, dq{}, coriolis{};
  std::array<double, 7> tau_J{}, tau_J_d{}, tau_ext{};  // measured, last desired, external
  std::array<double, 6> wrench_ext{};                  // O_F_ext_hat_K
  int robot_mode = 0;
  bool joint_collision = false, cartesian_collision = false;
  double success_rate = 1.0;  // control_command_success_rate
};

struct Command {
  std::array<double, 7> q_ref{}, tau{};
  bool finished = false;  // the last command: end the control loop (franka::MotionFinished)
};

enum class SessionStatus : int {
  kIdle = 0,      // not started
  kRefused = 1,   // start refused: no first target, or it is too far from the measured joints
  kRunning = 2,
  kFinished = 3,  // ended after finish()'s hold
  kStopped = 4,   // ended by stop()
  kReflex = 5,    // the robot's collision reflex stopped it
  kFault = 6,     // any other robot or communication error
};
const char *to_string(SessionStatus s);

// Trace flags, per row.
enum TraceFlag : std::uint32_t {
  kUnderrun = 1u << 0,   // no target queued for this tick: the last one is held
  kPeriodGap = 1u << 1,  // more than one control period since the previous call
  kNewTick = 1u << 2,    // this row starts a tick
  kSaturated = 1u << 3,  // the servo torque was clamped on some joint
  kTraceHold = 1u << 4,  // finish()'s hold
  kLast = 1u << 5,       // the session's last command
};

// One control period: what was requested, what was issued, what was measured, and the status.
struct TraceRow {
  double time = 0.0;
  std::int64_t step = 0, tick = 0;  // control period index, target tick index
  int period_steps = 0;
  std::uint32_t flags = 0;
  std::int64_t target_tick = -1;    // the tick the held target was submitted for (-1: none)
  std::array<double, 7> target{};   // requested: the tick's target
  std::array<double, 7> q_ref{}, tau{};  // issued
  std::array<double, 7> q{}, dq{}, coriolis{}, tau_J{}, tau_J_d{}, tau_ext{};  // measured
  std::array<double, 6> wrench_ext{};
  int robot_mode = 0;
  bool joint_collision = false, cartesian_collision = false;
  double success_rate = 1.0;
};

class Session {
 public:
  // Throws std::invalid_argument for non-positive sizes or a gain or limit outside its range
  // (docs/api.md, "What each configuration accepts").
  explicit Session(const HardwareConfig &config = {});
  Session(const Session &) = delete;
  Session &operator=(const Session &) = delete;

  const HardwareConfig &config() const { return c_; }

  // ---- outside the real-time loop ---------------------------------------------------------
  // Queue n targets (n x 7, row-major) for the next n ticks. False if the queue lacks room.
  bool submit(const double *targets, int n);
  // Check the first queued target against the measured joints q and start. Returns the status:
  // kRunning, or kRefused (the reason in refusal()) without commanding anything.
  SessionStatus start(const double *q);
  // After the queued targets, hold the last one for hold_ticks ticks, then end.
  void finish(int hold_ticks);
  // End at the next control period.
  void stop() { stop_.store(true, std::memory_order_release); }
  // The backend's report of an error that ended control (an exception from the robot).
  void fail(SessionStatus status, const std::string &reason);
  SessionStatus status() const { return status_.load(std::memory_order_acquire); }
  const std::string &refusal() const { return reason_; }
  // Move up to max trace rows, oldest first, into out; returns how many. Rows not drained before
  // the trace is full are dropped and counted.
  int drain(TraceRow *out, int max);
  std::int64_t dropped_rows() const { return dropped_.load(std::memory_order_acquire); }

  // ---- inside the real-time loop: one call per control period -----------------------------
  // Allocation-free, lock-free, never throws.
  Command step(const Observation &o);

 private:
  bool next_target();  // advance to the next tick's target; false on an underrun
  void law(const Observation &o, Command &out, std::uint32_t &flags) const;

  HardwareConfig c_;
  std::atomic<SessionStatus> status_{SessionStatus::kIdle};
  std::string reason_;
  std::atomic<bool> stop_{false};
  std::atomic<int> hold_ticks_{-1};  // -1: no finish() yet

  // Targets: a single-producer single-consumer ring of rows, indexed by tick.
  std::vector<double> targets_;
  std::atomic<std::int64_t> submitted_{0}, consumed_{0};

  // Trace: single-producer (step) single-consumer (drain) ring.
  std::vector<TraceRow> trace_;
  std::atomic<std::int64_t> written_{0}, read_{0}, dropped_{0};

  // Loop state (step only).
  bool begun_ = false;
  std::int64_t step_ = 0, tick_ = -1, target_tick_ = -1, held_ = 0;
  double from_[7] = {}, q_[7] = {};
};

// A backend that replays recorded observations through a session (no robot): the
// recorded-observation test and offline traces. errors[i], if set, is the error the robot
// raised instead of answering observation i (the session then ends with it).
struct RecordedError {
  SessionStatus status = SessionStatus::kFault;
  std::string reason;
};
// Runs until the session ends or the observations run out; returns the commands issued.
std::vector<Command> run_recorded(Session &session, const std::vector<Observation> &observations,
                                  const std::vector<int> &error_at = {},
                                  const RecordedError &error = {});

// The robot operations a run needs. FrankaRobot implements them with libfranka; a test can
// implement them without a robot. Each may throw std::runtime_error (franka::Exception is one) on
// a robot or communication error.
class RobotOps {
 public:
  virtual ~RobotOps() = default;
  virtual std::array<double, 7> joints() = 0;  // the measured joint positions
  // The robot's collision behavior: the session's reflex thresholds.
  virtual void set_collision_behavior(const HardwareConfig &config) = 0;
  // The control loop: session.step() once per control period until a command is finished.
  virtual void control(Session &session) = 0;
  // After control() threw: whether the robot's last motion errors include a joint or Cartesian
  // reflex.
  virtual bool reflex_stopped() = 0;
};

// Runs a session on a robot, in this order: read the joints; start the session (a refused start
// changes nothing on the robot); set the collision behavior; run the control loop. A
// std::runtime_error from any robot operation ends the session with its message as the reason:
// status reflex if the control loop threw and reflex_stopped(), otherwise fault. Returns the
// final status.
SessionStatus run_session(Session &session, RobotOps &robot);

}  // namespace mj_franka
