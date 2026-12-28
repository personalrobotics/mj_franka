// Cartesian pose and Cartesian velocity motions on a robot (docs/hardware.md, issue #50): the
// hardware counterpart of CartesianMotion (cartesian_motion.hpp), as MotionSession is of Motion.
//
// A CartesianSession hands libfranka one command per control period from a queue the caller
// fills, and ends the motion at rest. libfranka filters and rate-limits each command (its
// ControlLoop) and the robot solves its inverse kinematics and tracks the result with its
// internal joint impedance controller, so the session does no control arithmetic of its own
// except the stop: it decides which command each period gets, when the motion ends, and records
// what the robot reports. A backend calls step() once per period inside the real-time loop:
// step() never allocates, locks or throws. Everything else is called from outside the loop, by
// one thread.
//
// Frames, as CartesianMotion's: O is the robot base, EE = F * F_T_NE * NE_T_EE with F the flange.
// A pose is O_T_EE, 16 values column-major (m); a twist is [v; w] of the EE origin in O (m/s,
// rad/s); an elbow is [q3 (rad), the sign of q4 - q_elbow_flip].
//
// Ending: stop(), the queue running out after finish(), or the queue running out without it (an
// underrun) start the stop ramp of CartesianMotion::stop() (docs/cartesian.md, "Stopping"),
// computed from the robot's reported desired twist, elbow and elbow rate and the last command
// sent: the same computation in simulation and on the robot. The session ends the motion
// (franka::MotionFinished) in the first period whose reported desired state is at rest: status
// finished after finish(), stopped after stop() or an underrun.
#pragma once

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "mj_franka/cartesian_motion.hpp"
#include "mj_franka/hardware.hpp"
#include "mj_franka/motion_session.hpp"

namespace mj_franka {

struct CartesianSessionConfig {
  // The motion: its type, libfranka's limit_rate and cutoff_frequency for robot.control(), the
  // stop (rest_velocity, stop_deceleration, max_stop_periods) and the end effector (F_T_NE, set
  // in Desk on a robot; NE_T_EE, which the session sets with setEE).
  CartesianConfig motion{};
  // Whether every command carries an elbow (submit's elbows). The stop always commands one.
  bool elbow = false;
  // A pose motion's first command may differ from the measured end effector pose by at most
  // this much (m, rad), or the session is refused before any command.
  double alignment_translation = 0.01;
  double alignment_rotation = 0.01;
  // The robot's collision behavior, as MotionSessionConfig's.
  std::array<double, 7> joint_reflex_nm{20, 20, 20, 20, 20, 20, 20};
  std::array<double, 6> cartesian_reflex{20, 20, 20, 20, 20, 20};
  // The robot's internal joint impedance stiffness (setJointImpedance, N m/rad): the packaged
  // servo's K, which the simulated internal controller uses.
  std::array<double, 7> joint_impedance{600, 600, 600, 600, 250, 150, 50};
  int max_commands = 1 << 20;  // queued periods
  int trace_steps = 1 << 20;   // trace rows held until drained
};

// The largest difference allowed between the robot's F_T_NE and the session's (any element).
constexpr double kFrameTolerance = 1e-9;

// The largest element difference between the robot's F_T_NE and the session's, each element
// compared with the session's value and with that value rounded to float32, whichever is closer:
// the FR3's protocol (robot server 10) sends the robot state as float32 (issue #95).
inline double frame_difference(const std::array<double, 16> &robot,
                               const std::array<double, 16> &session) {
  double worst = 0.0;
  for (int i = 0; i < 16; ++i)
    worst = std::max(worst, std::min(std::abs(robot[i] - session[i]),
                                     std::abs(robot[i] - static_cast<float>(session[i]))));
  return worst;
}

// What the robot reports at one control period (from franka::RobotState).
struct CartesianObservation {
  double time = 0.0;     // s, robot time
  int period_steps = 0;  // control periods since the previous call: 0 first, 1 normally
  std::array<double, 7> q{}, dq{};      // measured
  std::array<double, 7> q_d{}, dq_d{};  // the robot's desired joints
  // The end effector pose: measured, and the robot's last commanded (desired) state with its
  // twist and acceleration.
  std::array<double, 16> O_T_EE{}, O_T_EE_c{};
  std::array<double, 6> O_dP_EE_c{}, O_ddP_EE_c{};
  std::array<double, 2> elbow{}, elbow_c{};  // measured, desired
  double delbow_c = 0.0;                     // the desired elbow's rate (rad/s)
  std::array<double, 16> F_T_NE{}, NE_T_EE{};  // the robot's end effector frames
  std::array<double, 7> tau_J{}, tau_ext{};    // measured joint torque, external torque
  std::array<double, 6> wrench_ext{};          // O_F_ext_hat_K
  int robot_mode = 0;
  bool joint_collision = false, cartesian_collision = false;
  double success_rate = 1.0;  // control_command_success_rate
};

struct CartesianCommand {
  std::array<double, 16> values{};  // a pose (16), or a twist (the first 6), by type
  std::array<double, 2> elbow{};
  bool has_elbow = false;
  bool finished = false;  // the last command (franka::MotionFinished)
};

// One control period: the command sent and what the robot reported when it was asked for it.
// Flags are MotionSession's (kMotionUnderrun, kMotionRest: a stop's command, kMotionPeriodGap,
// kMotionTraceLast).
struct CartesianTraceRow {
  double time = 0.0;
  std::int64_t step = 0;    // control period index
  std::int64_t index = -1;  // the queued command sent (-1: a stop's command)
  int period_steps = 0;
  std::uint32_t flags = 0;
  std::array<double, 16> values{};  // sent
  std::array<double, 2> elbow{};
  bool has_elbow = false;
  // Reported.
  std::array<double, 7> q{}, dq{}, q_d{}, dq_d{}, tau_J{}, tau_ext{};
  std::array<double, 16> O_T_EE{}, O_T_EE_c{};
  std::array<double, 6> O_dP_EE_c{}, wrench_ext{};
  std::array<double, 2> elbow_c{};
  double delbow_c = 0.0;
  int robot_mode = 0;
  bool joint_collision = false, cartesian_collision = false;
  double success_rate = 1.0;
};

class CartesianSession {
 public:
  // Throws std::invalid_argument for a Cartesian impedance controller, an external torque,
  // non-positive sizes, an F_T_NE or NE_T_EE that is not a homogeneous transform, or a gain or
  // limit outside its range (docs/api.md, "What each configuration accepts").
  explicit CartesianSession(const CartesianSessionConfig &config = {});
  CartesianSession(const CartesianSession &) = delete;
  CartesianSession &operator=(const CartesianSession &) = delete;

  const CartesianSessionConfig &config() const { return c_; }

  // ---- outside the real-time loop ---------------------------------------------------------
  // Queue n commands, one per control period: n x 16 poses (column-major) or n x 6 twists, and
  // n x 2 elbows when config().elbow (else null). False if the queue lacks room. Throws
  // std::invalid_argument, queueing nothing, for a non-finite value, a pose that is not a
  // homogeneous transform, an elbow sign other than +1 or -1, or elbows given or missing against
  // config().elbow.
  bool submit(const double *commands, const double *elbows, int n);
  // Check the queue and the robot's state and start. Refused (the reason in reason()), without
  // commanding: no command queued, a non-finite measured state, the robot's F_T_NE off the
  // session's by more than kFrameTolerance, or a pose motion whose first command is more than the
  // alignment tolerances from the measured end effector pose (taken under the session's NE_T_EE).
  SessionStatus start(const CartesianObservation &o);
  void finish() { finish_.store(true, std::memory_order_release); }
  void stop() { stop_.store(true, std::memory_order_release); }
  // As MotionSession::fail: an earlier fault or reflex stands.
  void fail(SessionStatus status, const std::string &reason);
  SessionStatus status() const { return status_.load(std::memory_order_acquire); }
  std::string reason() const;
  int drain(CartesianTraceRow *out, int max);
  std::int64_t dropped_rows() const { return dropped_.load(std::memory_order_acquire); }

  // ---- inside the real-time loop: one call per control period -----------------------------
  CartesianCommand step(const CartesianObservation &o);

 private:
  CartesianSessionConfig c_;
  std::atomic<SessionStatus> status_{SessionStatus::kIdle};
  std::string reason_;
  std::atomic<const char *> rt_reason_{nullptr};
  std::atomic<bool> stop_{false}, finish_{false};

  std::vector<double> commands_, elbows_;  // max_commands x 16, x 2
  std::atomic<std::int64_t> submitted_{0}, consumed_{0};
  std::vector<CartesianTraceRow> trace_;
  std::atomic<std::int64_t> written_{0}, read_{0}, dropped_{0};

  // Loop state (step only): the last queued command and elbow sent, and the stop's ramp.
  bool begun_ = false, sent_ = false, ending_ = false, underrun_ = false;
  SessionStatus end_ = SessionStatus::kFinished;
  std::int64_t step_ = 0;
  std::array<double, 16> last_command_{};
  std::array<double, 2> last_elbow_{};
  int ramp_periods_ = 0, ramp_length_ = 0;
  std::array<double, 6> ramp_twist_{};
  double ramp_delbow_ = 0.0, ramp_elbow_ = 0.0;
  std::array<double, 16> ramp_pose_{};
};

// The robot operations a Cartesian session needs. FrankaRobot implements them with libfranka.
// Each may throw std::runtime_error (franka::Exception is one) on a robot or communication error.
class CartesianOps {
 public:
  virtual ~CartesianOps() = default;
  virtual CartesianObservation state() = 0;  // one reading of the robot's state
  virtual void set_collision_behavior(const CartesianSessionConfig &config) = 0;
  virtual void set_joint_impedance(const CartesianSessionConfig &config) = 0;
  virtual void set_ee(const CartesianSessionConfig &config) = 0;  // setEE(motion.NE_T_EE)
  // The control loop: session.step() once per control period until a command is finished.
  virtual void control(CartesianSession &session) = 0;
  virtual bool reflex_stopped() = 0;
};

// Runs a Cartesian session on a robot, as run_motion_session does: read the state; start (a
// refused start changes nothing on the robot); set the collision behavior, the joint impedance
// and the end effector (setEE); run the control loop. A std::runtime_error from any of them ends
// the session with its message: status reflex if the control loop threw and reflex_stopped(),
// otherwise fault.
SessionStatus run_cartesian_session(CartesianSession &session, CartesianOps &robot);

// libfranka and the robot, simulated (docs/cartesian.md): each period the session is asked for a
// command with the observation from d and the motion's desired state, and motion.step() takes it.
// The motion must have the session's type and end effector. Starts the session at d's state and,
// unless refused, the motion (idle or ended). stop_at >= 0 calls session.stop() before that
// period. An error from the simulated robot ends the session with it. Returns the session's final
// status; the motion's periods are appended to trace if given.
SessionStatus run_simulated(CartesianSession &session, CartesianMotion &motion, mjData *d,
                            int stop_at = -1, std::vector<CartesianPeriod> *trace = nullptr);

}  // namespace mj_franka
