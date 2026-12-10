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
#include <string>
#include <vector>

#include "mj_franka/controller.hpp"
#include "mj_franka/model.hpp"

namespace mj_franka {

enum class MotionType : int {
  kJointPosition = 0,  // the caller commands joint positions q_c (rad)
  kJointVelocity = 1,  // the caller commands joint velocities dq_c (rad/s)
};

// The robot's internal controller (libfranka's ControllerMode).
enum class InternalController : int {
  kJointImpedance = 0,
  kCartesianImpedance = 1,  // not modeled: a Motion refuses it
};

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
  // internal controller applied (servo force plus the Coriolis feedforward; N m).
  std::array<double, 7> q{}, dq{}, tau{};
};

class Motion {
 public:
  // Throws std::invalid_argument for a Cartesian impedance controller, a model timestep other
  // than 1 ms, or a non-direct target mapping. The PandaModel's mjModel must outlive the Motion.
  Motion(const PandaModel &panda, MotionConfig config = {});
  Motion(const Motion &) = delete;
  Motion &operator=(const Motion &) = delete;

  const MotionConfig &config() const { return c_; }
  const PandaModel &panda() const { return panda_; }

  // Start a motion at d's current state: q_d = the measured joints, dq_d = ddq_d = 0. Allowed
  // when idle or after the previous motion ended (after a reflex, this is error recovery).
  void start(mjData *d);
  // One control period: command (7) through the filter and the rate limiter, the robot's checks
  // and desired-state update, then one physics step. finished makes it the last period: the
  // motion finishes if at rest, else faults. Throws std::logic_error unless running.
  const MotionPeriod &step(mjData *d, const double *command, bool finished = false);
  // Interrupt: from the next period, ignore commands and send the rest command instead (the
  // desired position held, or zero velocity) until the joints are at rest.
  void stop() { stopping_ = true; }

  // Step through n commands (n x 7, row-major) until the motion ends; with finish, the last
  // command finishes it. A stop() before or during the run takes effect as in step(). Appends a
  // row per period to trace if given. Returns the status.
  MotionStatus run(mjData *d, const double *commands, int n, bool finish,
                   std::vector<MotionPeriod> *trace = nullptr);

  // The robot's desired state: as start() set it, then after the last period.
  const std::array<double, 7> &q_d() const { return q_d_; }
  const std::array<double, 7> &dq_d() const { return dq_d_; }
  const std::array<double, 7> &ddq_d() const { return ddq_d_; }

  MotionStatus status() const { return status_; }
  const std::string &reason() const { return reason_; }
  const MotionPeriod &last() const { return p_; }

 private:
  void end(MotionStatus status, const char *reason);

  const PandaModel &panda_;
  MotionConfig c_;
  PandaModel one_;  // the arm with a one-period tick: the internal controller's physics step
  Controller controller_;
  std::array<double, 7> stiffness_{}, damping_{};  // the servo's K and D, per joint

  MotionStatus status_ = MotionStatus::kIdle;
  std::string reason_;
  bool stopping_ = false;
  int stop_periods_ = 0;
  std::array<double, 7> q_d_{}, dq_d_{}, ddq_d_{};
  MotionPeriod p_;
};

}  // namespace mj_franka
