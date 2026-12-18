// The libfranka backend of a hardware Session (docs/hardware.md, issue #6). Built only with
// -DMJF_LIBFRANKA=ON, into the separate library mj_franka_hardware; the simulation library and
// the Python wheel never need libfranka.
//
// A torque Session runs as libfranka's pure torque-control callback, with no motion generator:
//   robot.control(callback, limit_rate = true, cutoff_frequency = franka::kMaxCutoffFrequency)
// so libfranka's low-pass filter is skipped and its torque-rate limiter stays on as a guard.
// After a start that is not refused, the robot's collision behavior is set to the session's reflex
// thresholds (run_session, hardware.hpp). Coriolis comes from franka::Model; gravity is added by
// the robot.
//
// A MotionSession (motion_session.hpp, issue #34) runs as libfranka's joint-position or
// joint-velocity motion generator on the robot's internal joint impedance controller:
//   robot.setJointImpedance(config.joint_impedance)
//   robot.control(callback -> franka::JointPositions or franka::JointVelocities,
//                 ControllerMode::kJointImpedance, config.motion.limit_rate,
//                 config.motion.cutoff_frequency)
// libfranka filters and rate-limits each command itself; the session only chooses it.
//
// A CartesianSession (cartesian_session.hpp, issue #50) runs as libfranka's Cartesian pose or
// Cartesian velocity motion generator, on the same internal joint impedance controller, after
// setting the end effector (NE_T_EE; F_T_NE is Desk's, and the session checks it at start):
//   robot.setJointImpedance(config.joint_impedance)
//   robot.setEE(config.motion.NE_T_EE)
//   robot.control(callback -> franka::CartesianPose or franka::CartesianVelocities,
//                 ControllerMode::kJointImpedance, config.motion.limit_rate,
//                 config.motion.cutoff_frequency)
// Each period's state and command pass through src/franka_adapters.hpp, which
// tests/franka_adapters runs against libfranka's own types without a robot.
//
// A TorqueSession (torque_session.hpp, issue #49) runs its law as libfranka's torque-control
// callback, with no motion generator, after setting the end effector (as a CartesianSession):
//   robot.setEE(config.NE_T_EE)
//   robot.control(callback -> franka::Torques, config.torque.limit_rate,
//                 config.torque.cutoff_frequency)
// Each period the observation carries franka::Model's zeroJacobian(Frame::kEndEffector) and
// coriolis at the reported state; the session adds Coriolis and the robot adds gravity.
//
// Builds against exactly libfranka 0.9.2 (the Panda) or 0.21.3 (the FR3); a FrankaRobot serves
// the robot its build's libfranka is for (docs/hardware.md, "The FR3 (libfranka 0.21.3)").
// Untested on a robot: no Panda or FR3 has been connected.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "mj_franka/cartesian_session.hpp"
#include "mj_franka/hardware.hpp"
#include "mj_franka/motion_session.hpp"
#include "mj_franka/torque_session.hpp"

namespace franka {
class Robot;
class Model;
}  // namespace franka

namespace mj_franka {

struct FrankaInfo {
  std::string host;
  std::string robot;              // "panda" or "fr3", as constructed
  std::string libfranka_version;  // the libfranka this library was built against
  int server_version = 0;         // robot.serverVersion() at connect
  std::string served_robot;       // the served URDF's <robot name> (libfranka 0.21.3; else empty)
};

class FrankaRobot {
 public:
  // Connects to the robot at host, which must be `robot`: "panda" or "fr3". Throws
  // std::invalid_argument before connecting for another robot name, or when this build's
  // libfranka is not the robot's (0.9.2 for the Panda, 0.21.3 for the FR3); otherwise libfranka's
  // own exceptions (franka::NetworkException, franka::IncompatibleVersionException, ...). After
  // connecting, before any command or setting, throws std::runtime_error if the robot's server
  // version is not the robot's (5 for the Panda, 10 for the FR3) or, with libfranka 0.21.3, the
  // URDF the robot serves does not name it "fr3".
  // enforce_realtime requires a real-time kernel (libfranka's kEnforce).
  FrankaRobot(const std::string &host, const std::string &robot, bool enforce_realtime = true);
  ~FrankaRobot();
  FrankaRobot(const FrankaRobot &) = delete;
  FrankaRobot &operator=(const FrankaRobot &) = delete;

  const FrankaInfo &info() const { return info_; }
  // The measured joint positions (one readOnce).
  std::array<double, 7> joints();
  // Run the session to its end with run_session (hardware.hpp), blocking: a refused start
  // changes nothing on the robot; a libfranka exception, in setup or in the control loop, ends
  // the session with status reflex (the robot's joint or Cartesian reflex) or fault, its message
  // as the reason. Returns the final status.
  SessionStatus run(Session &session);
  // Run the motion session to its end with run_motion_session (motion_session.hpp), blocking,
  // with the same outcomes as run(Session&).
  SessionStatus run(MotionSession &session);
  // Run the Cartesian session to its end with run_cartesian_session (cartesian_session.hpp),
  // blocking, with the same outcomes.
  SessionStatus run(CartesianSession &session);
  // Run the torque session to its end with run_torque_session (torque_session.hpp), blocking,
  // with the same outcomes.
  SessionStatus run(TorqueSession &session);
  // Clear the robot's errors after a reflex or fault (libfranka's automaticErrorRecovery), so
  // that a next session can run. Throws libfranka's exceptions if the robot cannot recover.
  void recover();
  // The duration (ns, steady clock) of each control callback of the last run, in order: the
  // observation, the session's step and the command. Up to callback_capacity periods are kept;
  // the storage is reserved before each run, so the callback never allocates.
  const std::vector<std::int64_t> &callback_ns() const { return callback_ns_; }
  static constexpr std::size_t callback_capacity = 1 << 20;

 private:
  FrankaInfo info_;
  std::unique_ptr<franka::Robot> robot_;
  std::unique_ptr<franka::Model> model_;
  std::vector<std::int64_t> callback_ns_;
};

}  // namespace mj_franka
