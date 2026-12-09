// The libfranka backend of a hardware Session (docs/hardware.md, issue #6). Built only with
// -DMJF_LIBFRANKA=ON, into the separate library mj_franka_hardware; the simulation library and
// the Python wheel never need libfranka.
//
// It runs a session as libfranka's pure torque-control callback, with no motion generator:
//   robot.control(callback, limit_rate = true, cutoff_frequency = franka::kMaxCutoffFrequency)
// so libfranka's low-pass filter is skipped and its torque-rate limiter stays on as a guard.
// After a start that is not refused, the robot's collision behavior is set to the session's reflex
// thresholds (run_session, hardware.hpp). Coriolis comes from franka::Model; gravity is added by
// the robot.
//
// Untested on a robot: the supported robot, firmware and libfranka pair is not yet identified.
// It is written against libfranka 0.9.2's API and records the versions it actually runs with.
#pragma once

#include <array>
#include <memory>
#include <string>

#include "mj_franka/hardware.hpp"

namespace franka {
class Robot;
class Model;
}  // namespace franka

namespace mj_franka {

struct FrankaInfo {
  std::string host;
  std::string libfranka_version;  // the libfranka this library was built against
  int server_version = 0;         // robot.serverVersion() at connect
};

class FrankaRobot {
 public:
  // Connects; enforce_realtime requires a real-time kernel (libfranka's kEnforce).
  explicit FrankaRobot(const std::string &host, bool enforce_realtime = true);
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

 private:
  FrankaInfo info_;
  std::unique_ptr<franka::Robot> robot_;
  std::unique_ptr<franka::Model> model_;
};

}  // namespace mj_franka
