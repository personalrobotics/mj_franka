// The libfranka backend (franka_io.hpp). Written against libfranka 0.9.2.
#include "mj_franka/franka_io.hpp"

#include <franka/exception.h>
#include <franka/lowpass_filter.h>
#include <franka/model.h>
#include <franka/robot.h>

#ifndef MJF_LIBFRANKA_VERSION
#define MJF_LIBFRANKA_VERSION "unknown"
#endif

namespace mj_franka {

namespace {

Observation observe(const franka::RobotState &s, const franka::Duration &period,
                    const franka::Model &model) {
  Observation o;
  o.time = s.time.toSec();
  o.period_steps = static_cast<int>(period.toMSec());
  o.q = s.q, o.dq = s.dq;
  o.coriolis = model.coriolis(s);
  o.tau_J = s.tau_J, o.tau_J_d = s.tau_J_d, o.tau_ext = s.tau_ext_hat_filtered;
  o.wrench_ext = s.O_F_ext_hat_K;
  o.robot_mode = static_cast<int>(s.robot_mode);
  for (double c : s.joint_collision) o.joint_collision |= c != 0.0;
  for (double c : s.cartesian_collision) o.cartesian_collision |= c != 0.0;
  o.success_rate = s.control_command_success_rate;
  return o;
}

}  // namespace

FrankaRobot::FrankaRobot(const std::string &host, bool enforce_realtime) {
  robot_ = std::make_unique<franka::Robot>(
      host, enforce_realtime ? franka::RealtimeConfig::kEnforce : franka::RealtimeConfig::kIgnore);
  model_ = std::make_unique<franka::Model>(robot_->loadModel());
  info_.host = host;
  info_.libfranka_version = MJF_LIBFRANKA_VERSION;
  info_.server_version = robot_->serverVersion();
}

FrankaRobot::~FrankaRobot() = default;

std::array<double, 7> FrankaRobot::joints() { return robot_->readOnce().q; }

SessionStatus FrankaRobot::run(Session &session) {
  const HardwareConfig &c = session.config();
  // Lower thresholds only register a contact; the upper ones stop the robot (the reflex).
  robot_->setCollisionBehavior(c.joint_reflex_nm, c.joint_reflex_nm, c.cartesian_reflex,
                               c.cartesian_reflex);
  const std::array<double, 7> q = joints();
  if (session.start(q.data()) != SessionStatus::kRunning) return session.status();
  const franka::Model &model = *model_;
  try {
    robot_->control(
        [&session, &model](const franka::RobotState &s, franka::Duration period) -> franka::Torques {
          const Command cmd = session.step(observe(s, period, model));
          franka::Torques out(cmd.tau);
          return cmd.finished ? franka::MotionFinished(out) : out;
        },
        true, franka::kMaxCutoffFrequency);
  } catch (const franka::Exception &e) {
    bool reflex = false;
    try {
      const franka::Errors errors = robot_->readOnce().last_motion_errors;
      reflex = errors.joint_reflex || errors.cartesian_reflex;
    } catch (const franka::Exception &) {
    }
    session.fail(reflex ? SessionStatus::kReflex : SessionStatus::kFault, e.what());
  }
  return session.status();
}

}  // namespace mj_franka
