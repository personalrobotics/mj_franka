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

namespace {

// libfranka's side of run_session.
class LibfrankaOps final : public RobotOps {
 public:
  LibfrankaOps(franka::Robot &robot, const franka::Model &model) : robot_(robot), model_(model) {}
  std::array<double, 7> joints() override { return robot_.readOnce().q; }
  void set_collision_behavior(const HardwareConfig &c) override {
    // Lower thresholds only register a contact; the upper ones stop the robot (the reflex).
    robot_.setCollisionBehavior(c.joint_reflex_nm, c.joint_reflex_nm, c.cartesian_reflex,
                                c.cartesian_reflex);
  }
  void control(Session &session) override {
    const franka::Model &model = model_;
    robot_.control(
        [&session, &model](const franka::RobotState &s, franka::Duration period) -> franka::Torques {
          const Command cmd = session.step(observe(s, period, model));
          franka::Torques out(cmd.tau);
          return cmd.finished ? franka::MotionFinished(out) : out;
        },
        true, franka::kMaxCutoffFrequency);
  }
  bool reflex_stopped() override {
    const franka::Errors errors = robot_.readOnce().last_motion_errors;
    return errors.joint_reflex || errors.cartesian_reflex;
  }

 private:
  franka::Robot &robot_;
  const franka::Model &model_;
};

}  // namespace

SessionStatus FrankaRobot::run(Session &session) {
  LibfrankaOps ops(*robot_, *model_);
  return run_session(session, ops);
}

}  // namespace mj_franka
