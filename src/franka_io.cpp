// The libfranka backend (franka_io.hpp). Written against libfranka 0.9.2.
#include "mj_franka/franka_io.hpp"

#include <franka/exception.h>
#include <franka/lowpass_filter.h>
#include <franka/model.h>
#include <franka/robot.h>

#include "franka_adapters.hpp"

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

namespace {

MotionObservation observe_motion(const franka::RobotState &s, const franka::Duration &period) {
  MotionObservation o;
  o.time = s.time.toSec();
  o.period_steps = static_cast<int>(period.toMSec());
  o.q = s.q, o.dq = s.dq;
  o.q_d = s.q_d, o.dq_d = s.dq_d, o.ddq_d = s.ddq_d;
  o.tau_J = s.tau_J, o.tau_ext = s.tau_ext_hat_filtered;
  o.wrench_ext = s.O_F_ext_hat_K;
  o.robot_mode = static_cast<int>(s.robot_mode);
  for (double c : s.joint_collision) o.joint_collision |= c != 0.0;
  for (double c : s.cartesian_collision) o.cartesian_collision |= c != 0.0;
  o.success_rate = s.control_command_success_rate;
  return o;
}

// libfranka's side of run_motion_session.
class LibfrankaMotionOps final : public MotionOps {
 public:
  explicit LibfrankaMotionOps(franka::Robot &robot) : robot_(robot) {}
  std::array<double, 7> joints() override { return robot_.readOnce().q; }
  void set_collision_behavior(const MotionSessionConfig &c) override {
    robot_.setCollisionBehavior(c.joint_reflex_nm, c.joint_reflex_nm, c.cartesian_reflex,
                                c.cartesian_reflex);
  }
  void set_joint_impedance(const MotionSessionConfig &c) override {
    robot_.setJointImpedance(c.joint_impedance);
  }
  void control(MotionSession &session) override {
    const MotionConfig &m = session.config().motion;
    if (m.type == MotionType::kJointPosition) {
      robot_.control(
          [&session](const franka::RobotState &s, franka::Duration period) -> franka::JointPositions {
            const MotionCommand cmd = session.step(observe_motion(s, period));
            franka::JointPositions out(cmd.values);
            return cmd.finished ? franka::MotionFinished(out) : out;
          },
          franka::ControllerMode::kJointImpedance, m.limit_rate, m.cutoff_frequency);
    } else {
      robot_.control(
          [&session](const franka::RobotState &s,
                     franka::Duration period) -> franka::JointVelocities {
            const MotionCommand cmd = session.step(observe_motion(s, period));
            franka::JointVelocities out(cmd.values);
            return cmd.finished ? franka::MotionFinished(out) : out;
          },
          franka::ControllerMode::kJointImpedance, m.limit_rate, m.cutoff_frequency);
    }
  }
  bool reflex_stopped() override {
    const franka::Errors errors = robot_.readOnce().last_motion_errors;
    return errors.joint_reflex || errors.cartesian_reflex;
  }

 private:
  franka::Robot &robot_;
};

}  // namespace

namespace {

// libfranka's side of run_cartesian_session.
class LibfrankaCartesianOps final : public CartesianOps {
 public:
  explicit LibfrankaCartesianOps(franka::Robot &robot) : robot_(robot) {}
  CartesianObservation state() override {
    return franka_adapters::observe_cartesian(robot_.readOnce(), franka::Duration(0));
  }
  void set_collision_behavior(const CartesianSessionConfig &c) override {
    robot_.setCollisionBehavior(c.joint_reflex_nm, c.joint_reflex_nm, c.cartesian_reflex,
                                c.cartesian_reflex);
  }
  void set_joint_impedance(const CartesianSessionConfig &c) override {
    robot_.setJointImpedance(c.joint_impedance);
  }
  void set_ee(const CartesianSessionConfig &c) override { robot_.setEE(c.motion.NE_T_EE); }
  void control(CartesianSession &session) override {
    const CartesianConfig &m = session.config().motion;
    if (m.type == CartesianType::kPose) {
      robot_.control(
          [&session](const franka::RobotState &s, franka::Duration period) -> franka::CartesianPose {
            return franka_adapters::cartesian_pose(
                session.step(franka_adapters::observe_cartesian(s, period)));
          },
          franka::ControllerMode::kJointImpedance, m.limit_rate, m.cutoff_frequency);
    } else {
      robot_.control(
          [&session](const franka::RobotState &s,
                     franka::Duration period) -> franka::CartesianVelocities {
            return franka_adapters::cartesian_velocities(
                session.step(franka_adapters::observe_cartesian(s, period)));
          },
          franka::ControllerMode::kJointImpedance, m.limit_rate, m.cutoff_frequency);
    }
  }
  bool reflex_stopped() override {
    const franka::Errors errors = robot_.readOnce().last_motion_errors;
    return errors.joint_reflex || errors.cartesian_reflex;
  }

 private:
  franka::Robot &robot_;
};

// libfranka's side of run_torque_session: torque control with no motion generator, libfranka's
// filter and limiter as the session's configuration says.
class LibfrankaTorqueOps final : public TorqueOps {
 public:
  LibfrankaTorqueOps(franka::Robot &robot, const franka::Model &model)
      : robot_(robot), model_(model) {}
  TorqueObservation state() override {
    return franka_adapters::observe_torque(robot_.readOnce(), franka::Duration(0), model_);
  }
  void set_collision_behavior(const TorqueSessionConfig &c) override {
    robot_.setCollisionBehavior(c.joint_reflex_nm, c.joint_reflex_nm, c.cartesian_reflex,
                                c.cartesian_reflex);
  }
  void set_ee(const TorqueSessionConfig &c) override { robot_.setEE(c.NE_T_EE); }
  void control(TorqueSession &session) override {
    const franka::Model &model = model_;
    const TorqueConfig &t = session.config().torque;
    robot_.control(
        [&session, &model](const franka::RobotState &s, franka::Duration period) -> franka::Torques {
          return franka_adapters::torques(
              session.step(franka_adapters::observe_torque(s, period, model)));
        },
        t.limit_rate, t.cutoff_frequency);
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

SessionStatus FrankaRobot::run(CartesianSession &session) {
  LibfrankaCartesianOps ops(*robot_);
  return run_cartesian_session(session, ops);
}

SessionStatus FrankaRobot::run(TorqueSession &session) {
  LibfrankaTorqueOps ops(*robot_, *model_);
  return run_torque_session(session, ops);
}

SessionStatus FrankaRobot::run(MotionSession &session) {
  LibfrankaMotionOps ops(*robot_);
  return run_motion_session(session, ops);
}

SessionStatus FrankaRobot::run(Session &session) {
  LibfrankaOps ops(*robot_, *model_);
  return run_session(session, ops);
}

}  // namespace mj_franka
