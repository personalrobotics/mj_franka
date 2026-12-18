// The libfranka backend (franka_io.hpp). Built against libfranka 0.9.2 (the Panda) or 0.21.3
// (the FR3), never another (CMakeLists.txt).
#include "mj_franka/franka_io.hpp"

#include <franka/exception.h>
#include <franka/lowpass_filter.h>
#include <franka/model.h>
#include <franka/robot.h>

#include <chrono>
#include <regex>
#include <stdexcept>

#include "franka_adapters.hpp"

#ifndef MJF_LIBFRANKA_VERSION
#define MJF_LIBFRANKA_VERSION "unknown"
#endif

namespace mj_franka {

namespace {

// The libfranka release each robot's backend is qualified against (docs/hardware.md, "The FR3
// (libfranka 0.21.3)"); CMakeLists.txt builds against no other.
const char *libfranka_for(const std::string &robot) {
  if (robot == "panda") return "0.9.2";
  if (robot == "fr3") return "0.21.3";
  return nullptr;
}

// The robot server (protocol) version each robot's libfranka speaks.
int server_for(const std::string &robot) { return robot == "panda" ? 5 : 10; }

// The name attribute of a URDF's <robot> element ("" if there is none).
std::string urdf_robot_name(const std::string &urdf) {
  static const std::regex robot(R"re(<robot\s[^>]*?\bname\s*=\s*"([^"]*)")re");
  std::smatch m;
  return std::regex_search(urdf, m, robot) ? m[1].str() : std::string();
}

// The callback's duration, kept while there is reserved room (never allocating).
template <class F>
auto timed(std::vector<std::int64_t> &ns, F &&f) {
  const auto t0 = std::chrono::steady_clock::now();
  auto out = f();
  if (ns.size() < ns.capacity())
    ns.push_back(std::chrono::duration_cast<std::chrono::nanoseconds>(
                     std::chrono::steady_clock::now() - t0)
                     .count());
  return out;
}

}  // namespace

FrankaRobot::FrankaRobot(const std::string &host, const std::string &robot,
                         bool enforce_realtime) {
  // Before connecting: nothing is sent to a robot this build cannot serve.
  const char *needs = libfranka_for(robot);
  if (!needs)
    throw std::invalid_argument("FrankaRobot: unknown robot \"" + robot +
                                "\" (expected \"panda\" or \"fr3\")");
  if (std::string(needs) != MJF_LIBFRANKA_VERSION)
    throw std::invalid_argument("FrankaRobot: this build uses libfranka " MJF_LIBFRANKA_VERSION
                                "; the " + robot + " needs libfranka " + needs);
  robot_ = std::make_unique<franka::Robot>(
      host, enforce_realtime ? franka::RealtimeConfig::kEnforce : franka::RealtimeConfig::kIgnore);
  info_.host = host;
  info_.robot = robot;
  info_.libfranka_version = MJF_LIBFRANKA_VERSION;
  info_.server_version = robot_->serverVersion();
  // Before any command or setting: the robot answering must be the one named.
  if (info_.server_version != server_for(robot))
    throw std::runtime_error("FrankaRobot: the robot at " + host + " runs server version " +
                             std::to_string(info_.server_version) + "; the " + robot +
                             " needs " + std::to_string(server_for(robot)));
#ifdef MJF_LIBFRANKA_ROBOT_MODEL
  info_.served_robot = urdf_robot_name(robot_->getRobotModel());
  if (info_.served_robot != robot)
    throw std::runtime_error("FrankaRobot: the robot at " + host + " serves a URDF named \"" +
                             info_.served_robot + "\", not \"" + robot + "\"");
#endif
  model_ = std::make_unique<franka::Model>(robot_->loadModel());
}

void FrankaRobot::recover() { robot_->automaticErrorRecovery(); }

FrankaRobot::~FrankaRobot() = default;

std::array<double, 7> FrankaRobot::joints() { return robot_->readOnce().q; }

namespace {

// libfranka's side of run_session.
class LibfrankaOps final : public RobotOps {
 public:
  LibfrankaOps(franka::Robot &robot, const franka::Model &model, std::vector<std::int64_t> &ns)
      : robot_(robot), model_(model), ns_(ns) {}
  std::array<double, 7> joints() override { return robot_.readOnce().q; }
  void set_collision_behavior(const HardwareConfig &c) override {
    // Lower thresholds only register a contact; the upper ones stop the robot (the reflex).
    robot_.setCollisionBehavior(c.joint_reflex_nm, c.joint_reflex_nm, c.cartesian_reflex,
                                c.cartesian_reflex);
  }
  void control(Session &session) override {
    const franka::Model &model = model_;
    std::vector<std::int64_t> &ns = ns_;
    robot_.control(
        [&session, &model, &ns](const franka::RobotState &s,
                                franka::Duration period) -> franka::Torques {
          return timed(ns, [&] {
            return franka_adapters::torques(
                session.step(franka_adapters::observe(s, period, model)));
          });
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
  std::vector<std::int64_t> &ns_;
};

}  // namespace

namespace {

// libfranka's side of run_motion_session.
class LibfrankaMotionOps final : public MotionOps {
 public:
  LibfrankaMotionOps(franka::Robot &robot, std::vector<std::int64_t> &ns)
      : robot_(robot), ns_(ns) {}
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
          [&session, &ns = ns_](const franka::RobotState &s,
                                franka::Duration period) -> franka::JointPositions {
            return timed(ns, [&] {
              return franka_adapters::joint_positions(
                  session.step(franka_adapters::observe_motion(s, period)));
            });
          },
          franka::ControllerMode::kJointImpedance, m.limit_rate, m.cutoff_frequency);
    } else {
      robot_.control(
          [&session, &ns = ns_](const franka::RobotState &s,
                                franka::Duration period) -> franka::JointVelocities {
            return timed(ns, [&] {
              return franka_adapters::joint_velocities(
                  session.step(franka_adapters::observe_motion(s, period)));
            });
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
  std::vector<std::int64_t> &ns_;
};

}  // namespace

namespace {

// libfranka's side of run_cartesian_session.
class LibfrankaCartesianOps final : public CartesianOps {
 public:
  LibfrankaCartesianOps(franka::Robot &robot, std::vector<std::int64_t> &ns)
      : robot_(robot), ns_(ns) {}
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
          [&session, &ns = ns_](const franka::RobotState &s,
                                franka::Duration period) -> franka::CartesianPose {
            return timed(ns, [&] {
              return franka_adapters::cartesian_pose(
                  session.step(franka_adapters::observe_cartesian(s, period)));
            });
          },
          franka::ControllerMode::kJointImpedance, m.limit_rate, m.cutoff_frequency);
    } else {
      robot_.control(
          [&session, &ns = ns_](const franka::RobotState &s,
                                franka::Duration period) -> franka::CartesianVelocities {
            return timed(ns, [&] {
              return franka_adapters::cartesian_velocities(
                  session.step(franka_adapters::observe_cartesian(s, period)));
            });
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
  std::vector<std::int64_t> &ns_;
};

// libfranka's side of run_torque_session: torque control with no motion generator, libfranka's
// filter and limiter as the session's configuration says.
class LibfrankaTorqueOps final : public TorqueOps {
 public:
  LibfrankaTorqueOps(franka::Robot &robot, const franka::Model &model,
                     std::vector<std::int64_t> &ns)
      : robot_(robot), model_(model), ns_(ns) {}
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
    std::vector<std::int64_t> &ns = ns_;
    robot_.control(
        [&session, &model, &ns](const franka::RobotState &s,
                                franka::Duration period) -> franka::Torques {
          return timed(ns, [&] {
            return franka_adapters::torques(
                session.step(franka_adapters::observe_torque(s, period, model)));
          });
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
  std::vector<std::int64_t> &ns_;
};

// Before each run: an empty record with its room reserved.
void reserve(std::vector<std::int64_t> &ns) {
  ns.clear();
  ns.reserve(FrankaRobot::callback_capacity);
}

}  // namespace

SessionStatus FrankaRobot::run(CartesianSession &session) {
  reserve(callback_ns_);
  LibfrankaCartesianOps ops(*robot_, callback_ns_);
  return run_cartesian_session(session, ops);
}

SessionStatus FrankaRobot::run(TorqueSession &session) {
  reserve(callback_ns_);
  LibfrankaTorqueOps ops(*robot_, *model_, callback_ns_);
  return run_torque_session(session, ops);
}

SessionStatus FrankaRobot::run(MotionSession &session) {
  reserve(callback_ns_);
  LibfrankaMotionOps ops(*robot_, callback_ns_);
  return run_motion_session(session, ops);
}

SessionStatus FrankaRobot::run(Session &session) {
  reserve(callback_ns_);
  LibfrankaOps ops(*robot_, *model_, callback_ns_);
  return run_session(session, ops);
}

}  // namespace mj_franka
