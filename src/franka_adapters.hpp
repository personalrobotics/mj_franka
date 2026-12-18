// What a session's step() sees of libfranka and hands back to it, once per control period, for
// every session type: the robot's state as an observation, and the session's command as
// libfranka's motion type (docs/hardware.md). Internal, header-only, and needing only libfranka's
// headers and its control_types and duration sources, so that tests/franka_adapters can run
// exactly the code FrankaRobot runs (src/franka_io.cpp) without a robot. Everything here is
// real-time safe: no allocation, lock or throw. The observations that need franka::Model take it
// as a template parameter, so that a test can stand in for it.
#pragma once

#include <franka/control_types.h>
#include <franka/duration.h>
#include <franka/model.h>
#include <franka/robot_state.h>

#include <algorithm>
#include <array>

#include "mj_franka/cartesian_session.hpp"
#include "mj_franka/hardware.hpp"
#include "mj_franka/motion_session.hpp"
#include "mj_franka/torque_session.hpp"

namespace mj_franka::franka_adapters {

inline bool any(const std::array<double, 7> &flags) {
  return std::any_of(flags.begin(), flags.end(), [](double c) { return c != 0.0; });
}
inline bool any(const std::array<double, 6> &flags) {
  return std::any_of(flags.begin(), flags.end(), [](double c) { return c != 0.0; });
}

// A timed-target Session's observation: the robot's state as reported, and Coriolis from the
// model (franka::Model, or a stand-in with its coriolis method).
template <class Model>
Observation observe(const franka::RobotState &s, const franka::Duration &period,
                    const Model &model) {
  Observation o;
  o.time = s.time.toSec();
  o.period_steps = static_cast<int>(period.toMSec());
  o.q = s.q, o.dq = s.dq;
  o.coriolis = model.coriolis(s);
  o.tau_J = s.tau_J, o.tau_J_d = s.tau_J_d, o.tau_ext = s.tau_ext_hat_filtered;
  o.wrench_ext = s.O_F_ext_hat_K;
  o.robot_mode = static_cast<int>(s.robot_mode);
  o.joint_collision = any(s.joint_collision);
  o.cartesian_collision = any(s.cartesian_collision);
  o.success_rate = s.control_command_success_rate;
  return o;
}

// A timed-target Session's command: the requested torque.
inline franka::Torques torques(const Command &c) {
  franka::Torques out(c.tau);
  return c.finished ? franka::MotionFinished(out) : out;
}

// A joint MotionSession's observation: the robot's state as reported.
inline MotionObservation observe_motion(const franka::RobotState &s,
                                        const franka::Duration &period) {
  MotionObservation o;
  o.time = s.time.toSec();
  o.period_steps = static_cast<int>(period.toMSec());
  o.q = s.q, o.dq = s.dq;
  o.q_d = s.q_d, o.dq_d = s.dq_d, o.ddq_d = s.ddq_d;
  o.tau_J = s.tau_J, o.tau_ext = s.tau_ext_hat_filtered;
  o.wrench_ext = s.O_F_ext_hat_K;
  o.robot_mode = static_cast<int>(s.robot_mode);
  o.joint_collision = any(s.joint_collision);
  o.cartesian_collision = any(s.cartesian_collision);
  o.success_rate = s.control_command_success_rate;
  return o;
}

// A joint position motion's command.
inline franka::JointPositions joint_positions(const MotionCommand &c) {
  franka::JointPositions out(c.values);
  return c.finished ? franka::MotionFinished(out) : out;
}

// A joint velocity motion's command.
inline franka::JointVelocities joint_velocities(const MotionCommand &c) {
  franka::JointVelocities out(c.values);
  return c.finished ? franka::MotionFinished(out) : out;
}

inline CartesianObservation observe_cartesian(const franka::RobotState &s,
                                              const franka::Duration &period) {
  CartesianObservation o;
  o.time = s.time.toSec();
  o.period_steps = static_cast<int>(period.toMSec());
  o.q = s.q, o.dq = s.dq, o.q_d = s.q_d, o.dq_d = s.dq_d;
  o.O_T_EE = s.O_T_EE, o.O_T_EE_c = s.O_T_EE_c;
  o.O_dP_EE_c = s.O_dP_EE_c, o.O_ddP_EE_c = s.O_ddP_EE_c;
  o.elbow = s.elbow, o.elbow_c = s.elbow_c;
  o.delbow_c = s.delbow_c[0];
  o.F_T_NE = s.F_T_NE, o.NE_T_EE = s.NE_T_EE;
  o.tau_J = s.tau_J, o.tau_ext = s.tau_ext_hat_filtered;
  o.wrench_ext = s.O_F_ext_hat_K;
  o.robot_mode = static_cast<int>(s.robot_mode);
  o.joint_collision = any(s.joint_collision);
  o.cartesian_collision = any(s.cartesian_collision);
  o.success_rate = s.control_command_success_rate;
  return o;
}

// A pose motion's command: O_T_EE, with the elbow when the command carries one.
inline franka::CartesianPose cartesian_pose(const CartesianCommand &c) {
  franka::CartesianPose out = c.has_elbow ? franka::CartesianPose(c.values, c.elbow)
                                          : franka::CartesianPose(c.values);
  return c.finished ? franka::MotionFinished(out) : out;
}

// A velocity motion's command: the twist (the first 6 values), with the elbow when it has one.
inline franka::CartesianVelocities cartesian_velocities(const CartesianCommand &c) {
  std::array<double, 6> v;
  std::copy(c.values.begin(), c.values.begin() + 6, v.begin());
  franka::CartesianVelocities out =
      c.has_elbow ? franka::CartesianVelocities(v, c.elbow) : franka::CartesianVelocities(v);
  return c.finished ? franka::MotionFinished(out) : out;
}

// A torque law's observation: the pose and the robot's state as reported, the end effector's zero
// Jacobian and Coriolis from the model (franka::Model, or a stand-in with its two methods).
template <class Model>
TorqueObservation observe_torque(const franka::RobotState &s, const franka::Duration &period,
                                 const Model &model) {
  TorqueObservation o;
  o.time = s.time.toSec();
  o.period_steps = static_cast<int>(period.toMSec());
  o.q = s.q, o.dq = s.dq;
  o.O_T_EE = s.O_T_EE;
  o.O_J_EE = model.zeroJacobian(franka::Frame::kEndEffector, s);
  o.coriolis = model.coriolis(s);
  o.tau_J = s.tau_J, o.tau_J_d = s.tau_J_d, o.tau_ext = s.tau_ext_hat_filtered;
  o.wrench_ext = s.O_F_ext_hat_K;
  o.F_T_NE = s.F_T_NE, o.NE_T_EE = s.NE_T_EE;
  o.q_d = s.q_d, o.dq_d = s.dq_d, o.O_T_EE_d = s.O_T_EE_d;
  o.robot_mode = static_cast<int>(s.robot_mode);
  o.joint_collision = any(s.joint_collision);
  o.cartesian_collision = any(s.cartesian_collision);
  o.success_rate = s.control_command_success_rate;
  return o;
}

// A torque session's command: the requested torque, which libfranka then filters and limits.
inline franka::Torques torques(const TorqueCommand &c) {
  franka::Torques out(c.tau);
  return c.finished ? franka::MotionFinished(out) : out;
}

}  // namespace mj_franka::franka_adapters
