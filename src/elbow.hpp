// The elbow's sign, without the rest of the robot model's kinematics (panda_kinematics.hpp, which
// needs Eigen), so that the motion generator checks (generator_checks.hpp) can reach it from the
// Python bindings. Internal to the library; not installed.
#pragma once

namespace mj_franka::panda_kinematics {

// q_elbow-flip (rad): the elbow's sign is that of q4 - q_elbow_flip (robot_specifications.rst).
constexpr double kElbowFlip = -0.467002423653011;

inline double elbow_sign(double q4) { return q4 > kElbowFlip ? 1.0 : -1.0; }

}  // namespace mj_franka::panda_kinematics
