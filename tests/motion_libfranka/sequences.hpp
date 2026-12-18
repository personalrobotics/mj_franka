// The commanded sequences that motion_libfranka (main.cpp) and combined_libfranka (combined.cpp)
// share: examples/joint_motion.py's position and velocity motions, examples/cartesian_motion.py's
// pose and velocity motions with its tool, and, for the FR3, the joint velocity limits as
// libfranka 0.21.3 reads them from the robot's URDF.
#pragma once

#include <mj_franka/motion.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

#ifdef MJF_FR3
#include <franka/joint_velocity_limits.h>
#endif

namespace {

using Rows = std::vector<std::array<double, 7>>;
using Pose = std::array<double, 16>;

constexpr std::array<double, 7> kAmplitude{0.3, 0.2, 0.0, -0.25, 0.0, 0.2, 0.3};
constexpr std::array<double, 7> kVelocity{0.5, 0.4, 0.0, -0.4, 0.0, 0.4, 0.5};
constexpr int kMove = 1500, kHold = 1000;

Rows position_commands(const std::array<double, 7> &q0) {
  Rows out;
  for (int k = 1; k <= kMove + kHold; ++k) {
    const double s = std::sin(std::numbers::pi * std::min(k, kMove) / kMove / 2);
    std::array<double, 7> q;
    for (int j = 0; j < 7; ++j) q[j] = q0[j] + s * s * kAmplitude[j];
    out.push_back(q);
  }
  return out;
}

Rows velocity_commands() {
  Rows out;
  for (int k = 1; k <= 1000 + kHold; ++k) {
    const double s = k <= 1000 ? std::sin(std::numbers::pi * k / 1000) : 0.0;
    std::array<double, 7> v;
    for (int j = 0; j < 7; ++j) v[j] = s * s * kVelocity[j];
    out.push_back(v);
  }
  return out;
}

double profile(int k, int move) {
  const double s = std::sin(std::numbers::pi / 2 * std::min(k, move) / move);
  return s * s;
}

Pose rotate(const double *axis, double angle, const Pose &t) {  // R(axis, angle) * t's rotation
  const double n = std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
  const double a[3] = {axis[0] / n, axis[1] / n, axis[2] / n};
  const double c = std::cos(angle), s = std::sin(angle), v = 1 - c;
  const double r[3][3] = {
      {c + a[0] * a[0] * v, a[0] * a[1] * v - a[2] * s, a[0] * a[2] * v + a[1] * s},
      {a[1] * a[0] * v + a[2] * s, c + a[1] * a[1] * v, a[1] * a[2] * v - a[0] * s},
      {a[2] * a[0] * v - a[1] * s, a[2] * a[1] * v + a[0] * s, c + a[2] * a[2] * v}};
  Pose out = t;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) {
      double x = 0;
      for (int k = 0; k < 3; ++k) x += r[i][k] * t[4 * j + k];
      out[4 * j + i] = x;
    }
  return out;
}

// The example's tool: 30 degrees about (1, 1, 1), then (2, -3, 5) cm.
Pose example_tool() {
  const double axis[3] = {1, 1, 1};
  Pose tool = rotate(axis, std::numbers::pi / 6, mj_franka::kIdentityTransform);
  tool[12] = 0.02, tool[13] = -0.03, tool[14] = 0.05;
  return tool;
}

// The example's pose motion from t0 (n x 16) and its twist motion (n x 6).
std::vector<double> cartesian_pose_commands(const Pose &t0) {
  std::vector<double> pc;
  const double axis[3] = {0.3, -1.0, 0.5}, shift[3] = {0.10, -0.08, -0.12};
  for (int k = 1; k <= kMove + kHold; ++k) {
    const double s = profile(k, kMove);
    Pose t = rotate(axis, 0.5 * s, t0);
    for (int i = 0; i < 3; ++i) t[12 + i] += s * shift[i];
    pc.insert(pc.end(), t.begin(), t.end());
  }
  return pc;
}

std::vector<double> cartesian_velocity_commands() {
  std::vector<double> vc;
  const double twist[6] = {0.15, -0.10, 0.10, 0.30, -0.40, 0.50};
  for (int k = 1; k <= 1000 + kHold; ++k) {
    const double s = k <= 1000 ? std::sin(std::numbers::pi * k / 1000) : 0.0;
    for (double v : twist) vc.push_back(s * s * v);
  }
  return vc;
}

#ifdef MJF_FR3
// The FR3's joint velocity limits as libfranka 0.21.3 reads them from the robot's URDF: a URDF
// with franka_description's joint_limits.yaml values, as its xacro writes them.
franka::JointVelocityLimitsConfig fr3_limits() {
  std::ifstream in(MJF_FR3_JOINT_LIMITS);
  std::string line, urdf = "<robot name=\"fr3\">", joint;
  std::string lower, upper, velocity, offset, deceleration;
  auto close = [&] {
    if (joint.empty()) return;
    urdf += "<joint name=\"fr3_" + joint + "\" type=\"revolute\"><limit lower=\"" + lower +
            "\" upper=\"" + upper + "\" velocity=\"" + velocity +
            "\"/><position_based_velocity_limits velocity_offset=\"" + offset +
            "\" deceleration_limit=\"" + deceleration + "\"/></joint>";
  };
  while (std::getline(in, line)) {
    std::istringstream words(line);
    std::string key, value;
    words >> key >> value;
    if (key.empty()) continue;
    key.pop_back();  // the colon
    if (line[0] != ' ') close(), joint = key;
    else if (key == "lower") lower = value;
    else if (key == "upper") upper = value;
    else if (key == "velocity") velocity = value;
    else if (key == "velocity_offset") offset = value;
    else if (key == "deceleration_limit") deceleration = value;
  }
  close();
  return franka::JointVelocityLimitsConfig(urdf + "</robot>");
}
const franka::JointVelocityLimitsConfig kLimits = fr3_limits();
#endif

}  // namespace
