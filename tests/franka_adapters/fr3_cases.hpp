// The FR3 cases' inputs, shared by tests/franka_adapters/fr3.cpp, which runs them and writes the
// fixtures (tests/data/fr3_hw), and tests/fr3_hardware/model.cpp, which replays the fixtures with
// libfranka's own franka::Model (issue #95).
#pragma once

#include <Eigen/Dense>
#include <mj_franka/cartesian_motion.hpp>
#include <mj_franka/torque_session.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <vector>

#include "panda_kinematics.hpp"

namespace mj_franka::fr3_cases {

using T16 = std::array<double, 16>;
using A7 = std::array<double, 7>;

// The fixtures' per-period columns: time (s), q, dq, tau_J, tau_J_d, O_T_EE, the Coriolis the
// stand-in model gave (MuJoCo's, the fingers as they moved), the torque sent, and MuJoCo's
// Coriolis with the hand rigid (the fingers at their home positions, at rest: the end effector
// load libfranka's model takes); little-endian float64, row by row.
constexpr int kFixtureColumns = 1 + 7 * 4 + 16 + 7 + 7 + 7;

// Timed targets: kTicks ticks out and back, then a kHold-tick hold.
constexpr int kTicks = 60, kHold = 20;
constexpr A7 kAmplitude{0.3, 0.2, 0.0, -0.25, 0.0, 0.2, 0.3};  // rad

inline std::vector<double> timed_targets(const A7 &q0, int ticks) {
  std::vector<double> out(7 * ticks);
  for (int k = 0; k < ticks; ++k) {
    const double s = std::sin(std::numbers::pi * (k + 1) / ticks);
    for (int j = 0; j < 7; ++j) out[7 * k + j] = q0[j] + s * s * kAmplitude[j];
  }
  return out;
}

inline double profile(int k, int move) {
  const double s = std::sin(std::numbers::pi / 2 * std::min(k, move) / move);
  return s * s;
}

inline Eigen::Matrix4d to_matrix(const T16 &t) { return Eigen::Matrix4d::Map(t.data()); }
inline T16 to_array(const Eigen::Matrix4d &m) {
  T16 out;
  Eigen::Map<Eigen::Matrix4d>(out.data()) = m;
  return out;
}

// examples/cartesian_motion.py's tool: 30 degrees about (1, 1, 1), then (2, -3, 5) cm.
inline T16 tool() {
  Eigen::Matrix4d t = Eigen::Matrix4d::Identity();
  t.topLeftCorner<3, 3>() =
      Eigen::AngleAxisd(std::numbers::pi / 6, Eigen::Vector3d(1, 1, 1).normalized()).matrix();
  t.topRightCorner<3, 1>() << 0.02, -0.03, 0.05;
  return to_array(t);
}

// Poses: from t0, the end effector shifted and turned about an axis along profile(), then held.
inline std::vector<double> pose_commands(const T16 &t0, int n, int move) {
  const Eigen::Matrix4d m0 = to_matrix(t0);
  const Eigen::Vector3d shift(0.10, -0.08, -0.12), axis = Eigen::Vector3d(0.3, -1, 0.5).normalized();
  std::vector<double> out;
  for (int k = 1; k <= n; ++k) {
    const double s = profile(k, move);
    Eigen::Matrix4d m = m0;
    m.topRightCorner<3, 1>() += s * shift;
    m.topLeftCorner<3, 3>() = Eigen::AngleAxisd(0.5 * s, axis).matrix() * m0.topLeftCorner<3, 3>();
    const T16 a = to_array(m);
    out.insert(out.end(), a.begin(), a.end());
  }
  return out;
}

// The torque cases' session: the tool as NE_T_EE, libfranka's limiter, the filter off or at
// 100 Hz.
inline TorqueSessionConfig torque_config(bool filter) {
  TorqueSessionConfig c;
  c.NE_T_EE = tool();
  c.torque.cutoff_frequency = filter ? 100.0 : 1000.0;  // 1000: franka::kMaxCutoffFrequency
  return c;
}

// The Cartesian impedance cases' targets from the measured joints q0: 600 poses of the end
// effector under torque_config's tool, moving over 400 periods.
inline std::vector<double> impedance_targets(const A7 &q0) {
  namespace pk = panda_kinematics;
  const TorqueSessionConfig c = torque_config(false);
  const T16 F_T_EE = pk::to_array(pk::from_array(c.F_T_NE) * pk::from_array(c.NE_T_EE));
  return pose_commands(pk::to_array(pk::forward(q0, pk::from_array(F_T_EE))), 600, 400);
}

}  // namespace mj_franka::fr3_cases
