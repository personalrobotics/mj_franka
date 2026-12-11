// The Cartesian motions' arithmetic that the simulated motion (cartesian_motion.cpp) and the
// robot's motion session (cartesian_session.cpp) share, so that a stop is one computation in
// simulation and on a robot (docs/cartesian.md, "Stopping"). Internal: compiled into this
// library with its flags (-ffp-contract=off, no fast-math).
#pragma once

#include <algorithm>
#include <array>
#include <cmath>

#include "franka_rate.hpp"

namespace mj_franka::cartesian_stop {

namespace fr = franka_rate;

inline double norm3(const double *v) { return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

// last moved by the twist for one period, as libfranka's limitRate integrates it.
inline std::array<double, 16> integrate(const std::array<double, 16> &last,
                                        const std::array<double, 6> &twist) {
  Eigen::Matrix<double, 6, 1> dx(twist.data());
  Eigen::Affine3d last_commanded_pose(Eigen::Matrix4d::Map(last.data()));
  Eigen::Affine3d pose = Eigen::Affine3d::Identity();
  pose.translation() << last_commanded_pose.translation() + dx.head(3) * fr::kDeltaT;
  pose.linear() << last_commanded_pose.rotation();
  if (dx.tail(3).norm() > fr::kNormEps) {
    Eigen::Matrix3d omega_skew;
    Eigen::Vector3d w_norm(dx.tail(3) / dx.tail(3).norm());
    double theta = fr::kDeltaT * dx.tail(3).norm();
    omega_skew << 0, -w_norm(2), w_norm(1), w_norm(2), 0, -w_norm(0), -w_norm(1), w_norm(0), 0;
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity() + sin(theta) * omega_skew +
                        (1.0 - cos(theta)) * (omega_skew * omega_skew);
    pose.linear() << R * last_commanded_pose.rotation();
  }
  std::array<double, 16> out{};
  Eigen::Map<Eigen::Matrix4d>(out.data()) = pose.matrix();
  return out;
}

// The robot's desired state at rest: the twist's translational and rotational norms, the elbow's
// rate and every joint velocity at or below rest.
inline bool at_rest(const std::array<double, 6> &twist, double delbow,
                    const std::array<double, 7> &dq, double rest) {
  if (!(norm3(twist.data()) <= rest && norm3(twist.data() + 3) <= rest)) return false;
  if (!(std::abs(delbow) <= rest)) return false;
  for (double v : dq)
    if (!(std::abs(v) <= rest)) return false;
  return true;
}

// The stop's state: its ramp's length (periods), the stopping periods so far, the twist and
// elbow rate it starts from, and the pose and elbow it commands.
struct Ramp {
  int periods = 0, length = 0;
  std::array<double, 6> twist{};
  double delbow = 0.0, elbow = 0.0;
  std::array<double, 16> pose{};
};

// Begin a stop. A pose motion ramps the robot's desired twist O_dP_EE_c down from the last pose
// commanded; a velocity motion ramps the last twist commanded. The elbow ramps its desired rate
// delbow_c from the last elbow commanded (or, with none, the desired one). The ramp is the
// shortest whose peak deceleration, (pi/2) speed / (N dt), is within deceleration's.
inline void begin(Ramp &r, bool pose, const std::array<double, 6> &O_dP_EE_c,
                  const std::array<double, 16> &last_command, double delbow_c, double last_elbow,
                  const std::array<double, 3> &deceleration) {
  if (pose) {
    r.twist = O_dP_EE_c;
    r.pose = last_command;
  } else {
    std::copy(last_command.begin(), last_command.begin() + 6, r.twist.begin());
  }
  r.delbow = delbow_c, r.elbow = last_elbow;
  const std::array<double, 3> &a = deceleration;
  const double t = M_PI / 2 *
                   std::max({norm3(r.twist.data()) / a[0], norm3(r.twist.data() + 3) / a[1],
                             std::abs(r.delbow) / a[2]});
  r.length = static_cast<int>(std::ceil(t / fr::kDeltaT));
}

// The next stopping period's command (a pose, or a twist in the first 6 of 16) and elbow position:
// the twist and elbow rate scaled by cos^2(pi k / 2N) for k = 1 .. N, then zero (a pose: that
// twist integrated).
inline void next(Ramp &r, bool pose, std::array<double, 16> &command, double &elbow) {
  ++r.periods;
  double scale = 0.0;
  if (r.periods <= r.length) {
    const double c = std::cos(M_PI / 2 * r.periods / r.length);
    scale = c * c;
  }
  std::array<double, 6> twist;
  for (int i = 0; i < 6; ++i) twist[i] = r.twist[i] * scale;
  r.elbow += r.delbow * scale * fr::kDeltaT;
  command.fill(0.0);
  if (pose) {
    r.pose = integrate(r.pose, twist);
    command = r.pose;
  } else {
    std::copy(twist.begin(), twist.end(), command.begin());
  }
  elbow = r.elbow;
}

}  // namespace mj_franka::cartesian_stop
