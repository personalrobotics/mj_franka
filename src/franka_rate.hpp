// Copyright (c) 2017, 2019 Franka Emika GmbH
// Use of this source code is governed by the Apache-2.0 license (see the Apache License 2.0,
// http://www.apache.org/licenses/LICENSE-2.0).
//
// libfranka 0.9.2's joint and Cartesian rate limiters and low-pass filters, and its transform
// check (include/franka/rate_limiting.h, include/franka/control_tools.h, src/rate_limiting.cpp,
// src/lowpass_filter.cpp), ported operation for operation so that a motion's published command
// equals what libfranka 0.9.2 sends the robot, bitwise (docs/motion.md, docs/cartesian.md;
// tests/motion_libfranka checks it against libfranka's own source). Changes: the namespace,
// constant and function names, and no exceptions: callers check for finite inputs and valid
// transforms first. Internal to the library; not installed.
#pragma once

#include <Eigen/Dense>

#include "mj_franka/config.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <stdexcept>

namespace mj_franka::franka_rate {

// The constants below are libfranka 0.9.2's, the Panda's. The FR3's (libfranka 0.21.3, with
// position-based velocity limits) are #17's second part: until then its profile is refused
// wherever they would shape a command, rather than run silently under the Panda's limits.
inline void require_panda_limits(const PandaConfig &c, const char *who) {
  if (c.robot != "panda")
    throw std::invalid_argument(std::string(who) + " applies libfranka 0.9.2's Panda rate limits; "
                                "the " + c.robot + " profile's are not implemented yet (#17)");
}

constexpr double kDeltaT = 1e-3;
constexpr double kLimitEps = 1e-3;
constexpr double kTolNumberPacketsLost = 3.0;
constexpr std::array<double, 7> kMaxJointJerk{
    {7500.0 - kLimitEps, 3750.0 - kLimitEps, 5000.0 - kLimitEps, 6250.0 - kLimitEps,
     7500.0 - kLimitEps, 10000.0 - kLimitEps, 10000.0 - kLimitEps}};
constexpr std::array<double, 7> kMaxJointAcceleration{
    {15.0000 - kLimitEps, 7.500 - kLimitEps, 10.0000 - kLimitEps, 12.5000 - kLimitEps,
     15.0000 - kLimitEps, 20.0000 - kLimitEps, 20.0000 - kLimitEps}};
constexpr std::array<double, 7> kMaxJointVelocity{
    {2.1750 - kLimitEps - kTolNumberPacketsLost * kDeltaT * kMaxJointAcceleration[0],
     2.1750 - kLimitEps - kTolNumberPacketsLost * kDeltaT * kMaxJointAcceleration[1],
     2.1750 - kLimitEps - kTolNumberPacketsLost * kDeltaT * kMaxJointAcceleration[2],
     2.1750 - kLimitEps - kTolNumberPacketsLost * kDeltaT * kMaxJointAcceleration[3],
     2.6100 - kLimitEps - kTolNumberPacketsLost * kDeltaT * kMaxJointAcceleration[4],
     2.6100 - kLimitEps - kTolNumberPacketsLost * kDeltaT * kMaxJointAcceleration[5],
     2.6100 - kLimitEps - kTolNumberPacketsLost * kDeltaT * kMaxJointAcceleration[6]}};
constexpr double kNormEps = std::numeric_limits<double>::epsilon();
constexpr double kFactorCartesianRotationPoseInterface = 0.99;
constexpr double kMaxTranslationalJerk = 6500.0 - kLimitEps;
constexpr double kMaxTranslationalAcceleration = 13.0000 - kLimitEps;
constexpr double kMaxTranslationalVelocity =
    2.0000 - kLimitEps - kTolNumberPacketsLost * kDeltaT * kMaxTranslationalAcceleration;
constexpr double kMaxRotationalJerk = 12500.0 - kLimitEps;
constexpr double kMaxRotationalAcceleration = 25.0000 - kLimitEps;
constexpr double kMaxRotationalVelocity =
    2.5000 - kLimitEps - kTolNumberPacketsLost * kDeltaT * kMaxRotationalAcceleration;
constexpr double kMaxElbowJerk = 5000 - kLimitEps;
constexpr double kMaxElbowAcceleration = 10.0000 - kLimitEps;
constexpr double kMaxElbowVelocity =
    2.1750 - kLimitEps - kTolNumberPacketsLost * kDeltaT * kMaxElbowAcceleration;
// lowpass_filter.h: at or above this cutoff the filter is off.
constexpr double kMaxCutoffFrequency = 1000.0;

// lowpassFilter(sample_time, y, y_last, cutoff_frequency).
inline double lowpass(double sample_time, double y, double y_last, double cutoff_frequency) {
  double gain = sample_time / (sample_time + (1.0 / (2.0 * M_PI * cutoff_frequency)));
  return gain * y + (1 - gain) * y_last;
}

// limitRate(max_velocity, max_acceleration, max_jerk, commanded_velocity,
//           last_commanded_velocity, last_commanded_acceleration).
inline double limit_velocity(double max_velocity, double max_acceleration, double max_jerk,
                             double commanded_velocity, double last_commanded_velocity,
                             double last_commanded_acceleration) {
  double commanded_jerk =
      (((commanded_velocity - last_commanded_velocity) / kDeltaT) - last_commanded_acceleration) /
      kDeltaT;
  double commanded_acceleration = last_commanded_acceleration +
                                  std::max(std::min(commanded_jerk, max_jerk), -max_jerk) * kDeltaT;
  double safe_max_acceleration = std::min(
      (max_jerk / max_acceleration) * (max_velocity - last_commanded_velocity), max_acceleration);
  double safe_min_acceleration = std::max(
      (max_jerk / max_acceleration) * (-max_velocity - last_commanded_velocity), -max_acceleration);
  return last_commanded_velocity +
         std::max(std::min(commanded_acceleration, safe_max_acceleration), safe_min_acceleration) *
             kDeltaT;
}

// limitRate(max_velocity, max_acceleration, max_jerk, commanded_position,
//           last_commanded_position, last_commanded_velocity, last_commanded_acceleration).
inline double limit_position(double max_velocity, double max_acceleration, double max_jerk,
                             double commanded_position, double last_commanded_position,
                             double last_commanded_velocity, double last_commanded_acceleration) {
  return last_commanded_position +
         limit_velocity(max_velocity, max_acceleration, max_jerk,
                        (commanded_position - last_commanded_position) / kDeltaT,
                        last_commanded_velocity, last_commanded_acceleration) *
             kDeltaT;
}

// ---- Torque (rate_limiting.h, rate_limiting.cpp) ----

constexpr std::array<double, 7> kMaxTorqueRate{
    {1000 - kLimitEps, 1000 - kLimitEps, 1000 - kLimitEps, 1000 - kLimitEps, 1000 - kLimitEps,
     1000 - kLimitEps, 1000 - kLimitEps}};

// limitRate(max_derivatives, commanded_values, last_commanded_values). The caller has checked that
// commanded_values is finite.
inline std::array<double, 7> limit_torque(const std::array<double, 7> &max_derivatives,
                                          const std::array<double, 7> &commanded_values,
                                          const std::array<double, 7> &last_commanded_values) {
  std::array<double, 7> limited_values{};
  for (size_t i = 0; i < 7; i++) {
    double commanded_derivative = (commanded_values[i] - last_commanded_values[i]) / kDeltaT;
    limited_values[i] =
        last_commanded_values[i] +
        std::max(std::min(commanded_derivative, max_derivatives[i]), -max_derivatives[i]) * kDeltaT;
  }
  return limited_values;
}

// ---- Cartesian (control_tools.h, rate_limiting.cpp, lowpass_filter.cpp) ----

// isHomogeneousTransformation(transform): 16 values, column-major.
inline bool is_homogeneous(const std::array<double, 16> &transform) {
  constexpr double kOrthonormalThreshold = 1e-5;
  if (transform[3] != 0.0 || transform[7] != 0.0 || transform[11] != 0.0 || transform[15] != 1.0) {
    return false;
  }
  for (size_t j = 0; j < 3; ++j) {
    if (std::abs(std::sqrt(std::pow(transform[j * 4 + 0], 2) + std::pow(transform[j * 4 + 1], 2) +
                           std::pow(transform[j * 4 + 2], 2)) -
                 1.0) > kOrthonormalThreshold) {
      return false;
    }
  }
  for (size_t i = 0; i < 3; ++i) {
    if (std::abs(std::sqrt(std::pow(transform[0 * 4 + i], 2) + std::pow(transform[1 * 4 + i], 2) +
                           std::pow(transform[2 * 4 + i], 2)) -
                 1.0) > kOrthonormalThreshold) {
      return false;
    }
  }
  return true;
}

// rate_limiting.cpp's anonymous limitRate for one 3-vector (translation or rotation).
inline Eigen::Vector3d limit_vector(double max_velocity, double max_acceleration, double max_jerk,
                                    const Eigen::Vector3d &commanded_velocity,
                                    const Eigen::Vector3d &last_commanded_velocity,
                                    const Eigen::Vector3d &last_commanded_acceleration,
                                    bool *active = nullptr) {
  Eigen::Vector3d commanded_jerk =
      (((commanded_velocity - last_commanded_velocity) / kDeltaT) - last_commanded_acceleration) /
      kDeltaT;
  Eigen::Vector3d commanded_acceleration = last_commanded_acceleration;
  if (commanded_jerk.norm() > kNormEps) {
    commanded_acceleration += (commanded_jerk / commanded_jerk.norm()) *
                              std::max(std::min(commanded_jerk.norm(), max_jerk), -max_jerk) *
                              kDeltaT;
  }
  Eigen::Vector3d unit_commanded_acceleration =
      commanded_acceleration / commanded_acceleration.norm();
  double dot_product = unit_commanded_acceleration.transpose() * last_commanded_velocity;
  double distance_to_max_velocity =
      -dot_product + std::sqrt(pow(dot_product, 2.0) - last_commanded_velocity.squaredNorm() +
                               pow(max_velocity, 2.0));
  double safe_max_acceleration =
      std::min((max_jerk / max_acceleration) * distance_to_max_velocity, max_acceleration);
  Eigen::Vector3d limited_commanded_velocity = last_commanded_velocity;
  // Not in libfranka: whether a jerk or acceleration bound (the velocity's, through
  // safe_max_acceleration) clipped the command. The arithmetic is unchanged.
  if (active)
    *active = *active || commanded_jerk.norm() > max_jerk ||
              (commanded_acceleration.norm() > kNormEps &&
               commanded_acceleration.norm() > safe_max_acceleration);
  if (commanded_acceleration.norm() > kNormEps) {
    limited_commanded_velocity += unit_commanded_acceleration *
                                  std::min(commanded_acceleration.norm(), safe_max_acceleration) *
                                  kDeltaT;
  }
  return limited_commanded_velocity;
}

// limitRate(..., O_dP_EE_c, last_O_dP_EE_c, last_O_ddP_EE_c): a twist [v, w].
inline std::array<double, 6> limit_twist(double max_translational_velocity,
                                         double max_translational_acceleration,
                                         double max_translational_jerk,
                                         double max_rotational_velocity,
                                         double max_rotational_acceleration,
                                         double max_rotational_jerk,
                                         const std::array<double, 6> &O_dP_EE_c,
                                         const std::array<double, 6> &last_O_dP_EE_c,
                                         const std::array<double, 6> &last_O_ddP_EE_c,
                                         bool *active = nullptr) {
  Eigen::Matrix<double, 6, 1> dx(O_dP_EE_c.data());
  Eigen::Matrix<double, 6, 1> last_dx(last_O_dP_EE_c.data());
  Eigen::Matrix<double, 6, 1> last_ddx(last_O_ddP_EE_c.data());
  dx.head(3) << limit_vector(max_translational_velocity, max_translational_acceleration,
                             max_translational_jerk, dx.head(3), last_dx.head(3),
                             last_ddx.head(3), active);
  dx.tail(3) << limit_vector(max_rotational_velocity, max_rotational_acceleration,
                             max_rotational_jerk, dx.tail(3), last_dx.tail(3), last_ddx.tail(3),
                             active);
  std::array<double, 6> limited_values{};
  Eigen::Map<Eigen::Matrix<double, 6, 1>>(&limited_values[0], 6, 1) = dx;
  return limited_values;
}

// limitRate(..., O_T_EE_c, last_O_T_EE_c, last_O_dP_EE_c, last_O_ddP_EE_c): a pose, 16 values
// column-major. The caller has checked that O_T_EE_c is finite and homogeneous. If given, active
// is set when a bound clipped the twist (not in libfranka; the arithmetic is unchanged).
inline std::array<double, 16> limit_pose(double max_translational_velocity,
                                         double max_translational_acceleration,
                                         double max_translational_jerk,
                                         double max_rotational_velocity,
                                         double max_rotational_acceleration,
                                         double max_rotational_jerk,
                                         const std::array<double, 16> &O_T_EE_c,
                                         const std::array<double, 16> &last_O_T_EE_c,
                                         const std::array<double, 6> &last_O_dP_EE_c,
                                         const std::array<double, 6> &last_O_ddP_EE_c,
                                         bool *active = nullptr) {
  Eigen::Matrix<double, 6, 1> dx;
  Eigen::Affine3d commanded_pose(Eigen::Matrix4d::Map(O_T_EE_c.data()));
  Eigen::Affine3d limited_commanded_pose = Eigen::Affine3d::Identity();
  Eigen::Affine3d last_commanded_pose(Eigen::Matrix4d::Map(last_O_T_EE_c.data()));
  dx.head(3) << (commanded_pose.translation() - last_commanded_pose.translation()) / kDeltaT;
  Eigen::AngleAxisd rot_difference(commanded_pose.rotation() *
                                   last_commanded_pose.rotation().transpose());
  dx.tail(3) << rot_difference.axis() * rot_difference.angle() / kDeltaT;
  std::array<double, 6> commanded_O_dP_EE_c{};
  Eigen::Map<Eigen::Matrix<double, 6, 1>>(&commanded_O_dP_EE_c[0], 6, 1) = dx;
  commanded_O_dP_EE_c =
      limit_twist(max_translational_velocity, max_translational_acceleration,
                  max_translational_jerk,
                  kFactorCartesianRotationPoseInterface * max_rotational_velocity,
                  kFactorCartesianRotationPoseInterface * max_rotational_acceleration,
                  kFactorCartesianRotationPoseInterface * max_rotational_jerk, commanded_O_dP_EE_c,
                  last_O_dP_EE_c, last_O_ddP_EE_c, active);
  dx = Eigen::Matrix<double, 6, 1>(commanded_O_dP_EE_c.data());
  limited_commanded_pose.translation() << last_commanded_pose.translation() + dx.head(3) * kDeltaT;
  limited_commanded_pose.linear() << last_commanded_pose.rotation();
  if (dx.tail(3).norm() > kNormEps) {
    Eigen::Matrix3d omega_skew;
    Eigen::Vector3d w_norm(dx.tail(3) / dx.tail(3).norm());
    double theta = kDeltaT * dx.tail(3).norm();
    omega_skew << 0, -w_norm(2), w_norm(1), w_norm(2), 0, -w_norm(0), -w_norm(1), w_norm(0), 0;
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity() + sin(theta) * omega_skew +
                        (1.0 - cos(theta)) * (omega_skew * omega_skew);
    limited_commanded_pose.linear() << R * last_commanded_pose.rotation();
  }
  std::array<double, 16> limited_values{};
  Eigen::Map<Eigen::Matrix4d>(&limited_values[0], 4, 4) = limited_commanded_pose.matrix();
  return limited_values;
}

// cartesianLowpassFilter(sample_time, y, y_last, cutoff_frequency). The caller has checked that
// y and y_last are finite.
inline std::array<double, 16> lowpass_pose(double sample_time, std::array<double, 16> y,
                                           std::array<double, 16> y_last,
                                           double cutoff_frequency) {
  Eigen::Affine3d transform(Eigen::Matrix4d::Map(y.data()));
  Eigen::Affine3d transform_last(Eigen::Matrix4d::Map(y_last.data()));
  Eigen::Quaterniond orientation(transform.rotation());
  Eigen::Quaterniond orientation_last(transform_last.rotation());
  double gain = sample_time / (sample_time + (1.0 / (2.0 * M_PI * cutoff_frequency)));
  transform.translation() =
      gain * transform.translation() + (1.0 - gain) * transform_last.translation();
  orientation = orientation_last.slerp(gain, orientation);
  transform.linear() << orientation.normalized().toRotationMatrix();
  std::array<double, 16> filtered_values{};
  Eigen::Map<Eigen::Matrix4d>(&filtered_values[0], 4, 4) = transform.matrix();
  return filtered_values;
}

}  // namespace mj_franka::franka_rate
