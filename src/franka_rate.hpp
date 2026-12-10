// Copyright (c) 2017, 2019 Franka Emika GmbH
// Use of this source code is governed by the Apache-2.0 license (see the Apache License 2.0,
// http://www.apache.org/licenses/LICENSE-2.0).
//
// libfranka 0.9.2's joint rate limiter and low-pass filter (include/franka/rate_limiting.h,
// src/rate_limiting.cpp, src/lowpass_filter.cpp), ported operation for operation so that a
// motion's published command equals what libfranka 0.9.2 sends the robot, bitwise
// (docs/motion.md; tests/motion_libfranka checks it against libfranka's own source). Changes:
// the namespace, constant names, and no exceptions: callers check for finite inputs first.
// Internal to the library; not installed.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace mj_franka::franka_rate {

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

}  // namespace mj_franka::franka_rate
