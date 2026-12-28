// The gains and limits a configuration or a torque law is given (config_checks.hpp, #177).
#include "config_checks.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>

namespace mj_franka::detail {

namespace {

bool in(double v, Range r) {
  switch (r) {
    case Range::kFinite: return std::isfinite(v);
    case Range::kPositive: return std::isfinite(v) && v > 0.0;
    case Range::kNonNegative: return std::isfinite(v) && v >= 0.0;
    case Range::kNonNegativeOrInf: return v >= 0.0;  // false for NaN
  }
  return false;
}

const char *range_text(Range r) {
  switch (r) {
    case Range::kFinite: return "finite";
    case Range::kPositive: return "finite and > 0";
    case Range::kNonNegative: return "finite and >= 0";
    case Range::kNonNegativeOrInf: return ">= 0 (+inf allowed)";
  }
  return "";
}

// nan, inf, -inf, or the shorter of %.15g and %.17g that reads back as the value.
std::string shown(double v) {
  if (std::isnan(v)) return "nan";
  char b[40];
  std::snprintf(b, sizeof b, "%.15g", v);
  if (std::strtod(b, nullptr) != v) std::snprintf(b, sizeof b, "%.17g", v);
  return b;
}

[[noreturn]] void refuse(const char *what, const std::string &name, double v, Range r) {
  std::string full = what && *what ? std::string(what) + "." + name : name;
  throw std::invalid_argument(full + " must be " + range_text(r) + ", got " + shown(v));
}

void require_matrix(const char *what, const char *field, const std::array<double, 36> &m) {
  for (int k = 0; k < 36; ++k)
    if (!std::isfinite(m[k]))
      refuse(what, std::string(field) + "[" + std::to_string(k % 6) + ", " +
                       std::to_string(k / 6) + "]",
             m[k], Range::kFinite);
}

}  // namespace

void require(const char *what, const char *field, double value, Range range) {
  if (!in(value, range)) refuse(what, field, value, range);
}

void require(const char *what, const char *field, const double *values, std::size_t n,
             Range range) {
  for (std::size_t i = 0; i < n; ++i)
    if (!in(values[i], range))
      refuse(what, std::string(field) + "[" + std::to_string(i) + "]", values[i], range);
}

// libfranka's lowpassFilter refuses a cutoff_frequency that is "zero, negative, infinite or NaN"
// (0.9.2 and 0.21.3, src/lowpass_filter.cpp), at the first period it filters.
const TorqueConfig &checked(const TorqueConfig &c, const char *what) {
  require(what, "cutoff_frequency", c.cutoff_frequency, Range::kPositive);
  return c;
}

const ImpedanceGains &checked(const ImpedanceGains &g, const char *what, const char *stiffness,
                              const char *damping) {
  require_matrix(what, stiffness, g.stiffness);
  require_matrix(what, damping, g.damping);
  return g;
}

const ImpedanceConfig &checked(const ImpedanceConfig &c) {
  constexpr const char *w = "ImpedanceConfig";
  require(w, "torque.cutoff_frequency", c.torque.cutoff_frequency, Range::kPositive);
  checked(c.gains, w, "gains.stiffness", "gains.damping");
  // A norm's bound; +inf, the default, is no stop.
  require(w, "stop_force", c.stop_force, Range::kNonNegativeOrInf);
  return c;
}

const MotionConfig &checked(const MotionConfig &c, const char *what) {
  require(what, "cutoff_frequency", c.cutoff_frequency, Range::kPositive);
  require(what, "rest_velocity", c.rest_velocity, Range::kNonNegative);  // a bound on |dq_d|
  require(what, "torque.cutoff_frequency", c.torque.cutoff_frequency, Range::kPositive);
  require(what, "cartesian_stiffness", c.cartesian_stiffness, Range::kPositive);
  return c;
}

const CartesianConfig &checked(const CartesianConfig &c, const char *what) {
  require(what, "cutoff_frequency", c.cutoff_frequency, Range::kPositive);
  require(what, "rest_velocity", c.rest_velocity, Range::kNonNegative);
  // The stop's ramp lasts (pi/2) speed / deceleration.
  require(what, "stop_deceleration", c.stop_deceleration, Range::kPositive);
  require(what, "torque.cutoff_frequency", c.torque.cutoff_frequency, Range::kPositive);
  require(what, "cartesian_stiffness", c.cartesian_stiffness, Range::kPositive);
  return c;
}

const HardwareConfig &checked(const HardwareConfig &c) {
  constexpr const char *w = "HardwareConfig";
  require(w, "stiffness", c.stiffness, Range::kNonNegative);
  require(w, "damping", c.damping, Range::kNonNegative);
  require(w, "max_servo_torque", c.max_servo_torque, Range::kPositive);
  require(w, "alignment_tolerance", c.alignment_tolerance, Range::kNonNegative);
  require(w, "joint_reflex_nm", c.joint_reflex_nm, Range::kPositive);
  require(w, "cartesian_reflex", c.cartesian_reflex, Range::kPositive);
  return c;
}

const MotionSessionConfig &checked(const MotionSessionConfig &c) {
  constexpr const char *w = "MotionSessionConfig";
  checked(c.motion, "MotionSessionConfig.motion");
  require(w, "alignment_tolerance", c.alignment_tolerance, Range::kNonNegative);
  require(w, "joint_reflex_nm", c.joint_reflex_nm, Range::kPositive);
  require(w, "cartesian_reflex", c.cartesian_reflex, Range::kPositive);
  require(w, "joint_impedance", c.joint_impedance, Range::kNonNegative);
  return c;
}

const CartesianSessionConfig &checked(const CartesianSessionConfig &c) {
  constexpr const char *w = "CartesianSessionConfig";
  checked(c.motion, "CartesianSessionConfig.motion");
  require(w, "alignment_translation", c.alignment_translation, Range::kNonNegative);
  require(w, "alignment_rotation", c.alignment_rotation, Range::kNonNegative);
  require(w, "joint_reflex_nm", c.joint_reflex_nm, Range::kPositive);
  require(w, "cartesian_reflex", c.cartesian_reflex, Range::kPositive);
  require(w, "joint_impedance", c.joint_impedance, Range::kNonNegative);
  return c;
}

const TorqueSessionConfig &checked(const TorqueSessionConfig &c) {
  constexpr const char *w = "TorqueSessionConfig";
  require(w, "torque.cutoff_frequency", c.torque.cutoff_frequency, Range::kPositive);
  require(w, "rest_velocity", c.rest_velocity, Range::kNonNegative);
  require(w, "joint_reflex_nm", c.joint_reflex_nm, Range::kPositive);
  require(w, "cartesian_reflex", c.cartesian_reflex, Range::kPositive);
  return c;
}

// Each is the denominator of a use, |load| / threshold or |x| / limit, that stops at 1.
void check_limits(const PandaConfig &c) {
  constexpr const char *w = "PandaConfig";
  require(w, "reflex_thresholds", c.reflex_thresholds, Range::kPositive);
  require(w, "max_velocity", c.max_velocity, Range::kPositive);
  require(w, "max_acceleration", c.max_acceleration, Range::kPositive);
  require(w, "max_jerk", c.max_jerk, Range::kPositive);
  require(w, "max_torque", c.max_torque, Range::kPositive);
  require(w, "max_torque_rate", c.max_torque_rate, Range::kPositive);
}

}  // namespace mj_franka::detail
