// The gains and limits a configuration or a torque law is given, refused where they are given
// (#177): a NaN or an infinity, or a value outside the parameter's range, throws
// std::invalid_argument (ValueError in Python) naming the parameter and the value, before anything
// is built. docs/api.md ("What each configuration accepts") lists every rule.
#pragma once

#include <array>
#include <cstddef>
#include <string>

#include "mj_franka/cartesian_session.hpp"
#include "mj_franka/hardware.hpp"
#include "mj_franka/impedance.hpp"
#include "mj_franka/model.hpp"
#include "mj_franka/motion.hpp"
#include "mj_franka/motion_session.hpp"
#include "mj_franka/torque_session.hpp"

namespace mj_franka::detail {

enum class Range {
  kFinite,           // any finite value
  kPositive,         // finite and > 0
  kNonNegative,      // finite and >= 0
  kNonNegativeOrInf  // >= 0, +inf included (a threshold that +inf turns off)
};

// Throws std::invalid_argument "<what>.<field> must be <range>, got <value>" unless value is in
// range (what may be empty). Allocation-free unless it throws.
void require(const char *what, const char *field, double value, Range range);
// The same for each element, named <field>[i].
void require(const char *what, const char *field, const double *values, std::size_t n,
             Range range);
template <std::size_t N>
void require(const char *what, const char *field, const std::array<double, N> &values,
             Range range) {
  require(what, field, values.data(), N, range);
}

// Each returns its argument, so that a constructor can check it in its member initializers,
// before any other member is built. what names the configuration in messages.
const TorqueConfig &checked(const TorqueConfig &c, const char *what = "TorqueConfig");
// Each of the 36 values of K and D (column-major), named <stiffness>[row, column] and
// <damping>[row, column]: finite.
const ImpedanceGains &checked(const ImpedanceGains &g, const char *what, const char *stiffness,
                              const char *damping);
const ImpedanceConfig &checked(const ImpedanceConfig &c);
const MotionConfig &checked(const MotionConfig &c, const char *what = "MotionConfig");
const CartesianConfig &checked(const CartesianConfig &c, const char *what = "CartesianConfig");
const HardwareConfig &checked(const HardwareConfig &c);
const MotionSessionConfig &checked(const MotionSessionConfig &c);
const CartesianSessionConfig &checked(const CartesianSessionConfig &c);
const TorqueSessionConfig &checked(const TorqueSessionConfig &c);
// PandaConfig's reflex thresholds and monitored limits.
void check_limits(const PandaConfig &c);

}  // namespace mj_franka::detail
