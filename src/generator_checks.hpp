// The robot's motion generator checks (model), named as libfranka names the errors, shared by the
// native Motion and CartesianMotion and by the FCI shim's Arm (python/mj_franka/fci.py, #79), so
// that both paths refuse exactly the same commands. Each returns the error's name, or nullptr.
// Compiled with this library's flags (-ffp-contract=off, no fast-math).
#pragma once

#include <array>
#include <cmath>

#include "elbow.hpp"
#include "mj_franka/model.hpp"

namespace mj_franka {
namespace generator_checks {

// The robot's Cartesian limits: translation, rotation, elbow; velocity, acceleration, jerk.
struct CartesianLimits {
  double trans_vel, trans_acc, trans_jerk, rot_vel, rot_acc, rot_jerk, elbow_vel, elbow_acc,
      elbow_jerk;
};
// The Panda's: robot_specifications.rst, "Cartesian-space limits".
constexpr CartesianLimits kPandaLimits{1.7, 13.0, 6500.0, 2.5, 25.0, 12500.0, 2.175, 10.0, 5000.0};
// The FR3's: frankarobotics/docs 5f28326, control-parameters-cartesian-fr3 (docs/fr3.md).
constexpr CartesianLimits kFr3Limits{3.0, 9.0, 4500.0, 2.5, 17.0, 8500.0, 2.62, 10.0, 5000.0};

// This header is reachable from the Python bindings, which do not see Eigen, so it includes
// neither franka_rate.hpp nor cartesian_stop.hpp. Their period and norm3, restated: the same
// value and expression, so the same bits under this library's flags.
constexpr double kDeltaT = 1e-3;  // franka_rate::kDeltaT, the period (s)
inline double norm3(const double *v) {
  return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

inline const CartesianLimits &cartesian_limits(const PandaConfig &c) {
  return c.robot == "fr3" ? kFr3Limits : kPandaLimits;
}

// A joint motion generator's desired state (q_d, dq_d, ddq_d), after the last period's
// acceleration ddq_d_last, at the profile's nominal limits.
inline const char *joint_error(const PandaModel &panda, const PandaConfig &pc,
                               const std::array<double, 7> &q_d, const std::array<double, 7> &dq_d,
                               const std::array<double, 7> &ddq_d,
                               const std::array<double, 7> &ddq_d_last) {
  for (int j = 0; j < 7; ++j) {
    const double jerk = (ddq_d[j] - ddq_d_last[j]) / kDeltaT;
    if (!(q_d[j] >= panda.joint_lo[j] && q_d[j] <= panda.joint_hi[j]))
      return "joint_motion_generator_position_limits_violation";
    if (!(std::abs(dq_d[j]) <= pc.max_velocity[j]))
      return "joint_motion_generator_velocity_limits_violation";
    if (!(std::abs(ddq_d[j]) <= pc.max_acceleration[j]))
      return "joint_motion_generator_velocity_discontinuity";
    if (!(std::abs(jerk) <= pc.max_jerk[j]))
      return "joint_motion_generator_acceleration_discontinuity";
  }
  return nullptr;
}

// A Cartesian motion generator's desired twist dP and its rate ddP (base frame), after the last
// period's ddP_last, and the elbow's rates (del, ddel) after ddel_last, at the profile's
// documented limits.
inline const char *cartesian_error(const PandaConfig &pc, const std::array<double, 6> &dP,
                                   const std::array<double, 6> &ddP,
                                   const std::array<double, 6> &ddP_last, double del, double ddel,
                                   double ddel_last) {
  const CartesianLimits &cl = cartesian_limits(pc);
  std::array<double, 6> jerk;
  for (int i = 0; i < 6; ++i) jerk[i] = (ddP[i] - ddP_last[i]) / kDeltaT;
  const double eljerk = (ddel - ddel_last) / kDeltaT;
  if (!(norm3(dP.data()) <= cl.trans_vel && norm3(dP.data() + 3) <= cl.rot_vel))
    return "cartesian_motion_generator_velocity_limits_violation";
  if (!(norm3(ddP.data()) <= cl.trans_acc && norm3(ddP.data() + 3) <= cl.rot_acc))
    return "cartesian_motion_generator_velocity_discontinuity";
  if (!(norm3(jerk.data()) <= cl.trans_jerk && norm3(jerk.data() + 3) <= cl.rot_jerk))
    return "cartesian_motion_generator_acceleration_discontinuity";
  if (!(std::abs(del) <= cl.elbow_vel && std::abs(ddel) <= cl.elbow_acc &&
        std::abs(eljerk) <= cl.elbow_jerk))
    return "cartesian_motion_generator_elbow_limit_violation";
  return nullptr;
}

// The checks a Cartesian motion's inverse kinematics implies: the elbow sign the solution has,
// then its joints, at the profile's nominal limits.
inline const char *cartesian_joint_error(const PandaModel &panda, const PandaConfig &pc,
                                         double elbow_sign, const std::array<double, 7> &q_d,
                                         const std::array<double, 7> &dq_d,
                                         const std::array<double, 7> &ddq_d) {
  if (panda_kinematics::elbow_sign(q_d[3]) != elbow_sign)
    return "cartesian_motion_generator_elbow_sign_inconsistent";
  for (int j = 0; j < 7; ++j) {
    if (!(q_d[j] >= panda.joint_lo[j] && q_d[j] <= panda.joint_hi[j]))
      return "cartesian_motion_generator_joint_position_limits_violation";
    if (!(std::abs(dq_d[j]) <= pc.max_velocity[j]))
      return "cartesian_motion_generator_joint_velocity_limits_violation";
    if (!(std::abs(ddq_d[j]) <= pc.max_acceleration[j]))
      return "cartesian_motion_generator_joint_velocity_discontinuity";
  }
  return nullptr;
}

}  // namespace generator_checks
}  // namespace mj_franka
