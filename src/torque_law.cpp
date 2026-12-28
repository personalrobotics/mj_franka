// Torque laws (torque_law.hpp).
#include "mj_franka/torque_law.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <stdexcept>
#include <string>

#include "config_checks.hpp"
#include "franka_rate.hpp"
#include "impedance_law.hpp"
#include "panda_kinematics.hpp"

namespace mj_franka {

namespace pk = panda_kinematics;

void TorqueLaw::rest_target(const TorqueObservation &, const double *last, double *out) noexcept {
  const int n = target_width();
  if (last)
    std::copy(last, last + n, out);
  else
    std::fill(out, out + n, 0.0);
}

std::string TorqueLaw::check_target(const double *) const { return {}; }

std::string TorqueLaw::check_start(const TorqueObservation &, const double *) const { return {}; }

int TorqueLaw::state_size() const { return -1; }

void TorqueLaw::save_state(double *) const noexcept {}

void TorqueLaw::restore_state(const double *) noexcept {}

std::uint64_t TorqueLaw::state_id() const { return 0; }

CartesianImpedanceLaw::CartesianImpedanceLaw(const ImpedanceGains &gains)
    : gains_(detail::checked(gains, "CartesianImpedanceLaw", "stiffness", "damping")) {}

void CartesianImpedanceLaw::set_gains(const ImpedanceGains &gains) {
  gains_ = detail::checked(gains, "CartesianImpedanceLaw.set_gains", "stiffness", "damping");
}

void CartesianImpedanceLaw::torque(const TorqueObservation &o, const double *target,
                                   double *tau) noexcept {
  const Eigen::Matrix<double, 6, 7> jacobian =
      Eigen::Map<const Eigen::Matrix<double, 6, 7>>(o.O_J_EE.data());
  impedance_law::task_torque(Eigen::Matrix4d::Map(o.O_T_EE.data()), jacobian, o.dq.data(), target,
                             gains_, tau);
}

void CartesianImpedanceLaw::rest_target(const TorqueObservation &o, const double *,
                                        double *out) noexcept {
  std::copy(o.O_T_EE.begin(), o.O_T_EE.end(), out);
}

std::string CartesianImpedanceLaw::check_target(const double *target) const {
  std::array<double, 16> t;
  std::copy(target, target + 16, t.begin());
  return franka_rate::is_homogeneous(t) ? std::string()
                                        : "a target is not a homogeneous transform (column-major)";
}

std::string CartesianImpedanceLaw::check_start(const TorqueObservation &o,
                                               const double *first_target) const {
  // The tolerances are public members, set after construction: checked here, before the start.
  try {
    detail::require("CartesianImpedanceLaw", "alignment_translation", alignment_translation,
                    detail::Range::kNonNegative);
    detail::require("CartesianImpedanceLaw", "alignment_rotation", alignment_rotation,
                    detail::Range::kNonNegative);
  } catch (const std::invalid_argument &e) {
    return e.what();
  }
  std::array<double, 16> first;
  std::copy(first_target, first_target + 16, first.begin());
  const pk::Pose want = pk::from_array(first), at = pk::from_array(o.O_T_EE);
  const double dp = (want.translation() - at.translation()).norm();
  const double dr = Eigen::AngleAxisd(want.rotation() * at.rotation().transpose()).angle();
  if (dp <= alignment_translation && dr <= alignment_rotation) return {};
  return "the first target is " + std::to_string(dp) + " m and " + std::to_string(dr) +
         " rad from the measured end effector pose (tolerances " +
         std::to_string(alignment_translation) + " m, " + std::to_string(alignment_rotation) +
         " rad)";
}

JointImpedanceLaw::JointImpedanceLaw(const std::array<double, 7> &stiffness,
                                     const std::array<double, 7> &damping)
    : stiffness_(stiffness), damping_(damping) {
  detail::require("JointImpedanceLaw", "stiffness", stiffness_, detail::Range::kNonNegative);
  detail::require("JointImpedanceLaw", "damping", damping_, detail::Range::kNonNegative);
}

void JointImpedanceLaw::torque(const TorqueObservation &o, const double *target,
                               double *tau) noexcept {
  // The example's expression, term for term: k (q_d - q) - d dq, then the feedforward.
  for (int j = 0; j < 7; ++j)
    tau[j] = stiffness_[j] * (o.q_d[j] - o.q[j]) - damping_[j] * o.dq[j] + target[j];
}

void JointImpedanceLaw::rest_target(const TorqueObservation &, const double *,
                                    double *out) noexcept {
  std::fill(out, out + 7, 0.0);
}

}  // namespace mj_franka
