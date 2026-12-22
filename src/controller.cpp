// The controller's arithmetic, compiled with this library's flags (-ffp-contract=off, no
// fast-math) whatever the including program's are: see controller.hpp.
#include "mj_franka/controller.hpp"

#include "ramp.hpp"

#include <Eigen/Dense>

namespace mj_franka {

void Controller::write_ctrl(mjData *d, const double *q) const {
  if (c_.mapping == TargetMapping::kDirect) {
    for (int j = 0; j < 7; ++j) d->ctrl[p_.actuators[j]] = q[j];
  } else {
    for (int j = 0; j < 7; ++j) {
      const double v = std::min(std::max(q[j], p_.joint_lo[j]), p_.joint_hi[j]);
      const double u = (-p_.bias1[j] * p_.gear[j] * v - p_.bias0[j]) / p_.gain[j];
      d->ctrl[p_.actuators[j]] = std::min(std::max(u, p_.ctrl_lo[j]), p_.ctrl_hi[j]);
    }
  }
}

void Controller::begin_tick(mjData *d, const double *q) {
  if (stopped()) throw std::runtime_error("the robot stopped on a collision reflex");
  std::copy(q_, q_ + 7, from_);
  std::copy(q, q + 7, q_);
  if (!c_.interpolate) write_ctrl(d, q_);
  if (p_.fingers[0] >= 0) {
    d->ctrl[p_.fingers[0]] = -c_.grasp_force / 2;  // the total, split over the two fingers
    d->ctrl[p_.fingers[1]] = -c_.grasp_force / 2;
  }
  r_.peak_torque.fill(0.0), r_.peak_torque_rate.fill(0.0);
  r_.reflex_use = 0.0;
  r_.reflex = false;
  r_.substeps = 0;
}

void Controller::after_step1(mjData *d) const {
  if (c_.interpolate) {  // r_.substeps counts the steps already taken this tick
    const int s = r_.substeps;
    if (s + 1 >= c_.substeps) {
      write_ctrl(d, q_);
    } else {
      double q[7];
      ramp(from_, q_, s, c_.substeps, q);
      write_ctrl(d, q);
    }
  }
  if (!c_.feedforward) return;
  for (int j = 0; j < 7; ++j)
    d->qfrc_applied[p_.dadr[j]] = d->qfrc_bias[p_.dadr[j]] - d->qfrc_gravcomp[p_.dadr[j]];
}

bool Controller::after_step2(mjData *d) {
  ++r_.substeps;
  for (int j = 0; j < 7; ++j) {
    const double tau = d->actuator_force[p_.actuators[j]] + d->qfrc_applied[p_.dadr[j]];
    r_.peak_torque[j] = std::max(r_.peak_torque[j], std::abs(tau));
    r_.peak_torque_rate[j] =
        std::max(r_.peak_torque_rate[j], std::abs(tau - last_tau_[j]) / m_->opt.timestep);
    last_tau_[j] = tau;
  }
  if (!c_.reflex) return false;
  external(d, r_.load);
  double use = 0.0;
  for (int i = 0; i < 13; ++i) use = std::max(use, std::abs(r_.load[i]) / c_.reflex_thresholds[i]);
  r_.reflex_use = std::max(r_.reflex_use, use);
  if (use > 1.0) {
    reflex_ = d->time;
    r_.reflex = true;
    return true;
  }
  return false;
}

const TickResult &Controller::tick(mjData *d, const double *q, bool forward, bool fresh) {
  begin_tick(d, q);
  for (int s = 0; s < c_.substeps; ++s) {
    if (s > 0 || !fresh) mj_step1(m_, d);
    after_step1(d);
    mj_step2(m_, d);
    if (after_step2(d)) break;
  }
  if (forward) mj_forward(m_, d);
  return r_;
}

double Controller::limit_use(const mjData *d) {
  double use = 0.0;
  if (c_.limits) {
    const double tick = c_.tick;
    for (int j = 0; j < 7; ++j) {
      const double v0 = (q_[j] - prev_[0][j]) / tick, v1 = (prev_[0][j] - prev_[1][j]) / tick,
                   v2 = (prev_[1][j] - prev_[2][j]) / tick;
      const double a0 = (v0 - v1) / tick, a1 = (v1 - v2) / tick;
      const double jerk = (a0 - a1) / tick;
      u_.reference_velocity[j] = std::abs(v0) / c_.max_velocity[j];
      u_.reference_acceleration[j] = std::abs(a0) / c_.max_acceleration[j];
      u_.reference_jerk[j] = std::abs(jerk) / c_.max_jerk[j];
      u_.measured_velocity[j] = std::abs(d->qvel[p_.dadr[j]]) / c_.max_velocity[j];
      u_.torque[j] = r_.peak_torque[j] / c_.max_torque[j];
      u_.torque_rate[j] = r_.peak_torque_rate[j] / c_.max_torque_rate;
      use = std::max({use, u_.reference_velocity[j], u_.reference_acceleration[j],
                      u_.reference_jerk[j], u_.measured_velocity[j], u_.torque[j],
                      u_.torque_rate[j]});
    }
  }
  for (int h = 2; h > 0; --h) std::copy(prev_[h - 1], prev_[h - 1] + 7, prev_[h]);
  std::copy(q_, q_ + 7, prev_[0]);
  return use;
}

void Controller::external(const mjData *d, std::array<double, 13> &out) {
  Eigen::Matrix<double, 7, 1> t;
  for (int j = 0; j < 7; ++j) t[j] = d->qfrc_constraint[p_.dadr[j]];
  // Rows: equality, friction, limit, contact. Joint friction (frictionloss: the FR3's, #17) acts
  // before the robot's link-side torque sensors and a joint limit is the robot's own, so neither
  // is external: their shares are removed.
  for (int r = d->ne; r < d->ne + d->nf + d->nl; ++r) {
    int dof;
    if (d->efc_type[r] == mjCNSTR_FRICTION_DOF) dof = d->efc_id[r];
    else if (d->efc_type[r] == mjCNSTR_LIMIT_JOINT) dof = m_->jnt_dofadr[d->efc_id[r]];
    else continue;  // tendon friction and limits name no joint
    const int j = dof_arm_[dof];
    if (j < 0) continue;
    // The row's share of qfrc_constraint is J^T f: a friction row's Jacobian entry is +1, a
    // limit's +1 at a lower limit and -1 at an upper one (issue #42; mj_assembly subtracts f at
    // both, wrong at an upper limit). At a lower limit 1.0 * f is exact, so that case is
    // mj_assembly's bitwise.
    double jac = 0.0;
    if (mj_isSparse(m_)) {
      const int adr = d->efc_J_rowadr[r];
      for (int k = 0; k < d->efc_J_rownnz[r]; ++k)
        if (d->efc_J_colind[adr + k] == dof) jac = d->efc_J[adr + k];
    } else {
      jac = d->efc_J[r * m_->nv + dof];
    }
    t[j] -= jac * d->efc_force[r];
  }
  mj_jacSite(m_, d, jac_.data(), jac_.data() + 3 * m_->nv, p_.reflex_site);
  Eigen::Matrix<double, 6, 7> J;
  for (int r = 0; r < 6; ++r)
    for (int j = 0; j < 7; ++j) J(r, j) = jac_[r * m_->nv + p_.dadr[j]];
  const Eigen::Matrix<double, 6, 6> A = J * J.transpose();
  const Eigen::Matrix<double, 6, 1> w = A.partialPivLu().solve(J * t);
  for (int j = 0; j < 7; ++j) out[j] = t[j];
  for (int i = 0; i < 6; ++i) out[7 + i] = w[i];
  const auto &o = c_.reflex_offset;
  if (o[0] != 0.0 || o[1] != 0.0 || o[2] != 0.0) {
    // About K, r = R_site o from the site (world axes): the moment less r x f (#131).
    const mjtNum *R = d->site_xmat + 9 * p_.reflex_site;
    double r[3];
    for (int i = 0; i < 3; ++i) r[i] = R[3 * i] * o[0] + R[3 * i + 1] * o[1] + R[3 * i + 2] * o[2];
    const double f0 = out[7], f1 = out[8], f2 = out[9];
    out[10] -= r[1] * f2 - r[2] * f1;
    out[11] -= r[2] * f0 - r[0] * f2;
    out[12] -= r[0] * f1 - r[1] * f0;
  }
}

}  // namespace mj_franka
