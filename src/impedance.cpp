// The external Cartesian impedance controller's arithmetic, compiled with this library's flags
// (-ffp-contract=off, no fast-math): see impedance.hpp and docs/impedance.md.
#include "mj_franka/impedance.hpp"

#include <Eigen/Dense>

#include <cmath>
#include <stdexcept>

#include "franka_rate.hpp"
#include "panda_kinematics.hpp"

namespace mj_franka {

namespace pk = panda_kinematics;

ImpedanceGains compliance_gains(const std::array<double, 3> &translational,
                                const std::array<double, 3> &rotational, const double *O_R_C) {
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  if (O_R_C) R = Eigen::Matrix3d::Map(O_R_C);
  Eigen::Matrix<double, 6, 6> K = Eigen::Matrix<double, 6, 6>::Zero(), D = K;
  Eigen::Vector3d kt(translational.data()), kr(rotational.data());
  K.topLeftCorner(3, 3) = R * kt.asDiagonal() * R.transpose();
  K.bottomRightCorner(3, 3) = R * kr.asDiagonal() * R.transpose();
  D.topLeftCorner(3, 3) = R * (2.0 * kt.cwiseSqrt()).asDiagonal() * R.transpose();
  D.bottomRightCorner(3, 3) = R * (2.0 * kr.cwiseSqrt()).asDiagonal() * R.transpose();
  ImpedanceGains g;
  Eigen::Map<Eigen::Matrix<double, 6, 6>>(g.stiffness.data()) = K;
  Eigen::Map<Eigen::Matrix<double, 6, 6>>(g.damping.data()) = D;
  return g;
}

CartesianImpedance::CartesianImpedance(const PandaModel &panda, ImpedanceConfig config)
    : panda_(panda), c_(config), torque_(panda, config.torque) {
  if (!franka_rate::is_homogeneous(c_.F_T_NE) || !franka_rate::is_homogeneous(c_.NE_T_EE))
    throw std::invalid_argument("F_T_NE and NE_T_EE must be homogeneous transforms");
  F_T_EE_ = pk::to_array(pk::from_array(c_.F_T_NE) * pk::from_array(c_.NE_T_EE));
}

std::array<double, 16> CartesianImpedance::forward(const std::array<double, 7> &q) const {
  return pk::to_array(pk::forward(q, pk::from_array(F_T_EE_)));
}

// libfranka 0.9.2's examples/cartesian_impedance_control.cpp callback, operation for operation,
// without Coriolis (added by the caller of this function) and with the target per period instead
// of the initial pose.
std::array<double, 7> CartesianImpedance::torque(const std::array<double, 7> &q_array,
                                                 const std::array<double, 7> &dq_array,
                                                 const double *target,
                                                 std::array<double, 16> *O_T_EE) const {
  pk::Pose pose;
  const Eigen::Matrix<double, 6, 7> jacobian =
      pk::jacobian(q_array, pk::from_array(F_T_EE_), &pose);
  Eigen::Map<const Eigen::Matrix<double, 7, 1>> dq(dq_array.data());
  Eigen::Map<const Eigen::Matrix<double, 6, 6>> stiffness(c_.gains.stiffness.data());
  Eigen::Map<const Eigen::Matrix<double, 6, 6>> damping(c_.gains.damping.data());
  Eigen::Affine3d desired(Eigen::Matrix4d::Map(target));
  Eigen::Vector3d position_d(desired.translation());
  Eigen::Quaterniond orientation_d(desired.linear());
  Eigen::Affine3d transform(pose.matrix());
  Eigen::Vector3d position(transform.translation());
  Eigen::Quaterniond orientation(transform.linear());
  // compute error to desired equilibrium pose
  Eigen::Matrix<double, 6, 1> error;
  error.head(3) << position - position_d;
  if (orientation_d.coeffs().dot(orientation.coeffs()) < 0.0) {
    orientation.coeffs() << -orientation.coeffs();
  }
  Eigen::Quaterniond error_quaternion(orientation.inverse() * orientation_d);
  error.tail(3) << error_quaternion.x(), error_quaternion.y(), error_quaternion.z();
  error.tail(3) << -transform.linear() * error.tail(3);
  Eigen::Matrix<double, 7, 1> tau_task;
  tau_task << jacobian.transpose() * (-stiffness * error - damping * (jacobian * dq));
  if (O_T_EE) *O_T_EE = pk::to_array(pose);
  std::array<double, 7> out;
  Eigen::Map<Eigen::Matrix<double, 7, 1>>(out.data()) = tau_task;
  return out;
}

const ImpedanceStep &CartesianImpedance::step(mjData *d, const double *target) {
  std::array<double, 7> q, dq;
  for (int j = 0; j < 7; ++j) {
    q[j] = d->qpos[panda_.qadr[j]];
    dq[j] = d->qvel[panda_.dadr[j]];
  }
  std::copy(target, target + 16, p_.target.begin());
  p_.tau_task = torque(q, dq, target, &p_.O_T_EE);
  const std::array<double, 7> coriolis = torque_.coriolis(d);
  std::array<double, 7> tau;
  for (int j = 0; j < 7; ++j) tau[j] = p_.tau_task[j] + coriolis[j];
  p_.torque = torque_.step(d, tau.data());
  if (torque_.status() == MotionStatus::kRunning) {
    const double *f = p_.torque.load.data() + 7;
    if (std::sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]) > c_.stop_force) {
      torque_.halt("the estimated external force exceeded stop_force");
      p_.torque.status = MotionStatus::kStopped;
    }
  }
  return p_;
}

MotionStatus CartesianImpedance::run(mjData *d, const double *targets, int n,
                                     std::vector<ImpedanceStep> *trace) {
  for (int k = 0; k < n && status() == MotionStatus::kRunning; ++k) {
    step(d, targets + 16 * k);
    if (trace) trace->push_back(p_);
  }
  return status();
}

ImpedancePool::ImpedancePool(const PandaModel &panda, ImpedanceConfig config, int workers,
                             bool pin)
    : panda_(panda), c_(config), pool_(panda, workers, pin) {
  for (int w = 0; w < workers; ++w) ctl_.push_back(std::make_unique<CartesianImpedance>(panda, c_));
  const mjModel *m = panda.model();
  const int first = m->jnt_bodyid[m->actuator_trnid[2 * panda.actuators[0]]];  // link1
  arm_.assign(m->nbody, 0);
  for (int b = 1; b < m->nbody; ++b) {
    int a = b;
    while (a > 0 && a != first) a = m->body_parentid[a];
    arm_[b] = a == first;
  }
}

void ImpedancePool::rollout(const Checkpoint &parent, const double *targets,
                            size_t targets_stride, const int *periods, int n,
                            std::span<Checkpoint> children, ImpedanceResult *results,
                            const ImpedanceGains *gains, double *trace, size_t trace_stride) {
  if (static_cast<int>(children.size()) < n)
    throw std::invalid_argument("fewer children than items");
  if (n > 0 && (!targets || !periods)) throw std::invalid_argument("a batch needs targets");
  const mjModel *m = panda_.model();
  pool_.each(n, [&](int i, int w, mjData *d) {
    CartesianImpedance &ctl = *ctl_[w];
    ctl.set_gains(gains ? gains[i] : c_.gains);
    ctl.restore(d, parent);
    if (ctl.status() != MotionStatus::kRunning)
      throw std::invalid_argument("the parent's control is not running");
    const double *t = targets + i * targets_stride;
    double *row = trace ? trace + i * trace_stride : nullptr;
    int k = 0;
    for (; k < periods[i] && ctl.status() == MotionStatus::kRunning; ++k) {
      const ImpedanceStep &s = ctl.step(d, t + 16 * k);
      if (row) {
        row[0] = s.torque.time;
        std::copy(s.torque.q.begin(), s.torque.q.end(), row + 1);
        const std::array<double, 16> T = ctl.forward(s.torque.q);
        std::copy(T.begin() + 12, T.begin() + 15, row + 8);
        bool contact = false;
        for (int c = 0; c < d->ncon && !contact; ++c)
          contact = arm_[m->geom_bodyid[d->contact[c].geom[0]]] ||
                    arm_[m->geom_bodyid[d->contact[c].geom[1]]];
        row[11] = contact ? 1.0 : 0.0;
        std::copy(s.torque.load.begin(), s.torque.load.end(), row + 12);
        row += kImpedanceTraceWidth;
      }
    }
    ctl.capture_into(d, children[i]);
    if (results) results[i] = {ctl.status(), k};
  });
}

}  // namespace mj_franka
