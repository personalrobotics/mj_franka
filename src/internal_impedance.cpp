// The internal Cartesian impedance controller's model (internal_impedance.hpp), compiled with
// this library's flags (-ffp-contract=off, no fast-math).
#include "internal_impedance.hpp"

#include <Eigen/Dense>

#include <cmath>
#include <stdexcept>

#include "cartesian_desired.hpp"
#include "franka_rate.hpp"
#include "impedance_law.hpp"
#include "joint_impedance.hpp"
#include "mj_franka/impedance.hpp"
#include "panda_kinematics.hpp"

namespace mj_franka::internal_impedance {

namespace {

void task_and_null(const std::array<double, 16> &F_T_K, const std::array<double, 16> &EE_T_K,
                   const std::array<double, 6> &K_x, const std::array<double, 7> &K_n,
                   const std::array<double, 7> &D_n, const std::array<double, 7> &q,
                   const std::array<double, 7> &dq, const std::array<double, 16> &O_T_EE_d,
                   const std::array<double, 7> &q_d, const std::array<double, 7> &dq_d,
                   double *tau) {
  namespace pk = panda_kinematics;
  pk::Pose O_T_K;
  const Eigen::Matrix<double, 6, 7> J = pk::jacobian(q, pk::from_array(F_T_K), &O_T_K);
  const std::array<double, 16> O_T_K_d = end_effector(O_T_EE_d, EE_T_K);
  // K and D diagonal in K (its measured axes, O_R_K), per block; the rotational stiffness doubled
  // for the example's half-angle orientation error.
  const Eigen::Matrix3d R = O_T_K.linear();
  Eigen::Matrix<double, 6, 6> K = Eigen::Matrix<double, 6, 6>::Zero(), D = K;
  const Eigen::Vector3d kt(K_x[0], K_x[1], K_x[2]), kr(K_x[3], K_x[4], K_x[5]);
  K.topLeftCorner(3, 3) = R * kt.asDiagonal() * R.transpose();
  K.bottomRightCorner(3, 3) = R * (2.0 * kr).asDiagonal() * R.transpose();
  D.topLeftCorner(3, 3) = R * (2.0 * kt.cwiseSqrt()).asDiagonal() * R.transpose();
  D.bottomRightCorner(3, 3) = R * (2.0 * kr.cwiseSqrt()).asDiagonal() * R.transpose();
  ImpedanceGains g;
  Eigen::Map<Eigen::Matrix<double, 6, 6>>(g.stiffness.data()) = K;
  Eigen::Map<Eigen::Matrix<double, 6, 6>>(g.damping.data()) = D;
  impedance_law::task_torque(O_T_K.matrix(), J, dq.data(), O_T_K_d.data(), g, tau);

  // N = I - J^+ J: J's row space is spanned by the eigenvectors of J^T J whose eigenvalues are
  // not negligible (above 1e-12 of the largest: singular values above 1e-6 of the largest).
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 7, 7>> eig(J.transpose() * J);
  const Eigen::Matrix<double, 7, 1> &lambda = eig.eigenvalues();  // ascending
  const Eigen::Matrix<double, 7, 7> &V = eig.eigenvectors();
  Eigen::Matrix<double, 7, 7> N = Eigen::Matrix<double, 7, 7>::Identity();
  for (int i = 0; i < 7; ++i)
    if (lambda(i) > 1e-12 * lambda(6)) N -= V.col(i) * V.col(i).transpose();
  Eigen::Matrix<double, 7, 1> servo;
  for (int j = 0; j < 7; ++j) servo(j) = K_n[j] * (q_d[j] - q[j]) + D_n[j] * (dq_d[j] - dq[j]);
  const Eigen::Matrix<double, 7, 1> null = N * servo;
  for (int j = 0; j < 7; ++j) tau[j] += null(j);
}

class Law final : public TorqueLaw {
 public:
  Law(const PandaModel &panda, const std::array<double, 16> &F_T_EE,
      const std::array<double, 16> &EE_T_K, const std::array<double, 6> &K_x)
      : EE_T_K_(EE_T_K), F_T_K_(end_effector(F_T_EE, EE_T_K)), K_x_(K_x) {
    servo_gains(panda, K_n_, D_n_);
  }
  int target_width() const override { return 1; }
  void torque(const TorqueObservation &o, const double *, double *tau) noexcept override {
    task_and_null(F_T_K_, EE_T_K_, K_x_, K_n_, D_n_, o.q, o.dq, o.O_T_EE_d, o.q_d, o.dq_d, tau);
  }

 private:
  std::array<double, 16> EE_T_K_, F_T_K_;
  std::array<double, 6> K_x_;
  std::array<double, 7> K_n_{}, D_n_{};
};

}  // namespace

void torque(const PandaModel &panda, const std::array<double, 16> &F_T_EE,
            const std::array<double, 16> &EE_T_K, const std::array<double, 6> &K_x,
            const std::array<double, 7> &q, const std::array<double, 7> &dq,
            const std::array<double, 16> &O_T_EE_d, const std::array<double, 7> &q_d,
            const std::array<double, 7> &dq_d, double *tau) {
  std::array<double, 7> K_n, D_n;
  servo_gains(panda, K_n, D_n);
  task_and_null(end_effector(F_T_EE, EE_T_K), EE_T_K, K_x, K_n, D_n, q, dq, O_T_EE_d, q_d, dq_d,
                tau);
}

std::unique_ptr<TorqueLaw> law(const PandaModel &panda, const std::array<double, 16> &F_T_EE,
                               const std::array<double, 16> &EE_T_K,
                               const std::array<double, 6> &K_x) {
  return std::make_unique<Law>(panda, F_T_EE, EE_T_K, K_x);
}

void check(const std::array<double, 6> &K_x, const std::array<double, 16> &EE_T_K,
           bool external_torque) {
  if (external_torque)
    throw std::invalid_argument(
        "the internal Cartesian impedance controller does not run with an external torque "
        "(libfranka offers no such control)");
  for (double k : K_x)
    if (!(std::isfinite(k) && k > 0.0))
      throw std::invalid_argument("the Cartesian stiffness K_x must be finite and positive");
  if (!franka_rate::is_homogeneous(EE_T_K))
    throw std::invalid_argument("EE_T_K must be a homogeneous transform");
}

}  // namespace mj_franka::internal_impedance
