// libfranka 0.9.2's Cartesian impedance law (examples/cartesian_impedance_control.cpp), without
// its nullspace term and without Coriolis: one function shared by CartesianImpedance, which
// computes the pose and Jacobian with the robot model's kinematics in simulation, and by
// CartesianImpedanceLaw, which takes them from the observation (franka::RobotState and
// franka::Model on a robot). Internal; real-time safe (fixed-size Eigen, no allocation).
#pragma once

#include <Eigen/Dense>

#include "mj_franka/impedance.hpp"

namespace mj_franka::impedance_law {

// tau (7) = J^T (-K e - D J dq), e = [p - p_d; -R vec(q^-1 * q_d)], for the end effector pose
// O_T_EE, its zero Jacobian (rows [v; w], at the EE origin, in O), joint velocities dq (7) and
// the target O_T_EE_d (16, column-major). The example's callback, operation for operation.
inline void task_torque(const Eigen::Matrix4d &O_T_EE, const Eigen::Matrix<double, 6, 7> &jacobian,
                        const double *dq_array, const double *target, const ImpedanceGains &gains,
                        double *tau) {
  Eigen::Map<const Eigen::Matrix<double, 7, 1>> dq(dq_array);
  Eigen::Map<const Eigen::Matrix<double, 6, 6>> stiffness(gains.stiffness.data());
  Eigen::Map<const Eigen::Matrix<double, 6, 6>> damping(gains.damping.data());
  Eigen::Affine3d desired(Eigen::Matrix4d::Map(target));
  Eigen::Vector3d position_d(desired.translation());
  Eigen::Quaterniond orientation_d(desired.linear());
  Eigen::Affine3d transform(O_T_EE);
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
  Eigen::Map<Eigen::Matrix<double, 7, 1>> out(tau);
  out = tau_task;
}

}  // namespace mj_franka::impedance_law
