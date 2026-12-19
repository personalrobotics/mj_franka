// The robot's internal Cartesian impedance controller, as Motion and CartesianMotion model it
// (InternalController::kCartesianImpedance; docs/motion.md, "Under the internal Cartesian impedance
// controller"; issue #96). The robot's controller is closed: this is a declared simulation model,
// not a reconstruction. Internal to the library; not installed.
//
// Per period, on the state the period begins with and the desired state the generator has just
// set (the robot's O_T_EE_d, q_d, dq_d):
//   O_T_K = O_T_EE * EE_T_K (measured), O_T_K_d = O_T_EE_d * EE_T_K (setK; the desired end effector
//   is the generator's, so K does not move where the robot goes, as libfranka documents)
//   tau = J_K^T (-K e - D J_K dq)                     libfranka's example law (impedance_law.hpp)
//       + N (K_n (q_d - q) + D_n (dq_d - dq))          the joint servo toward q_d, in the null space
// with K and D diagonal in the measured frame K: setCartesianImpedance's K_x, and D = 2 sqrt(K_x)
// per axis (libfranka's Cartesian impedance example's rule). The example's orientation error is
// the quaternion's vector part, sin(theta / 2) about the axis, so its rotational stiffness is
// doubled here: a small rotation theta gives K_x theta (N m/rad, as libfranka documents K_x).
// N = I - J_K^+ J_K (= I - J_K^T J_K^T+) projects onto J_K's null space; K_n and D_n are the
// packaged servo's gains, the joint impedance controller's. The caller adds Coriolis; the plant
// compensates gravity and clamps the torque to the joint limits (TorqueControl's step).
#pragma once

#include <array>
#include <memory>

#include "mj_franka/model.hpp"
#include "mj_franka/torque_law.hpp"

namespace mj_franka::internal_impedance {

// The task and null-space torque (7, N m), without Coriolis, for joints q, dq and the desired
// state (O_T_EE_d, 16 column-major; q_d, dq_d), with panda's servo gains in the null space.
// F_T_EE = F_T_NE * NE_T_EE. Real-time safe (fixed-size Eigen, no allocation).
void torque(const PandaModel &panda, const std::array<double, 16> &F_T_EE,
            const std::array<double, 16> &EE_T_K, const std::array<double, 6> &K_x,
            const std::array<double, 7> &q, const std::array<double, 7> &dq,
            const std::array<double, 16> &O_T_EE_d, const std::array<double, 7> &q_d,
            const std::array<double, 7> &dq_d, double *tau);

// The model as a TorqueLaw on the observation a motion makes after its generator's update (its
// q_d, dq_d and O_T_EE_d are the period's new desired state), so that the external torque's
// plumbing (external_torque.hpp) applies it: no libfranka filter or limiter, Coriolis added, then
// the plant. Its one-value target is unused. panda must outlive it.
std::unique_ptr<TorqueLaw> law(const PandaModel &panda, const std::array<double, 16> &F_T_EE,
                               const std::array<double, 16> &EE_T_K,
                               const std::array<double, 6> &K_x);

// The configuration's checks: K_x finite and positive, EE_T_K homogeneous, and no external torque
// with it (libfranka's control() takes a controller mode only for a motion generator alone).
// Throws std::invalid_argument.
void check(const std::array<double, 6> &K_x, const std::array<double, 16> &EE_T_K,
           bool external_torque);

}  // namespace mj_franka::internal_impedance
