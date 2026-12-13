// The robot's desired state for one period of a Cartesian motion (model): a CartesianMotion's
// steps 3 and 5 without their checks. From the published command (a pose, or a twist in the first
// 6 values) and elbow (2 values, or null to hold the desired one), and the last period's desired
// state: the desired pose, twist and acceleration, the elbow and its rates, and the desired joints
// by the robot's inverse kinematics from the last desired joints, with their rates. The FCI shim
// (python/mj_franka/fci.py) derives its desired state with it too. Internal; not installed.
#pragma once

#include <array>

namespace mj_franka {

struct CartesianDesired {
  std::array<double, 16> O_T_EE_c{};
  std::array<double, 6> O_dP_EE_c{}, O_ddP_EE_c{};
  std::array<double, 2> elbow_c{};
  double delbow_c = 0.0, ddelbow_c = 0.0;
  std::array<double, 7> q_d{}, dq_d{}, ddq_d{};
  bool ik_converged = false;
  int ik_iterations = 0;
  double ik_residual = 0.0;
};

// The end effector in the flange frame: F_T_NE * NE_T_EE (column-major), as CartesianMotion
// computes it.
std::array<double, 16> end_effector(const std::array<double, 16> &F_T_NE,
                                    const std::array<double, 16> &NE_T_EE);

// Poses are column-major, as libfranka's; F_T_EE is end_effector()'s.
CartesianDesired cartesian_desired(bool pose, const std::array<double, 16> &published,
                                   const double *elbow, const std::array<double, 16> &F_T_EE,
                                   const std::array<double, 16> &O_T_EE_c,
                                   const std::array<double, 6> &O_dP_EE_c,
                                   const std::array<double, 2> &elbow_c, double delbow_c,
                                   const std::array<double, 7> &q_d,
                                   const std::array<double, 7> &dq_d);

}  // namespace mj_franka
