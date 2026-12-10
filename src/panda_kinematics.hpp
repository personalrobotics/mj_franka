// The Panda's kinematics as the Cartesian motion generators' robot model uses them
// (docs/cartesian.md): Franka's published Denavit-Hartenberg parameters (Craig's convention,
// robot_specifications.rst), the flange, and the end effector frame F_T_NE * NE_T_EE; the
// geometric Jacobian of the end effector; and the inverse kinematics model, Newton's method on
// the six joints other than joint 3 (the elbow), from the previous solution. Independent of
// MuJoCo's arithmetic. Internal to the library; not installed.
#pragma once

#include <Eigen/Dense>

#include <array>
#include <cmath>

namespace mj_franka::panda_kinematics {

// q_elbow-flip (rad): the elbow's sign is that of q4 - q_elbow_flip (robot_specifications.rst).
constexpr double kElbowFlip = -0.467002423653011;

// Craig's DH rows (a_{i-1}, d_i, alpha_{i-1}) for joints 1..7, then the flange (theta = 0).
constexpr double kA[8] = {0, 0, 0, 0.0825, -0.0825, 0, 0.088, 0};
constexpr double kD[8] = {0.333, 0, 0.316, 0, 0.384, 0, 0, 0.107};
constexpr double kAlpha[8] = {0, -M_PI / 2, M_PI / 2, M_PI / 2, -M_PI / 2, M_PI / 2, M_PI / 2, 0};

using Pose = Eigen::Isometry3d;

inline Pose from_array(const std::array<double, 16> &t) {
  Pose p;
  p.matrix() = Eigen::Matrix4d::Map(t.data());
  return p;
}

inline std::array<double, 16> to_array(const Pose &p) {
  std::array<double, 16> out{};
  Eigen::Map<Eigen::Matrix4d>(out.data()) = p.matrix();
  return out;
}

// One Craig row: RotX(alpha) TransX(a) RotZ(theta) TransZ(d).
inline Pose dh(double a, double d, double alpha, double theta) {
  const double ca = std::cos(alpha), sa = std::sin(alpha), ct = std::cos(theta),
               st = std::sin(theta);
  Pose t;
  t.matrix() << ct, -st, 0, a,            //
      st * ca, ct * ca, -sa, -d * sa,     //
      st * sa, ct * sa, ca, d * ca,       //
      0, 0, 0, 1;
  return t;
}

// Forward kinematics: O_T_EE for joints q and the end effector F_T_EE; optionally the joint
// frames' z axes and origins in O (for the Jacobian).
inline Pose forward(const std::array<double, 7> &q, const Pose &F_T_EE,
                    std::array<Eigen::Vector3d, 7> *axes = nullptr,
                    std::array<Eigen::Vector3d, 7> *origins = nullptr) {
  Pose t = Pose::Identity();
  for (int i = 0; i < 7; ++i) {
    t = t * dh(kA[i], kD[i], kAlpha[i], q[i]);
    if (axes) (*axes)[i] = t.linear().col(2);
    if (origins) (*origins)[i] = t.translation();
  }
  t = t * dh(kA[7], kD[7], kAlpha[7], 0.0);  // the flange
  return t * F_T_EE;
}

// The geometric Jacobian of the end effector: rows [v of the EE origin; w], both in O.
inline Eigen::Matrix<double, 6, 7> jacobian(const std::array<double, 7> &q, const Pose &F_T_EE,
                                            Pose *O_T_EE = nullptr) {
  std::array<Eigen::Vector3d, 7> z, o;
  const Pose t = forward(q, F_T_EE, &z, &o);
  Eigen::Matrix<double, 6, 7> J;
  for (int i = 0; i < 7; ++i) {
    J.block<3, 1>(0, i) = z[i].cross(t.translation() - o[i]);
    J.block<3, 1>(3, i) = z[i];
  }
  if (O_T_EE) *O_T_EE = t;
  return J;
}

// The pose error [p* - p; the rotation vector (axis * angle) of R* R^T], in O.
inline Eigen::Matrix<double, 6, 1> pose_error(const Pose &target, const Pose &at) {
  Eigen::Matrix<double, 6, 1> e;
  e.head<3>() = target.translation() - at.translation();
  const Eigen::AngleAxisd r(target.linear() * at.linear().transpose());
  e.tail<3>() = r.axis() * r.angle();
  return e;
}

constexpr double kTolerance = 1e-12;  // max-norm of the pose error (m, rad)
constexpr int kMaxIterations = 20;

struct IkResult {
  std::array<double, 7> q{};
  int iterations = 0;     // Newton steps taken
  double residual = 0.0;  // max-norm of the final pose error
  bool converged = false;
};

// Inverse kinematics model: joint 3 held at q3, the other six solved by Newton's method from q0
// (the previous desired joints) until the pose error's max-norm is at most kTolerance.
inline IkResult inverse(const Pose &target, double q3, const std::array<double, 7> &q0,
                        const Pose &F_T_EE) {
  constexpr int kFree[6] = {0, 1, 3, 4, 5, 6};
  IkResult r;
  r.q = q0;
  r.q[2] = q3;
  for (;;) {
    Pose at;
    const Eigen::Matrix<double, 6, 7> J = jacobian(r.q, F_T_EE, &at);
    const Eigen::Matrix<double, 6, 1> e = pose_error(target, at);
    r.residual = e.cwiseAbs().maxCoeff();
    if (r.residual <= kTolerance) {
      r.converged = true;
      return r;
    }
    if (r.iterations == kMaxIterations || !std::isfinite(r.residual)) return r;
    Eigen::Matrix<double, 6, 6> Js;
    for (int k = 0; k < 6; ++k) Js.col(k) = J.col(kFree[k]);
    const Eigen::Matrix<double, 6, 1> dq = Js.colPivHouseholderQr().solve(e);
    for (int k = 0; k < 6; ++k) r.q[kFree[k]] += dq[k];
    ++r.iterations;
  }
}

inline double elbow_sign(double q4) { return q4 > kElbowFlip ? 1.0 : -1.0; }

}  // namespace mj_franka::panda_kinematics
