// The Cartesian motion generators' arithmetic, compiled with this library's flags
// (-ffp-contract=off, no fast-math): see cartesian_motion.hpp and docs/cartesian.md.
#include "mj_franka/cartesian_motion.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "franka_rate.hpp"
#include "joint_impedance.hpp"
#include "panda_kinematics.hpp"

namespace mj_franka {

namespace fr = franka_rate;
namespace pk = panda_kinematics;

namespace {

// The robot's Cartesian limits for the Panda (robot_specifications.rst, "Cartesian-space
// limits"): translation, rotation, elbow; velocity, acceleration, jerk.
constexpr double kTransVel = 1.7, kTransAcc = 13.0, kTransJerk = 6500.0;
constexpr double kRotVel = 2.5, kRotAcc = 25.0, kRotJerk = 12500.0;
constexpr double kElbowVel = 2.175, kElbowAcc = 10.0, kElbowJerk = 5000.0;

double norm3(const double *v) { return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

bool finite(const double *v, int n) {
  for (int k = 0; k < n; ++k)
    if (!std::isfinite(v[k])) return false;
  return true;
}

// The twist that moves last to pose in one period, by libfranka's limitRate formula.
std::array<double, 6> twist_between(const std::array<double, 16> &pose,
                                    const std::array<double, 16> &last) {
  Eigen::Affine3d commanded_pose(Eigen::Matrix4d::Map(pose.data()));
  Eigen::Affine3d last_commanded_pose(Eigen::Matrix4d::Map(last.data()));
  Eigen::Matrix<double, 6, 1> dx;
  dx.head(3) << (commanded_pose.translation() - last_commanded_pose.translation()) / fr::kDeltaT;
  Eigen::AngleAxisd rot_difference(commanded_pose.rotation() *
                                   last_commanded_pose.rotation().transpose());
  dx.tail(3) << rot_difference.axis() * rot_difference.angle() / fr::kDeltaT;
  std::array<double, 6> out{};
  Eigen::Map<Eigen::Matrix<double, 6, 1>>(out.data()) = dx;
  return out;
}

// last moved by the twist for one period, as libfranka's limitRate integrates it.
std::array<double, 16> integrate(const std::array<double, 16> &last,
                                 const std::array<double, 6> &twist) {
  Eigen::Matrix<double, 6, 1> dx(twist.data());
  Eigen::Affine3d last_commanded_pose(Eigen::Matrix4d::Map(last.data()));
  Eigen::Affine3d pose = Eigen::Affine3d::Identity();
  pose.translation() << last_commanded_pose.translation() + dx.head(3) * fr::kDeltaT;
  pose.linear() << last_commanded_pose.rotation();
  if (dx.tail(3).norm() > fr::kNormEps) {
    Eigen::Matrix3d omega_skew;
    Eigen::Vector3d w_norm(dx.tail(3) / dx.tail(3).norm());
    double theta = fr::kDeltaT * dx.tail(3).norm();
    omega_skew << 0, -w_norm(2), w_norm(1), w_norm(2), 0, -w_norm(0), -w_norm(1), w_norm(0), 0;
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity() + sin(theta) * omega_skew +
                        (1.0 - cos(theta)) * (omega_skew * omega_skew);
    pose.linear() << R * last_commanded_pose.rotation();
  }
  std::array<double, 16> out{};
  Eigen::Map<Eigen::Matrix4d>(out.data()) = pose.matrix();
  return out;
}

bool at_rest(const std::array<double, 6> &twist, double delbow, const std::array<double, 7> &dq,
             double rest) {
  if (!(norm3(twist.data()) <= rest && norm3(twist.data() + 3) <= rest)) return false;
  if (!(std::abs(delbow) <= rest)) return false;
  for (double v : dq)
    if (!(std::abs(v) <= rest)) return false;
  return true;
}

// The motion's state in a checkpoint: status and counters, the desired Cartesian and joint state,
// the stop's ramp, and the last command.
constexpr int kExtra = 4 + 16 + 6 + 6 + 2 + 2 + 21 + 1 + 6 + 2 + 16 + 16 + 2;

}  // namespace

CartesianMotion::CartesianMotion(const PandaModel &panda, CartesianConfig config)
    : panda_(panda), c_(config), one_(panda.model(), one_period(panda, config.controller)),
      controller_(one_) {
  if (!fr::is_homogeneous(c_.F_T_NE) || !fr::is_homogeneous(c_.NE_T_EE))
    throw std::invalid_argument("F_T_NE and NE_T_EE must be homogeneous transforms");
  F_T_EE_ = pk::to_array(pk::from_array(c_.F_T_NE) * pk::from_array(c_.NE_T_EE));
  servo_gains(panda, stiffness_, damping_);
}

std::array<double, 16> CartesianMotion::forward(const std::array<double, 7> &q) const {
  return pk::to_array(pk::forward(q, pk::from_array(F_T_EE_)));
}

void CartesianMotion::start(mjData *d) {
  if (status_ == MotionStatus::kRunning) throw std::logic_error("a motion is already running");
  for (int j = 0; j < 7; ++j) q_d_[j] = d->qpos[panda_.qadr[j]];
  dq_d_.fill(0.0);
  ddq_d_.fill(0.0);
  O_T_EE_c_ = forward(q_d_);
  last_command_.fill(0.0);
  if (c_.type == CartesianType::kPose) last_command_ = O_T_EE_c_;
  O_dP_EE_c_.fill(0.0);
  O_ddP_EE_c_.fill(0.0);
  elbow_c_ = {q_d_[2], pk::elbow_sign(q_d_[3])};
  last_elbow_ = elbow_c_;
  delbow_c_ = ddelbow_c_ = 0.0;
  controller_.reset(q_d_.data());
  status_ = MotionStatus::kRunning;
  reason_.clear();
  stopping_ = false;
  stop_periods_ = stop_ramp_ = 0;
  p_ = CartesianPeriod{};
  p_.period = -1;
}

void CartesianMotion::end(MotionStatus status, const char *reason) {
  status_ = status;
  reason_ = reason;
  p_.status = status;
  p_.flags |= kMotionLast;
}

const CartesianPeriod &CartesianMotion::fault(const mjData *d, const char *reason) {
  for (int j = 0; j < 7; ++j) {
    p_.q[j] = d->qpos[panda_.qadr[j]];
    p_.dq[j] = d->qvel[panda_.dadr[j]];
  }
  p_.tau.fill(0.0);
  p_.O_T_EE = forward(p_.q);
  end(MotionStatus::kFault, reason);
  return p_;
}

const CartesianPeriod &CartesianMotion::step(mjData *d, const double *command,
                                             const double *elbow, bool finished) {
  if (status_ != MotionStatus::kRunning) throw std::logic_error("no motion is running");
  const bool pose = c_.type == CartesianType::kPose;
  const int width = pose ? 16 : 6;
  const PandaConfig &pc = one_.config();
  ++p_.period;
  p_.time = d->time;
  p_.flags = 0;
  p_.status = MotionStatus::kRunning;

  // 1. The command: the caller's, or stop()'s: the twist and elbow rate at the stop scaled by
  // cos^2(pi k / 2N) over the ramp's N periods, then zero (a pose: that twist integrated).
  p_.command.fill(0.0);
  if (stopping_) {
    p_.flags |= kMotionStopping;
    if (stop_periods_ == 0) {
      if (pose) {
        stop_twist_ = O_dP_EE_c_;
        stop_pose_ = last_command_;
      } else {
        std::copy(last_command_.begin(), last_command_.begin() + 6, stop_twist_.begin());
      }
      stop_delbow_ = delbow_c_, stop_elbow_ = last_elbow_[0];
      const std::array<double, 3> &a = c_.stop_deceleration;
      const double t =
          M_PI / 2 *
          std::max({norm3(stop_twist_.data()) / a[0], norm3(stop_twist_.data() + 3) / a[1],
                    std::abs(stop_delbow_) / a[2]});
      stop_ramp_ = static_cast<int>(std::ceil(t / fr::kDeltaT));
    }
    ++stop_periods_;
    double scale = 0.0;
    if (stop_periods_ <= stop_ramp_) {
      const double c = std::cos(M_PI / 2 * stop_periods_ / stop_ramp_);
      scale = c * c;
    }
    std::array<double, 6> twist;
    for (int i = 0; i < 6; ++i) twist[i] = stop_twist_[i] * scale;
    stop_elbow_ += stop_delbow_ * scale * fr::kDeltaT;
    if (pose) {
      stop_pose_ = integrate(stop_pose_, twist);
      p_.command = stop_pose_;
    } else {
      std::copy(twist.begin(), twist.end(), p_.command.begin());
    }
    p_.elbow = true;
    p_.elbow_command = {stop_elbow_, elbow_c_[1]};
  } else {
    std::copy(command, command + width, p_.command.begin());
    p_.elbow = elbow != nullptr;
    if (elbow) p_.elbow_command = {elbow[0], elbow[1]};
    else p_.elbow_command = {0.0, 0.0};
  }
  if (!finite(p_.command.data(), width) || (p_.elbow && !finite(p_.elbow_command.data(), 2))) {
    return fault(d, "the command is infinite or NaN");
  }

  // 2. The published command: libfranka's ControlLoop::convertMotion against the robot's
  // desired Cartesian state (reference, bitwise).
  p_.published.fill(0.0);
  std::array<double, 6> twist_in{}, twist_out{};
  if (pose) {
    p_.published = p_.command;
    if (c_.cutoff_frequency < fr::kMaxCutoffFrequency) {
      p_.flags |= kMotionFiltered;
      p_.published = fr::lowpass_pose(fr::kDeltaT, p_.published, O_T_EE_c_, c_.cutoff_frequency);
    }
    if (c_.limit_rate) {
      if (!fr::is_homogeneous(p_.published))
        return fault(d, "O_T_EE_c is invalid transformation matrix. Has to be column major!");
      p_.published = fr::limit_pose(
          fr::kMaxTranslationalVelocity, fr::kMaxTranslationalAcceleration,
          fr::kMaxTranslationalJerk, fr::kMaxRotationalVelocity, fr::kMaxRotationalAcceleration,
          fr::kMaxRotationalJerk, p_.published, O_T_EE_c_, O_dP_EE_c_, O_ddP_EE_c_, &twist_in,
          &twist_out);
      if (twist_in != twist_out) p_.flags |= kMotionLimited;
    }
    if (!finite(p_.published.data(), 16) || !fr::is_homogeneous(p_.published))
      return fault(d,
                   "libfranka: Attempt to set invalid transformation in motion generator. Has to "
                   "be column major!");
  } else {
    std::array<double, 6> v{};
    std::copy(p_.command.begin(), p_.command.begin() + 6, v.begin());
    if (c_.cutoff_frequency < fr::kMaxCutoffFrequency) {
      p_.flags |= kMotionFiltered;
      for (int i = 0; i < 6; ++i)
        v[i] = fr::lowpass(fr::kDeltaT, v[i], O_dP_EE_c_[i], c_.cutoff_frequency);
    }
    if (c_.limit_rate) {
      const std::array<double, 6> in = v;
      v = fr::limit_twist(fr::kMaxTranslationalVelocity, fr::kMaxTranslationalAcceleration,
                          fr::kMaxTranslationalJerk, fr::kMaxRotationalVelocity,
                          fr::kMaxRotationalAcceleration, fr::kMaxRotationalJerk, v, O_dP_EE_c_,
                          O_ddP_EE_c_);
      if (v != in) p_.flags |= kMotionLimited;
    }
    std::copy(v.begin(), v.end(), p_.published.begin());
    if (!finite(v.data(), 6)) return fault(d, "Commanding value is infinite or NaN.");
  }
  p_.elbow_published = {0.0, 0.0};
  if (p_.elbow) {
    double e = p_.elbow_command[0];
    if (c_.cutoff_frequency < fr::kMaxCutoffFrequency)
      e = fr::lowpass(fr::kDeltaT, e, elbow_c_[0], c_.cutoff_frequency);
    if (c_.limit_rate)
      e = fr::limit_position(fr::kMaxElbowVelocity, fr::kMaxElbowAcceleration, fr::kMaxElbowJerk,
                             e, elbow_c_[0], delbow_c_, ddelbow_c_);
    p_.elbow_published = {e, p_.elbow_command[1]};
    if (!std::isfinite(e) || !(p_.elbow_published[1] == -1.0 || p_.elbow_published[1] == 1.0))
      return fault(d,
                   "Invalid elbow configuration given! Only +1 or -1 are allowed for the sign of "
                   "the 4th joint.");
  }

  // 3. The robot's desired Cartesian state (model): a published pose and the twist that reaches
  // it, or a published twist and the pose it reaches, by libfranka's own formulas; the elbow
  // published, or held.
  std::array<double, 16> T;
  std::array<double, 6> dP, ddP;
  if (pose) {
    T = p_.published;
    dP = twist_between(T, O_T_EE_c_);
  } else {
    std::copy(p_.published.begin(), p_.published.begin() + 6, dP.begin());
    T = integrate(O_T_EE_c_, dP);
  }
  for (int i = 0; i < 6; ++i) ddP[i] = (dP[i] - O_dP_EE_c_[i]) / fr::kDeltaT;
  const std::array<double, 2> el = p_.elbow ? p_.elbow_published : elbow_c_;
  const double del = (el[0] - elbow_c_[0]) / fr::kDeltaT;
  const double ddel = (del - delbow_c_) / fr::kDeltaT;

  // 4. The robot's Cartesian checks (model), at the Panda's documented limits, named as
  // libfranka names the errors.
  {
    std::array<double, 6> jerk;
    for (int i = 0; i < 6; ++i) jerk[i] = (ddP[i] - O_ddP_EE_c_[i]) / fr::kDeltaT;
    const double eljerk = (ddel - ddelbow_c_) / fr::kDeltaT;
    const char *error = nullptr;
    if (!(norm3(dP.data()) <= kTransVel && norm3(dP.data() + 3) <= kRotVel))
      error = "cartesian_motion_generator_velocity_limits_violation";
    else if (!(norm3(ddP.data()) <= kTransAcc && norm3(ddP.data() + 3) <= kRotAcc))
      error = "cartesian_motion_generator_velocity_discontinuity";
    else if (!(norm3(jerk.data()) <= kTransJerk && norm3(jerk.data() + 3) <= kRotJerk))
      error = "cartesian_motion_generator_acceleration_discontinuity";
    else if (!(std::abs(del) <= kElbowVel && std::abs(ddel) <= kElbowAcc &&
               std::abs(eljerk) <= kElbowJerk))
      error = "cartesian_motion_generator_elbow_limit_violation";
    if (error) return fault(d, error);
  }

  // 5. The robot's inverse kinematics (model): joint 3 at the elbow, the other joints by
  // Newton's method from the previous desired joints, then the checks it implies.
  const pk::IkResult ik = pk::inverse(pk::from_array(T), el[0], q_d_, pk::from_array(F_T_EE_));
  p_.ik_iterations = ik.iterations;
  p_.ik_residual = ik.residual;
  if (!ik.converged) {
    return fault(d, "no inverse kinematics solution near the desired joints (model)");
  }
  if (pk::elbow_sign(ik.q[3]) != el[1]) {
    return fault(d, "cartesian_motion_generator_elbow_sign_inconsistent");
  }
  std::array<double, 7> q_d, dq_d, ddq_d;
  for (int j = 0; j < 7; ++j) {
    q_d[j] = ik.q[j];
    dq_d[j] = (q_d[j] - q_d_[j]) / fr::kDeltaT;
    ddq_d[j] = (dq_d[j] - dq_d_[j]) / fr::kDeltaT;
  }
  for (int j = 0; j < 7; ++j) {
    const char *error = nullptr;
    if (!(q_d[j] >= panda_.joint_lo[j] && q_d[j] <= panda_.joint_hi[j]))
      error = "cartesian_motion_generator_joint_position_limits_violation";
    else if (!(std::abs(dq_d[j]) <= pc.max_velocity[j]))
      error = "cartesian_motion_generator_joint_velocity_limits_violation";
    else if (!(std::abs(ddq_d[j]) <= pc.max_acceleration[j]))
      error = "cartesian_motion_generator_joint_velocity_discontinuity";
    if (error) return fault(d, error);
  }
  last_command_ = p_.command;
  last_elbow_ = p_.elbow ? p_.elbow_command : el;
  O_T_EE_c_ = T, O_dP_EE_c_ = dP, O_ddP_EE_c_ = ddP;
  elbow_c_ = el, delbow_c_ = del, ddelbow_c_ = ddel;
  q_d_ = q_d, dq_d_ = dq_d, ddq_d_ = ddq_d;
  p_.O_T_EE_c = O_T_EE_c_, p_.O_dP_EE_c = O_dP_EE_c_, p_.O_ddP_EE_c = O_ddP_EE_c_;
  p_.elbow_c = elbow_c_, p_.delbow_c = delbow_c_, p_.ddelbow_c = ddelbow_c_;
  p_.q_d = q_d_, p_.dq_d = dq_d_, p_.ddq_d = ddq_d_;

  // 6. The internal joint impedance controller (model), as Motion's.
  const bool reflex =
      impedance_step(one_, controller_, stiffness_, damping_, d, q_d_, dq_d_, p_.q, p_.dq, p_.tau);
  p_.time = d->time;
  p_.O_T_EE = forward(p_.q);

  // 7. How the period ends the motion.
  if (reflex) {
    end(MotionStatus::kReflex, "the collision reflex stopped the robot");
  } else if (stopping_) {
    if (at_rest(O_dP_EE_c_, delbow_c_, dq_d_, c_.rest_velocity))
      end(MotionStatus::kStopped, "stopped");
    else if (stop_periods_ >= stop_ramp_ + c_.max_stop_periods)
      end(MotionStatus::kFault, "the stop did not reach rest");
  } else if (finished) {
    if (at_rest(O_dP_EE_c_, delbow_c_, dq_d_, c_.rest_velocity))
      end(MotionStatus::kFinished, "finished");
    else
      end(MotionStatus::kFault, "motion_finished_while_moving");
  }
  return p_;
}

MotionStatus CartesianMotion::run(mjData *d, const double *commands, int n, const double *elbows,
                                  bool finish, std::vector<CartesianPeriod> *trace) {
  const int width = c_.type == CartesianType::kPose ? 16 : 6;
  for (int k = 0; k < n && status_ == MotionStatus::kRunning; ++k) {
    step(d, commands + width * k, elbows ? elbows + 2 * k : nullptr, finish && k == n - 1);
    if (trace) trace->push_back(p_);
  }
  return status_;
}

Checkpoint CartesianMotion::capture(const mjData *d) const {
  std::array<double, kExtra> x{};
  double *o = x.data();
  *o++ = static_cast<double>(status_);
  *o++ = stopping_ ? 1.0 : 0.0;
  *o++ = static_cast<double>(stop_periods_);
  *o++ = static_cast<double>(p_.period);
  o = std::copy(O_T_EE_c_.begin(), O_T_EE_c_.end(), o);
  o = std::copy(O_dP_EE_c_.begin(), O_dP_EE_c_.end(), o);
  o = std::copy(O_ddP_EE_c_.begin(), O_ddP_EE_c_.end(), o);
  o = std::copy(elbow_c_.begin(), elbow_c_.end(), o);
  *o++ = delbow_c_;
  *o++ = ddelbow_c_;
  o = std::copy(q_d_.begin(), q_d_.end(), o);
  o = std::copy(dq_d_.begin(), dq_d_.end(), o);
  o = std::copy(ddq_d_.begin(), ddq_d_.end(), o);
  *o++ = static_cast<double>(stop_ramp_);
  o = std::copy(stop_twist_.begin(), stop_twist_.end(), o);
  *o++ = stop_delbow_;
  *o++ = stop_elbow_;
  o = std::copy(stop_pose_.begin(), stop_pose_.end(), o);
  o = std::copy(last_command_.begin(), last_command_.end(), o);
  std::copy(last_elbow_.begin(), last_elbow_.end(), o);
  return Checkpoint::capture(one_, d, controller_, x);
}

void CartesianMotion::restore(mjData *d, const Checkpoint &checkpoint) {
  if (checkpoint.extra_size() != kExtra)
    throw std::invalid_argument("not a Cartesian motion's checkpoint");
  checkpoint.restore(one_, d, controller_);
  const double *x = checkpoint.extra().data();
  status_ = static_cast<MotionStatus>(static_cast<int>(*x++));
  stopping_ = *x++ != 0.0;
  stop_periods_ = static_cast<int>(*x++);
  const std::int64_t period = static_cast<std::int64_t>(*x++);
  std::copy(x, x + 16, O_T_EE_c_.begin()), x += 16;
  std::copy(x, x + 6, O_dP_EE_c_.begin()), x += 6;
  std::copy(x, x + 6, O_ddP_EE_c_.begin()), x += 6;
  std::copy(x, x + 2, elbow_c_.begin()), x += 2;
  delbow_c_ = *x++;
  ddelbow_c_ = *x++;
  std::copy(x, x + 7, q_d_.begin()), x += 7;
  std::copy(x, x + 7, dq_d_.begin()), x += 7;
  std::copy(x, x + 7, ddq_d_.begin()), x += 7;
  stop_ramp_ = static_cast<int>(*x++);
  std::copy(x, x + 6, stop_twist_.begin()), x += 6;
  stop_delbow_ = *x++;
  stop_elbow_ = *x++;
  std::copy(x, x + 16, stop_pose_.begin()), x += 16;
  std::copy(x, x + 16, last_command_.begin()), x += 16;
  std::copy(x, x + 2, last_elbow_.begin());
  reason_ = status_ == MotionStatus::kRunning ? "" : to_string(status_);
  p_ = CartesianPeriod{};
  p_.period = period;
  p_.status = status_;
}

}  // namespace mj_franka
