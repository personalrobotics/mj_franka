// The Cartesian motion generators' arithmetic, compiled with this library's flags
// (-ffp-contract=off, no fast-math): see cartesian_motion.hpp and docs/cartesian.md.
#include "mj_franka/cartesian_motion.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "cartesian_desired.hpp"
#include "config_checks.hpp"
#include "cartesian_stop.hpp"
#include "external_torque.hpp"
#include "franka_rate.hpp"
#include "generator_checks.hpp"
#include "internal_impedance.hpp"
#include "joint_impedance.hpp"
#include "panda_kinematics.hpp"

namespace mj_franka {

namespace fr = franka_rate;
namespace pk = panda_kinematics;
namespace cs = cartesian_stop;
using cs::at_rest;
using cs::integrate;

namespace {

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

// The motion's state in a checkpoint: status and counters, the desired Cartesian and joint state,
// the stop's ramp, and the last command.
constexpr int kExtra = 4 + 16 + 6 + 6 + 2 + 2 + 21 + 1 + 6 + 2 + 16 + 16 + 2;
// With an external torque, after it: the last published command and elbow, and whether it had one.
constexpr int kExternalExtra = 16 + 2 + 1;

}  // namespace

std::array<double, 16> end_effector(const std::array<double, 16> &F_T_NE,
                                    const std::array<double, 16> &NE_T_EE) {
  return pk::to_array(pk::from_array(F_T_NE) * pk::from_array(NE_T_EE));
}

CartesianDesired cartesian_desired(bool pose, const std::array<double, 16> &published,
                                   const double *elbow, const std::array<double, 16> &F_T_EE,
                                   const std::array<double, 16> &O_T_EE_c,
                                   const std::array<double, 6> &O_dP_EE_c,
                                   const std::array<double, 2> &elbow_c, double delbow_c,
                                   const std::array<double, 7> &q_d,
                                   const std::array<double, 7> &dq_d) {
  CartesianDesired n;
  // Step 3: a published pose and the twist that reaches it, or a published twist and the pose it
  // reaches, by libfranka's own formulas; the elbow published, or held.
  if (pose) {
    n.O_T_EE_c = published;
    n.O_dP_EE_c = twist_between(n.O_T_EE_c, O_T_EE_c);
  } else {
    std::copy(published.begin(), published.begin() + 6, n.O_dP_EE_c.begin());
    n.O_T_EE_c = integrate(O_T_EE_c, n.O_dP_EE_c);
  }
  for (int i = 0; i < 6; ++i) n.O_ddP_EE_c[i] = (n.O_dP_EE_c[i] - O_dP_EE_c[i]) / fr::kDeltaT;
  n.elbow_c = elbow ? std::array<double, 2>{elbow[0], elbow[1]} : elbow_c;
  n.delbow_c = (n.elbow_c[0] - elbow_c[0]) / fr::kDeltaT;
  n.ddelbow_c = (n.delbow_c - delbow_c) / fr::kDeltaT;
  // Step 5: joint 3 at the elbow, the other joints by Newton's method from the last desired joints.
  const pk::IkResult ik =
      pk::inverse(pk::from_array(n.O_T_EE_c), n.elbow_c[0], q_d, pk::from_array(F_T_EE));
  n.ik_converged = ik.converged;
  n.ik_iterations = ik.iterations;
  n.ik_residual = ik.residual;
  for (int j = 0; j < 7; ++j) {
    n.q_d[j] = ik.q[j];
    n.dq_d[j] = (n.q_d[j] - q_d[j]) / fr::kDeltaT;
    n.ddq_d[j] = (n.dq_d[j] - dq_d[j]) / fr::kDeltaT;
  }
  return n;
}

CartesianMotion::CartesianMotion(const PandaModel &panda, CartesianConfig config)
    : panda_(panda), c_(detail::checked(config)), one_(panda.model(), one_period(panda)),
      controller_(one_) {
  // Every reason is a literal shorter than this: a batch kernel's worker then never allocates.
  reason_.reserve(128);
  if (c_.controller == InternalController::kCartesianImpedance)
    internal_impedance::check(c_.cartesian_stiffness, c_.EE_T_K, c_.external_torque);
  if (c_.external_torque)
    throw std::invalid_argument("a motion with an external torque needs a torque law");
  if (!fr::is_homogeneous(c_.F_T_NE) || !fr::is_homogeneous(c_.NE_T_EE))
    throw std::invalid_argument("F_T_NE and NE_T_EE must be homogeneous transforms");
  F_T_EE_ = end_effector(c_.F_T_NE, c_.NE_T_EE);
  servo_gains(panda, stiffness_, damping_);
  if (c_.controller == InternalController::kCartesianImpedance) {
    // As Motion's (motion.cpp): the model applied by the external torque's plumbing.
    internal_law_ = internal_impedance::law(panda, F_T_EE_, c_.EE_T_K, c_.cartesian_stiffness);
    external_ = std::make_unique<ExternalTorque>(
        panda, *internal_law_, TorqueConfig{false, fr::kMaxCutoffFrequency}, true, c_.F_T_NE,
        c_.NE_T_EE);
    internal_ = true;
  }
}

CartesianMotion::CartesianMotion(const PandaModel &panda, CartesianConfig config, TorqueLaw &law)
    : panda_(panda), c_(detail::checked(config)), one_(panda.model(), one_period(panda)),
      controller_(one_) {
  reason_.reserve(128);
  if (c_.controller == InternalController::kCartesianImpedance)
    internal_impedance::check(c_.cartesian_stiffness, c_.EE_T_K, c_.external_torque);
  if (!c_.external_torque)
    throw std::invalid_argument("a torque law needs CartesianConfig.external_torque");
  if (!fr::is_homogeneous(c_.F_T_NE) || !fr::is_homogeneous(c_.NE_T_EE))
    throw std::invalid_argument("F_T_NE and NE_T_EE must be homogeneous transforms");
  F_T_EE_ = end_effector(c_.F_T_NE, c_.NE_T_EE);
  servo_gains(panda, stiffness_, damping_);
  external_ = std::make_unique<ExternalTorque>(panda, law, c_.torque, c_.add_coriolis, c_.F_T_NE,
                                               c_.NE_T_EE);
}

CartesianMotion::~CartesianMotion() = default;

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
  if (external_) {
    external_->start(d);
    // libfranka's value-initialized MotionGeneratorCommand, without an elbow.
    last_published_.fill(0.0), last_elbow_published_.fill(0.0);
    last_had_elbow_ = false;
  }
  status_ = MotionStatus::kRunning;
  reason_.clear();
  cause_ = StopCause{};
  stopping_ = false;
  stop_periods_ = stop_ramp_ = 0;
  p_ = CartesianPeriod{};
  p_.period = -1;
}

void CartesianMotion::end(MotionStatus status, const char *reason, StopCause cause) {
  status_ = status;
  reason_ = reason;
  cause_ = cause;
  p_.status = status;
  p_.flags |= kMotionLast;
}

const CartesianPeriod &CartesianMotion::fault(const mjData *d, const char *reason,
                                              StopCause cause) {
  for (int j = 0; j < 7; ++j) {
    p_.q[j] = d->qpos[panda_.qadr[j]];
    p_.dq[j] = d->qvel[panda_.dadr[j]];
  }
  p_.tau.fill(0.0);
  p_.O_T_EE = forward(p_.q);
  end(MotionStatus::kFault, reason, cause);
  return p_;
}

const char *CartesianMotion::generate(const double *command, const double *elbow,
                                      CartesianDesired &n) {
  const bool pose = c_.type == CartesianType::kPose;
  const int width = pose ? 16 : 6;
  const PandaConfig &pc = one_.config();
  using C = RolloutCause;
  generated_ = StopCause{};
  const auto fail = [&](C what, const char *error) {
    generated_ = StopCause{what};
    return error;
  };
  if (!command && !stopping_) {
    // A finish that skips the generator (an external torque's): libfranka re-sends the last
    // published command and elbow, unconverted.
    p_.flags |= kMotionGeneratorSkipped;
    p_.command = last_published_;
    p_.published = last_published_;
    p_.elbow = last_had_elbow_;
    p_.elbow_command = p_.elbow_published = last_elbow_published_;
  } else {
    // 1. The command: the caller's, or stop()'s: the twist and elbow rate at the stop scaled by
    // cos^2(pi k / 2N) over the ramp's N periods, then zero (a pose: that twist integrated).
    p_.command.fill(0.0);
    if (stopping_) {
      p_.flags |= kMotionStopping;
      cs::Ramp r{stop_periods_, stop_ramp_, stop_twist_, stop_delbow_, stop_elbow_, stop_pose_};
      if (r.periods == 0)
        cs::begin(r, pose, O_dP_EE_c_, last_command_, delbow_c_, last_elbow_[0],
                  c_.stop_deceleration);
      double e;
      cs::next(r, pose, p_.command, e);
      stop_periods_ = r.periods, stop_ramp_ = r.length, stop_twist_ = r.twist;
      stop_delbow_ = r.delbow, stop_elbow_ = r.elbow, stop_pose_ = r.pose;
      p_.elbow = true;
      p_.elbow_command = {e, elbow_c_[1]};
    } else {
      std::copy(command, command + width, p_.command.begin());
      p_.elbow = elbow != nullptr;
      if (elbow) p_.elbow_command = {elbow[0], elbow[1]};
      else p_.elbow_command = {0.0, 0.0};
    }
    if (!finite(p_.command.data(), width) || (p_.elbow && !finite(p_.elbow_command.data(), 2)))
      return fail(C::kFaultNonFinite, "the command is infinite or NaN");

    // 2. The published command: libfranka's ControlLoop::convertMotion against the robot's
    // desired Cartesian state (reference, bitwise), except that libfranka 0.21.3 (the FR3) takes a
    // pose motion's first command, and its elbow, as their own reference (initialized_filter_).
    const fr::Limits &lim = fr::limits(panda_.config());
    const bool first_is_reference = lim.first_reference_is_command && pose && p_.period == 0;
    std::array<double, 16> reference_pose = O_T_EE_c_;
    double reference_elbow = elbow_c_[0];
    if (first_is_reference) {
      std::copy(p_.command.begin(), p_.command.begin() + 16, reference_pose.begin());
      if (p_.elbow) reference_elbow = p_.elbow_command[0];
    }
    p_.published.fill(0.0);
    bool limited = false;  // a bound of libfranka's rate limiter clipped the twist
    if (pose) {
      p_.published = p_.command;
      if (c_.cutoff_frequency < fr::kMaxCutoffFrequency) {
        p_.flags |= kMotionFiltered;
        p_.published =
            fr::lowpass_pose(fr::kDeltaT, p_.published, reference_pose, c_.cutoff_frequency);
      }
      if (c_.limit_rate) {
        if (!fr::is_homogeneous(p_.published))
          return fail(C::kFaultInvalidCommand,
                      "O_T_EE_c is invalid transformation matrix. Has to be column major!");
        p_.published = fr::limit_pose(lim.translational_velocity, lim.translational_acceleration,
                                      lim.translational_jerk, lim.rotational_velocity,
                                      lim.rotational_acceleration, lim.rotational_jerk,
                                      p_.published, reference_pose, O_dP_EE_c_, O_ddP_EE_c_,
                                      &limited);
      }
      if (!finite(p_.published.data(), 16) || !fr::is_homogeneous(p_.published))
        return fail(C::kFaultInvalidCommand,
                    "libfranka: Attempt to set invalid transformation in motion generator. Has "
                    "to be column major!");
    } else {
      std::array<double, 6> v{};
      std::copy(p_.command.begin(), p_.command.begin() + 6, v.begin());
      if (c_.cutoff_frequency < fr::kMaxCutoffFrequency) {
        p_.flags |= kMotionFiltered;
        for (int i = 0; i < 6; ++i)
          v[i] = fr::lowpass(fr::kDeltaT, v[i], O_dP_EE_c_[i], c_.cutoff_frequency);
      }
      if (c_.limit_rate) {
        v = fr::limit_twist(lim.translational_velocity, lim.translational_acceleration,
                            lim.translational_jerk, lim.rotational_velocity,
                            lim.rotational_acceleration, lim.rotational_jerk, v, O_dP_EE_c_,
                            O_ddP_EE_c_, &limited);
      }
      std::copy(v.begin(), v.end(), p_.published.begin());
      if (!finite(v.data(), 6))
        return fail(C::kFaultNonFinite, "Commanding value is infinite or NaN.");
    }
    if (limited) p_.flags |= kMotionLimited;
    p_.elbow_published = {0.0, 0.0};
    if (p_.elbow) {
      double e = p_.elbow_command[0];
      if (c_.cutoff_frequency < fr::kMaxCutoffFrequency)
        e = fr::lowpass(fr::kDeltaT, e, reference_elbow, c_.cutoff_frequency);
      if (c_.limit_rate)
        e = fr::limit_position(lim.elbow_velocity, -lim.elbow_velocity, lim.elbow_acceleration,
                               lim.elbow_jerk, e, reference_elbow, delbow_c_, ddelbow_c_);
      p_.elbow_published = {e, p_.elbow_command[1]};
      if (!std::isfinite(e) || !(p_.elbow_published[1] == -1.0 || p_.elbow_published[1] == 1.0))
        return fail(C::kFaultInvalidCommand,
                    "Invalid elbow configuration given! Only +1 or -1 are allowed for the sign "
                    "of the 4th joint.");
    }
  }

  // 3 and 5. The robot's desired Cartesian state and its inverse kinematics (model,
  // cartesian_desired.hpp). The checks below report in the order the robot makes them: the
  // Cartesian ones (4) before those of the inverse kinematics (5).
  n = cartesian_desired(pose, p_.published, p_.elbow ? p_.elbow_published.data() : nullptr,
                        F_T_EE_, O_T_EE_c_, O_dP_EE_c_, elbow_c_, delbow_c_, q_d_, dq_d_);
  const std::array<double, 6> &dP = n.O_dP_EE_c, &ddP = n.O_ddP_EE_c;
  const std::array<double, 2> &el = n.elbow_c;
  const double del = n.delbow_c, ddel = n.ddelbow_c;

  // 4. The robot's Cartesian checks (model), at the profile's documented limits, named as
  // libfranka names the errors (generator_checks.hpp, shared with the FCI shim).
  if (const char *error = generator_checks::cartesian_error(pc, dP, ddP, O_ddP_EE_c_, del, ddel,
                                                            ddelbow_c_, &generated_))
    return error;

  // 5. The checks the inverse kinematics implies.
  p_.ik_iterations = n.ik_iterations;
  p_.ik_residual = n.ik_residual;
  if (!n.ik_converged) {
    generated_ = StopCause{C::kFaultInverseKinematics, -1, n.ik_residual};
    return "no inverse kinematics solution near the desired joints (model)";
  }
  const std::array<double, 7> q_d = n.q_d, dq_d = n.dq_d, ddq_d = n.ddq_d;
  if (const char *error =
          generator_checks::cartesian_joint_error(panda_, pc, el[1], q_d, dq_d, ddq_d,
                                                  &generated_))
    return error;
  return nullptr;
}

void CartesianMotion::commit(const CartesianDesired &n) {
  last_command_ = p_.command;
  last_elbow_ = p_.elbow ? p_.elbow_command : n.elbow_c;
  O_T_EE_c_ = n.O_T_EE_c, O_dP_EE_c_ = n.O_dP_EE_c, O_ddP_EE_c_ = n.O_ddP_EE_c;
  elbow_c_ = n.elbow_c, delbow_c_ = n.delbow_c, ddelbow_c_ = n.ddelbow_c;
  q_d_ = n.q_d, dq_d_ = n.dq_d, ddq_d_ = n.ddq_d;
  p_.O_T_EE_c = O_T_EE_c_, p_.O_dP_EE_c = O_dP_EE_c_, p_.O_ddP_EE_c = O_ddP_EE_c_;
  p_.elbow_c = elbow_c_, p_.delbow_c = delbow_c_, p_.ddelbow_c = ddelbow_c_;
  p_.q_d = q_d_, p_.dq_d = dq_d_, p_.ddq_d = ddq_d_;
}

void CartesianMotion::conclude(bool reflex, bool finished) {
  // 7. How the period ends the motion.
  if (reflex) {
    end(MotionStatus::kReflex, "the collision reflex stopped the robot");
  } else if (stopping_) {
    if (at_rest(O_dP_EE_c_, delbow_c_, dq_d_, c_.rest_velocity))
      end(MotionStatus::kStopped, "stopped");
    else if (stop_periods_ >= stop_ramp_ + c_.max_stop_periods)
      end(MotionStatus::kFault, "the stop did not reach rest",
          StopCause{RolloutCause::kFaultStopNotAtRest});
  } else if (finished) {
    if (at_rest(O_dP_EE_c_, delbow_c_, dq_d_, c_.rest_velocity))
      end(MotionStatus::kFinished, "finished");
    else
      end(MotionStatus::kFault, "motion_finished_while_moving",
          StopCause{RolloutCause::kFaultFinishedWhileMoving});
  }
}

const CartesianPeriod &CartesianMotion::step(mjData *d, const double *command,
                                             const double *elbow, bool finished) {
  if (status_ != MotionStatus::kRunning) throw std::logic_error("no motion is running");
  if (external_ && !internal_)
    throw std::invalid_argument("a motion with an external torque steps with a target and finish");
  ++p_.period;
  p_.time = d->time;
  p_.flags = 0;
  p_.status = MotionStatus::kRunning;

  CartesianDesired n;
  if (const char *error = generate(command, elbow, n)) return fault(d, error, generated_);
  commit(n);

  if (internal_) {
    // 6. The internal Cartesian impedance controller (model, internal_impedance.hpp), as Motion's,
    // toward the desired pose O_T_EE_c.
    ExternalTorque &x = *external_;
    const TorqueObservation o = x.observe(d, p_.period, q_d_, dq_d_, O_T_EE_c_);
    static constexpr double kUnused = 0.0;
    std::array<double, 7> published{};
    if (!x.publish(o, &kUnused, false, p_.tau_task, p_.tau_requested, published, p_.coriolis,
                   p_.flags))
      return fault(d, "the internal controller's torque is infinite or NaN (model)",
                   StopCause{RolloutCause::kFaultNonFinite});
    p_.tau_published = published;
    const bool reflex = x.apply(d, published, p_.tau, p_.q, p_.dq);
    p_.time = d->time;
    p_.O_T_EE = forward(p_.q);
    conclude(reflex, finished);
    return p_;
  }

  // 6. The internal joint impedance controller (model), as Motion's.
  const bool reflex =
      impedance_step(one_, controller_, stiffness_, damping_, d, q_d_, dq_d_, p_.q, p_.dq, p_.tau);
  p_.time = d->time;
  p_.O_T_EE = forward(p_.q);
  conclude(reflex, finished);
  return p_;
}

const CartesianPeriod &CartesianMotion::step(mjData *d, const double *command,
                                             const double *elbow, const double *target,
                                             MotionFinish finish) {
  if (status_ != MotionStatus::kRunning) throw std::logic_error("no motion is running");
  if (!external_ || internal_) throw std::invalid_argument("this motion has no external torque");
  ExternalTorque &x = *external_;
  ++p_.period;
  p_.time = d->time;
  p_.flags = 0;
  p_.status = MotionStatus::kRunning;
  // As Motion's (motion.cpp): one observation, libfranka's order, a skipped stream re-sent. The
  // desired pose the robot reports is its O_T_EE_c.
  const TorqueObservation o = x.observe(d, p_.period, q_d_, dq_d_, O_T_EE_c_);
  std::array<double, 7> published = x.tau_J_d();
  const bool law = !(finish == MotionFinish::kGenerator && !x.control_first());
  const bool generator = stopping_ || !(finish == MotionFinish::kController && x.control_first());
  auto run_law = [&]() -> bool {
    if (!law) {
      p_.flags |= kMotionLawSkipped;
      p_.tau_task.fill(0.0), p_.tau_requested.fill(0.0);
      p_.coriolis = o.coriolis;
      return true;
    }
    return x.publish(o, target, stopping_, p_.tau_task, p_.tau_requested, published, p_.coriolis,
                     p_.flags);
  };
  CartesianDesired n;
  const double *c = generator ? (stopping_ ? O_T_EE_c_.data() : command) : nullptr;
  const char *error = nullptr;
  StopCause cause;  // the failing check's
  const StopCause non_finite{RolloutCause::kFaultNonFinite};
  if (x.control_first()) {
    if (!run_law()) {
      error = "Commanding value is infinite or NaN.", cause = non_finite;
    } else {
      error = generate(c, elbow, n);
      cause = generated_;
    }
  } else {
    error = generate(c, elbow, n);
    cause = generated_;
    if (!error && !run_law()) error = "Commanding value is infinite or NaN.", cause = non_finite;
  }
  p_.tau_published = published;
  // The robot's torque rate check (model, A4)
  if (!error) error = x.rate_error(published, &cause);
  if (error) return fault(d, error, cause);
  last_published_ = p_.published;
  last_elbow_published_ = p_.elbow_published;
  last_had_elbow_ = p_.elbow;
  commit(n);

  // 6. No internal controller: the published torque for one physics step (external_torque.hpp).
  const bool reflex = x.apply(d, published, p_.tau, p_.q, p_.dq);
  p_.time = d->time;
  p_.O_T_EE = forward(p_.q);
  conclude(reflex, finish != MotionFinish::kNone);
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

MotionStatus CartesianMotion::run(mjData *d, const double *commands, int n, const double *elbows,
                                  const double *targets, MotionFinish finish,
                                  std::vector<CartesianPeriod> *trace) {
  if (!external_ || internal_) throw std::invalid_argument("this motion has no external torque");
  const int width = c_.type == CartesianType::kPose ? 16 : 6, tw = external_->width();
  for (int k = 0; k < n && status_ == MotionStatus::kRunning; ++k) {
    step(d, commands + width * k, elbows ? elbows + 2 * k : nullptr, targets + tw * k,
         k == n - 1 ? finish : MotionFinish::kNone);
    if (trace) trace->push_back(p_);
  }
  return status_;
}

Checkpoint CartesianMotion::capture(const mjData *d) const {
  Checkpoint out;
  capture_into(d, out);
  return out;
}

void CartesianMotion::capture_into(const mjData *d, Checkpoint &out) const {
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
  if (!external_) {
    detail::CheckpointAccess::capture(out, one_, Layout::kCartesianMotion, cartesian_config_id(c_),
                                      d, controller_, x);
    return;
  }
  // With an external torque: also the last published command and elbow (kExternalExtra).
  std::array<double, kExtra + kExternalExtra> y{};
  o = std::copy(x.begin(), x.end(), y.begin());
  o = std::copy(last_published_.begin(), last_published_.end(), o);
  o = std::copy(last_elbow_published_.begin(), last_elbow_published_.end(), o);
  *o = last_had_elbow_ ? 1.0 : 0.0;
  external_->capture_into(one_, Layout::kCartesianMotionExternal, cartesian_config_id(c_), d,
                          y.data(), static_cast<int>(y.size()), out);
}

void CartesianMotion::restore(mjData *d, const Checkpoint &checkpoint) {
  const double *x;
  if (external_) {
    x = external_->restore(one_, Layout::kCartesianMotionExternal, cartesian_config_id(c_), d,
                           checkpoint, kExtra + kExternalExtra);
    const double *e = x + kExtra;
    std::copy(e, e + 16, last_published_.begin()), e += 16;
    std::copy(e, e + 2, last_elbow_published_.begin()), e += 2;
    last_had_elbow_ = *e != 0.0;
  } else {
    x = detail::CheckpointAccess::restore(checkpoint, one_, Layout::kCartesianMotion,
                                          cartesian_config_id(c_), kExtra, d, controller_)
            .data();
  }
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
  cause_ = StopCause{};
  p_ = CartesianPeriod{};
  p_.period = period;
  p_.status = status_;
}

}  // namespace mj_franka
