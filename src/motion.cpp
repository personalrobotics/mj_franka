// The joint motion generators' arithmetic, compiled with this library's flags
// (-ffp-contract=off, no fast-math): see motion.hpp and docs/motion.md.
#include "mj_franka/motion.hpp"

#include <cmath>
#include <stdexcept>

#include "cartesian_desired.hpp"
#include "config_checks.hpp"
#include "external_torque.hpp"
#include "franka_rate.hpp"
#include "generator_checks.hpp"
#include "internal_impedance.hpp"
#include "joint_impedance.hpp"

namespace mj_franka {

namespace fr = franka_rate;

const char *to_string(MotionStatus s) {
  switch (s) {
    case MotionStatus::kIdle: return "idle";
    case MotionStatus::kRunning: return "running";
    case MotionStatus::kFinished: return "finished";
    case MotionStatus::kStopped: return "stopped";
    case MotionStatus::kReflex: return "reflex";
    case MotionStatus::kFault: return "fault";
  }
  return "unknown";
}

namespace {

// The capacity Motion reserves for its reason (every reason is a literal of at most 65 chars).
constexpr size_t kReasonCapacity = 128;

bool at_rest(const std::array<double, 7> &dq, double rest) {
  for (double v : dq)
    if (!(std::abs(v) <= rest)) return false;
  return true;
}

}  // namespace

Motion::Motion(const PandaModel &panda, MotionConfig config)
    : panda_(panda), c_(detail::checked(config)), one_(panda.model(), one_period(panda)),
      controller_(one_) {
  // Every reason is a literal shorter than this: a batch kernel's worker then never allocates.
  reason_.reserve(kReasonCapacity);
  if (c_.controller == InternalController::kCartesianImpedance)
    internal_impedance::check(c_.cartesian_stiffness, c_.EE_T_K, c_.external_torque);
  if (c_.external_torque)
    throw std::invalid_argument("a motion with an external torque needs a torque law");
  servo_gains(panda, stiffness_, damping_);
  if (c_.controller == InternalController::kCartesianImpedance) {
    // The model (internal_impedance.hpp), applied by the external torque's plumbing with no
    // libfranka filter or limiter and with Coriolis: the robot's own torque, not a client's.
    const std::array<double, 16> F_T_EE = end_effector(c_.F_T_NE, c_.NE_T_EE);
    internal_law_ = internal_impedance::law(panda, F_T_EE, c_.EE_T_K, c_.cartesian_stiffness);
    external_ = std::make_unique<ExternalTorque>(
        panda, *internal_law_, TorqueConfig{false, fr::kMaxCutoffFrequency}, true, c_.F_T_NE,
        c_.NE_T_EE);
    internal_ = true;
  }
}

Motion::Motion(const PandaModel &panda, MotionConfig config, TorqueLaw &law)
    : panda_(panda), c_(detail::checked(config)), one_(panda.model(), one_period(panda)),
      controller_(one_) {
  reason_.reserve(kReasonCapacity);
  if (c_.controller == InternalController::kCartesianImpedance)
    internal_impedance::check(c_.cartesian_stiffness, c_.EE_T_K, c_.external_torque);
  if (!c_.external_torque)
    throw std::invalid_argument("a torque law needs MotionConfig.external_torque");
  servo_gains(panda, stiffness_, damping_);
  external_ = std::make_unique<ExternalTorque>(panda, law, c_.torque, c_.add_coriolis, c_.F_T_NE,
                                               c_.NE_T_EE);
}

Motion::~Motion() = default;

void Motion::start(mjData *d) {
  if (status_ == MotionStatus::kRunning) throw std::logic_error("a motion is already running");
  for (int j = 0; j < 7; ++j) q_d_[j] = d->qpos[panda_.qadr[j]];
  dq_d_.fill(0.0);
  ddq_d_.fill(0.0);
  controller_.reset(q_d_.data());
  if (external_) {
    external_->start(d);
    last_published_.fill(0.0);  // libfranka's value-initialized MotionGeneratorCommand
  }
  status_ = MotionStatus::kRunning;
  reason_.clear();
  cause_ = StopCause{};
  stopping_ = false;
  stop_periods_ = 0;
  p_ = MotionPeriod{};
  p_.period = -1;
}

void Motion::end(MotionStatus status, const char *reason, StopCause cause) {
  status_ = status;
  reason_ = reason;
  cause_ = cause;
  p_.status = status;
  p_.flags |= kMotionLast;
}

const MotionPeriod &Motion::step(mjData *d, const double *command, bool finished) {
  if (status_ != MotionStatus::kRunning) throw std::logic_error("no motion is running");
  if (external_ && !internal_)
    throw std::invalid_argument("a motion with an external torque steps with a target and finish");
  ++p_.period;
  p_.time = d->time;
  p_.flags = 0;
  p_.status = MotionStatus::kRunning;

  std::array<double, 7> q_d, dq_d, ddq_d;
  if (const char *error = generate(command, q_d, dq_d, ddq_d)) {
    end(MotionStatus::kFault, error, generated_);
    return p_;
  }
  q_d_ = q_d, dq_d_ = dq_d, ddq_d_ = ddq_d;
  p_.q_d = q_d_, p_.dq_d = dq_d_, p_.ddq_d = ddq_d_;

  if (internal_) {
    // 4. The internal Cartesian impedance controller (model, internal_impedance.hpp) on the state
    // the period begins with and the new desired state, the desired pose that of q_d; then one
    // physics step under its torque, with the model's gravity compensation, and the reflex.
    ExternalTorque &x = *external_;
    const TorqueObservation o = x.observe(d, p_.period, q_d_, dq_d_, x.forward(q_d_));
    static constexpr double kUnused = 0.0;
    std::array<double, 7> published{};
    if (!x.publish(o, &kUnused, false, p_.tau_task, p_.tau_requested, published, p_.coriolis,
                   p_.flags)) {
      for (int j = 0; j < 7; ++j) {
        p_.q[j] = d->qpos[panda_.qadr[j]];
        p_.dq[j] = d->qvel[panda_.dadr[j]];
      }
      p_.tau.fill(0.0);
      end(MotionStatus::kFault, "the internal controller's torque is infinite or NaN (model)",
          StopCause{RolloutCause::kFaultNonFinite});
      return p_;
    }
    p_.tau_published = published;
    const bool reflex = x.apply(d, published, p_.tau, p_.q, p_.dq);
    p_.time = d->time;
    conclude(reflex, finished);
    return p_;
  }

  // 4. The internal joint impedance controller (model) for one physics step: the shipped servo,
  // driven at q_d + (D / K) dq_d, applies clamp(K (q_d - q) + D (dq_d - dq), forcerange), the
  // whole impedance law inside its torque limit; the Coriolis feedforward is added as in torque
  // mode. MuJoCo clamps ctrl to its ctrlrange, the joint range.
  const bool reflex =
      impedance_step(one_, controller_, stiffness_, damping_, d, q_d_, dq_d_, p_.q, p_.dq, p_.tau);
  p_.time = d->time;
  conclude(reflex, finished);
  return p_;
}

const char *Motion::generate(const double *command, std::array<double, 7> &q_d,
                             std::array<double, 7> &dq_d, std::array<double, 7> &ddq_d) {
  const bool position = c_.type == MotionType::kJointPosition;
  const PandaConfig &pc = one_.config();
  generated_ = StopCause{};

  // 1. The published command: libfranka's ControlLoop::convertMotion of the caller's command, or
  // of stop()'s rest command (the desired position held, or zero velocity), which a
  // MotionSession sends a robot in the same way. A null command (an external torque's finish
  // that skips the generator) re-sends the last published command, unconverted.
  std::array<double, 7> &out = p_.published;
  if (!command && !stopping_) {
    p_.flags |= kMotionGeneratorSkipped;
    p_.command = last_published_;
    out = last_published_;
  } else {
    if (stopping_) {
      p_.flags |= kMotionStopping;
      ++stop_periods_;
      for (int j = 0; j < 7; ++j) p_.command[j] = position ? q_d_[j] : 0.0;
    } else {
      for (int j = 0; j < 7; ++j) p_.command[j] = command[j];
    }
    for (int j = 0; j < 7; ++j) {
      if (!std::isfinite(p_.command[j])) {
        generated_ = StopCause{RolloutCause::kFaultNonFinite, j, p_.command[j]};
        return "the command is infinite or NaN";
      }
    }
    // The reference the command is filtered and limited against: the desired state, except
    // that libfranka 0.21.3 (the FR3) takes a position motion's first command as its own
    // reference (ControlLoop's initialized_filter_).
    const fr::Limits &lim = fr::limits(panda_.config());
    const std::array<double, 7> &reference_position =
        lim.first_reference_is_command && position && p_.period == 0 ? p_.command : q_d_;
    const std::array<double, 7> &last = position ? reference_position : dq_d_;
    out = p_.command;
    if (c_.cutoff_frequency < fr::kMaxCutoffFrequency) {
      p_.flags |= kMotionFiltered;
      for (int j = 0; j < 7; ++j)
        out[j] = fr::lowpass(fr::kDeltaT, out[j], last[j], c_.cutoff_frequency);
    }
    if (c_.limit_rate) {
      for (int j = 0; j < 7; ++j) {
        // The velocity bounds at the reference position (a velocity motion's is q_d).
        double upper, lower;
        fr::joint_velocity_bounds(lim, j, reference_position[j], &upper, &lower);
        // limitRate's position form is last + limitRate(velocity form)(...) * kDeltaT; written
        // out here so that the limiter's velocity can be compared with what it was asked for.
        const double v = position ? (out[j] - reference_position[j]) / fr::kDeltaT : out[j];
        const double limited =
            fr::limit_velocity(upper, lower, lim.joint_acceleration[j], lim.joint_jerk[j], v,
                               dq_d_[j], ddq_d_[j]);
        if (limited != v) p_.flags |= kMotionLimited;
        out[j] = position ? reference_position[j] + limited * fr::kDeltaT : limited;
      }
    }
  }

  // 2. The robot's desired state (model): position commands are differentiated, velocity
  // commands integrated (explicit Euler), at the 1 ms period.
  for (int j = 0; j < 7; ++j) {
    if (position) {
      q_d[j] = out[j];
      dq_d[j] = (out[j] - q_d_[j]) / fr::kDeltaT;
    } else {
      dq_d[j] = out[j];
      q_d[j] = q_d_[j] + out[j] * fr::kDeltaT;
    }
    ddq_d[j] = (dq_d[j] - dq_d_[j]) / fr::kDeltaT;
  }

  // 3. The robot's continuity checks on the command (model), at the profile's nominal limits,
  // named as libfranka names the errors (generator_checks.hpp, shared with the FCI shim).
  return generator_checks::joint_error(panda_, pc, q_d, dq_d, ddq_d, ddq_d_, &generated_);
}

void Motion::conclude(bool reflex, bool finished) {
  // 5. How the period ends the motion.
  if (reflex) {
    end(MotionStatus::kReflex, "the collision reflex stopped the robot");
  } else if (stopping_) {
    if (at_rest(dq_d_, c_.rest_velocity))
      end(MotionStatus::kStopped, "stopped");
    else if (stop_periods_ >= c_.max_stop_periods)
      end(MotionStatus::kFault, "the stop did not reach rest",
          StopCause{RolloutCause::kFaultStopNotAtRest});
  } else if (finished) {
    if (at_rest(dq_d_, c_.rest_velocity))
      end(MotionStatus::kFinished, "finished");
    else
      end(MotionStatus::kFault, "motion_finished_while_moving",
          StopCause{RolloutCause::kFaultFinishedWhileMoving});
  }
}

const MotionPeriod &Motion::step(mjData *d, const double *command, const double *target,
                                 MotionFinish finish) {
  if (status_ != MotionStatus::kRunning) throw std::logic_error("no motion is running");
  if (!external_ || internal_) throw std::invalid_argument("this motion has no external torque");
  ExternalTorque &x = *external_;
  ++p_.period;
  p_.time = d->time;
  p_.flags = 0;
  p_.status = MotionStatus::kRunning;
  // Both callbacks read the state the period begins with: d (current between periods), and the
  // desired state after the last period.
  const TorqueObservation o = x.observe(d, p_.period, q_d_, dq_d_, x.forward(q_d_));
  std::array<double, 7> q_d{}, dq_d{}, ddq_d{}, published = x.tau_J_d();
  // libfranka's order (franka_rate::Limits::control_first): 0.9.2 the generator, then the law,
  // which a generator finish skips; 0.21.3 the law, then the generator, which a law finish skips.
  // A skipped stream re-sends its last published command. A stop's rest command is always sent.
  const bool law = !(finish == MotionFinish::kGenerator && !x.control_first());
  const bool generator = stopping_ || !(finish == MotionFinish::kController && x.control_first());
  auto run_law = [&]() -> bool {
    if (!law) {
      p_.flags |= kMotionLawSkipped;
      published = x.tau_J_d();
      p_.tau_task.fill(0.0), p_.tau_requested.fill(0.0);
      p_.coriolis = o.coriolis;
      return true;
    }
    return x.publish(o, target, stopping_, p_.tau_task, p_.tau_requested, published, p_.coriolis,
                     p_.flags);
  };
  const char *error = nullptr;
  StopCause cause;  // the failing check's
  const StopCause non_finite{RolloutCause::kFaultNonFinite};
  if (x.control_first()) {
    if (!run_law()) {
      error = "Commanding value is infinite or NaN.", cause = non_finite;
    } else {
      error = generate(generator ? (stopping_ ? q_d_.data() : command) : nullptr, q_d, dq_d,
                       ddq_d);
      cause = generated_;
    }
  } else {
    error = generate(generator ? (stopping_ ? q_d_.data() : command) : nullptr, q_d, dq_d, ddq_d);
    cause = generated_;
    if (!error && !run_law()) error = "Commanding value is infinite or NaN.", cause = non_finite;
  }
  p_.tau_published = published;
  // The robot's torque rate check (model, A4), after its generator checks.
  if (!error) error = x.rate_error(published, &cause);
  if (error) {
    for (int j = 0; j < 7; ++j) {
      p_.q[j] = d->qpos[panda_.qadr[j]];
      p_.dq[j] = d->qvel[panda_.dadr[j]];
    }
    p_.tau.fill(0.0);
    end(MotionStatus::kFault, error, cause);
    return p_;
  }
  last_published_ = p_.published;
  q_d_ = q_d, dq_d_ = dq_d, ddq_d_ = ddq_d;
  p_.q_d = q_d_, p_.dq_d = dq_d_, p_.ddq_d = ddq_d_;

  // 4. No internal controller: the arm receives the published torque, with the model's gravity
  // compensation, for one physics step, then the reflex (external_torque.hpp).
  const bool reflex = x.apply(d, published, p_.tau, p_.q, p_.dq);
  p_.time = d->time;
  conclude(reflex, finish != MotionFinish::kNone);
  return p_;
}

MotionStatus Motion::run(mjData *d, const double *commands, int n, bool finish,
                         std::vector<MotionPeriod> *trace) {
  for (int k = 0; k < n && status_ == MotionStatus::kRunning; ++k) {
    step(d, commands + 7 * k, finish && k == n - 1);
    if (trace) trace->push_back(p_);
  }
  return status_;
}

MotionStatus Motion::run(mjData *d, const double *commands, const double *targets, int n,
                         MotionFinish finish, std::vector<MotionPeriod> *trace) {
  if (!external_ || internal_) throw std::invalid_argument("this motion has no external torque");
  const int width = external_->width();
  for (int k = 0; k < n && status_ == MotionStatus::kRunning; ++k) {
    step(d, commands + 7 * k, targets + width * k, k == n - 1 ? finish : MotionFinish::kNone);
    if (trace) trace->push_back(p_);
  }
  return status_;
}

namespace {
// The joint motion's part of its checkpoint: status, stopping, stop periods, period, the desired
// state and the last published command.
constexpr int kMotionExtra = 4 + 4 * 7;
}  // namespace

Checkpoint Motion::capture(const mjData *d) const {
  Checkpoint out;
  capture_into(d, out);
  return out;
}

void Motion::capture_into(const mjData *d, Checkpoint &out) const {
  std::array<double, kMotionExtra> x{};
  double *o = x.data();
  *o++ = static_cast<double>(status_);
  *o++ = stopping_ ? 1.0 : 0.0;
  *o++ = static_cast<double>(stop_periods_);
  *o++ = static_cast<double>(p_.period);
  o = std::copy(q_d_.begin(), q_d_.end(), o);
  o = std::copy(dq_d_.begin(), dq_d_.end(), o);
  o = std::copy(ddq_d_.begin(), ddq_d_.end(), o);
  std::copy(last_published_.begin(), last_published_.end(), o);
  if (!external_) {
    // Under the internal joint impedance controller: d's world, the servo's controller block,
    // and the motion's part.
    detail::CheckpointAccess::capture(out, one_, Layout::kMotionJointImpedance,
                                      motion_config_id(c_), d, controller_, x);
    return;
  }
  external_->capture_into(one_, Layout::kMotion, motion_config_id(c_), d, x.data(), kMotionExtra,
                          out);
}

void Motion::restore(mjData *d, const Checkpoint &checkpoint) {
  const double *x =
      external_
          ? external_->restore(one_, Layout::kMotion, motion_config_id(c_), d, checkpoint,
                               kMotionExtra)
          : detail::CheckpointAccess::restore(checkpoint, one_, Layout::kMotionJointImpedance,
                                              motion_config_id(c_), kMotionExtra, d, controller_)
                .data();
  status_ = static_cast<MotionStatus>(static_cast<int>(*x++));
  stopping_ = *x++ != 0.0;
  stop_periods_ = static_cast<int>(*x++);
  const std::int64_t period = static_cast<std::int64_t>(*x++);
  std::copy(x, x + 7, q_d_.begin()), x += 7;
  std::copy(x, x + 7, dq_d_.begin()), x += 7;
  std::copy(x, x + 7, ddq_d_.begin()), x += 7;
  std::copy(x, x + 7, last_published_.begin());
  reason_ = status_ == MotionStatus::kRunning ? "" : to_string(status_);
  cause_ = StopCause{};
  p_ = MotionPeriod{};
  p_.period = period;
  p_.status = status_;
}

}  // namespace mj_franka
