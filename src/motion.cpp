// The joint motion generators' arithmetic, compiled with this library's flags
// (-ffp-contract=off, no fast-math): see motion.hpp and docs/motion.md.
#include "mj_franka/motion.hpp"

#include <cmath>
#include <stdexcept>

#include "franka_rate.hpp"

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

// The internal controller steps once per control period.
PandaConfig one_period(const PandaModel &panda, const MotionConfig &c) {
  if (c.controller != InternalController::kJointImpedance)
    throw std::invalid_argument("a Cartesian impedance controller is not modeled (docs/motion.md)");
  if (panda.model()->opt.timestep != fr::kDeltaT)
    throw std::invalid_argument("a motion needs a 1 ms model timestep, libfranka's period");
  PandaConfig cfg = panda.config();
  if (cfg.mapping != TargetMapping::kDirect)
    throw std::invalid_argument("a motion needs the direct target mapping");
  cfg.substeps = 1;
  cfg.tick = panda.model()->opt.timestep;
  cfg.interpolate = false;
  return cfg;
}

bool at_rest(const std::array<double, 7> &dq, double rest) {
  for (double v : dq)
    if (!(std::abs(v) <= rest)) return false;
  return true;
}

}  // namespace

Motion::Motion(const PandaModel &panda, MotionConfig config)
    : panda_(panda), c_(config), one_(panda.model(), one_period(panda, config)),
      controller_(one_) {
  const mjModel *m = panda.model();
  for (int j = 0; j < 7; ++j) {
    stiffness_[j] = m->actuator_gainprm[mjNGAIN * panda.actuators[j]];
    damping_[j] = -m->actuator_biasprm[mjNBIAS * panda.actuators[j] + 2];
  }
}

void Motion::start(mjData *d) {
  if (status_ == MotionStatus::kRunning) throw std::logic_error("a motion is already running");
  for (int j = 0; j < 7; ++j) q_d_[j] = d->qpos[panda_.qadr[j]];
  dq_d_.fill(0.0);
  ddq_d_.fill(0.0);
  controller_.reset(q_d_.data());
  status_ = MotionStatus::kRunning;
  reason_.clear();
  stopping_ = false;
  stop_periods_ = 0;
  p_ = MotionPeriod{};
  p_.period = -1;
}

void Motion::end(MotionStatus status, const char *reason) {
  status_ = status;
  reason_ = reason;
  p_.status = status;
  p_.flags |= kMotionLast;
}

const MotionPeriod &Motion::step(mjData *d, const double *command, bool finished) {
  if (status_ != MotionStatus::kRunning) throw std::logic_error("no motion is running");
  const bool position = c_.type == MotionType::kJointPosition;
  const PandaConfig &pc = one_.config();
  ++p_.period;
  p_.time = d->time;
  p_.flags = 0;
  p_.status = MotionStatus::kRunning;

  // 1. The published command: libfranka's ControlLoop::convertMotion, or stop()'s deceleration.
  std::array<double, 7> &out = p_.published;
  if (stopping_) {
    p_.flags |= kMotionStopping;
    ++stop_periods_;
    for (int j = 0; j < 7; ++j) {
      p_.command[j] = position ? q_d_[j] : 0.0;  // hold where the desired state is, at rest
      out[j] = position ? fr::limit_position(fr::kMaxJointVelocity[j],
                                             fr::kMaxJointAcceleration[j], fr::kMaxJointJerk[j],
                                             q_d_[j], q_d_[j], dq_d_[j], ddq_d_[j])
                        : fr::limit_velocity(fr::kMaxJointVelocity[j],
                                             fr::kMaxJointAcceleration[j], fr::kMaxJointJerk[j],
                                             0.0, dq_d_[j], ddq_d_[j]);
    }
  } else {
    for (int j = 0; j < 7; ++j) p_.command[j] = command[j];
    for (int j = 0; j < 7; ++j) {
      if (!std::isfinite(command[j])) {
        end(MotionStatus::kFault, "the command is infinite or NaN");
        return p_;
      }
    }
    const std::array<double, 7> &last = position ? q_d_ : dq_d_;
    out = p_.command;
    if (c_.cutoff_frequency < fr::kMaxCutoffFrequency) {
      p_.flags |= kMotionFiltered;
      for (int j = 0; j < 7; ++j)
        out[j] = fr::lowpass(fr::kDeltaT, out[j], last[j], c_.cutoff_frequency);
    }
    if (c_.limit_rate) {
      for (int j = 0; j < 7; ++j) {
        // limitRate's position form is last + limitRate(velocity form)(...) * kDeltaT; written
        // out here so that the limiter's velocity can be compared with what it was asked for.
        const double v = position ? (out[j] - q_d_[j]) / fr::kDeltaT : out[j];
        const double limited =
            fr::limit_velocity(fr::kMaxJointVelocity[j], fr::kMaxJointAcceleration[j],
                               fr::kMaxJointJerk[j], v, dq_d_[j], ddq_d_[j]);
        if (limited != v) p_.flags |= kMotionLimited;
        out[j] = position ? q_d_[j] + limited * fr::kDeltaT : limited;
      }
    }
  }

  // 2. The robot's desired state (model): position commands are differentiated, velocity
  // commands integrated (explicit Euler), at the 1 ms period.
  std::array<double, 7> q_d, dq_d, ddq_d;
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

  // 3. The robot's continuity checks on the command (model), at the nominal Panda limits,
  // named as libfranka names the errors.
  for (int j = 0; j < 7; ++j) {
    const double jerk = (ddq_d[j] - ddq_d_[j]) / fr::kDeltaT;
    const char *error = nullptr;
    if (!(q_d[j] >= panda_.joint_lo[j] && q_d[j] <= panda_.joint_hi[j]))
      error = "joint_motion_generator_position_limits_violation";
    else if (!(std::abs(dq_d[j]) <= pc.max_velocity[j]))
      error = "joint_motion_generator_velocity_limits_violation";
    else if (!(std::abs(ddq_d[j]) <= pc.max_acceleration[j]))
      error = "joint_motion_generator_velocity_discontinuity";
    else if (!(std::abs(jerk) <= pc.max_jerk[j]))
      error = "joint_motion_generator_acceleration_discontinuity";
    if (error) {
      end(MotionStatus::kFault, error);
      return p_;
    }
  }
  q_d_ = q_d, dq_d_ = dq_d, ddq_d_ = ddq_d;
  p_.q_d = q_d_, p_.dq_d = dq_d_, p_.ddq_d = ddq_d_;

  // 4. The internal joint impedance controller (model) for one physics step: the shipped servo,
  // driven at q_d + (D / K) dq_d, applies clamp(K (q_d - q) + D (dq_d - dq), forcerange), the
  // whole impedance law inside its torque limit; the Coriolis feedforward is added as in torque
  // mode. MuJoCo clamps ctrl to its ctrlrange, the joint range.
  std::array<double, 7> ref;
  for (int j = 0; j < 7; ++j) ref[j] = q_d_[j] + damping_[j] / stiffness_[j] * dq_d_[j];
  controller_.begin_tick(d, ref.data());
  mj_step1(one_.model(), d);
  controller_.after_step1(d);
  mj_step2(one_.model(), d);
  const bool reflex = controller_.after_step2(d);
  p_.time = d->time;
  for (int j = 0; j < 7; ++j) {
    p_.q[j] = d->qpos[panda_.qadr[j]];
    p_.dq[j] = d->qvel[panda_.dadr[j]];
    p_.tau[j] = d->actuator_force[panda_.actuators[j]] + d->qfrc_applied[panda_.dadr[j]];
  }

  // 5. How the period ends the motion.
  if (reflex) {
    end(MotionStatus::kReflex, "the collision reflex stopped the robot");
  } else if (stopping_) {
    if (at_rest(dq_d_, c_.rest_velocity))
      end(MotionStatus::kStopped, "stopped");
    else if (stop_periods_ >= c_.max_stop_periods)
      end(MotionStatus::kFault, "the stop did not reach rest");
  } else if (finished) {
    if (at_rest(dq_d_, c_.rest_velocity))
      end(MotionStatus::kFinished, "finished");
    else
      end(MotionStatus::kFault, "motion_finished_while_moving");
  }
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

}  // namespace mj_franka
