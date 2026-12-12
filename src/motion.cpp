// The joint motion generators' arithmetic, compiled with this library's flags
// (-ffp-contract=off, no fast-math): see motion.hpp and docs/motion.md.
#include "mj_franka/motion.hpp"

#include <cmath>
#include <stdexcept>

#include "franka_rate.hpp"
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

bool at_rest(const std::array<double, 7> &dq, double rest) {
  for (double v : dq)
    if (!(std::abs(v) <= rest)) return false;
  return true;
}

}  // namespace

Motion::Motion(const PandaModel &panda, MotionConfig config)
    : panda_(panda), c_(config), one_(panda.model(), one_period(panda, config.controller)),
      controller_(one_) {
  servo_gains(panda, stiffness_, damping_);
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

  // 1. The published command: libfranka's ControlLoop::convertMotion of the caller's command, or
  // of stop()'s rest command (the desired position held, or zero velocity), which a
  // MotionSession sends a robot in the same way.
  std::array<double, 7> &out = p_.published;
  if (stopping_) {
    p_.flags |= kMotionStopping;
    ++stop_periods_;
    for (int j = 0; j < 7; ++j) p_.command[j] = position ? q_d_[j] : 0.0;
  } else {
    for (int j = 0; j < 7; ++j) p_.command[j] = command[j];
  }
  {
    for (int j = 0; j < 7; ++j) {
      if (!std::isfinite(p_.command[j])) {
        end(MotionStatus::kFault, "the command is infinite or NaN");
        return p_;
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

  // 3. The robot's continuity checks on the command (model), at the profile's nominal limits,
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
  const bool reflex =
      impedance_step(one_, controller_, stiffness_, damping_, d, q_d_, dq_d_, p_.q, p_.dq, p_.tau);
  p_.time = d->time;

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
