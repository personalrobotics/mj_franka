// External torque control's arithmetic, compiled with this library's flags (-ffp-contract=off, no
// fast-math): see torque.hpp and docs/torque.md.
#include "mj_franka/torque.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "checkpoint_access.hpp"
#include "config_checks.hpp"
#include "franka_rate.hpp"
#include "joint_impedance.hpp"
#include "v5_velocity.hpp"

namespace mj_franka {

namespace fr = franka_rate;

namespace {

bool finite(const std::array<double, 7> &v) {
  for (double x : v)
    if (!std::isfinite(x)) return false;
  return true;
}

// The control's state in a checkpoint: status, period, and the last published torque.
constexpr int kExtra = 2 + 7;

}  // namespace

TorqueControl::TorqueControl(const PandaModel &panda, TorqueConfig config, bool check_rate)
    : panda_(panda), c_(detail::checked(config)), check_rate_(check_rate),
      config_id_(torque_config_id(config, check_rate)),
      one_(panda.model(), one_period(panda)),
      controller_(one_) {
  // Every reason the control writes itself is a literal shorter than this: a batch kernel's
  // worker then never allocates on a fault or the reflex.
  reason_.reserve(128);
  servo_gains(panda, kp_, kv_);
  const mjModel *m = panda.model();
  for (int j = 0; j < 7; ++j) {
    const int a = panda.actuators[j];
    ctrl_lo_[j] = m->actuator_ctrllimited[a] ? m->actuator_ctrlrange[2 * a] : -mjMAXVAL;
    ctrl_hi_[j] = m->actuator_ctrllimited[a] ? m->actuator_ctrlrange[2 * a + 1] : mjMAXVAL;
    force_lo_[j] = m->actuator_forcelimited[a] ? m->actuator_forcerange[2 * a] : -mjMAXVAL;
    force_hi_[j] = m->actuator_forcelimited[a] ? m->actuator_forcerange[2 * a + 1] : mjMAXVAL;
  }
}

std::array<double, 7> TorqueControl::coriolis(const mjData *d) const {
  std::array<double, 7> out;
  for (int j = 0; j < 7; ++j)
    out[j] = d->qfrc_bias[panda_.dadr[j]] - d->qfrc_gravcomp[panda_.dadr[j]];
  return out;
}

const char *TorqueControl::rate_error(const std::array<double, 7> &published) const {
  return rate_error(published, tau_J_d_);
}

const char *TorqueControl::rate_error(const std::array<double, 7> &published,
                                      const std::array<double, 7> &tau_J_d,
                                      StopCause *cause) const {
  const double max = panda_.config().max_torque_rate;
  for (int j = 0; j < 7; ++j) {
    const double rate = std::abs(published[j] - tau_J_d[j]) / fr::kDeltaT;
    if (!(rate <= max)) {
      if (cause) *cause = StopCause{RolloutCause::kFaultTorqueRate, j, rate};
      return "controller_torque_discontinuity";
    }
  }
  return nullptr;
}

void TorqueControl::start(mjData *d) { start(d, std::array<double, 7>{}); }

void TorqueControl::start(mjData *d, const std::array<double, 7> &tau_J_d) {
  if (status_ == MotionStatus::kRunning) throw std::logic_error("a control is already running");
  mj_forward(panda_.model(), d);
  std::array<double, 7> q;
  for (int j = 0; j < 7; ++j) q[j] = d->qpos[panda_.qadr[j]];
  controller_.reset(q.data());
  tau_J_d_ = tau_J_d;
  status_ = MotionStatus::kRunning;
  reason_.clear();
  cause_ = StopCause{};
  p_ = TorqueStep{};
  p_.period = -1;
}

void TorqueControl::end(MotionStatus status, const char *reason, StopCause cause) {
  status_ = status;
  reason_ = reason;
  cause_ = cause;
  p_.status = status;
}

const TorqueStep &TorqueControl::step(mjData *d, const double *tau) {
  if (status_ != MotionStatus::kRunning) throw std::logic_error("no control is running");
  const mjModel *m = panda_.model();
  ++p_.period;
  p_.time = d->time;
  p_.flags = 0;
  p_.status = MotionStatus::kRunning;
  std::copy(tau, tau + 7, p_.requested.begin());
  p_.coriolis = coriolis(d);
  std::array<double, 7> q, dq;
  for (int j = 0; j < 7; ++j) {
    q[j] = d->qpos[panda_.qadr[j]];
    dq[j] = d->qvel[panda_.dadr[j]];
  }

  // 1. The published torque: libfranka's ControlLoop<Torques>::spinControl against tau_J_d
  // (reference, bitwise): lowpassFilter, then limitRate, which like checkFinite refuses a
  // non-finite torque before the robot receives it.
  p_.published = p_.requested;
  if (c_.cutoff_frequency < fr::kMaxCutoffFrequency) {
    p_.flags |= kTorqueFiltered;
    for (int i = 0; i < 7; ++i)
      p_.published[i] =
          fr::lowpass(fr::kDeltaT, p_.published[i], tau_J_d_[i], c_.cutoff_frequency);
  }
  if (!finite(p_.published)) {
    p_.q = q, p_.dq = dq;
    p_.applied.fill(0.0);
    end(MotionStatus::kFault, "Commanding value is infinite or NaN.",
        StopCause{RolloutCause::kFaultNonFinite});
    return p_;
  }
  if (c_.limit_rate) {
    const std::array<double, 7> limited = fr::limit_torque(
        fr::limits(panda_.config()).torque_rate, p_.published, tau_J_d_);
    if (limited != p_.published) p_.flags |= kTorqueLimited;
    p_.published = limited;
  }
  // The robot's rate check (model), on the torque it receives: refused before it is applied.
  if (check_rate_) {
    StopCause cause;
    if (const char *error = rate_error(p_.published, tau_J_d_, &cause)) {
      p_.q = q, p_.dq = dq;
      p_.applied.fill(0.0);
      end(MotionStatus::kFault, error, cause);
      return p_;
    }
  }
  tau_J_d_ = p_.published;

  // 2. The robot applies it (model): clamped to the joints' torque limits, through each servo
  // set to output it, with any part the servo's control range cannot carry in qfrc_applied; no
  // feedforward. Gravity is the model's compensation.
  controller_.begin_tick(d, q.data());
  for (int j = 0; j < 7; ++j) {
    const double a = std::min(std::max(p_.published[j], force_lo_[j]), force_hi_[j]);
    if (a != p_.published[j]) p_.flags |= kTorqueSaturated;
    const double u = q[j] + (a + kv_[j] * dq[j]) / kp_[j];
    const double uc = std::min(std::max(u, ctrl_lo_[j]), ctrl_hi_[j]);
    d->ctrl[panda_.actuators[j]] = uc;
    // With the target clipped, the servo's force is MuJoCo's at that target, itself clamped to
    // the actuator's force range (a joint arriving at its limit fast can exceed it).
    const double servo = std::min(std::max(kp_[j] * uc - kp_[j] * q[j] - kv_[j] * dq[j],
                                           force_lo_[j]), force_hi_[j]);
    d->qfrc_applied[panda_.dadr[j]] = uc == u ? 0.0 : a - servo;
  }
  mj_step2(m, d);
  const bool reflex = controller_.after_step2(d);
  for (int j = 0; j < 7; ++j)
    p_.applied[j] = d->actuator_force[panda_.actuators[j]] + d->qfrc_applied[panda_.dadr[j]];
  p_.load = controller_.last_tick().load;
  p_.reflex_use = controller_.last_tick().reflex_use;

  // 3. The next state's position and velocity stages, so d is current.
  mj_step1(m, d);
  for (int j = 0; j < 7; ++j) {
    p_.q[j] = d->qpos[panda_.qadr[j]];
    p_.dq[j] = d->qvel[panda_.dadr[j]];
  }
  p_.time = d->time;
  if (reflex) end(MotionStatus::kReflex, "the collision reflex stopped the robot");
  return p_;
}

void TorqueControl::halt(const char *reason) {
  if (status_ != MotionStatus::kRunning) throw std::logic_error("no control is running");
  end(MotionStatus::kStopped, reason);
}

MotionStatus TorqueControl::run(mjData *d, const double *taus, int n,
                                std::vector<TorqueStep> *trace) {
  for (int k = 0; k < n && status_ == MotionStatus::kRunning; ++k) {
    step(d, taus + 7 * k);
    if (trace) trace->push_back(p_);
  }
  return status_;
}

Checkpoint TorqueControl::capture(const mjData *d) const {
  Checkpoint out;
  capture_into(d, out);
  return out;
}

void TorqueControl::capture_into(const mjData *d, Checkpoint &out) const {
  std::array<double, kExtra> x{};
  x[0] = static_cast<double>(status_);
  x[1] = static_cast<double>(p_.period);
  std::copy(tau_J_d_.begin(), tau_J_d_.end(), x.begin() + 2);
  detail::CheckpointAccess::capture(out, one_, Layout::kTorque, config_id_, d, controller_, x);
}

void TorqueControl::restore(mjData *d, const Checkpoint &checkpoint) {
  const double *x = detail::CheckpointAccess::restore(checkpoint, one_, Layout::kTorque, config_id_,
                                                      kExtra, d, controller_)
                        .data();
  status_ = static_cast<MotionStatus>(static_cast<int>(x[0]));
  std::copy(x + 2, x + 9, tau_J_d_.begin());
  reason_ = status_ == MotionStatus::kRunning ? "" : to_string(status_);
  cause_ = StopCause{};
  p_ = TorqueStep{};
  p_.period = static_cast<std::int64_t>(x[1]);
  p_.status = status_;
}

namespace fci_v5 {

int torque_only_velocity_outside(const std::array<double, 7> &dq_c,
                                 const std::array<double, 7> &dq_d,
                                 const std::array<double, 7> &ddq_d) {
  for (int j = 0; j < 7; ++j) {
    const double lo = std::min(0.0, dq_d[j]), hi = std::max(0.0, dq_d[j]);
    if (lo <= dq_c[j] && dq_c[j] <= hi) continue;  // limit_rate off
    const auto f = [&](double v) {                 // limit_rate on: 0.9.2's limitRate
      const double max = fr::kMaxJointVelocity[j];
      return fr::limit_velocity(max, -max, fr::kMaxJointAcceleration[j], fr::kMaxJointJerk[j], v,
                                dq_d[j], ddq_d[j]);
    };
    if (f(lo) <= dq_c[j] && dq_c[j] <= f(hi)) continue;
    return j;
  }
  return -1;
}

}  // namespace fci_v5

}  // namespace mj_franka
