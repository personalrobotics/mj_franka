// The internal joint impedance controller driven by a desired state, compiled with this library's
// flags (-ffp-contract=off, no fast-math): see joint_impedance.hpp.
#include "mj_franka/joint_impedance.hpp"

#include <cmath>
#include <stdexcept>

#include "checkpoint_access.hpp"
#include "joint_impedance.hpp"

namespace mj_franka {

namespace {

// The control's state in a checkpoint: status and period.
constexpr int kExtra = 2;

}  // namespace

JointImpedance::JointImpedance(const PandaModel &panda)
    : panda_(panda),
      one_(panda.model(), one_period(panda)),
      controller_(one_) {
  // The reflex's reason is a literal shorter than this: a batch kernel's worker then never
  // allocates on the reflex.
  reason_.reserve(128);
  servo_gains(panda, stiffness_, damping_);
}

void JointImpedance::start(mjData *d) {
  if (status_ == MotionStatus::kRunning) throw std::logic_error("a control is already running");
  mj_forward(panda_.model(), d);
  std::array<double, 7> q;
  for (int j = 0; j < 7; ++j) q[j] = d->qpos[panda_.qadr[j]];
  controller_.reset(q.data());
  status_ = MotionStatus::kRunning;
  reason_.clear();
  cause_ = StopCause{};
  p_ = JointImpedanceStep{};
  p_.period = -1;
}

void JointImpedance::end(MotionStatus status, const char *reason, StopCause cause) {
  status_ = status;
  reason_ = reason;
  cause_ = cause;
  p_.status = status;
}

void JointImpedance::halt(const char *reason) {
  if (status_ != MotionStatus::kRunning) throw std::logic_error("no control is running");
  end(MotionStatus::kStopped, reason);
}

const JointImpedanceStep &JointImpedance::step(mjData *d, const double *q_d, const double *dq_d) {
  if (status_ != MotionStatus::kRunning) throw std::logic_error("no control is running");
  ++p_.period;
  p_.time = d->time;
  p_.status = MotionStatus::kRunning;
  for (int j = 0; j < 7; ++j) {
    p_.q_d[j] = q_d[j];
    p_.dq_d[j] = dq_d[j];
  }
  for (int j = 0; j < 7; ++j) {
    if (!std::isfinite(p_.q_d[j]) || !std::isfinite(p_.dq_d[j])) {
      for (int i = 0; i < 7; ++i) {
        p_.q[i] = d->qpos[panda_.qadr[i]];
        p_.dq[i] = d->qvel[panda_.dadr[i]];
      }
      p_.tau.fill(0.0);
      end(MotionStatus::kFault, "the desired state is infinite or NaN",
          StopCause{RolloutCause::kFaultNonFinite, j,
                    std::isfinite(p_.q_d[j]) ? p_.dq_d[j] : p_.q_d[j]});
      return p_;
    }
  }

  // The same sequence as Motion's step 4 (impedance_step): the servo's target, then one physics
  // step with the feedforward, then the reflex. d is current, so the position and velocity stages
  // that impedance_step runs first are already done; begin_tick writes only ctrl, which they do
  // not read. Then the next state's stages, so that d is current again.
  const mjModel *m = one_.model();
  std::array<double, 7> ref;
  for (int j = 0; j < 7; ++j) ref[j] = p_.q_d[j] + damping_[j] / stiffness_[j] * p_.dq_d[j];
  controller_.begin_tick(d, ref.data());
  controller_.after_step1(d);
  mj_step2(m, d);
  const bool reflex = controller_.after_step2(d);
  for (int j = 0; j < 7; ++j)
    p_.tau[j] = d->actuator_force[one_.actuators[j]] + d->qfrc_applied[one_.dadr[j]];
  p_.load = controller_.last_tick().load;
  p_.reflex_use = controller_.last_tick().reflex_use;
  mj_step1(m, d);
  for (int j = 0; j < 7; ++j) {
    p_.q[j] = d->qpos[one_.qadr[j]];
    p_.dq[j] = d->qvel[one_.dadr[j]];
  }
  p_.time = d->time;
  if (reflex) end(MotionStatus::kReflex, "the collision reflex stopped the robot");
  return p_;
}

Checkpoint JointImpedance::capture(const mjData *d) const {
  Checkpoint out;
  capture_into(d, out);
  return out;
}

void JointImpedance::capture_into(const mjData *d, Checkpoint &out) const {
  const std::array<double, kExtra> x{static_cast<double>(status_),
                                     static_cast<double>(p_.period)};
  detail::CheckpointAccess::capture(out, one_, Layout::kJointImpedance, 0, d, controller_, x);
}

void JointImpedance::restore(mjData *d, const Checkpoint &checkpoint) {
  const double *x = detail::CheckpointAccess::restore(checkpoint, one_, Layout::kJointImpedance, 0,
                                                      kExtra, d, controller_)
                        .data();
  status_ = static_cast<MotionStatus>(static_cast<int>(x[0]));
  reason_ = status_ == MotionStatus::kRunning ? "" : to_string(status_);
  cause_ = StopCause{};
  p_ = JointImpedanceStep{};
  p_.period = static_cast<std::int64_t>(x[1]);
  p_.status = status_;
}

}  // namespace mj_franka
