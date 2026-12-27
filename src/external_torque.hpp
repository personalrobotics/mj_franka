// A motion generator's external torque (docs/motion.md, "With an external torque"; issue #97):
// the torque law's stream of a Motion or CartesianMotion run with libfranka's
// control(torque_callback, motion_callback). Internal to the library; not installed.
//
// The law is asked for its torque on the period's observation; libfranka's
// ControlLoop::spinControl (0.9.2) or createControlCommand (0.21.3), whose arithmetic is the same,
// filters and rate-limits it against the last published torque (tau_J_d); the robot (model)
// checks its rate and applies it for one physics step with the model's gravity compensation and
// no internal controller, by a TorqueControl whose filter, limiter and own rate check are off (the
// torque it receives is applied as it is; the motion runs the plant's rate check itself, after
// the generator's checks), then the collision reflex. That TorqueControl is the one the FCI
// shim applies a client's published torque with (python/mj_franka/fci.py), so the native and the
// served paths apply a torque with the same code.
#pragma once

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>

#include "checkpoint_access.hpp"
#include "franka_rate.hpp"
#include "mj_franka/checkpoint.hpp"
#include "mj_franka/motion.hpp"
#include "mj_franka/torque.hpp"
#include "mj_franka/torque_law.hpp"
#include "panda_kinematics.hpp"

namespace mj_franka {

class ExternalTorque {
 public:
  // Doubles of state in a checkpoint's extra block, after the plant's own.
  static constexpr int kExtra = 7 + 7 + 13 + 2 * kMaxTargetWidth + 2;
  // The plant's checkpoint extra (TorqueControl's: status, period, tau_J_d).
  static constexpr int kPlantExtra = 2 + 7;

  ExternalTorque(const PandaModel &panda, TorqueLaw &law, const TorqueConfig &torque,
                 bool add_coriolis, const std::array<double, 16> &F_T_NE,
                 const std::array<double, 16> &NE_T_EE)
      : law_(law), torque_(torque), add_coriolis_(add_coriolis), F_T_NE_(F_T_NE),
        NE_T_EE_(NE_T_EE),
        plant_(panda, TorqueConfig{false, franka_rate::kMaxCutoffFrequency}, false),
        limits_(franka_rate::limits(panda.config())), width_(law.target_width()),
        law_size_(std::max(law.state_size(), 0)), law_id_(law_size_ ? law.state_id() : 0) {
    if (width_ < 1 || width_ > kMaxTargetWidth)
      throw std::invalid_argument("a law's target width must be 1 to " +
                                  std::to_string(kMaxTargetWidth));
    if (law_size_ && !law_id_)
      throw std::invalid_argument("a law that declares state (state_size " +
                                  std::to_string(law_size_) +
                                  ") needs a state_id other than 0 (docs/outcomes.md)");
    if (!franka_rate::is_homogeneous(F_T_NE) || !franka_rate::is_homogeneous(NE_T_EE))
      throw std::invalid_argument("F_T_NE and NE_T_EE must be homogeneous transforms");
    F_T_EE_ = panda_kinematics::to_array(panda_kinematics::from_array(F_T_NE) *
                                         panda_kinematics::from_array(NE_T_EE));
  }

  TorqueLaw &law() { return law_; }
  int width() const { return width_; }
  // The law block of this stream's checkpoints: the law's declared state size (an undeclared law
  // has none) and its state_id, as the law gave them at construction.
  int law_size() const { return law_size_; }
  std::uint64_t law_id() const { return law_id_; }
  bool control_first() const { return limits_.control_first; }
  const std::array<double, 7> &tau_J_d() const { return tau_J_d_; }

  // The motion's start: the plant starts at d's state (d made current), no torque published yet.
  void start(mjData *d) {
    plant_.start(d);
    tau_J_d_.fill(0.0), applied_.fill(0.0), load_.fill(0.0);
    last_target_.fill(0.0), rest_.fill(0.0);
    sent_ = resting_ = false;
  }

  // What the law sees as the period begins: d's state (current), the robot model's kinematics
  // under the end effector, Coriolis, the desired state the robot reports, the last published and
  // applied torques and the reflex's load estimate from the last period.
  TorqueObservation observe(const mjData *d, std::int64_t period, const std::array<double, 7> &q_d,
                            const std::array<double, 7> &dq_d,
                            const std::array<double, 16> &O_T_EE_d) const {
    namespace pk = panda_kinematics;
    const PandaModel &p = plant_.panda();
    TorqueObservation o;
    o.time = d->time;
    o.period_steps = period == 0 ? 0 : 1;
    for (int j = 0; j < 7; ++j) {
      o.q[j] = d->qpos[p.qadr[j]];
      o.dq[j] = d->qvel[p.dadr[j]];
    }
    pk::Pose pose;
    const Eigen::Matrix<double, 6, 7> J = pk::jacobian(o.q, pk::from_array(F_T_EE_), &pose);
    o.O_T_EE = pk::to_array(pose);
    Eigen::Map<Eigen::Matrix<double, 6, 7>>(o.O_J_EE.data()) = J;
    o.coriolis = plant_.coriolis(d);
    o.tau_J = applied_;
    o.tau_J_d = tau_J_d_;
    std::copy(load_.begin(), load_.begin() + 7, o.tau_ext.begin());
    std::copy(load_.begin() + 7, load_.end(), o.wrench_ext.begin());
    o.F_T_NE = F_T_NE_, o.NE_T_EE = NE_T_EE_;
    o.q_d = q_d, o.dq_d = dq_d, o.O_T_EE_d = O_T_EE_d;
    return o;
  }

  // The robot's end effector pose of joints q (the observation's kinematics).
  std::array<double, 16> forward(const std::array<double, 7> &q) const {
    namespace pk = panda_kinematics;
    return pk::to_array(pk::forward(q, pk::from_array(F_T_EE_)));
  }

  // The control callback and libfranka's torque path for one period: the law's torque for target
  // (from stop() on, the rest target, set once from the period it starts in), plus Coriolis if
  // configured, through the filter and the rate limiter against tau_J_d. Writes the task,
  // requested and published torques and the Coriolis; adds the torque flags. Returns false for a
  // non-finite torque, which libfranka refuses (checkFinite) before sending anything.
  bool publish(const TorqueObservation &o, const double *target, bool stopping,
               std::array<double, 7> &task, std::array<double, 7> &requested,
               std::array<double, 7> &published, std::array<double, 7> &coriolis,
               std::uint32_t &flags) {
    namespace fr = franka_rate;
    if (stopping && !resting_) {
      law_.rest_target(o, sent_ ? last_target_.data() : nullptr, rest_.data());
      resting_ = true;
    }
    if (!stopping) {
      std::copy(target, target + width_, last_target_.begin());
      sent_ = true;
    }
    const double *t = stopping ? rest_.data() : last_target_.data();
    task.fill(0.0);
    law_.torque(o, t, task.data());
    coriolis = o.coriolis;
    for (int j = 0; j < 7; ++j) requested[j] = add_coriolis_ ? task[j] + o.coriolis[j] : task[j];
    published = requested;
    if (torque_.cutoff_frequency < fr::kMaxCutoffFrequency) {
      flags |= kMotionTorqueFiltered;
      for (int i = 0; i < 7; ++i)
        published[i] = fr::lowpass(fr::kDeltaT, published[i], tau_J_d_[i], torque_.cutoff_frequency);
    }
    for (double x : published)
      if (!std::isfinite(x)) return false;
    if (torque_.limit_rate) {
      const std::array<double, 7> limited =
          fr::limit_torque(limits_.torque_rate, published, tau_J_d_);
      if (limited != published) flags |= kMotionTorqueLimited;
      published = limited;
    }
    return true;
  }

  // The robot's torque rate check (model, #97 A4): the plant's (TorqueControl::rate_error),
  // against the last published torque, which the plant holds as this stream does.
  // A failing check is recorded in cause, if given.
  const char *rate_error(const std::array<double, 7> &published, StopCause *cause = nullptr) const {
    return plant_.rate_error(published, plant_.tau_J_d(), cause);
  }

  // The robot applies the published torque for one physics step (and the reflex), leaving d
  // current. Writes the applied torque and the measured joints. Returns whether the reflex fired.
  bool apply(mjData *d, const std::array<double, 7> &published, std::array<double, 7> &applied,
             std::array<double, 7> &q, std::array<double, 7> &dq) {
    tau_J_d_ = published;
    const TorqueStep &r = plant_.step(d, published.data());
    applied_ = r.applied, load_ = r.load;
    applied = r.applied, q = r.q, dq = r.dq;
    return plant_.status() == MotionStatus::kReflex;
  }

  // The checkpoint, of the motion's layout and configuration: the plant's world and reflex, then
  // its control block: the plant's (status, period, tau_J_d), this stream's state, then the
  // motion's (more); then the law's block (TorqueLaw::save_state), if it declares state. one must
  // be the motion's one-period model: the plant's identity.
  Checkpoint capture(const PandaModel &one, Layout layout, std::uint64_t config_id,
                     const mjData *d, const double *more, int n_more) const {
    Checkpoint out;
    capture_into(one, layout, config_id, d, more, n_more, out);
    return out;
  }
  // The same into out, reusing its buffer (and the plant's scratch checkpoint): no allocation
  // once both have their shapes.
  void capture_into(const PandaModel &one, Layout layout, std::uint64_t config_id,
                    const mjData *d, const double *more, int n_more, Checkpoint &out) const {
    plant_.capture_into(d, plant_cp_);
    if (n_more < 0 || kPlantExtra + kExtra + n_more > kMaxControl)
      throw std::invalid_argument("a motion's checkpoint block is too large");
    std::array<double, kMaxControl> x;
    double *o = std::copy(plant_cp_.control().begin(), plant_cp_.control().end(), x.data());
    o = std::copy(tau_J_d_.begin(), tau_J_d_.end(), o);
    o = std::copy(applied_.begin(), applied_.end(), o);
    o = std::copy(load_.begin(), load_.end(), o);
    o = std::copy(last_target_.begin(), last_target_.end(), o);
    o = std::copy(rest_.begin(), rest_.end(), o);
    *o++ = sent_ ? 1.0 : 0.0;
    *o++ = resting_ ? 1.0 : 0.0;
    o = std::copy(more, more + n_more, o);
    detail::CheckpointAccess::compose_into(out, one, layout, config_id, plant_cp_.world(),
                                           plant_cp_.controller(),
                                           {x.data(), size_t(o - x.data())}, law_size_, law_id_);
    if (law_size_) law_.save_state(detail::CheckpointAccess::law(out).data());
  }

  // Restores the plant, this stream and the law's state from a checkpoint capture() made, after
  // checking its identity (with the law block's); returns the motion's part of the control block.
  // Reuses the plant's scratch checkpoint: no allocation once it has its shape.
  const double *restore(const PandaModel &one, Layout layout, std::uint64_t config_id, mjData *d,
                        const Checkpoint &c, int n_more) {
    c.check(one, layout, config_id, law_size_, law_id_);
    if (c.control_size() != kPlantExtra + kExtra + n_more)
      throw std::invalid_argument(std::string("the ") + to_string(layout) +
                                  " checkpoint's control block has the wrong size");
    const std::span<const double> e = c.control();
    detail::CheckpointAccess::compose_into(plant_cp_, one, Layout::kTorque,
                                           detail::CheckpointAccess::config_id(plant_), c.world(),
                                           c.controller(), e.subspan(0, kPlantExtra));
    plant_.restore(d, plant_cp_);
    const double *x = e.data() + kPlantExtra;
    std::copy(x, x + 7, tau_J_d_.begin()), x += 7;
    std::copy(x, x + 7, applied_.begin()), x += 7;
    std::copy(x, x + 13, load_.begin()), x += 13;
    std::copy(x, x + kMaxTargetWidth, last_target_.begin()), x += kMaxTargetWidth;
    std::copy(x, x + kMaxTargetWidth, rest_.begin()), x += kMaxTargetWidth;
    sent_ = *x++ != 0.0;
    resting_ = *x++ != 0.0;
    if (law_size_) law_.restore_state(c.law().data());
    return x;
  }

  // The reflex's load at the last applied period (tau_ext, then the wrench).
  const std::array<double, 13> &load() const { return load_; }

 private:
  TorqueLaw &law_;
  TorqueConfig torque_;
  bool add_coriolis_;
  std::array<double, 16> F_T_NE_, NE_T_EE_, F_T_EE_{};
  TorqueControl plant_;
  const franka_rate::Limits &limits_;
  int width_;
  int law_size_;
  std::uint64_t law_id_;

  std::array<double, 7> tau_J_d_{}, applied_{};
  std::array<double, 13> load_{};
  std::array<double, kMaxTargetWidth> last_target_{}, rest_{};
  bool sent_ = false, resting_ = false;
  // The largest control block a motion's checkpoint has (CartesianMotion with an external torque:
  // 221), and the plant's checkpoint, reused by capture_into and restore.
  static constexpr int kMaxControl = 256;
  mutable Checkpoint plant_cp_;
};

}  // namespace mj_franka
