#include "mj_franka/checkpoint.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#include "checkpoint_access.hpp"
#include "test_plants.hpp"
#include "mj_franka/cartesian_motion.hpp"
#include "mj_franka/joint_impedance.hpp"
#include "mj_franka/torque.hpp"

namespace mj_franka {

namespace {

std::string hex(std::uint64_t v) {
  char s[17];
  std::snprintf(s, sizeof s, "%016llx", static_cast<unsigned long long>(v));
  return s;
}

// The control block's size of each layout (docs/rollout.md). The external-torque motions' blocks
// are the plant's (9), the torque stream's (93), then the motion's own.
constexpr int kTickControl = 1, kTorqueControl = 9, kStream = 93;

// Where a layout's control block holds the writing control's MotionStatus.
int status_offset(Layout l) {
  switch (l) {
    case Layout::kMotion:
    case Layout::kCartesianMotionExternal:
      return kTorqueControl + kStream;
    default:
      return 0;
  }
}

}  // namespace

const char *to_string(RolloutStatus s) {
  switch (s) {
    case RolloutStatus::kComplete: return "complete";
    case RolloutStatus::kFinished: return "finished";
    case RolloutStatus::kReflex: return "reflex";
    case RolloutStatus::kLimit: return "limit";
    case RolloutStatus::kJudge: return "judge";
    case RolloutStatus::kStopForce: return "stop_force";
    case RolloutStatus::kFault: return "fault";
    case RolloutStatus::kJudgeStep: return "judge_step";
  }
  return "unknown";
}

const char *to_string(Layout l) {
  switch (l) {
    case Layout::kTick: return "tick";
    case Layout::kTorque: return "torque";
    case Layout::kJointImpedance: return "joint_impedance";
    case Layout::kMotion: return "motion";
    case Layout::kCartesianMotion: return "cartesian_motion";
    case Layout::kCartesianMotionExternal: return "cartesian_motion_external";
    case Layout::kMotionJointImpedance: return "motion_joint_impedance";
  }
  return "unknown";
}

RolloutStatus rollout_status(MotionStatus s) {
  switch (s) {
    case MotionStatus::kRunning: return RolloutStatus::kComplete;
    case MotionStatus::kFinished: return RolloutStatus::kFinished;
    case MotionStatus::kStopped: return RolloutStatus::kStopForce;
    case MotionStatus::kReflex: return RolloutStatus::kReflex;
    case MotionStatus::kIdle:
    case MotionStatus::kFault: return RolloutStatus::kFault;
  }
  return RolloutStatus::kFault;
}

std::uint64_t torque_config_id(const TorqueConfig &torque, bool check_rate) {
  return ConfigHash().add(int(Layout::kTorque)).add(torque.limit_rate).add(torque.cutoff_frequency)
      .add(check_rate).value();
}

std::uint64_t motion_config_id(const MotionConfig &c) {
  ConfigHash h;
  h.add(int(Layout::kMotion)).add(c.type).add(c.controller).add(c.limit_rate)
      .add(c.cutoff_frequency).add(c.rest_velocity).add(c.max_stop_periods).add(c.external_torque)
      .add(c.torque.limit_rate).add(c.torque.cutoff_frequency).add(c.add_coriolis).add(c.F_T_NE)
      .add(c.NE_T_EE).add(c.cartesian_stiffness).add(c.EE_T_K);
  return h.value();
}

std::uint64_t cartesian_config_id(const CartesianConfig &c) {
  ConfigHash h;
  h.add(int(Layout::kCartesianMotion)).add(c.type).add(c.controller).add(c.limit_rate)
      .add(c.cutoff_frequency).add(c.rest_velocity).add(c.stop_deceleration)
      .add(c.max_stop_periods).add(c.F_T_NE).add(c.NE_T_EE).add(c.external_torque)
      .add(c.torque.limit_rate).add(c.torque.cutoff_frequency).add(c.add_coriolis)
      .add(c.cartesian_stiffness).add(c.EE_T_K);
  return h.value();
}

Checkpoint::Checkpoint(const PandaModel &panda, int n_extra) {
  shape(panda, Layout::kTick, 0, kTickControl, n_extra);
}

void Checkpoint::shape(const PandaModel &panda, Layout layout, std::uint64_t control_config_id,
                       int n_control, int n_extra, int n_law, std::uint64_t law_id) {
  if (n_extra < 0) throw std::invalid_argument("a checkpoint's extra size cannot be negative");
  if (n_law < 0) throw std::invalid_argument("a checkpoint's law size cannot be negative");
  model_id_ = panda.model_id();
  config_id_ = panda.config_id();
  layout_ = layout;
  control_config_id_ = control_config_id;
  law_id_ = n_law ? law_id : 0;
  nint_ = panda.state_size();
  n_control_ = n_control;
  n_law_ = n_law;
  n_extra_ = n_extra;
  buf_.assign(static_cast<size_t>(nint_) + kStateSize + n_control_ + n_law_ + n_extra_, 0.0);
}

RolloutStatus Checkpoint::status() const {
  if (buf_.empty() || n_control_ == 0) return RolloutStatus::kComplete;
  const double x = control()[status_offset(layout_)];
  if (layout_ == Layout::kTick) return static_cast<RolloutStatus>(static_cast<int>(x));
  return rollout_status(static_cast<MotionStatus>(static_cast<int>(x)));
}

Checkpoint Checkpoint::capture(const PandaModel &panda, const mjData *d, const Controller &controller,
                               std::span<const double> extra) {
  Checkpoint c(panda, static_cast<int>(extra.size()));
  c.capture_into(panda, d, controller, extra);
  return c;
}

Checkpoint Checkpoint::from_state(const PandaModel &panda, std::span<const double> world,
                                 std::span<const double> controller, std::span<const double> extra) {
  const double status = 0;  // complete: 0.4's arrays carry none
  return detail::CheckpointAccess::compose(panda, Layout::kTick, 0, world, controller, {&status, 1},
                                           extra);
}

void Checkpoint::capture_into(const PandaModel &panda, const mjData *d, const Controller &controller,
                              std::span<const double> extra) {
  const double status = static_cast<double>(
      controller.stopped() ? RolloutStatus::kReflex : RolloutStatus::kComplete);
  detail::CheckpointAccess::capture(*this, panda, Layout::kTick, 0, d, controller, {&status, 1},
                                    extra);
}

void Checkpoint::assign_state(const PandaModel &panda, const mjData *d, const Controller &controller) {
  check(panda, Layout::kTick, 0);
  mj_getState(panda.model(), d, buf_.data(), mjSTATE_INTEGRATION);
  controller.save(buf_.data() + nint_);
  control_mut()[0] = static_cast<double>(RolloutStatus::kComplete);
}

void restore_state(const PandaModel &panda, mjData *d, Controller &controller, const double *world,
                   const double *block) {
  const mjModel *m = panda.model();
#ifdef MJF_TEST_PLANTS
  namespace tp = test_plants;
  std::vector<double> warm;  // the warmstart d held
  if (tp::defect == tp::kRestoreKeepWarmstart)
    warm.assign(d->qacc_warmstart, d->qacc_warmstart + m->nv);
#endif
  mj_resetData(m, d);
  mj_setState(m, d, world, mjSTATE_INTEGRATION);
#ifdef MJF_TEST_PLANTS
  if (tp::defect == tp::kRestoreFlipByte) reinterpret_cast<unsigned char *>(d->qvel)[0] ^= 1;
  if (tp::defect == tp::kRestoreKeepWarmstart)
    std::copy(warm.begin(), warm.end(), d->qacc_warmstart);
#endif
  mj_forward(m, d);
  controller.restore(block);
}

void Checkpoint::restore(const PandaModel &panda, mjData *d, Controller &controller) const {
  detail::CheckpointAccess::restore(*this, panda, Layout::kTick, 0, kTickControl, d, controller);
}

bool Checkpoint::compatible(const PandaModel &panda) const {
  return !buf_.empty() && model_id_ == panda.model_id() && config_id_ == panda.config_id() &&
         nint_ == panda.state_size();
}

bool Checkpoint::compatible(const PandaModel &panda, Layout layout,
                            std::uint64_t control_config_id) const {
  return compatible(panda, layout, control_config_id, 0, 0);
}

bool Checkpoint::compatible(const PandaModel &panda, Layout layout, std::uint64_t control_config_id,
                            int law_size, std::uint64_t law_id) const {
  return compatible(panda) && layout_ == layout && control_config_id_ == control_config_id &&
         n_law_ == law_size && law_id_ == (law_size ? law_id : 0);
}

void Checkpoint::check(const PandaModel &panda) const {
  if (buf_.empty()) throw std::invalid_argument("the checkpoint is empty");
  if (model_id_ != panda.model_id())
    throw std::invalid_argument("the checkpoint is of another model (model_id " + hex(model_id_) +
                                ", this model " + hex(panda.model_id()) + ")");
  if (config_id_ != panda.config_id())
    throw std::invalid_argument("the checkpoint is of another controller configuration (config_id " +
                                hex(config_id_) + ", this configuration " + hex(panda.config_id()) +
                                ")");
  if (nint_ != panda.state_size())
    throw std::invalid_argument("the checkpoint's world state size does not match the model");
}

void Checkpoint::check(const PandaModel &panda, Layout layout,
                       std::uint64_t control_config_id) const {
  check(panda, layout, control_config_id, 0, 0);
}

void Checkpoint::check(const PandaModel &panda, Layout layout, std::uint64_t control_config_id,
                       int law_size, std::uint64_t law_id) const {
  if (!buf_.empty() && layout_ != layout)
    throw std::invalid_argument(std::string("the checkpoint is a ") + to_string(layout_) +
                                " checkpoint, not a " + to_string(layout) + " one" +
                                (layout == Layout::kTick ? "; restore it through its control" : ""));
  check(panda);
  if (control_config_id_ != control_config_id)
    throw std::invalid_argument(std::string("the checkpoint is of another ") + to_string(layout) +
                                " control configuration (control_config_id " +
                                hex(control_config_id_) + ", this control " +
                                hex(control_config_id) + ")");
  if (law_size == 0) law_id = 0;
  if (n_law_ != law_size || law_id_ != law_id) {
    const auto block = [](int n, std::uint64_t id) {
      return n ? std::to_string(n) + " doubles, law_id " + hex(id) : std::string("none");
    };
    throw std::invalid_argument("the checkpoint's law state is another law's (its law block: " +
                                block(n_law_, law_id_) + "; this control's law: " +
                                block(law_size, law_id) + "; docs/outcomes.md)");
  }
}

bool Checkpoint::operator==(const Checkpoint &o) const {
  return model_id_ == o.model_id_ && config_id_ == o.config_id_ && layout_ == o.layout_ &&
         control_config_id_ == o.control_config_id_ && law_id_ == o.law_id_ && nint_ == o.nint_ &&
         n_control_ == o.n_control_ && n_law_ == o.n_law_ && n_extra_ == o.n_extra_ &&
         buf_.size() == o.buf_.size() &&
         std::memcmp(buf_.data(), o.buf_.data(), buf_.size() * sizeof(double)) == 0;
}

namespace detail {

void CheckpointAccess::capture(Checkpoint &out, const PandaModel &panda, Layout layout,
                               std::uint64_t control_config_id, const mjData *d,
                               const Controller &controller, std::span<const double> control,
                               std::span<const double> extra) {
  if (!out.compatible(panda, layout, control_config_id) ||
      out.n_control_ != static_cast<int>(control.size()) ||
      out.n_extra_ != static_cast<int>(extra.size()))
    out.shape(panda, layout, control_config_id, static_cast<int>(control.size()),
              static_cast<int>(extra.size()));
  mj_getState(panda.model(), d, out.buf_.data(), mjSTATE_INTEGRATION);
  controller.save(out.buf_.data() + out.nint_);
  std::copy(control.begin(), control.end(), out.control_mut().begin());
  std::copy(extra.begin(), extra.end(), out.extra().begin());
}

void CheckpointAccess::compose_into(Checkpoint &out, const PandaModel &panda, Layout layout,
                                    std::uint64_t control_config_id,
                                    std::span<const double> world,
                                    std::span<const double> controller,
                                    std::span<const double> control, int law_size,
                                    std::uint64_t law_id) {
  if (static_cast<int>(world.size()) != panda.state_size() ||
      controller.size() != static_cast<size_t>(kStateSize))
    throw std::invalid_argument("a checkpoint's world or controller block has the wrong size");
  if (!out.compatible(panda, layout, control_config_id, law_size, law_id) ||
      out.n_control_ != static_cast<int>(control.size()) || out.n_extra_ != 0)
    out.shape(panda, layout, control_config_id, static_cast<int>(control.size()), 0, law_size,
              law_id);
  std::copy(world.begin(), world.end(), out.buf_.begin());
  std::copy(controller.begin(), controller.end(), out.buf_.begin() + out.nint_);
  std::copy(control.begin(), control.end(), out.control_mut().begin());
}

Checkpoint CheckpointAccess::compose(const PandaModel &panda, Layout layout,
                                     std::uint64_t control_config_id, std::span<const double> world,
                                     std::span<const double> controller,
                                     std::span<const double> control,
                                     std::span<const double> extra, std::span<const double> law,
                                     std::uint64_t law_id) {
  if (static_cast<int>(world.size()) != panda.state_size())
    throw std::invalid_argument("world state has " + std::to_string(world.size()) +
                                " scalars; the model's has " + std::to_string(panda.state_size()));
  if (controller.size() != static_cast<size_t>(kStateSize))
    throw std::invalid_argument("controller state has " + std::to_string(controller.size()) +
                                " scalars, not " + std::to_string(kStateSize));
  Checkpoint c;
  c.shape(panda, layout, control_config_id, static_cast<int>(control.size()),
          static_cast<int>(extra.size()), static_cast<int>(law.size()), law_id);
  std::copy(world.begin(), world.end(), c.buf_.begin());
  std::copy(controller.begin(), controller.end(), c.buf_.begin() + c.nint_);
  std::copy(control.begin(), control.end(), c.control_mut().begin());
  std::copy(law.begin(), law.end(), c.law_mut().begin());
  std::copy(extra.begin(), extra.end(), c.extra().begin());
  return c;
}

std::span<const double> CheckpointAccess::restore(const Checkpoint &c, const PandaModel &panda,
                                                  Layout layout, std::uint64_t control_config_id,
                                                  int control_size, mjData *d,
                                                  Controller &controller) {
  c.check(panda, layout, control_config_id);
  if (c.n_control_ != control_size)
    throw std::invalid_argument(std::string("the ") + to_string(layout) +
                                " checkpoint's control block has " +
                                std::to_string(c.n_control_) + " scalars, not " +
                                std::to_string(control_size));
  restore_state(panda, d, controller, c.buf_.data(), c.buf_.data() + c.nint_);
  return c.control();
}

std::span<double> CheckpointAccess::law(Checkpoint &c) { return c.law_mut(); }

void CheckpointAccess::set_status(Checkpoint &c, RolloutStatus s) {
  c.control_mut()[0] = static_cast<double>(s);
}

std::uint64_t CheckpointAccess::config_id(const TorqueControl &t) { return t.config_id_; }
const PandaModel &CheckpointAccess::one(const TorqueControl &t) { return t.one_; }
const PandaModel &CheckpointAccess::one(const JointImpedance &j) { return j.one_; }
const PandaModel &CheckpointAccess::one(const Motion &m) { return m.one_; }
const PandaModel &CheckpointAccess::one(const CartesianMotion &m) { return m.one_; }

void CheckpointAccess::copy_extra(const Checkpoint &from, Checkpoint &to) {
  std::copy(from.extra().begin(), from.extra().end(), to.extra().begin());
}

}  // namespace detail

}  // namespace mj_franka
