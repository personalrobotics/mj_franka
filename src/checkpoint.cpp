#include "mj_franka/checkpoint.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>

namespace mj_franka {

namespace {
std::string hex(std::uint64_t v) {
  char s[17];
  std::snprintf(s, sizeof s, "%016llx", static_cast<unsigned long long>(v));
  return s;
}
}  // namespace

Checkpoint::Checkpoint(const PandaModel &panda, int n_extra) { shape(panda, n_extra); }

void Checkpoint::shape(const PandaModel &panda, int n_extra) {
  if (n_extra < 0) throw std::invalid_argument("a checkpoint's extra size cannot be negative");
  model_id_ = panda.model_id();
  config_id_ = panda.config_id();
  nint_ = panda.state_size();
  n_extra_ = n_extra;
  buf_.assign(static_cast<size_t>(nint_) + kStateSize + n_extra_, 0.0);
}

Checkpoint Checkpoint::capture(const PandaModel &panda, const mjData *d, const Controller &controller,
                               std::span<const double> extra) {
  Checkpoint c(panda, static_cast<int>(extra.size()));
  c.capture_into(panda, d, controller, extra);
  return c;
}

Checkpoint Checkpoint::from_state(const PandaModel &panda, std::span<const double> world,
                                 std::span<const double> controller, std::span<const double> extra) {
  if (static_cast<int>(world.size()) != panda.state_size())
    throw std::invalid_argument("world state has " + std::to_string(world.size()) +
                                " scalars; the model's has " + std::to_string(panda.state_size()));
  if (controller.size() != static_cast<size_t>(kStateSize))
    throw std::invalid_argument("controller state has " + std::to_string(controller.size()) +
                                " scalars, not " + std::to_string(kStateSize));
  Checkpoint c(panda, static_cast<int>(extra.size()));
  std::copy(world.begin(), world.end(), c.buf_.begin());
  std::copy(controller.begin(), controller.end(), c.buf_.begin() + c.nint_);
  std::copy(extra.begin(), extra.end(), c.buf_.begin() + c.nint_ + kStateSize);
  return c;
}

void Checkpoint::capture_into(const PandaModel &panda, const mjData *d, const Controller &controller,
                              std::span<const double> extra) {
  if (!compatible(panda) || n_extra_ != static_cast<int>(extra.size()) || buf_.empty())
    shape(panda, static_cast<int>(extra.size()));
  assign_state(panda, d, controller);
  std::copy(extra.begin(), extra.end(), buf_.begin() + nint_ + kStateSize);
}

void Checkpoint::assign_state(const PandaModel &panda, const mjData *d, const Controller &controller) {
  check(panda);
  mj_getState(panda.model(), d, buf_.data(), mjSTATE_INTEGRATION);
  controller.save(buf_.data() + nint_);
}

void restore_state(const PandaModel &panda, mjData *d, Controller &controller, const double *world,
                   const double *block) {
  const mjModel *m = panda.model();
  mj_resetData(m, d);
  mj_setState(m, d, world, mjSTATE_INTEGRATION);
  mj_forward(m, d);
  controller.restore(block);
}

void Checkpoint::restore(const PandaModel &panda, mjData *d, Controller &controller) const {
  check(panda);
  restore_state(panda, d, controller, buf_.data(), buf_.data() + nint_);
}

bool Checkpoint::compatible(const PandaModel &panda) const {
  return !buf_.empty() && model_id_ == panda.model_id() && config_id_ == panda.config_id() &&
         nint_ == panda.state_size();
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

bool Checkpoint::operator==(const Checkpoint &o) const {
  return model_id_ == o.model_id_ && config_id_ == o.config_id_ && nint_ == o.nint_ &&
         n_extra_ == o.n_extra_ && buf_.size() == o.buf_.size() &&
         std::memcmp(buf_.data(), o.buf_.data(), buf_.size() * sizeof(double)) == 0;
}

}  // namespace mj_franka
