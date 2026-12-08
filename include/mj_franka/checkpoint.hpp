// A checkpoint at a tick boundary: the world, the controller and the caller's command generator,
// composed so that restoring it and continuing is bitwise the uninterrupted run (docs/api.md,
// docs/contract.md).
//
// Layout, one contiguous buffer: [world: mjSTATE_INTEGRATION | controller: kStateSize | extra].
// The world part includes the constraint solver's warmstart. extra is the caller's own state (a
// command generator's, such as assembly's commanded TCP pose); the library carries it untouched.
//
// A checkpoint records the identity of the PandaModel it came from (PandaModel::model_id and
// config_id) and restores only into one with the same identity: the same compiled model and the
// same controller configuration. It owns its bytes; restore() reads them only, so one checkpoint
// can be restored by many workers at once, and as often as needed.
#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include "mj_franka/controller.hpp"

namespace mj_franka {

// The contract's restore composition from raw buffers, unchecked: mj_resetData,
// mj_setState(world, mjSTATE_INTEGRATION), mj_forward, then controller.restore(block).
void restore_state(const PandaModel &panda, mjData *d, Controller &controller, const double *world,
                   const double *block);

class Checkpoint {
 public:
  Checkpoint() = default;
  // An empty checkpoint of panda's shape with n_extra caller scalars (all zero): a buffer for
  // capture_into or a pool's children.
  Checkpoint(const PandaModel &panda, int n_extra);

  // The state of d and controller now, at a tick boundary, with the caller's extra block.
  static Checkpoint capture(const PandaModel &panda, const mjData *d, const Controller &controller,
                            std::span<const double> extra = {});
  // A checkpoint of panda's shape from raw blocks: world (state_size() scalars, mjSTATE_INTEGRATION),
  // controller (kStateSize, Controller::save's layout) and extra. Throws std::invalid_argument on
  // a size mismatch. Nothing checks that the blocks came from panda's model: that is the caller's.
  static Checkpoint from_state(const PandaModel &panda, std::span<const double> world,
                               std::span<const double> controller,
                               std::span<const double> extra = {});
  // The same into this checkpoint, reusing its buffer: allocates nothing when it already has
  // panda's shape and extra's size.
  void capture_into(const PandaModel &panda, const mjData *d, const Controller &controller,
                    std::span<const double> extra = {});
  // Restore d and controller (the contract's composition: mj_resetData, mj_setState, mj_forward,
  // then the controller block). Throws std::invalid_argument if panda is not compatible.
  void restore(const PandaModel &panda, mjData *d, Controller &controller) const;

  // Throws std::invalid_argument, naming what differs, unless this checkpoint restores into panda.
  void check(const PandaModel &panda) const;
  bool compatible(const PandaModel &panda) const;

  std::uint64_t model_id() const { return model_id_; }
  std::uint64_t config_id() const { return config_id_; }
  bool empty() const { return buf_.empty(); }
  int world_size() const { return nint_; }
  int extra_size() const { return n_extra_; }
  std::span<const double> world() const { return {buf_.data(), size_t(nint_)}; }
  std::span<const double> controller() const { return {buf_.data() + nint_, size_t(kStateSize)}; }
  std::span<const double> extra() const {
    return {buf_.data() + nint_ + kStateSize, size_t(n_extra_)};
  }
  std::span<double> extra() { return {buf_.data() + nint_ + kStateSize, size_t(n_extra_)}; }
  // The whole buffer, in the layout above.
  std::span<const double> data() const { return buf_; }

  // Overwrite this checkpoint's world and controller from raw buffers (a pool's output path);
  // the shape must already match. extra is left as it is.
  void assign_state(const PandaModel &panda, const mjData *d, const Controller &controller);

  // Bitwise equality of identity, shape and bytes (a NaN equals the same NaN).
  bool operator==(const Checkpoint &o) const;

 private:
  void shape(const PandaModel &panda, int n_extra);
  std::uint64_t model_id_ = 0, config_id_ = 0;
  int nint_ = 0, n_extra_ = 0;
  std::vector<double> buf_;
};

}  // namespace mj_franka
