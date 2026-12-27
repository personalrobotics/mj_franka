// A checkpoint at a period boundary: the world, the controller, the 1 ms control that wrote it and
// the caller's command generator, composed so that restoring it and continuing is bitwise the
// uninterrupted run (docs/rollout.md, docs/contract.md).
//
// Layout, one contiguous buffer: [world: mjSTATE_INTEGRATION | controller: kStateSize |
// control: control_size() | law: law_size() | extra]. The world part includes the constraint
// solver's warmstart. control is the state of the control that wrote the checkpoint (its
// layout()); a tick checkpoint's control block is its status. law is the state of the torque law
// a motion with an external torque runs (TorqueLaw::save_state, docs/outcomes.md, "Stateful
// native laws"): empty for every other checkpoint and for a law that declares none. extra is the
// caller's own state (a command generator's, such as assembly's commanded TCP pose); the library
// carries it untouched.
//
// A checkpoint records the identity it restores into: the PandaModel (model_id, config_id), the
// layout, the configuration of the control that wrote it (control_config_id, docs/rollout.md),
// and the law's state identity (law_id, its TorqueLaw::state_id(); 0 when law_size() is 0).
// It owns its bytes; restoring reads them only, so one checkpoint can be restored by many workers
// at once, and as often as needed.
#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include "mj_franka/controller.hpp"
#include "mj_franka/rollout.hpp"

namespace mj_franka {

// Which control wrote a checkpoint, and so what its control block holds. Values are stable.
enum class Layout : int {
  kTick = 0,                     // Checkpoint::capture with a Controller, Pool: 1 (the status)
  kTorque = 1,                   // TorqueControl, CartesianImpedance, ImpedancePool: 9
  kJointImpedance = 2,           // JointImpedance: 2
  kMotion = 3,                   // Motion (external torque or internal Cartesian controller): 134
  kCartesianMotion = 4,          // CartesianMotion: 100
  kCartesianMotionExternal = 5,  // CartesianMotion with an external torque: 221
  kMotionJointImpedance = 6,     // Motion under the internal joint impedance controller: 32
};
const char *to_string(Layout l);

class Pool;
namespace detail {
struct CheckpointAccess;  // the library's controls and kernels: src/checkpoint_access.hpp
}

// The contract's restore composition from raw buffers, unchecked: mj_resetData,
// mj_setState(world, mjSTATE_INTEGRATION), mj_forward, then controller.restore(block).
void restore_state(const PandaModel &panda, mjData *d, Controller &controller, const double *world,
                   const double *block);

class Checkpoint {
 public:
  Checkpoint() = default;
  // An empty tick checkpoint of panda's shape with n_extra caller scalars (all zero) and status
  // complete: a buffer for capture_into or a pool's children.
  Checkpoint(const PandaModel &panda, int n_extra);

  // A tick checkpoint of d and controller now, at a tick boundary, with the caller's extra block.
  // Its status is complete, or reflex if the controller's reflex has stopped the robot.
  static Checkpoint capture(const PandaModel &panda, const mjData *d, const Controller &controller,
                            std::span<const double> extra = {});
  // A tick checkpoint of panda's shape from raw blocks: world (state_size() scalars,
  // mjSTATE_INTEGRATION), controller (kStateSize, Controller::save's layout) and extra, with
  // status complete (0.4's meaning). Throws std::invalid_argument on a size mismatch. Nothing
  // checks that the blocks came from panda's model: that is the caller's.
  static Checkpoint from_state(const PandaModel &panda, std::span<const double> world,
                               std::span<const double> controller,
                               std::span<const double> extra = {});
  // capture into this tick checkpoint, reusing its buffer: allocates nothing when it already has
  // panda's tick shape and extra's size.
  void capture_into(const PandaModel &panda, const mjData *d, const Controller &controller,
                    std::span<const double> extra = {});
  // Restore d and controller from a tick checkpoint (the contract's composition: mj_resetData,
  // mj_setState, mj_forward, then the controller block). Throws std::invalid_argument, naming what
  // differs, unless it is a tick checkpoint of panda. A 1 ms control's checkpoint restores through
  // that control.
  void restore(const PandaModel &panda, mjData *d, Controller &controller) const;

  // Throws std::invalid_argument, naming what differs, unless this checkpoint's model, controller
  // configuration and world size are panda's (any layout).
  void check(const PandaModel &panda) const;
  // The same, and the layout and control configuration too, and no law block.
  void check(const PandaModel &panda, Layout layout, std::uint64_t control_config_id) const;
  // The same, and a law block of law_size doubles with identity law_id (both 0 for none).
  void check(const PandaModel &panda, Layout layout, std::uint64_t control_config_id, int law_size,
             std::uint64_t law_id) const;
  bool compatible(const PandaModel &panda) const;
  bool compatible(const PandaModel &panda, Layout layout, std::uint64_t control_config_id) const;
  bool compatible(const PandaModel &panda, Layout layout, std::uint64_t control_config_id,
                  int law_size, std::uint64_t law_id) const;

  std::uint64_t model_id() const { return model_id_; }
  std::uint64_t config_id() const { return config_id_; }
  Layout layout() const { return layout_; }
  std::uint64_t control_config_id() const { return control_config_id_; }
  // The identity of the law state's meaning (TorqueLaw::state_id()), 0 without a law block.
  std::uint64_t law_id() const { return law_id_; }
  // How the control that wrote it ended: a tick checkpoint's status, or the 1 ms control's
  // (complete while it runs).
  RolloutStatus status() const;
  bool empty() const { return buf_.empty(); }
  int world_size() const { return nint_; }
  int control_size() const { return n_control_; }
  int law_size() const { return n_law_; }
  int extra_size() const { return n_extra_; }
  std::span<const double> world() const { return {buf_.data(), size_t(nint_)}; }
  std::span<const double> controller() const { return {buf_.data() + nint_, size_t(kStateSize)}; }
  std::span<const double> control() const {
    return {buf_.data() + nint_ + kStateSize, size_t(n_control_)};
  }
  // The law's state, which the motion that wrote it owns (read-only here).
  std::span<const double> law() const {
    return {buf_.data() + nint_ + kStateSize + n_control_, size_t(n_law_)};
  }
  std::span<const double> extra() const {
    return {buf_.data() + nint_ + kStateSize + n_control_ + n_law_, size_t(n_extra_)};
  }
  std::span<double> extra() {
    return {buf_.data() + nint_ + kStateSize + n_control_ + n_law_, size_t(n_extra_)};
  }
  // The whole buffer, in the layout above.
  std::span<const double> data() const { return buf_; }

  // Overwrite this tick checkpoint's world and controller from raw buffers (a pool's output
  // path), with status complete; the shape must already match. extra is left as it is.
  void assign_state(const PandaModel &panda, const mjData *d, const Controller &controller);

  // Bitwise equality of identity, shape and bytes (a NaN equals the same NaN).
  bool operator==(const Checkpoint &o) const;

 private:
  friend struct detail::CheckpointAccess;
  friend class Pool;
  void shape(const PandaModel &panda, Layout layout, std::uint64_t control_config_id,
             int n_control, int n_extra, int n_law = 0, std::uint64_t law_id = 0);
  std::span<double> control_mut() { return {buf_.data() + nint_ + kStateSize, size_t(n_control_)}; }
  std::span<double> law_mut() {
    return {buf_.data() + nint_ + kStateSize + n_control_, size_t(n_law_)};
  }
  std::uint64_t model_id_ = 0, config_id_ = 0, control_config_id_ = 0, law_id_ = 0;
  Layout layout_ = Layout::kTick;
  int nint_ = 0, n_control_ = 0, n_law_ = 0, n_extra_ = 0;
  std::vector<double> buf_;
};

}  // namespace mj_franka
