// The library's own composition of checkpoints with a layout other than tick: the 1 ms controls
// and the kernels write and read their control blocks here (docs/rollout.md). Internal to the
// library; not installed.
#pragma once

#include <array>
#include <cstdint>
#include <cstring>
#include <span>
#include <type_traits>

#include "mj_franka/checkpoint.hpp"
#include "mj_franka/motion.hpp"

namespace mj_franka {

struct CartesianConfig;
class CartesianMotion;
class JointImpedance;
class TorqueControl;

// FNV-1a over a configuration's fields, one at a time (never over a struct's padding).
class ConfigHash {
 public:
  template <class T>
  ConfigHash &add(const T &v) {
    static_assert(std::is_arithmetic_v<T> || std::is_enum_v<T>);
    if constexpr (std::is_same_v<T, bool>) {
      const unsigned char b = v ? 1 : 0;
      bytes(&b, 1);
    } else if constexpr (std::is_floating_point_v<T>) {
      const double x = v == 0 ? 0.0 : static_cast<double>(v);  // -0 and +0 are one setting
      bytes(&x, sizeof x);
    } else {
      const long long x = static_cast<long long>(v);
      bytes(&x, sizeof x);
    }
    return *this;
  }
  template <class T, size_t N>
  ConfigHash &add(const std::array<T, N> &a) {
    for (const T &x : a) add(x);
    return *this;
  }
  std::uint64_t value() const { return h_ ? h_ : 1; }  // 0 means "no control configuration"

 private:
  void bytes(const void *p, size_t n) {
    const auto *b = static_cast<const unsigned char *>(p);
    for (size_t i = 0; i < n; ++i) h_ = (h_ ^ b[i]) * 1099511628211ULL;
  }
  std::uint64_t h_ = 1469598103934665603ULL;
};

// The control configuration identities (docs/rollout.md, "Configuration compatibility"). The
// gains, which a control lets the caller change between periods, are not in them.
std::uint64_t torque_config_id(const TorqueConfig &torque, bool check_rate);
std::uint64_t motion_config_id(const MotionConfig &c);
std::uint64_t cartesian_config_id(const CartesianConfig &c);

namespace detail {

struct CheckpointAccess {
  // out becomes a checkpoint of panda with this layout and control configuration: d's world,
  // controller's block, the control block and the caller's extra. Reuses out's buffer when it has
  // the shape already (no allocation).
  static void capture(Checkpoint &out, const PandaModel &panda, Layout layout,
                      std::uint64_t control_config_id, const mjData *d,
                      const Controller &controller, std::span<const double> control,
                      std::span<const double> extra = {});
  // The same into out, reusing its buffer when it has the shape already (no allocation); no extra.
  // With law_size > 0, out gets a law block of that size and identity, which the caller fills
  // (law(out)); its contents are otherwise left as they were.
  static void compose_into(Checkpoint &out, const PandaModel &panda, Layout layout,
                           std::uint64_t control_config_id, std::span<const double> world,
                           std::span<const double> controller, std::span<const double> control,
                           int law_size = 0, std::uint64_t law_id = 0);
  // A checkpoint of this layout from raw blocks.
  static Checkpoint compose(const PandaModel &panda, Layout layout, std::uint64_t control_config_id,
                            std::span<const double> world, std::span<const double> controller,
                            std::span<const double> control, std::span<const double> extra = {},
                            std::span<const double> law = {}, std::uint64_t law_id = 0);
  // A checkpoint's world block, writable (observation mode: the host record's, and estimate()).
  static std::span<double> world(Checkpoint &c) { return {c.buf_.data(), size_t(c.nint_)}; }
  // A checkpoint's law block, writable: the motion that captures it fills it.
  static std::span<double> law(Checkpoint &c);
  // Check c's identity against panda, layout and control configuration, and its control block's
  // size, then restore its world and controller; returns its control block.
  static std::span<const double> restore(const Checkpoint &c, const PandaModel &panda,
                                         Layout layout, std::uint64_t control_config_id,
                                         int control_size, mjData *d, Controller &controller);
  // A tick checkpoint's status.
  static void set_status(Checkpoint &c, RolloutStatus s);
  // Copy the caller's extra block of from into to (same size).
  static void copy_extra(const Checkpoint &from, Checkpoint &to);
  // A torque control's checkpoint identity: its one-period model and control configuration.
  static std::uint64_t config_id(const TorqueControl &t);
  static const PandaModel &one(const TorqueControl &t);
  // A joint impedance control's one-period model (its checkpoints' identity).
  static const PandaModel &one(const JointImpedance &j);
  // A motion's one-period model.
  static const PandaModel &one(const Motion &m);
  static const PandaModel &one(const CartesianMotion &m);
};

}  // namespace detail

// How a 1 ms control's status reads as a rollout's: running is complete.
RolloutStatus rollout_status(MotionStatus s);

}  // namespace mj_franka
