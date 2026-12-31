// A Panda in a caller's MuJoCo model: its configuration with every model id resolved once.
// Immutable after construction (its model identity is computed once, on first use, thread-safely),
// so one PandaModel serves any number of workers.
#pragma once

#include <mujoco/mujoco.h>

#include <array>
#include <cstdint>
#include <mutex>

#include "mj_franka/config.hpp"

namespace mj_franka {

// A compiled model's identity, as PandaModel::model_id and checkpoints record it: FNV-1a 64 over
// every size and array of the compiled model that MuJoCo's mjxmacro.h lists, names, visual
// geometry and options included, except the asset paths (docs/design/model_identity.md). The same
// model gives the same id from any directory or installation. Tens of ms with meshes.
std::uint64_t model_id(const mjModel *model);

class PandaModel {
 public:
  // The model must outlive this object. Throws std::invalid_argument if a named element is
  // missing, an actuator does not drive its joint, tick != substeps * timestep, or a reflex
  // threshold or monitored limit is not finite and > 0.
  PandaModel(const mjModel *model, PandaConfig config);

  const mjModel *model() const { return m_; }
  const PandaConfig &config() const { return c_; }

  // Identity (docs/api.md, checkpoints): mj_franka::model_id of the compiled model, and FNV-1a 64
  // over every PandaConfig field. A checkpoint restores only where both match. model_id hashes
  // the whole model (tens of ms with meshes), so it is computed at its first use, normally the
  // first checkpoint, and fixed from then on; config_id is fixed at construction. Changes made to
  // the model after this object is built are not detected: build it last.
  std::uint64_t model_id() const;
  std::uint64_t config_id() const { return config_id_; }
  // mj_stateSize(model, mjSTATE_INTEGRATION): the world part of a checkpoint.
  int state_size() const { return nint_; }

  // Resolved ids.
  std::array<int, 7> qadr, dadr, actuators;
  std::array<int, 2> fingers;  // -1 without a hand
  int reflex_site = -1;
  // Affine mapping (TargetMapping::kAffine): per arm actuator.
  std::array<double, 7> gain{}, bias0{}, bias1{}, gear{}, ctrl_lo{}, ctrl_hi{}, joint_lo{},
      joint_hi{};

 private:
  const mjModel *m_;
  PandaConfig c_;
  mutable std::once_flag model_id_once_;
  mutable std::uint64_t model_id_ = 0;
  std::uint64_t config_id_ = 0;
  int nint_ = 0;
};

}  // namespace mj_franka
