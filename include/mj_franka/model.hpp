// A Panda in a caller's MuJoCo model: its configuration with every model id resolved once.
// Immutable after construction, so one PandaModel serves any number of workers.
#pragma once

#include <mujoco/mujoco.h>

#include <array>
#include <cstdint>

#include "mj_franka/config.hpp"

namespace mj_franka {

class PandaModel {
 public:
  // The model must outlive this object. Throws std::invalid_argument if a named element is
  // missing, an actuator does not drive its joint, or tick != substeps * timestep.
  PandaModel(const mjModel *model, PandaConfig config);

  const mjModel *model() const { return m_; }
  const PandaConfig &config() const { return c_; }

  // Identity, fixed at construction (docs/api.md, checkpoints): FNV-1a 64 over the compiled
  // model's mj_saveModel bytes, and over every PandaConfig field. A checkpoint restores only where
  // both match. Changes made to the model after this object is built are not seen: build it last.
  std::uint64_t model_id() const { return model_id_; }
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
  std::uint64_t model_id_ = 0, config_id_ = 0;
  int nint_ = 0;
};

}  // namespace mj_franka
