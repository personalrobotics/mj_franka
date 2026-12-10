// The robot's internal joint impedance controller, as the motion generators model it
// (docs/motion.md step 4; docs/cartesian.md): the packaged servo driven at q_d + (D / K) dq_d,
// which applies clamp(K (q_d - q) + D (dq_d - dq), forcerange), plus the Coriolis feedforward of
// the Controller's embedding path, for one 1 ms physics step, then the collision reflex. Shared
// by Motion and CartesianMotion. Internal to the library; not installed.
#pragma once

#include <mujoco/mujoco.h>

#include <array>
#include <stdexcept>

#include "franka_rate.hpp"
#include "mj_franka/controller.hpp"
#include "mj_franka/model.hpp"
#include "mj_franka/motion.hpp"

namespace mj_franka {

// The arm's configuration with a one-period tick: the internal controller steps once per period.
inline PandaConfig one_period(const PandaModel &panda, InternalController controller) {
  if (controller != InternalController::kJointImpedance)
    throw std::invalid_argument("a Cartesian impedance controller is not modeled (docs/motion.md)");
  if (panda.model()->opt.timestep != franka_rate::kDeltaT)
    throw std::invalid_argument("a motion needs a 1 ms model timestep, libfranka's period");
  PandaConfig cfg = panda.config();
  if (cfg.mapping != TargetMapping::kDirect)
    throw std::invalid_argument("a motion needs the direct target mapping");
  cfg.substeps = 1;
  cfg.tick = panda.model()->opt.timestep;
  cfg.interpolate = false;
  return cfg;
}

// The servo's stiffness K and damping D, per arm joint.
inline void servo_gains(const PandaModel &panda, std::array<double, 7> &stiffness,
                        std::array<double, 7> &damping) {
  const mjModel *m = panda.model();
  for (int j = 0; j < 7; ++j) {
    stiffness[j] = m->actuator_gainprm[mjNGAIN * panda.actuators[j]];
    damping[j] = -m->actuator_biasprm[mjNBIAS * panda.actuators[j] + 2];
  }
}

// One physics step of the one-period arm `one` tracking (q_d, dq_d) with its controller. Writes
// the measured joints and the applied joint torque (servo force plus feedforward). Returns
// whether the collision reflex fired.
inline bool impedance_step(const PandaModel &one, Controller &controller,
                           const std::array<double, 7> &stiffness,
                           const std::array<double, 7> &damping, mjData *d,
                           const std::array<double, 7> &q_d, const std::array<double, 7> &dq_d,
                           std::array<double, 7> &q, std::array<double, 7> &dq,
                           std::array<double, 7> &tau) {
  std::array<double, 7> ref;
  for (int j = 0; j < 7; ++j) ref[j] = q_d[j] + damping[j] / stiffness[j] * dq_d[j];
  controller.begin_tick(d, ref.data());
  mj_step1(one.model(), d);
  controller.after_step1(d);
  mj_step2(one.model(), d);
  const bool reflex = controller.after_step2(d);
  for (int j = 0; j < 7; ++j) {
    q[j] = d->qpos[one.qadr[j]];
    dq[j] = d->qvel[one.dadr[j]];
    tau[j] = d->actuator_force[one.actuators[j]] + d->qfrc_applied[one.dadr[j]];
  }
  return reflex;
}

}  // namespace mj_franka
