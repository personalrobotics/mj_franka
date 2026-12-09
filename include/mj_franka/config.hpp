// The configuration of a Panda controller: which model elements it drives, how a joint target
// becomes a servo command, and what it monitors and enforces (docs/contract.md).
#pragma once

#include <array>
#include <string>

namespace mj_franka {

// How a joint target becomes the arm servo's ctrl.
enum class TargetMapping {
  // ctrl = q. The servo is a position actuator with gain K and bias (0, -K, -D), so ctrl is the
  // joint target itself; MuJoCo clamps it to ctrlrange. mj_assembly's controller.
  kDirect,
  // ctrl = clamp((-bias1 * gear * clamp(q, joint range) - bias0) / gain, ctrlrange): the general
  // affine servo of ssrobot, as mj_pusht maps its targets. An unlimited joint or control is not
  // clamped; a zero gain is refused.
  kAffine,
};

struct PandaConfig {
  // Model elements, by name. Joint i is driven by actuator i.
  std::array<std::string, 7> joints{"joint1", "joint2", "joint3", "joint4",
                                    "joint5", "joint6", "joint7"};
  std::array<std::string, 7> actuators{"actuator1", "actuator2", "actuator3", "actuator4",
                                       "actuator5", "actuator6", "actuator7"};
  // The hand's two finger force motors, commanded to -grasp_force every tick. Empty names: no
  // hand. Grasp initialization (closing onto a part, the force ramp) belongs to the task.
  std::array<std::string, 2> fingers{"finger1", "finger2"};
  double grasp_force = 60.0;  // N per finger

  // One target per tick, held for substeps physics steps; tick must equal substeps * timestep.
  double tick = 0.01;
  int substeps = 5;
  TargetMapping mapping = TargetMapping::kDirect;
  // Target interpolation: physics step s (0-based) of a tick drives
  // q_prev + (s + 1) / substeps * (q - q_prev), where q_prev is the previous tick's target, so
  // the target ramps to q over the tick and equals q at its last step. Off: q is held the whole
  // tick (a step at the tick's start). Off is mj_assembly's controller.
  bool interpolate = false;

  // Coriolis feedforward: qfrc_applied = qfrc_bias - qfrc_gravcomp on the arm dofs, written
  // between mj_step1 and mj_step2 of every physics step (libfranka's joint impedance law).
  bool feedforward = true;

  // The collision reflex (enforced): the external joint torques (7) and libfranka's wrench
  // estimate at reflex_site (force xyz, moment xyz) are checked after every physics step; the
  // tick ends at the step where any |load| / threshold exceeds 1.
  bool reflex = true;
  std::string reflex_site = "grasp";
  std::array<double, 13> reflex_thresholds{20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20};

  // Panda limits (monitored, never enforced): joint velocity, acceleration and jerk of the
  // targets, measured joint velocity, joint torque and torque rate.
  bool limits = true;
  std::array<double, 7> max_velocity{2.175, 2.175, 2.175, 2.175, 2.61, 2.61, 2.61};
  std::array<double, 7> max_acceleration{15.0, 7.5, 10.0, 12.5, 15.0, 20.0, 20.0};
  std::array<double, 7> max_jerk{7500.0, 3750.0, 5000.0, 6250.0, 7500.0, 10000.0, 10000.0};
  std::array<double, 7> max_torque{87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0};
  double max_torque_rate = 1000.0;

  // mj_assembly's controller at the pinned commit (docs/contract.md): the defaults above.
  static PandaConfig assembly_m1() { return PandaConfig{}; }

  // The Panda as the real robot runs it: each tick's target interpolated over 10 physics steps
  // of 1 ms, the 1 kHz of libfranka's control loop (docs/hardware.md). Needs a 1 ms model
  // timestep, as the packaged model has.
  static PandaConfig panda() {
    PandaConfig c;
    c.substeps = 10;
    c.interpolate = true;
    return c;
  }
};

}  // namespace mj_franka
