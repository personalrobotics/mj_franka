// The configuration of a Panda controller: which model elements it drives, how a joint target
// becomes a servo command, and what it monitors and enforces (docs/contract.md).
#pragma once

#include <array>
#include <string>

#include "mj_franka/abi.hpp"

namespace mj_franka {

// How a joint target becomes the arm servo's ctrl.
enum class TargetMapping {
  // ctrl = q. The servo is a position actuator with gain K and bias (0, -K, -D), so ctrl is the
  // joint target itself; MuJoCo clamps it to ctrlrange. The frozen reference's mapping.
  kDirect,
  // ctrl = clamp((-bias1 * gear * clamp(q, joint range) - bias0) / gain, ctrlrange): the general
  // affine servo of ssrobot. An unlimited joint or control is not
  // clamped; a zero gain is refused.
  kAffine,
};

struct PandaConfig {
  // The robot profile: "panda" (the Panda, FER) or "fr3" (the Franka Research 3, docs/fr3.md).
  // It selects the robot's limits and libfranka semantics, is part of config_id, and must equal
  // the model's text "mj_franka.robot" when the model has one (the packaged FR3's does).
  std::string robot = "panda";

  // Model elements, by name. Joint i is driven by actuator i.
  std::array<std::string, 7> joints{"joint1", "joint2", "joint3", "joint4",
                                    "joint5", "joint6", "joint7"};
  std::array<std::string, 7> actuators{"actuator1", "actuator2", "actuator3", "actuator4",
                                       "actuator5", "actuator6", "actuator7"};
  // The hand's two finger force motors. grasp_force is the total grasp force (Franka's grasping
  // force, the sum over both fingers): each motor is commanded to -grasp_force / 2 every tick. It
  // must be >= 0 and grasp_force / 2 within each motor's ctrlrange (the packaged models: 70 N
  // total, Franka's continuous maximum). Empty names: no hand. Grasp initialization (closing onto
  // a part, the force ramp) belongs to the task.
  std::array<std::string, 2> fingers{"finger1", "finger2"};
  double grasp_force = 60.0;  // N, total

  // One target per tick, held for substeps physics steps; tick must equal substeps * timestep.
  double tick = 0.01;
  int substeps = 5;
  TargetMapping mapping = TargetMapping::kDirect;
  // Target interpolation: physics step s (0-based) of a tick drives
  // q_prev + (s + 1) / substeps * (q - q_prev), where q_prev is the previous tick's target, so
  // the target ramps to q over the tick and equals q at its last step. Off: q is held the whole
  // tick (a step at the tick's start). Off is the frozen reference's.
  bool interpolate = false;

  // Coriolis feedforward: qfrc_applied = qfrc_bias - qfrc_gravcomp on the arm dofs, written
  // between mj_step1 and mj_step2 of every physics step (libfranka's joint impedance law).
  bool feedforward = true;

  // The collision reflex (enforced): the external joint torques (7) and libfranka's wrench
  // estimate at reflex_site (force xyz, moment xyz) are checked after every physics step; the
  // tick ends at the step where any |load| / threshold exceeds 1.
  bool reflex = true;
  std::string reflex_site = "grasp";
  // The wrench's reference point, libfranka's stiffness frame K (#131): its origin in
  // reflex_site's frame (m). The wrench (still in world axes) is taken about it: the force is
  // the same, the moment is moved there. Zero: about the site itself, the arithmetic unchanged.
  // libfranka's setK and setEE move K on the robot; fci.Arm sets this from them.
  std::array<double, 3> reflex_offset{0.0, 0.0, 0.0};
  std::array<double, 13> reflex_thresholds{20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20, 20};

  // Panda limits (monitored, never enforced): joint velocity, acceleration and jerk of the
  // targets, measured joint velocity, joint torque and torque rate.
  bool limits = true;
  std::array<double, 7> max_velocity{2.175, 2.175, 2.175, 2.175, 2.61, 2.61, 2.61};
  std::array<double, 7> max_acceleration{15.0, 7.5, 10.0, 12.5, 15.0, 20.0, 20.0};
  std::array<double, 7> max_jerk{7500.0, 3750.0, 5000.0, 6250.0, 7500.0, 10000.0, 10000.0};
  std::array<double, 7> max_torque{87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0};
  double max_torque_rate = 1000.0;

  // The retired frozen reference's controller (docs/contract.md): the defaults above, but a grasp
  // of 60 N on each finger, 120 N total. Deprecated in 0.6; removal targeted for 0.7 (docs/api.md).
  [[deprecated("set grasp_force = 120.0 on a default PandaConfig instead; removed in 0.7 "
               "(docs/api.md)")]] static PandaConfig assembly_m1() {
    PandaConfig c;
    c.grasp_force = 120.0;
    return c;
  }

  // The Panda as the real robot runs it: each tick's target interpolated over 10 physics steps
  // of 1 ms, the 1 kHz of libfranka's control loop (docs/hardware.md). Needs a 1 ms model
  // timestep, as the packaged model has.
  static PandaConfig panda() {
    PandaConfig c;
    c.substeps = 10;
    c.interpolate = true;
    return c;
  }

  // The Franka Research 3 as the real robot runs it, as panda(), with the FR3's joint limits
  // (frankarobotics/docs, control-parameters-joint-fr3.csv; docs/fr3.md). Needs a 1 ms model
  // timestep, as the packaged model (models/fr3) has.
  static PandaConfig fr3() {
    PandaConfig c = panda();
    c.robot = "fr3";
    c.max_velocity = {2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26};
    c.max_acceleration = {10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0};
    c.max_jerk = {5000.0, 5000.0, 5000.0, 5000.0, 5000.0, 5000.0, 5000.0};
    return c;
  }
};

}  // namespace mj_franka
