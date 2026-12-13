// The robot's internal joint impedance controller, driven by a desired state (docs/motion.md,
// step 4; issue #58).
//
// A Motion turns a client's command into the robot's desired state (q_d, dq_d), checks it, and
// tracks it with the robot's internal joint impedance controller. A JointImpedance is that last
// part alone: per 1 ms period it tracks a desired state the caller supplies, for one physics step,
// then runs the collision reflex. It is the arithmetic Motion and CartesianMotion use, so the same
// desired states give bitwise the same arm. It applies no filter, rate limiter or command checks:
// whoever produced the desired state owns them (an FCI server, for instance).
//
// Per period: the packaged servo, driven at q_d + (D / K) dq_d, applies
// clamp(K (q_d - q) + D (dq_d - dq), forcerange); the Coriolis feedforward is added; one physics
// step runs; then the reflex. Between periods d is current (positions, velocities, kinematics and
// qfrc_bias describe the arm the next period acts on), as with TorqueControl.
#pragma once

#include <mujoco/mujoco.h>

#include <array>
#include <cstdint>
#include <string>

#include "mj_franka/checkpoint.hpp"
#include "mj_franka/controller.hpp"
#include "mj_franka/model.hpp"
#include "mj_franka/motion.hpp"

namespace mj_franka {

// One control period.
struct JointImpedanceStep {
  std::int64_t period = 0;  // index from start(), 0-based
  double time = 0.0;        // mjData time after the period's physics step (s)
  MotionStatus status = MotionStatus::kRunning;  // after this period
  // The desired state tracked (rad, rad/s).
  std::array<double, 7> q_d{}, dq_d{};
  // Measured after the physics step: joint positions, velocities, and the joint torque the
  // controller applied (servo force plus the Coriolis feedforward; N m). Gravity compensation is
  // not in it.
  std::array<double, 7> q{}, dq{}, tau{};
  // The reflex's external load at the physics step (tau_ext, then the wrench at the reflex site,
  // as Controller::external) and its largest fraction of a threshold.
  std::array<double, 13> load{};
  double reflex_use = 0.0;
};

class JointImpedance {
 public:
  // Throws std::invalid_argument for a model timestep other than 1 ms or a non-direct target
  // mapping, as a Motion does. The PandaModel's mjModel must outlive the object.
  explicit JointImpedance(const PandaModel &panda);
  JointImpedance(const JointImpedance &) = delete;
  JointImpedance &operator=(const JointImpedance &) = delete;

  const PandaModel &panda() const { return panda_; }

  // Start at d's state, holding its joints, and make d current (mj_forward). Allowed when idle or
  // after the previous control ended (after a reflex, this is error recovery).
  void start(mjData *d);
  // One control period tracking (q_d, dq_d), each 7 values. A non-finite value faults before the
  // physics step. d must be as start(), restore() or the last step left it: call mj_forward after
  // changing it. Throws std::logic_error unless running.
  const JointImpedanceStep &step(mjData *d, const double *q_d, const double *dq_d);

  // The control's whole state with d's, and its restoration, which leaves d current: continuing
  // from a restored checkpoint is bitwise the same as continuing from the captured state.
  Checkpoint capture(const mjData *d) const;
  void capture_into(const mjData *d, Checkpoint &out) const;
  void restore(mjData *d, const Checkpoint &checkpoint);

  MotionStatus status() const { return status_; }
  const std::string &reason() const { return reason_; }
  const JointImpedanceStep &last() const { return p_; }

 private:
  void end(MotionStatus status, const char *reason);

  const PandaModel &panda_;
  PandaModel one_;  // the arm with a one-period tick: the internal controller's physics step
  Controller controller_;
  std::array<double, 7> stiffness_{}, damping_{};  // the servo's K and D, per joint
  MotionStatus status_ = MotionStatus::kIdle;
  std::string reason_;
  JointImpedanceStep p_;
};

}  // namespace mj_franka
