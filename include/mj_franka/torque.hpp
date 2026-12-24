// The Panda's external torque control in simulation (docs/torque.md, issue #29).
//
// A TorqueControl runs libfranka-style torque control (franka::Robot::control with a Torques
// callback) on a caller-owned mjData. Per 1 ms control period the caller's seven joint torques
// become the published torque exactly as libfranka 0.9.2 makes it: its low-pass filter, then its
// torque rate limiter, against the last published torque (the robot's tau_J_d). The simulated
// robot applies that torque, clamped to the joints' torque limits, for one physics step, then runs
// the collision reflex. The published torque is libfranka's, bitwise; everything the robot does
// with it is a simulation model (docs/torque.md says which parts and how), including the robot's
// torque rate check (controller_torque_discontinuity, #134), which refuses a published torque that
// changes faster than the profile's max_torque_rate before it is applied.
//
// The torque is libfranka's: link-side joint torque without gravity. The model compensates
// gravity, as the robot does; Coriolis is the caller's to add, as libfranka's examples do, and
// coriolis() gives it. Between periods d is current: its positions, velocities and every
// quantity derived from them (kinematics, Jacobians, qfrc_bias) describe the arm the next torque
// acts on.
#pragma once

#include <mujoco/mujoco.h>

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "mj_franka/checkpoint.hpp"
#include "mj_franka/controller.hpp"
#include "mj_franka/model.hpp"
#include "mj_franka/motion.hpp"

namespace mj_franka {

// TorqueConfig: motion.hpp, which a motion with an external torque shares.

enum TorqueFlag : std::uint32_t {
  kTorqueFiltered = 1u << 0,   // the low-pass filter ran
  kTorqueLimited = 1u << 1,    // the rate limiter changed the torque
  kTorqueSaturated = 1u << 2,  // a joint's torque limit clamped the applied torque
};

// One control period.
struct TorqueStep {
  std::int64_t period = 0;  // index from start(), 0-based
  double time = 0.0;        // mjData time after the period's physics step (s)
  std::uint32_t flags = 0;
  MotionStatus status = MotionStatus::kRunning;  // after this period
  // The caller's torque, the published one (libfranka's tau_J_d), and the torque the arm
  // received: the published one clamped to the torque limits, as MuJoCo applied it (actuator
  // force plus qfrc_applied; N m). Gravity compensation is not in any of them.
  std::array<double, 7> requested{}, published{}, applied{};
  // coriolis() of the state the torque acted on, as the period began.
  std::array<double, 7> coriolis{};
  // Measured after the physics step.
  std::array<double, 7> q{}, dq{};
  // The reflex's external load at the physics step (tau_ext, then the wrench at the reflex site,
  // as Controller::external) and its largest fraction of a threshold.
  std::array<double, 13> load{};
  double reflex_use = 0.0;
};

class TorqueControl {
 public:
  // Throws std::invalid_argument for a model timestep other than 1 ms or a non-direct target
  // mapping. The PandaModel's mjModel must outlive the object. check_rate is the robot's torque
  // rate check (rate_error), on as on the robot. Off, a torque is applied however fast it
  // changes: for the robot's own internal controllers, which the check does not cover, and for
  // callers that check it themselves or compare with a reference that did not (docs/torque.md).
  TorqueControl(const PandaModel &panda, TorqueConfig config = {}, bool check_rate = true);
  TorqueControl(const TorqueControl &) = delete;
  TorqueControl &operator=(const TorqueControl &) = delete;

  const TorqueConfig &config() const { return c_; }
  const PandaModel &panda() const { return panda_; }
  bool check_rate() const { return check_rate_; }

  // Start at d's state, with no published torque yet (tau_J_d = 0), and make d current
  // (mj_forward). Allowed when idle or after the previous control ended (after a reflex, this is
  // error recovery).
  void start(mjData *d);
  // The same, with tau_J_d the torque the robot last reported publishing (the state's tau_J_d the
  // first command answers): the filter, the limiter and the rate check start from it, as
  // libfranka's start from the state's (an FCI server's segment, #134).
  void start(mjData *d, const std::array<double, 7> &tau_J_d);
  // One control period: tau (7) through the filter and the rate limiter, then one physics step,
  // the collision reflex, and the position and velocity stages of the next state (mj_step1), so d
  // is current again. A non-finite torque, or with check_rate one rate_error refuses (status
  // fault, reason controller_torque_discontinuity), faults before the physics step: d and
  // tau_J_d are left unchanged. d must be as start(),
  // restore() or the last step left it: call mj_forward after changing it. Throws
  // std::logic_error unless running.
  const TorqueStep &step(mjData *d, const double *tau);
  // End a running control with status stopped and this reason: a caller's own declared stop
  // (CartesianImpedance's stop_force). The robot is left as the last period left it.
  void halt(const char *reason);
  // Step through n torques (n x 7, row-major) until the control ends.
  MotionStatus run(mjData *d, const double *taus, int n, std::vector<TorqueStep> *trace = nullptr);

  // The robot's torque rate check (model, #97 and #134): "controller_torque_discontinuity" if a
  // published torque changes faster than the profile's max_torque_rate (1000 N m/s) from the
  // last published one (tau_J_d) on any joint, |published - tau_J_d| / 1 ms > max_torque_rate;
  // nullptr otherwise. Both are commanded torques, without gravity. libfranka's limiter, at
  // kMaxTorqueRate = 1000 - 1e-3 N m/s, keeps every torque it publishes inside it.
  const char *rate_error(const std::array<double, 7> &published) const;
  // The same check from another last published torque: the one the robot reported, where it
  // differs from the one this control holds (an FCI server's state, published at another
  // precision than it received the torque).
  const char *rate_error(const std::array<double, 7> &published,
                         const std::array<double, 7> &tau_J_d) const;

  // The model's Coriolis and centrifugal torque on the arm at d's state, qfrc_bias -
  // qfrc_gravcomp: franka::Model::coriolis's counterpart.
  std::array<double, 7> coriolis(const mjData *d) const;

  // The control's whole state with d's (world, the reflex's controller, and the last published
  // torque in extra), and its restoration, which leaves d current: continuing from a restored
  // checkpoint is bitwise the same as continuing from the captured state.
  Checkpoint capture(const mjData *d) const;
  // The same into out, reusing its buffer: allocates nothing when out already has this control's
  // shape (a batch's children).
  void capture_into(const mjData *d, Checkpoint &out) const;
  void restore(mjData *d, const Checkpoint &checkpoint);

  MotionStatus status() const { return status_; }
  const std::string &reason() const { return reason_; }
  const TorqueStep &last() const { return p_; }
  // The last published torque: the robot's tau_J_d.
  const std::array<double, 7> &tau_J_d() const { return tau_J_d_; }

 private:
  friend struct detail::CheckpointAccess;
  void end(MotionStatus status, const char *reason);

  const PandaModel &panda_;
  TorqueConfig c_;
  bool check_rate_;
  std::uint64_t config_id_;  // control_config_id of its checkpoints (docs/rollout.md)
  PandaModel one_;  // the arm with a one-period tick: the reflex's controller
  Controller controller_;
  std::array<double, 7> kp_{}, kv_{}, ctrl_lo_{}, ctrl_hi_{}, force_lo_{}, force_hi_{};

  MotionStatus status_ = MotionStatus::kIdle;
  std::string reason_;
  std::array<double, 7> tau_J_d_{};
  TorqueStep p_;
};

}  // namespace mj_franka
