// Torque laws: a user's feedback law, computed natively once per 1 ms control period from what the
// robot reports, run through a TorqueSession (torque_session.hpp) in simulation or through direct
// libfranka on a robot (docs/hardware.md, "Torque laws on a robot"; issue #49).
//
// A TorqueLaw maps one period's observation and one period's target to a task torque. The session
// owns everything else: the queue of targets, Coriolis, ending at rest, and the trace. The robot
// side (libfranka) owns the filter and the rate limiter; the robot adds gravity.
#pragma once

#include <array>
#include <cstdint>
#include <string>

#include "mj_franka/impedance.hpp"

namespace mj_franka {

// The most doubles one period's target may hold.
constexpr int kMaxTargetWidth = 32;

// What a torque law sees at one control period, with the same meaning in simulation and on a
// robot. Frames as CartesianMotion's: O is the robot base, EE = F * F_T_NE * NE_T_EE with F the
// flange; matrices column-major.
struct TorqueObservation {
  double time = 0.0;     // s, robot time
  int period_steps = 0;  // control periods since the previous call: 0 first, 1 normally
  std::array<double, 7> q{}, dq{};  // measured joints (rad, rad/s)
  // The end effector pose (franka::RobotState::O_T_EE) and its zero Jacobian, 6 x 7, at the EE
  // origin, expressed in O, rows [v; w] (franka::Model::zeroJacobian(Frame::kEndEffector)).
  std::array<double, 16> O_T_EE{};
  std::array<double, 42> O_J_EE{};
  std::array<double, 7> coriolis{};  // franka::Model::coriolis (N m)
  // Measured joint torque, the last published torque (libfranka's filter and limiter output, the
  // robot's tau_J_d), the external torque estimate; all without gravity (N m).
  std::array<double, 7> tau_J{}, tau_J_d{}, tau_ext{};
  std::array<double, 6> wrench_ext{};          // O_F_ext_hat_K
  std::array<double, 16> F_T_NE{}, NE_T_EE{};  // the robot's end effector frames
  int robot_mode = 0;
  bool joint_collision = false, cartesian_collision = false;
  double success_rate = 1.0;  // control_command_success_rate
  // The desired state the robot reports (franka::RobotState q_d, dq_d, O_T_EE_d): with a motion
  // generator (Motion and CartesianMotion with an external torque, #97), the generator's desired
  // state after the last period; libfranka's joint impedance example tracks q_d.
  std::array<double, 7> q_d{}, dq_d{};
  std::array<double, 16> O_T_EE_d{};
};

// A user's torque law. torque() runs inside the real-time loop, once per control period: it must
// not allocate, lock, throw, call Python or block. Everything else runs outside it.
class TorqueLaw {
 public:
  virtual ~TorqueLaw() = default;
  // Doubles per period's target, 1 to kMaxTargetWidth.
  virtual int target_width() const = 0;
  // The task torque (7, N m) for this period: without gravity (the robot's, or the model's
  // gravity compensation) and without Coriolis (the session adds o.coriolis unless configured
  // not to). A non-finite value ends the session with a fault.
  virtual void torque(const TorqueObservation &o, const double *target, double *tau) noexcept = 0;
  // The target held while the session ends at rest (after finish, stop or an underrun), computed
  // once, from the period the ending starts in and the last target sent (null if none). By
  // default the last target, or zeros if none.
  virtual void rest_target(const TorqueObservation &o, const double *last,
                           double *out) noexcept;
  // Outside the loop. A reason to reject a target at submit (empty: accepted). By default every
  // finite target is accepted.
  virtual std::string check_target(const double *target) const;
  // Outside the loop. A reason to refuse the start (empty: accepted), from the robot's state at
  // start (its O_T_EE taken under the session's end effector, which the backend sets after start)
  // and the first queued target. By default always accepted.
  virtual std::string check_start(const TorqueObservation &o, const double *first_target) const;
  // The doubles of state the law keeps from one period to the next (docs/rollout.md, D4;
  // docs/outcomes.md, "Stateful native laws"): 0 for a law whose torque depends only on the
  // observation and the target. By default -1, undeclared. A motion with an external torque
  // reads it, with state_id(), once at construction: a law that declares state > 0 has it saved
  // into the law block of the motion's checkpoints (save_state) and restored from it
  // (restore_state); an undeclared law's checkpoints have no law block, as before. A batch kernel
  // refuses an undeclared law. The declaration is trusted, not verified: a law that keeps state
  // it does not declare fails the A, B, A check (examples/downstream/stateful_law.cpp).
  // TorqueSession never checkpoints and does not read it.
  virtual int state_size() const;
  // Outside the loop's arithmetic, but called on the motion's thread (a kernel's worker): no
  // allocation, lock, throw, Python or blocking. save_state writes the state_size() doubles that
  // continue the law; restore_state sets the law from them, so that the law then continues
  // bitwise as the one that saved them. By default they do nothing (a law without state).
  virtual void save_state(double *out) const noexcept;
  virtual void restore_state(const double *in) noexcept;
  // What the state means: a hash of the law's type and of every configuration that changes how
  // it continues from its state; a checkpoint records it as its law_id and restores only into a
  // law with the same one. 0 by default, which a law declaring state may not return.
  virtual std::uint64_t state_id() const;
};

// libfranka 0.9.2's Cartesian impedance example (CartesianImpedance's law, the same function,
// impedance.hpp) as a TorqueLaw: the target is O_T_EE_d, 16 values column-major; the rest target
// is the measured pose when the ending starts; the start is refused when the first target is
// more than the alignment tolerances from the measured pose.
class CartesianImpedanceLaw final : public TorqueLaw {
 public:
  // Throws std::invalid_argument for a gain that is not finite, naming it and its value.
  explicit CartesianImpedanceLaw(
      const ImpedanceGains &gains = compliance_gains({150, 150, 150}, {10, 10, 10}));

  const ImpedanceGains &gains() const { return gains_; }
  // Between sessions, never while a session using this law runs. Throws as the constructor, the
  // gains unchanged.
  void set_gains(const ImpedanceGains &gains);
  // Finite and >= 0: check_start refuses the start, naming the tolerance, otherwise.
  double alignment_translation = 0.01;  // m
  double alignment_rotation = 0.01;     // rad

  int target_width() const override { return 16; }
  void torque(const TorqueObservation &o, const double *target, double *tau) noexcept override;
  void rest_target(const TorqueObservation &o, const double *last, double *out) noexcept override;
  std::string check_target(const double *target) const override;
  std::string check_start(const TorqueObservation &o, const double *first_target) const override;
  int state_size() const override { return 0; }

 private:
  ImpedanceGains gains_;
};

// libfranka's joint impedance example law (examples/joint_impedance_control.cpp, 0.9.2 and 0.21.3):
// tau = K (q_d - q) - D dq toward the desired joints the robot reports, which a motion generator
// run with it supplies (Motion or CartesianMotion with an external torque, #97). The target is a
// feedforward task torque (7, N m) added to it; libfranka's example sends none (zeros). The rest
// target is zero. The session or motion adds Coriolis.
class JointImpedanceLaw final : public TorqueLaw {
 public:
  // The example's gains: K (N m/rad) and D (N m s/rad). Throws std::invalid_argument for a gain
  // that is not finite and >= 0, naming it and its value.
  static constexpr std::array<double, 7> kStiffness{600, 600, 600, 600, 250, 150, 50};
  static constexpr std::array<double, 7> kDamping{50, 50, 50, 50, 30, 25, 15};
  explicit JointImpedanceLaw(const std::array<double, 7> &stiffness = kStiffness,
                             const std::array<double, 7> &damping = kDamping);

  const std::array<double, 7> &stiffness() const { return stiffness_; }
  const std::array<double, 7> &damping() const { return damping_; }

  int target_width() const override { return 7; }
  void torque(const TorqueObservation &o, const double *target, double *tau) noexcept override;
  void rest_target(const TorqueObservation &o, const double *last, double *out) noexcept override;
  int state_size() const override { return 0; }

 private:
  std::array<double, 7> stiffness_, damping_;
};

}  // namespace mj_franka
