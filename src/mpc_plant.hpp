// The executor's and the predictor's control, per control type (docs/async_mpc.md, #102): one
// period of commands, its trace row, its checkpoints, and what the fallbacks do with it, for each
// of the six controls make_pool batches. Each period is the control's own kernel's arithmetic, so
// that an executed tick equals a rollout's period bitwise. Internal to the library; not installed.
#pragma once

#include <mujoco/mujoco.h>

#include <array>
#include <cstdint>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#include "checkpoint_access.hpp"
#include "kernel_batch.hpp"
#include "mj_franka/cartesian_motion.hpp"
#include "mj_franka/checkpoint.hpp"
#include "mj_franka/controller.hpp"
#include "mj_franka/impedance.hpp"
#include "mj_franka/joint_impedance.hpp"
#include "mj_franka/motion.hpp"
#include "mj_franka/mpc.hpp"
#include "mj_franka/terminate.hpp"
#include "mj_franka/torque.hpp"
#include "panda_kinematics.hpp"
#include "trace_rows.hpp"

namespace mj_franka::detail {

namespace pk = panda_kinematics;

// What one period did: whether it ran a physics step (a rejected command runs none), how many,
// and the application's code at the step that stopped it (0: none), within the period's steps
// (Controller's tick: before its last).
struct PlantPeriod {
  bool stepped = false;
  int steps = 0;
  int code = 0;
  bool within = false;
};

inline constexpr std::array<double, 13> kPlantNoLoad{};

inline std::array<double, 16> plant_end_effector(const std::array<double, 16> &F_T_NE,
                                                 const std::array<double, 16> &NE_T_EE) {
  return pk::to_array(pk::from_array(F_T_NE) * pk::from_array(NE_T_EE));
}

// The 1 ms controls: one physics step per period, the Terminate after it when it ran.
template <class Derived, class Control>
struct PlantMs {
  const PandaModel &panda;
  Control control;
  std::array<double, 16> F_T_EE;
  pk::Pose F;
  template <class... A>
  PlantMs(const PandaModel &p, const std::array<double, 16> &ee, A &&...a)
      : panda(p), control(p, std::forward<A>(a)...), F_T_EE(ee), F(pk::from_array(ee)) {}

  int restores = 0;  // how often restore() ran (MpcAccess::executor_restores)

  int substeps() const { return 1; }
  void restore(mjData *d, const Checkpoint &c) {
    ++restores;
    control.restore(d, c);
  }
  void capture_into(const mjData *d, Checkpoint &c) const { control.capture_into(d, c); }
  Checkpoint capture(const mjData *d) const { return control.capture(d); }
  bool running() const { return control.status() == MotionStatus::kRunning; }
  RolloutStatus status() const { return rollout_status(control.status()); }
  void finish(Checkpoint &, RolloutStatus) const {}
  std::array<double, 16> pose(const std::array<double, 7> &q) const {
    return pk::to_array(pk::forward(q, F));
  }
  PlantPeriod step(mjData *d, const double *c, Terminate *term, mjData *kin, std::int64_t id,
                   int tick) {
    const double t0 = d->time;
    static_cast<Derived *>(this)->period(d, c);
    PlantPeriod out;
    out.stepped = d->time != t0;
    out.steps = out.stepped ? 1 : 0;
    if (term && out.stepped)  // after the control's own checks of the step
      out.code = term->check(StepView(panda.model(), d, kin, id, 0, tick, 1, 1));
    return out;
  }
  // The period's trace row, as the control's kernel writes it.
  void row(const TraceLayout &layout, const mjData *d, mjData *kin, const std::vector<char> &arm,
           std::span<const int> bodies, const double *c, bool stepped, double *out) const {
    const Derived &self = *static_cast<const Derived *>(this);
    std::array<double, 7> measured;
    std::array<double, 16> T;
    double desired[28];
    RowValues v;
    v.t = self.last_time();
    v.q = &self.last_q(d, measured);
    if (layout.has(TraceGroup::kEe) || layout.has(TraceGroup::kEeRotation))
      T = pose(*v.q), v.pose = &T;
    v.load = &self.load(stepped);
    v.tau = self.last_tau();
    v.command = c;
    if (layout.has(TraceGroup::kDesired)) v.desired = self.desired(desired);
    write_row(layout, panda, d, kin, arm, bodies, v, out);
  }
  const double *desired(double *) const { return nullptr; }
  void check_plan(const double *, int, bool) const {}
};

template <class Control>
struct MpcPlant;

template <>
struct MpcPlant<CartesianImpedance> : PlantMs<MpcPlant<CartesianImpedance>, CartesianImpedance> {
  using Config = ImpedanceConfig;
  MpcPlant(const PandaModel &p, const Config &c, bool)
      : PlantMs(p, plant_end_effector(c.F_T_NE, c.NE_T_EE), c) {}
  int width() const { return 16; }
  TraceLayout layout(TraceColumns columns, int nbodies) const {
    return trace_layout("Mpc<CartesianImpedance>", columns, 16, 0, true, nbodies);
  }
  void period(mjData *d, const double *c) { control.step(d, c); }
  double last_time() const { return control.last().torque.time; }
  const std::array<double, 7> &last_q(const mjData *, std::array<double, 7> &) const {
    return control.last().torque.q;
  }
  const std::array<double, 13> &load(bool stepped) const {
    return stepped ? control.last().torque.load : kPlantNoLoad;
  }
  const double *last_tau() const { return control.last().torque.applied.data(); }
  static const char *hold_refusal(const Config &) { return nullptr; }
  void halt() { control.halt("plan exhausted"); }
  bool decelerates() const { return false; }
};

template <>
struct MpcPlant<TorqueControl> : PlantMs<MpcPlant<TorqueControl>, TorqueControl> {
  using Config = TorqueConfig;
  MpcPlant(const PandaModel &p, const Config &c, bool check_rate)
      : PlantMs(p, plant_end_effector(kFrankaHandF_T_NE, kIdentityTransform), c, check_rate) {}
  int width() const { return 7; }
  TraceLayout layout(TraceColumns columns, int nbodies) const {
    return trace_layout("Mpc<TorqueControl>", columns, 7, 0, true, nbodies);
  }
  void period(mjData *d, const double *c) { control.step(d, c); }
  double last_time() const { return control.last().time; }
  const std::array<double, 7> &last_q(const mjData *, std::array<double, 7> &) const {
    return control.last().q;
  }
  const std::array<double, 13> &load(bool stepped) const {
    return stepped ? control.last().load : kPlantNoLoad;
  }
  const double *last_tau() const { return control.last().applied.data(); }
  static const char *hold_refusal(const Config &) {
    return "a held torque keeps pushing: TorqueControl takes the stop fallback only";
  }
  void halt() { control.halt("plan exhausted"); }
  bool decelerates() const { return false; }
};

template <>
struct MpcPlant<JointImpedance> : PlantMs<MpcPlant<JointImpedance>, JointImpedance> {
  using Config = MpcNoConfig;
  MpcPlant(const PandaModel &p, const Config &, bool)
      : PlantMs(p, plant_end_effector(kFrankaHandF_T_NE, kIdentityTransform)) {}
  int width() const { return 14; }  // q_d, then dq_d
  TraceLayout layout(TraceColumns columns, int nbodies) const {
    return trace_layout("Mpc<JointImpedance>", columns, 14, 0, true, nbodies);
  }
  void period(mjData *d, const double *c) { control.step(d, c, c + 7); }
  double last_time() const { return control.last().time; }
  const std::array<double, 7> &last_q(const mjData *, std::array<double, 7> &) const {
    return control.last().q;
  }
  const std::array<double, 13> &load(bool stepped) const {
    return stepped ? control.last().load : kPlantNoLoad;
  }
  const double *last_tau() const { return control.last().tau.data(); }
  static const char *hold_refusal(const Config &) { return nullptr; }
  // docs/async_mpc.md, "JointImpedance holds only a desired state at rest": under hold, the last
  // executable command's dq_d must be exactly zero.
  void check_plan(const double *c, int executable, bool hold) const {
    if (!hold) return;
    const double *dq_d = c + 14 * size_t(executable - 1) + 7;
    for (int j = 0; j < 7; ++j)
      if (dq_d[j] != 0.0)
        throw std::invalid_argument(
            "Mpc: under the hold fallback, a JointImpedance plan's last executable command must "
            "have dq_d exactly zero (docs/async_mpc.md, \"When the executable prefix runs out\")");
  }
  void halt() { control.halt("plan exhausted"); }
  bool decelerates() const { return false; }
};

template <>
struct MpcPlant<Motion> : PlantMs<MpcPlant<Motion>, Motion> {
  using Config = MotionConfig;
  static const Config &checked(const Config &c) {
    if (c.external_torque)
      throw std::invalid_argument("Mpc: a Motion with an external torque is not supported");
    return c;
  }
  MpcPlant(const PandaModel &p, const Config &c, bool)
      : PlantMs(p, plant_end_effector(c.F_T_NE, c.NE_T_EE), checked(c)) {}
  int width() const { return 7; }
  TraceLayout layout(TraceColumns columns, int nbodies) const {
    return trace_layout("Mpc<Motion>", columns, 7, 21, true, nbodies);
  }
  void period(mjData *d, const double *c) { control.step(d, c); }
  double last_time() const { return control.last().time; }
  const std::array<double, 7> &last_q(const mjData *d, std::array<double, 7> &q) const {
    for (int j = 0; j < 7; ++j) q[j] = d->qpos[panda.qadr[j]];
    return q;
  }
  const std::array<double, 13> &load(bool stepped) const {
    return stepped ? KernelAccess::load(control) : kPlantNoLoad;
  }
  const double *last_tau() const { return control.last().tau.data(); }
  const double *desired(double *buf) const {
    const MotionPeriod &s = control.last();
    std::copy(s.q_d.begin(), s.q_d.end(), buf);
    std::copy(s.dq_d.begin(), s.dq_d.end(), buf + 7);
    std::copy(s.ddq_d.begin(), s.ddq_d.end(), buf + 14);
    return buf;
  }
  static const char *hold_refusal(const Config &) {
    return "a held motion-generator command jumps from moving to stopped: Motion takes the stop "
           "fallback only";
  }
  void halt() { control.stop(); }  // decelerates to rest over the next periods
  bool decelerates() const { return true; }
};

template <>
struct MpcPlant<CartesianMotion> : PlantMs<MpcPlant<CartesianMotion>, CartesianMotion> {
  using Config = CartesianConfig;
  static const Config &checked(const Config &c) {
    if (c.external_torque)
      throw std::invalid_argument("Mpc: a CartesianMotion with an external torque is not supported");
    return c;
  }
  MpcPlant(const PandaModel &p, const Config &c, bool)
      : PlantMs(p, plant_end_effector(c.F_T_NE, c.NE_T_EE), checked(c)),
        pose_(c.type == CartesianType::kPose) {}
  int width() const { return pose_ ? 16 : 6; }  // a column-major pose, or a twist
  TraceLayout layout(TraceColumns columns, int nbodies) const {
    return trace_layout("Mpc<CartesianMotion>", columns, width(), 28, true, nbodies);
  }
  void period(mjData *d, const double *c) { control.step(d, c); }
  double last_time() const { return control.last().time; }
  const std::array<double, 7> &last_q(const mjData *, std::array<double, 7> &) const {
    return control.last().q;
  }
  const std::array<double, 13> &load(bool stepped) const {
    return stepped ? KernelAccess::load(control) : kPlantNoLoad;
  }
  const double *last_tau() const { return control.last().tau.data(); }
  const double *desired(double *buf) const {  // column-major, as the C++ kernel's
    const CartesianPeriod &s = control.last();
    std::copy(s.O_T_EE_c.begin(), s.O_T_EE_c.end(), buf);
    std::copy(s.O_dP_EE_c.begin(), s.O_dP_EE_c.end(), buf + 16);
    std::copy(s.O_ddP_EE_c.begin(), s.O_ddP_EE_c.end(), buf + 22);
    return buf;
  }
  static const char *hold_refusal(const Config &) {
    return "a held motion-generator command jumps from moving to stopped: CartesianMotion takes "
           "the stop fallback only";
  }
  void halt() { control.stop(); }
  bool decelerates() const { return true; }

 private:
  bool pose_;
};

// Controller: Pool's 10 ms tick of substeps physics steps (Pool::checked_tick's arithmetic), its
// monitored limits after the tick, and a tick checkpoint whose status records how it ended.
template <>
struct MpcPlant<Controller> {
  using Config = MpcNoConfig;
  const PandaModel &panda;
  Controller control;
  std::array<double, 16> F_T_EE;
  RolloutStatus state = RolloutStatus::kComplete;  // kReflex or kLimit once the robot stopped
  bool running_ = false;
  int restores = 0;  // how often restore() ran (MpcAccess::executor_restores)

  MpcPlant(const PandaModel &p, const Config &, bool)
      : panda(p), control(p), F_T_EE(plant_end_effector(kFrankaHandF_T_NE, kIdentityTransform)) {}
  int width() const { return 7; }
  int substeps() const { return panda.config().substeps; }
  TraceLayout layout(TraceColumns columns, int nbodies) const {
    return trace_layout("Mpc<Controller>", columns, 7, 0, false, nbodies);
  }
  void restore(mjData *d, const Checkpoint &c) {
    ++restores;
    c.restore(panda, d, control);
    state = c.status();
    running_ = state == RolloutStatus::kComplete;
  }
  void capture_into(const mjData *d, Checkpoint &c) const {
    c.capture_into(panda, d, control);
    if (state != RolloutStatus::kComplete) CheckpointAccess::set_status(c, state);
  }
  Checkpoint capture(const mjData *d) const {
    Checkpoint c(panda, 0);
    capture_into(d, c);
    return c;
  }
  void finish(Checkpoint &c, RolloutStatus s) const { CheckpointAccess::set_status(c, s); }
  bool running() const { return running_; }
  RolloutStatus status() const { return state; }
  std::array<double, 16> pose(const std::array<double, 7> &q) const {
    return pk::to_array(pk::forward(q, pk::from_array(F_T_EE)));
  }
  PlantPeriod step(mjData *d, const double *q, Terminate *term, mjData *kin, std::int64_t id,
                   int tick) {
    const mjModel *m = panda.model();
    const int n = substeps();
    const bool each = term && term->every_step();
    control.begin_tick(d, q);
    PlantPeriod out;
    bool reflex = false;
    for (int s = 0; s < n; ++s) {
      if (s > 0) mj_step1(m, d);  // the first: fresh, as a restored or forwarded d always is
      control.after_step1(d);
      mj_step2(m, d);
      reflex = control.after_step2(d);  // the robot's check at this step comes first
      ++out.steps;
      if (term && (each || s == n - 1))
        out.code = term->check(StepView(m, d, kin, id, 0, tick, s + 1, n));
      if (reflex || out.code != 0) break;
    }
    mj_forward(m, d);
    const double use = control.limit_use(d);
    out.stepped = true;
    out.within = out.steps < n;
    if (reflex)
      state = RolloutStatus::kReflex, running_ = false;
    else if (use > 1.0)
      state = RolloutStatus::kLimit, running_ = false;
    return out;
  }
  void row(const TraceLayout &layout, const mjData *d, mjData *kin, const std::vector<char> &arm,
           std::span<const int> bodies, const double *c, bool, double *out) const {
    std::array<double, 7> q;
    for (int j = 0; j < 7; ++j) q[j] = d->qpos[panda.qadr[j]];
    std::array<double, 16> T;
    RowValues v;
    v.t = d->time;
    v.q = &q;
    if (layout.has(TraceGroup::kEe) || layout.has(TraceGroup::kEeRotation))
      T = pose(q), v.pose = &T;
    v.load = &control.last_tick().load;
    v.command = c;
    write_row(layout, panda, d, kin, arm, bodies, v, out);
  }
  const std::array<double, 13> &load(bool) const { return control.last_tick().load; }
  static const char *hold_refusal(const Config &) { return nullptr; }
  void check_plan(const double *, int, bool) const {}
  void halt() {}  // Controller has no stop of its own: the run ends at the tick boundary
  bool decelerates() const { return false; }
};

}  // namespace mj_franka::detail
