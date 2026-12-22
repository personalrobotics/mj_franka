// The Panda joint-target controller (docs/contract.md, docs/api.md).
//
// A Controller drives the arm of a caller-owned mjData. It owns only the controller's state:
// the joint targets held, the last joint torques, the reflex time, and the limit monitor's three
// previous targets. The caller owns the world and its clock; a tick advances the whole world.
//
// The arithmetic is the frozen reference's controller (docs/contract.md), operation for operation,
// so that a tick is bitwise equal to the reference on a pinned build: keep it that way. One
// deliberate exception: external() leaves an upper joint limit's force out of tau_ext, where
// arm.hpp doubles it (issue #42); every tick that loads no upper limit is unchanged. It lives
// in src/controller.cpp, compiled without floating-point contraction or fast-math whatever the
// including program's flags; only run()'s control flow is inline.
#pragma once

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include "mj_franka/model.hpp"

namespace mj_franka {

// The controller's state at a tick boundary, as save() and restore() lay it out.
//   [0, 7)    command_q: the joint targets held (the arm)
//   [7, 14)   last_tau: the last physics step's joint torques (the arm; read by the monitor)
//   [14]      reflex: world time of the collision reflex, NaN while the robot runs (the arm)
//   [15, 36)  the limit monitor's three previous targets, newest first
constexpr int kStateSize = 36;

// Why a tick or a run stopped.
enum class Stop : int {
  kNone = 0,
  kReflex = 1,  // the collision reflex: the robot halts at that physics step
  kTask = 2,    // the caller's judge returned a nonzero code
  kLimit = 3,   // a monitored Panda limit was exceeded (limit use > 1)
};

// What one tick did.
struct TickResult {
  bool reflex = false;     // the reflex stopped the robot during this tick
  int substeps = 0;        // physics steps run (fewer than configured after a reflex)
  double reflex_use = 0;   // largest |load| / threshold over the tick's steps
  std::array<double, 7> peak_torque{}, peak_torque_rate{};
  std::array<double, 13> load{};  // external load at the tick's last step: tau_ext (7), wrench
};

// The limit monitor's terms for one tick, per joint, each a fraction of its Panda limit
// (PandaConfig::max_*). limit_use is the largest of them all. They fall in three groups, which
// differ in what the hardware checks (docs/contract.md, "Limit channels"):
// - reference: the joint targets' velocity, acceleration and jerk, by finite differences of the
//   last four targets over the 10 ms tick. Reference smoothness: in the external torque mode
//   (direct mapping and the Coriolis feedforward, libfranka's torque callback) libfranka checks
//   none of them; its joint acceleration and jerk limits apply to motion-generator commands.
// - commanded: the peak joint torque and torque rate over the tick's physics steps, the torque
//   the torque callback returns (actuator force plus the feedforward).
// - measured: the joint velocity at the end of the tick.
struct LimitUse {
  std::array<double, 7> reference_velocity{}, reference_acceleration{}, reference_jerk{};
  std::array<double, 7> torque{}, torque_rate{};
  std::array<double, 7> measured_velocity{};
};

// What a run (a contiguous sequence of targets) did.
struct RunResult {
  Stop stop = Stop::kNone;
  int task_code = 0;       // the judge's nonzero code when stop == kTask
  int ticks = 0;           // ticks run, including the one that stopped
  long long steps = 0;     // physics steps run
  int stop_substep = 0;    // physics steps of the last tick
};

class Controller {
 public:
  explicit Controller(const PandaModel &panda)
      : p_(panda), m_(panda.model()), c_(panda.config()), jac_(6 * panda.model()->nv, 0.0) {
    dof_arm_.assign(m_->nv, -1);
    for (int j = 0; j < 7; ++j) dof_arm_[p_.dadr[j]] = j;
  }

  const PandaModel &panda() const { return p_; }

  // ---- state -----------------------------------------------------------------------------------
  void save(double *out) const {
    std::copy(q_, q_ + 7, out);
    std::copy(last_tau_, last_tau_ + 7, out + 7);
    out[14] = reflex_;
    for (int h = 0; h < 3; ++h) std::copy(prev_[h], prev_[h] + 7, out + 15 + 7 * h);
  }
  void restore(const double *in) {
    std::copy(in, in + 7, q_);
    std::copy(in + 7, in + 14, last_tau_);
    reflex_ = in[14];
    for (int h = 0; h < 3; ++h) std::copy(in + 15 + 7 * h, in + 22 + 7 * h, prev_[h]);
  }
  // Start holding q, with no torque history and a monitor history at rest on q.
  void reset(const double *q) {
    std::copy(q, q + 7, q_);
    std::fill(last_tau_, last_tau_ + 7, 0.0);
    reflex_ = std::numeric_limits<double>::quiet_NaN();
    for (auto &h : prev_) std::copy(q, q + 7, h);
  }
  const double *command_q() const { return q_; }
  bool stopped() const { return !std::isnan(reflex_); }
  double reflex_time() const { return reflex_; }

  // ---- the embedding path: for a caller that owns the step loop --------------------------------
  // Per tick: begin_tick(d, q); then per physics step: mj_step1; after_step1(d); mj_step2;
  // if (after_step2(d)) the reflex stopped the robot: end the tick there. tick() is exactly this.
  void begin_tick(mjData *d, const double *q);
  void after_step1(mjData *d) const;
  // Monitors the step just taken; true if the reflex stops the robot at it.
  bool after_step2(mjData *d);
  const TickResult &last_tick() const { return r_; }

  // ---- ticks and runs --------------------------------------------------------------------------
  // Hold q for one tick: substeps physics steps, or fewer if the reflex stops the robot; then,
  // with forward, mj_forward so that positions, contacts and forces are current (it does not
  // change the integration state). fresh says d's position and velocity stages are already
  // current (mj_forward ran and nothing has changed d since): the first physics step then skips
  // mj_step1, which would recompute them identically. The result is bitwise the same.
  const TickResult &tick(mjData *d, const double *q, bool forward = true, bool fresh = false);

  // The largest fraction of a monitored Panda limit the tick just run used, and advance the
  // monitor's history (once per tick, after the tick). Zero with limits off. last_limits() then
  // holds its terms (all zero with limits off).
  double limit_use(const mjData *d);
  const LimitUse &last_limits() const { return u_; }

  // Run n ticks of targets (n x 7, row-major), judging every tick after it, and stop at the
  // first that fails. Per tick, in the frozen reference's order: the limit monitor advances; a reflex
  // stops the run; then judge(d) (the task's own tests, 0 = ok) is called; then limit use over 1
  // stops it. The judge is any callable int(const mjData*); it runs inline, without a virtual
  // call. forward = false skips each tick's closing mj_forward (the judge then sees the state
  // the last physics step left). fresh says mj_forward ran on d and nothing has changed it since,
  // as tick's fresh; with forward, every later tick is fresh, since the judge cannot change d.
  template <class Judge>
  RunResult run(mjData *d, const double *targets, int n, Judge &&judge, bool forward = true,
                bool fresh = false) {
    RunResult out;
    for (int k = 0; k < n; ++k) {
      tick(d, targets + 7 * k, forward, k == 0 ? fresh : forward);
      ++out.ticks;
      out.steps += r_.substeps;
      out.stop_substep = r_.substeps;
      const double use = limit_use(d);
      if (r_.reflex) {
        out.stop = Stop::kReflex;
        return out;
      }
      if (const int code = judge(static_cast<const mjData *>(d)); code != 0) {
        out.stop = Stop::kTask;
        out.task_code = code;
        return out;
      }
      if (use > 1.0) {
        out.stop = Stop::kLimit;
        return out;
      }
    }
    return out;
  }
  RunResult run(mjData *d, const double *targets, int n, bool forward = true, bool fresh = false) {
    return run(d, targets, n, [](const mjData *) { return 0; }, forward, fresh);
  }

  // The reflex's external load: tau_ext, MuJoCo's constraint force on the arm dofs without the
  // joint-limit rows (7), then libfranka's wrench estimate pinv(J^T) tau_ext at the reflex site
  // (force, moment; world axes), its moment taken about PandaConfig::reflex_offset when set. Allocation-free; the arithmetic of arm.hpp's Scene::external,
  // except that a joint-limit row's force is removed through its Jacobian entry (+1 at a lower
  // limit, -1 at an upper one; issue #42).
  void external(const mjData *d, std::array<double, 13> &out);

 private:
  const PandaModel &p_;
  const mjModel *m_;
  const PandaConfig &c_;
  std::vector<int> dof_arm_;
  std::vector<mjtNum> jac_;
  // The servo command for the joint targets q.
  void write_ctrl(mjData *d, const double *q) const;

  double q_[7] = {}, last_tau_[7] = {}, reflex_ = std::numeric_limits<double>::quiet_NaN(),
         prev_[3][7] = {};
  double from_[7] = {};  // the previous target, where an interpolated tick starts (not state)
  TickResult r_;
  LimitUse u_;  // the last limit_use's terms (not state)
};

}  // namespace mj_franka
