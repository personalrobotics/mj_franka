// #100's ten new command modes on #105's paths, for the qualification's instruments
// (bench/RELEASE_0_5.md, "#100's combined qualification"): bench/rollout_bench.cpp,
// bench/rollout_memory.cpp and bench/pygap/gap_bench.cpp. bench/q100_modes.py is the same in
// Python, and gives the same commands bit for bit.
//
// Every mode starts from home (its control's start() at the home keyframe) and follows the
// candidates' impedance paths: the end effector's targets (n x T x 16, column-major) that
// ImpedancePool tracks from its own home parent.
//   torque           TorquePool: per candidate, the torques CartesianImpedance requests when run
//                    alone along its path (TorqueStep::requested), replayed open loop
//   joint_impedance  JointImpedancePool: q_d the joints ImpedancePool's traced batch reached at
//                    every period, dq_d their differences per period (from the home joints)
//   joint_position   MotionPool, joint position: those joints
//   joint_velocity   MotionPool, joint velocity: their differences per period
//   joint_cartesian  MotionPool, joint position under the internal Cartesian impedance controller
//   pose             CartesianMotionPool, pose: the end effector's pose at those joints
//                    (CartesianImpedance::forward), per period
//   twist            CartesianMotionPool, twist: that pose's differences per period (from the
//                    home pose): the translation's, and the rotation's as the skew part of
//                    R_k R_(k-1)^T
//   pose_cartesian   CartesianMotionPool, pose under the internal Cartesian impedance controller
//   joint_law        MotionPool, joint position with JointImpedanceLaw (zero feedforward targets)
//   pose_law         CartesianMotionPool, pose with CartesianImpedanceLaw (its targets the poses)
// The Cartesian modes do not take the targets themselves: their sin^2 profile starts with a step
// in acceleration, which libfranka's Cartesian generator rejects within 8 periods
// (cartesian_motion_generator_joint_velocity_discontinuity); the tracked joints' poses are smooth.
// A candidate whose impedance run stopped before T holds its last joints (or torque) after. Each
// mode runs with libfranka's defaults (filter and rate limiter on); a candidate may end early (a
// reflex or a fault), which the instruments report.
#pragma once

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "mj_franka/cartesian_motion.hpp"
#include "mj_franka/impedance.hpp"
#include "mj_franka/joint_impedance.hpp"
#include "mj_franka/motion.hpp"
#include "mj_franka/torque.hpp"
#include "mj_franka/torque_law.hpp"

namespace q100 {

using namespace mj_franka;

inline const char *const kModes[] = {"torque",         "joint_impedance", "joint_position",
                                     "joint_velocity", "joint_cartesian", "pose",
                                     "twist",          "pose_cartesian",  "joint_law",
                                     "pose_law"};

inline bool is_mode(const std::string &m) {
  return std::any_of(std::begin(kModes), std::end(kModes), [&](const char *k) { return m == k; });
}

inline RolloutStatus status_of(MotionStatus s) {
  return s == MotionStatus::kRunning    ? RolloutStatus::kComplete
         : s == MotionStatus::kReflex   ? RolloutStatus::kReflex
         : s == MotionStatus::kFinished ? RolloutStatus::kFinished
         : s == MotionStatus::kStopped  ? RolloutStatus::kStopForce
                                        : RolloutStatus::kFault;
}

// One mode's parent, commands, kernel and standalone loop.
class Mode {
 public:
  // targets: n x T x 16 impedance targets; ci_parent: ImpedancePool's home parent; workers: the
  // kernel's (also used, unpinned, to set up the paths).
  Mode(const PandaModel &panda, const std::string &mode, int n, int T, const double *targets,
       const Checkpoint &ci_parent, int workers)
      : p_(panda), mode_(mode), n_(n), T_(T), workers_(workers) {
    if (!is_mode(mode)) throw std::invalid_argument("unknown mode " + mode);
    const mjModel *m = p_.model();
    mjData *d = mj_makeData(m);
    std::array<double, 7> q0;
    mj_resetDataKeyframe(m, d, mj_name2id(m, mjOBJ_KEY, "home"));
    mj_forward(m, d);
    for (int j = 0; j < 7; ++j) q0[j] = d->qpos[p_.qadr[j]];
    const bool joint_path = mode != "torque";
    w_ = mode == "twist" ? 6 : (mode == "pose" || mode == "pose_cartesian" || mode == "pose_law")
                                   ? 16 : 7;
    we_ = mode == "joint_impedance" || mode == "joint_law" ? 7 : mode == "pose_law" ? 16 : 0;
    cmds_.assign(size_t(n) * T * w_, 0.0);
    ext_.assign(size_t(n) * T * we_, 0.0);
    if (joint_path) {
      // The joints of one traced ImpedancePool batch, per period.
      const size_t tw = size_t(T) * kImpedanceTraceWidth;
      std::vector<double> trace(size_t(n) * tw, NAN);
      std::vector<Checkpoint> ch(n);
      std::vector<RolloutResult> res(n);
      std::vector<int> periods(n, T);
      ImpedancePool pool(p_, ImpedanceConfig{}, workers, false);
      pool.rollout(ci_parent, targets, size_t(T) * 16, periods.data(), n, ch, res.data(), nullptr,
                   trace.data(), tw);
      const CartesianImpedance ee(p_, ImpedanceConfig{});
      const std::array<double, 16> X0 = ee.forward(q0);
      for (int i = 0; i < n; ++i) {
        std::array<double, 7> q = q0, prev = q0;
        std::array<double, 16> Xp = X0;
        for (int k = 0; k < T; ++k) {
          if (k < res[i].periods)
            std::copy_n(trace.data() + i * tw + size_t(k) * kImpedanceTraceWidth + 1, 7,
                        q.data());
          double *c = cmds_.data() + (size_t(i) * T + k) * w_;
          double *e = we_ ? ext_.data() + (size_t(i) * T + k) * we_ : nullptr;
          if (w_ == 7) {
            if (mode == "joint_velocity")
              for (int j = 0; j < 7; ++j) c[j] = (q[j] - prev[j]) / 0.001;
            else
              std::copy(q.begin(), q.end(), c);
            if (mode == "joint_impedance")
              for (int j = 0; j < 7; ++j) e[j] = (q[j] - prev[j]) / 0.001;
          } else {
            const std::array<double, 16> X = ee.forward(q);
            if (mode == "twist") {
              for (int a = 0; a < 3; ++a) c[a] = (X[12 + a] - Xp[12 + a]) / 0.001;
              // The rotation's rate: the skew part of R Rp^T, per period.
              const auto M = [&](int a, int b) {
                return X[a] * Xp[b] + X[4 + a] * Xp[4 + b] + X[8 + a] * Xp[8 + b];
              };
              c[3] = 0.5 * (M(2, 1) - M(1, 2)) / 0.001;
              c[4] = 0.5 * (M(0, 2) - M(2, 0)) / 0.001;
              c[5] = 0.5 * (M(1, 0) - M(0, 1)) / 0.001;
            } else {
              std::copy(X.begin(), X.end(), c);
              if (mode == "pose_law") std::copy(X.begin(), X.end(), e);
            }
            Xp = X;
          }
          prev = q;
        }
      }
    } else if (mode == "torque") {
      // CartesianImpedance alone along each path, its requested torques recorded; candidates
      // split over threads, each with its own control and data (the result does not depend on
      // the split).
      const int threads = std::max(1, std::min(workers, n));
      std::vector<std::thread> pool;
      for (int t = 0; t < threads; ++t)
        pool.emplace_back([&, t] {
          mjData *e = mj_makeData(m);
          CartesianImpedance ci(p_, ImpedanceConfig{});
          for (int i = t; i < n; i += threads) {
            ci.restore(e, ci_parent);
            std::array<double, 7> tau{};
            for (int k = 0; k < T; ++k) {
              if (ci.status() == MotionStatus::kRunning)
                tau = ci.step(e, targets + (size_t(i) * T + k) * 16).torque.requested;
              std::copy(tau.begin(), tau.end(), cmds_.data() + (size_t(i) * T + k) * 7);
            }
          }
          mj_deleteData(e);
        });
      for (auto &t : pool) t.join();
    }
    // The parent: the mode's control started at home.
    mj_resetDataKeyframe(m, d, mj_name2id(m, mjOBJ_KEY, "home"));
    mj_forward(m, d);
    make_control();
    start(d);
    parent_ = capture(d);
    mj_deleteData(d);
  }

  void make_kernel() {
    if (mode_ == "torque") tp_ = std::make_unique<TorquePool>(p_, TorqueConfig{}, true, workers_);
    else if (mode_ == "joint_impedance") jp_ = std::make_unique<JointImpedancePool>(p_, workers_);
    else if (motion()) {
      if (mode_ == "joint_law") {
        make_laws(false);
        mp_ = std::make_unique<MotionPool>(p_, motion_config(),
                                           std::span<TorqueLaw *const>(ptrs_));
      } else {
        mp_ = std::make_unique<MotionPool>(p_, motion_config(), workers_);
      }
    } else if (mode_ == "pose_law") {
      make_laws(true);
      cp_ = std::make_unique<CartesianMotionPool>(p_, cartesian_config(),
                                                  std::span<TorqueLaw *const>(ptrs_));
    } else {
      cp_ = std::make_unique<CartesianMotionPool>(p_, cartesian_config(), workers_);
    }
  }
  void drop_kernel() { tp_.reset(), jp_.reset(), mp_.reset(), cp_.reset(); }

  // One batch of every candidate's T periods.
  void run(std::span<Checkpoint> children, RolloutResult *results, double *trace,
           size_t trace_stride) {
    const int *per = periods();
    const size_t s = size_t(T_) * w_, se = size_t(T_) * we_;
    if (tp_)
      tp_->rollout(parent_, cmds_.data(), s, per, n_, children, results, trace, trace_stride);
    else if (jp_)
      jp_->rollout(parent_, cmds_.data(), s, ext_.data(), se, per, n_, children, results, trace,
                   trace_stride);
    else if (mp_)
      mp_->rollout(parent_, cmds_.data(), s, per, n_, children, results,
                   we_ ? ext_.data() : nullptr, se, nullptr, trace, trace_stride);
    else
      cp_->rollout(parent_, cmds_.data(), s, nullptr, 0, per, n_, children, results,
                   we_ ? ext_.data() : nullptr, se, nullptr, trace, trace_stride);
  }

  // The standalone control run per candidate in a loop on this thread: restore the parent, step
  // the periods, capture the child.
  void loop(std::span<Checkpoint> children, RolloutResult *results) {
    for (int i = 0; i < n_; ++i) {
      restore(loop_data(), parent_);
      int k = 0, steps = 0;
      bool stepped = false;
      for (; k < T_ && status() == MotionStatus::kRunning; ++k) {
        const double t0 = loop_data()->time;
        step(loop_data(), i, k);
        stepped = loop_data()->time != t0;
        steps += stepped;
      }
      capture_into(loop_data(), children[i]);
      const RolloutStatus st = status_of(status());
      results[i] = RolloutResult{st, 0, k, steps,
                                 st == RolloutStatus::kComplete ? 0 : int(stepped)};
    }
  }

  const Checkpoint &parent() const { return parent_; }
  int width() const { return w_; }

 private:
  bool motion() const { return mode_.rfind("joint_", 0) == 0 && mode_ != "joint_impedance"; }
  MotionConfig motion_config() const {
    MotionConfig c;
    if (mode_ == "joint_velocity") c.type = MotionType::kJointVelocity;
    if (mode_ == "joint_cartesian") c.controller = InternalController::kCartesianImpedance;
    c.external_torque = mode_ == "joint_law";
    return c;
  }
  CartesianConfig cartesian_config() const {
    CartesianConfig c;
    if (mode_ == "twist") c.type = CartesianType::kVelocity;
    if (mode_ == "pose_cartesian") c.controller = InternalController::kCartesianImpedance;
    c.external_torque = mode_ == "pose_law";
    return c;
  }
  void make_laws(bool cartesian) {
    laws_.clear(), ptrs_.clear();
    for (int i = 0; i < workers_; ++i) {
      if (cartesian) laws_.push_back(std::make_unique<CartesianImpedanceLaw>());
      else laws_.push_back(std::make_unique<JointImpedanceLaw>());
      ptrs_.push_back(laws_.back().get());
    }
  }
  const int *periods() {
    if (int(periods_.size()) != n_) periods_.assign(n_, T_);
    return periods_.data();
  }
  mjData *loop_data() {
    if (!ld_) ld_ = mj_makeData(p_.model());
    return ld_;
  }
  void make_control() {
    if (mode_ == "torque") tc_ = std::make_unique<TorqueControl>(p_);
    else if (mode_ == "joint_impedance") ji_ = std::make_unique<JointImpedance>(p_);
    else if (motion()) {
      if (mode_ == "joint_law") {
        own_ = std::make_unique<JointImpedanceLaw>();
        mo_ = std::make_unique<Motion>(p_, motion_config(), *own_);
      } else {
        mo_ = std::make_unique<Motion>(p_, motion_config());
      }
    } else if (mode_ == "pose_law") {
      own_ = std::make_unique<CartesianImpedanceLaw>();
      cm_ = std::make_unique<CartesianMotion>(p_, cartesian_config(), *own_);
    } else {
      cm_ = std::make_unique<CartesianMotion>(p_, cartesian_config());
    }
  }
  void start(mjData *d) {
    if (tc_) tc_->start(d);
    else if (ji_) ji_->start(d);
    else if (mo_) mo_->start(d);
    else cm_->start(d);
  }
  Checkpoint capture(const mjData *d) const {
    return tc_ ? tc_->capture(d) : ji_ ? ji_->capture(d) : mo_ ? mo_->capture(d) : cm_->capture(d);
  }
  void capture_into(const mjData *d, Checkpoint &c) const {
    if (tc_) tc_->capture_into(d, c);
    else if (ji_) ji_->capture_into(d, c);
    else if (mo_) mo_->capture_into(d, c);
    else cm_->capture_into(d, c);
  }
  void restore(mjData *d, const Checkpoint &c) {
    if (tc_) tc_->restore(d, c);
    else if (ji_) ji_->restore(d, c);
    else if (mo_) mo_->restore(d, c);
    else cm_->restore(d, c);
  }
  MotionStatus status() const {
    return tc_ ? tc_->status() : ji_ ? ji_->status() : mo_ ? mo_->status() : cm_->status();
  }
  void step(mjData *d, int i, int k) {
    const double *c = cmds_.data() + (size_t(i) * T_ + k) * w_;
    const double *e = we_ ? ext_.data() + (size_t(i) * T_ + k) * we_ : nullptr;
    if (tc_) tc_->step(d, c);
    else if (ji_) ji_->step(d, c, e);
    else if (mo_ && e) mo_->step(d, c, e, MotionFinish::kNone);
    else if (mo_) mo_->step(d, c);
    else if (e) cm_->step(d, c, nullptr, e, MotionFinish::kNone);
    else cm_->step(d, c);
  }

 public:
  ~Mode() {
    drop_kernel();
    if (ld_) mj_deleteData(ld_);
  }
  Mode(const Mode &) = delete;
  Mode &operator=(const Mode &) = delete;

 private:
  const PandaModel &p_;
  std::string mode_;
  int n_, T_, workers_, w_ = 7, we_ = 0;
  std::vector<double> cmds_, ext_;
  std::vector<int> periods_;
  Checkpoint parent_;
  mjData *ld_ = nullptr;
  std::unique_ptr<TorqueLaw> own_;
  std::unique_ptr<TorqueControl> tc_;
  std::unique_ptr<JointImpedance> ji_;
  std::unique_ptr<Motion> mo_;
  std::unique_ptr<CartesianMotion> cm_;
  std::vector<std::unique_ptr<TorqueLaw>> laws_;
  std::vector<TorqueLaw *> ptrs_;
  std::unique_ptr<TorquePool> tp_;
  std::unique_ptr<JointImpedancePool> jp_;
  std::unique_ptr<MotionPool> mp_;
  std::unique_ptr<CartesianMotionPool> cp_;
};

}  // namespace q100
