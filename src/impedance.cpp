// The external Cartesian impedance controller's arithmetic, compiled with this library's flags
// (-ffp-contract=off, no fast-math): see impedance.hpp and docs/impedance.md.
#include "mj_franka/impedance.hpp"

#include "checkpoint_access.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "cartesian_desired.hpp"
#include "config_checks.hpp"
#include "franka_rate.hpp"
#include "impedance_law.hpp"
#include "outcome.hpp"
#include "panda_kinematics.hpp"
#include "trace_rows.hpp"

namespace mj_franka {

namespace pk = panda_kinematics;

namespace {
// A batch's checks run on the workers at and above this many target values per worker; below
// it, one worker hand-off, which grows with the worker count, costs more than the checks it
// saves. Measured (bench/impedance_prep.md).
constexpr size_t kParallelCheckValuesPerWorker = size_t(1) << 14;
}  // namespace

ImpedanceGains compliance_gains(const std::array<double, 3> &translational,
                                const std::array<double, 3> &rotational, const double *O_R_C) {
  // The damping is 2 sqrt(k).
  using detail::Range;
  detail::require("compliance_gains", "translational", translational, Range::kNonNegative);
  detail::require("compliance_gains", "rotational", rotational, Range::kNonNegative);
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  if (O_R_C) R = Eigen::Matrix3d::Map(O_R_C);
  Eigen::Matrix<double, 6, 6> K = Eigen::Matrix<double, 6, 6>::Zero(), D = K;
  Eigen::Vector3d kt(translational.data()), kr(rotational.data());
  K.topLeftCorner(3, 3) = R * kt.asDiagonal() * R.transpose();
  K.bottomRightCorner(3, 3) = R * kr.asDiagonal() * R.transpose();
  D.topLeftCorner(3, 3) = R * (2.0 * kt.cwiseSqrt()).asDiagonal() * R.transpose();
  D.bottomRightCorner(3, 3) = R * (2.0 * kr.cwiseSqrt()).asDiagonal() * R.transpose();
  ImpedanceGains g;
  Eigen::Map<Eigen::Matrix<double, 6, 6>>(g.stiffness.data()) = K;
  Eigen::Map<Eigen::Matrix<double, 6, 6>>(g.damping.data()) = D;
  return g;
}

CartesianImpedance::CartesianImpedance(const PandaModel &panda, ImpedanceConfig config)
    : panda_(panda), c_(detail::checked(config)),
      torque_(panda, config.torque, config.check_rate) {
  if (!franka_rate::is_homogeneous(c_.F_T_NE) || !franka_rate::is_homogeneous(c_.NE_T_EE))
    throw std::invalid_argument("F_T_NE and NE_T_EE must be homogeneous transforms");
  F_T_EE_ = pk::to_array(pk::from_array(c_.F_T_NE) * pk::from_array(c_.NE_T_EE));
}

void CartesianImpedance::set_gains(const ImpedanceGains &gains) {
  c_.gains = detail::checked(gains, "CartesianImpedance.set_gains", "stiffness", "damping");
}

std::array<double, 16> CartesianImpedance::forward(const std::array<double, 7> &q) const {
  return pk::to_array(pk::forward(q, pk::from_array(F_T_EE_)));
}

// libfranka 0.9.2's examples/cartesian_impedance_control.cpp callback (impedance_law.hpp), without
// Coriolis (added by the caller of this function) and with the target per period instead of the
// initial pose.
std::array<double, 7> CartesianImpedance::torque(const std::array<double, 7> &q_array,
                                                 const std::array<double, 7> &dq_array,
                                                 const double *target,
                                                 std::array<double, 16> *O_T_EE) const {
  pk::Pose pose;
  const Eigen::Matrix<double, 6, 7> jacobian =
      pk::jacobian(q_array, pk::from_array(F_T_EE_), &pose);
  std::array<double, 7> out;
  impedance_law::task_torque(pose.matrix(), jacobian, dq_array.data(), target, c_.gains,
                             out.data());
  if (O_T_EE) *O_T_EE = pk::to_array(pose);
  return out;
}

const ImpedanceStep &CartesianImpedance::step(mjData *d, const double *target) {
  std::array<double, 7> q, dq;
  for (int j = 0; j < 7; ++j) {
    q[j] = d->qpos[panda_.qadr[j]];
    dq[j] = d->qvel[panda_.dadr[j]];
  }
  std::copy(target, target + 16, p_.target.begin());
  p_.tau_task = torque(q, dq, target, &p_.O_T_EE);
  const std::array<double, 7> coriolis = torque_.coriolis(d);
  std::array<double, 7> tau;
  for (int j = 0; j < 7; ++j) tau[j] = p_.tau_task[j] + coriolis[j];
  p_.torque = torque_.step(d, tau.data());
  if (torque_.status() == MotionStatus::kRunning) {
    const double *f = p_.torque.load.data() + 7;
    if (std::sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]) > c_.stop_force) {
      torque_.halt("the estimated external force exceeded stop_force");
      p_.torque.status = MotionStatus::kStopped;
    }
  }
  return p_;
}

MotionStatus CartesianImpedance::run(mjData *d, const double *targets, int n,
                                     std::vector<ImpedanceStep> *trace) {
  for (int k = 0; k < n && status() == MotionStatus::kRunning; ++k) {
    step(d, targets + 16 * k);
    if (trace) trace->push_back(p_);
  }
  return status();
}

ImpedancePool::ImpedancePool(const PandaModel &panda, ImpedanceConfig config, int workers,
                             bool pin)
    : panda_(panda), c_(detail::checked(config)), pool_(panda, workers, pin),
      arm_(detail::arm_bodies(panda)),
      F_T_EE_(end_effector(config.F_T_NE, config.NE_T_EE)) {
  for (int w = 0; w < workers; ++w) ctl_.push_back(std::make_unique<CartesianImpedance>(panda, c_));
}

RolloutOutcome ImpedancePool::parent_outcome(const Checkpoint &parent,
                                             std::span<const int> bodies, double *body_block) {
  const TorqueControl &tc = ctl_[0]->torque_control();
  parent.check(detail::CheckpointAccess::one(tc), Layout::kTorque,
               detail::CheckpointAccess::config_id(tc));
  RolloutOutcome out;
  mjData *d = pool_.scratch();
  detail::parent_outcome(panda_, d, parent.world(), arm_, F_T_EE_, out);
  if (body_block && !bodies.empty()) {
    detail::check_bodies(panda_.model(), bodies);
    detail::body_block(panda_.model(), d, d, bodies, body_block);
  }
  return out;
}

TraceLayout ImpedancePool::trace_layout(TraceColumns columns, int bodies) const {
  return detail::trace_layout("ImpedancePool", columns, 16, 0, true, bodies);
}

std::span<const char *const> ImpedancePool::trace_columns() {
  static constexpr const char *kColumns[kImpedanceTraceWidth] = {
      "t",     "q0",    "q1",    "q2",     "q3",     "q4",     "q5",     "q6",    "x",
      "y",     "z",     "contact", "load0", "load1", "load2", "load3", "load4", "load5",
      "load6", "load7", "load8", "load9",  "load10", "load11", "load12"};
  return kColumns;
}

void ImpedancePool::rollout(const Checkpoint &parent, const double *targets,
                            size_t targets_stride, const int *periods, int n,
                            std::span<Checkpoint> children, RolloutResult *results,
                            const ImpedanceGains *gains, double *trace, size_t trace_stride,
                            RolloutOutcome *outcomes, const TraceSpec *spec,
                            const Terminate *terminate, std::span<const std::int64_t> ids) {
  run(parent, targets, targets_stride, periods, n, children, results, nullptr, gains, trace,
      trace_stride, outcomes, spec ? *spec : TraceSpec{}, false, terminate, ids);
}

void ImpedancePool::run(const Checkpoint &parent, const double *targets, size_t targets_stride,
                        const int *periods, int n, std::span<Checkpoint> children,
                        RolloutResult *results, ImpedanceResult *legacy,
                        const ImpedanceGains *gains, double *trace, size_t trace_stride,
                        RolloutOutcome *outcomes, const TraceSpec &spec, bool row_major,
                        const Terminate *terminate, std::span<const std::int64_t> ids) {
  // Every check before a worker is touched (docs/rollout.md).
  if (n < 0) throw std::invalid_argument("a batch cannot have a negative size");
  const TraceLayout layout = trace_layout(spec.columns, int(spec.bodies.size()));
  detail::check_bodies(panda_.model(), spec.bodies);
  pool_.check_terminate(terminate, ids, n);
  const TorqueControl &tc = ctl_[0]->torque_control();
  parent.check(detail::CheckpointAccess::one(tc), Layout::kTorque,
               detail::CheckpointAccess::config_id(tc));
  const RolloutStatus ps = parent.status();
  if (!branchable(ps))
    throw std::invalid_argument(std::string("the parent ended with status ") + to_string(ps) +
                                " and cannot be branched from (docs/rollout.md)");
  if (!children.empty() && static_cast<int>(children.size()) < n)
    throw std::invalid_argument("fewer children than items");
  const bool keep = !children.empty();  // children=False: none (docs/outcomes.md)
  if (n > 0 && !periods) throw std::invalid_argument("a batch needs period counts");
  // Item i's checks, reading only the caller's arrays. A large batch spreads them over the
  // workers, which touch no worker state; each() then throws the lowest failing item's error, as
  // the loop does (docs/rollout.md, "The calling thread").
  size_t values = 0;
  const auto check = [&](int i) {
    if (periods[i] < 0)
      throw std::invalid_argument("item " + std::to_string(i) + " has a negative period count");
    if (periods[i] > 0 && !targets) throw std::invalid_argument("a batch needs targets");
    const double *t = targets ? targets + i * targets_stride : nullptr;
    for (int k = 0; k < 16 * periods[i]; ++k)
      if (!std::isfinite(t[k]))
        throw std::invalid_argument("item " + std::to_string(i) + "'s target at period " +
                                    std::to_string(k / 16) + " is not finite");
    if (gains)
      for (int k = 0; k < 36; ++k)
        if (!std::isfinite(gains[i].stiffness[k]) || !std::isfinite(gains[i].damping[k]))
          throw std::invalid_argument("item " + std::to_string(i) + "'s gains are not finite");
  };
  for (int i = 0; i < n; ++i) values += size_t(periods[i] > 0 ? periods[i] : 0);
  const size_t w = size_t(pool_.workers());
  if (w > 1 && 16 * values >= kParallelCheckValuesPerWorker * w)
    pool_.each(n, [&](int i, int, mjData *) { check(i); });
  else
    for (int i = 0; i < n; ++i) check(i);
  const mjModel *m = panda_.model();
  const size_t nb = spec.bodies.size();
  if (nb) pool_.prepare_kinematics();
  const Pool::TerminateCopies copies(pool_, terminate);  // after every check (docs/outcomes.md)
  const int rows = trace ? spec.rows : 0;
  const auto nan_rows = [&](double *row, int from) {
    if (row && from < rows)
      std::fill(row, row + size_t(rows - from) * size_t(layout.row),
                std::numeric_limits<double>::quiet_NaN());
  };
  static constexpr std::array<double, 13> kNoLoad{};
  pool_.each(n, [&](int i, int w, mjData *d) {
    double *row = trace ? trace + i * trace_stride : nullptr;
    double *bodies = spec.terminal_bodies && nb
                         ? spec.terminal_bodies + size_t(i) * nb * kBodyValues
                         : nullptr;
    mjData *kin = nb || terminate ? pool_.kinematics(w) : nullptr;
    if (periods[i] == 0) {  // an identity rollout: the parent, bit for bit
      if (keep) children[i] = parent;
      if (outcomes) detail::parent_outcome(panda_, d, parent.world(), arm_, F_T_EE_, outcomes[i]);
      if (bodies) {
        if (!outcomes) detail::restore_world(m, d, parent.world());
        detail::body_block(m, d, kin, spec.bodies, bodies);
      }
      if (results) results[i] = RolloutResult{};
      if (legacy) legacy[i] = {MotionStatus::kRunning, 0};
      nan_rows(row, 0);
      return;
    }
    CartesianImpedance &ctl = *ctl_[w];
    ctl.set_gains(gains ? gains[i] : c_.gains);
    ctl.restore(d, parent);
    Terminate *term = pool_.terminate(w);
    const std::int64_t id = ids.empty() ? std::int64_t(i) : ids[size_t(i)];
    if (term) term->begin(id);
    int app = 0;          // the callback's code at the last period's step
    bool judged = false;  // it stopped the candidate, still running (as kernels.cpp's)
    const double *t = targets + i * targets_stride;
    std::array<double, 16> cols;
    int k = 0;
    long long steps = 0;
    bool stepped = false;  // whether the last period ran its physics step: a period whose torque
                           // is rejected (a fault) does not (docs/rollout.md, the result's fields)
    for (; k < periods[i] && ctl.status() == MotionStatus::kRunning; ++k) {
      const double *target = t + 16 * k;
      const double *given = target;  // the command group's: as the caller laid it out
      if (row_major) {  // NumPy's 4 x 4 to the wire's column-major 16, exactly
        for (int r = 0; r < 4; ++r)
          for (int c = 0; c < 4; ++c) cols[4 * c + r] = target[4 * r + c];
        target = cols.data();
      }
      const double t0 = d->time;
      const ImpedanceStep &s = ctl.step(d, target);
      stepped = d->time != t0;
      steps += stepped;
      if (row) {
        std::array<double, 16> T;
        detail::RowValues v;
        v.t = s.torque.time;
        v.q = &s.torque.q;
        if (layout.has(TraceGroup::kEe) || layout.has(TraceGroup::kEeRotation))
          T = ctl.forward(s.torque.q), v.pose = &T;
        // A rejected period has no load of its own: its step row still holds the previous one's.
        v.load = stepped ? &s.torque.load : &kNoLoad;
        v.tau = s.torque.applied.data();
        v.command = given;
        detail::write_row(layout, panda_, d, kin, arm_, spec.bodies, v, row);
        row += layout.row;
      }
      if (term && stepped) {  // after the control's own checks (the reflex, stop_force)
        app = term->check(StepView(m, d, kin, id, i, k, 1, 1));
        if (app != 0) {
          judged = ctl.status() == MotionStatus::kRunning;
          ++k;
          break;
        }
      }
    }
    nan_rows(row, k);
    if (keep) ctl.capture_into(d, children[i]);
    const MotionStatus st = ctl.status();
    if (bodies) detail::body_block(m, d, kin, spec.bodies, bodies);
    if (outcomes) {  // a rejected period has no load of its own (as its trace row)
      detail::write_outcome(panda_, d, arm_, F_T_EE_, stepped ? ctl.last().torque.load : kNoLoad,
                            st == MotionStatus::kFault ? ctl.reason().c_str() : nullptr,
                            outcomes[i]);
      outcomes[i].app_reason = app;
      const std::array<double, 13> &load = stepped ? ctl.last().torque.load : kNoLoad;
      StopCause cause;
      if (judged) cause = StopCause{RolloutCause::kApplication};
      else if (st == MotionStatus::kReflex) cause = detail::reflex_cause(panda_.config(), load);
      else if (st == MotionStatus::kStopped) cause = detail::stop_force_cause(load);
      else if (st == MotionStatus::kFault) cause = ctl.torque_control().fault_cause();
      detail::write_cause(cause, outcomes[i]);
    }
    if (results) {
      RolloutResult r;
      r.status = judged ? RolloutStatus::kJudge : rollout_status(st);
      r.reason = judged ? app : 0;
      r.periods = k;
      r.steps = steps;
      r.stop_step = judged ? 1 : st == MotionStatus::kRunning ? 0 : stepped ? 1 : 0;
      results[i] = r;
    }
    if (legacy) legacy[i] = {st, k};
  });
}

}  // namespace mj_franka
