// The batch kernels of TorqueControl, JointImpedance, Motion and CartesianMotion (docs/rollout.md,
// #100), the motions also with an external torque's laws (#97), compiled with this library's
// flags (-ffp-contract=off, no fast-math). Each has ImpedancePool's shape:
// checks as a read-only pass before any worker is touched, then one candidate per worker at a
// time, restored from the parent and stepped period by period through the standalone control.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <string>
#include <type_traits>

#include "cartesian_desired.hpp"
#include "checkpoint_access.hpp"
#include "config_checks.hpp"
#include "external_torque.hpp"
#include "kernel_batch.hpp"
#include "trace_rows.hpp"
#include "outcome.hpp"
#include "pool_access.hpp"
#include "mj_franka/cartesian_motion.hpp"
#include "mj_franka/impedance.hpp"
#include "mj_franka/joint_impedance.hpp"
#include "mj_franka/motion.hpp"
#include "mj_franka/torque.hpp"
#include "mj_franka/torque_law.hpp"
#include "panda_kinematics.hpp"

namespace mj_franka {

const std::array<double, 13> &detail::KernelAccess::load(const Motion &m) {
  return m.external_ ? m.external_->load() : m.controller_.last_tick().load;
}
const std::array<double, 13> &detail::KernelAccess::load(const CartesianMotion &m) {
  return m.external_ ? m.external_->load() : m.controller_.last_tick().load;
}
int detail::KernelAccess::law_size(const Motion &m) {
  return m.external_ ? m.external_->law_size() : 0;
}
int detail::KernelAccess::law_size(const CartesianMotion &m) {
  return m.external_ ? m.external_->law_size() : 0;
}
std::uint64_t detail::KernelAccess::law_id(const Motion &m) {
  return m.external_ ? m.external_->law_id() : 0;
}
std::uint64_t detail::KernelAccess::law_id(const CartesianMotion &m) {
  return m.external_ ? m.external_->law_id() : 0;
}
TorqueLaw *detail::KernelAccess::law(Motion &m) {
  return m.external_ && !m.internal_ ? &m.external_->law() : nullptr;
}
TorqueLaw *detail::KernelAccess::law(CartesianMotion &m) {
  return m.external_ && !m.internal_ ? &m.external_->law() : nullptr;
}

#ifdef MJF_TEST_PLANTS
// Defects planted in a test build only (tests/batch_kernels.cpp): each makes a worker's restore
// skip or damage one part of the parent, which the A, B, A and restored-vs-uninterrupted checks
// must detect, or (kShareLaw, read at construction) makes every worker's motion use law 0, or
// (kSkipLawState) leaves a worker's law with the state its previous candidate left, as a restore
// that skips TorqueLaw::restore_state would. The library proper has none of this code.
namespace test_plants {
enum : int {
  kNone = 0,
  kSkipController = 1,
  kSkipControl = 2,
  kSkipWarmstart = 3,
  kZeroHistory = 4,
  kShareLaw = 5,
  kSkipLawState = 6
};
int defect = kNone;
}  // namespace test_plants
#endif

namespace {

namespace pk = panda_kinematics;

// The trace's row: ImpedancePool's.
constexpr int kWidth = kImpedanceTraceWidth;

// ImpedancePool's threshold (src/impedance.cpp, bench/impedance_prep.md): a batch's checks run on
// the workers at and above this many command values per worker.
constexpr size_t kParallelCheckValuesPerWorker = size_t(1) << 14;

constexpr const char *kColumns[kWidth] = {
    "t",     "q0",    "q1",    "q2",     "q3",     "q4",     "q5",     "q6",    "x",
    "y",     "z",     "contact", "load0", "load1", "load2", "load3", "load4", "load5",
    "load6", "load7", "load8", "load9",  "load10", "load11", "load12"};

// The Franka Hand's end effector, composed as CartesianImpedance composes its default.
std::array<double, 16> hand_F_T_EE() {
  return pk::to_array(pk::from_array(kFrankaHandF_T_NE) * pk::from_array(kIdentityTransform));
}

// A new worker's control, before it runs an item: a capture and restore of its own state on a
// scratch mjData. Its first restore computes what then stays (its one-period model's identity,
// and under the internal Cartesian controller the torque plant's, and the plant's scratch
// checkpoint's shape), which on a worker would allocate the first time that worker runs an item,
// in whichever batch that is. The control's state is the parent's from its next restore on.
template <class Control>
std::unique_ptr<Control> prepared(const PandaModel &panda, std::unique_ptr<Control> c) {
  mjData *d = mj_makeData(panda.model());
  c->restore(d, c->capture(d));
  mj_deleteData(d);
  return c;
}

void check_branchable(const Checkpoint &parent) {
  const RolloutStatus ps = parent.status();
  if (!branchable(ps))
    throw std::invalid_argument(std::string("the parent ended with status ") + to_string(ps) +
                                " and cannot be branched from (docs/rollout.md)");
}

// Item i's checks, check(i), or check(i, w) where w is the worker running them (0 on the
// calling thread), reading only the caller's arrays. A large batch spreads them over the workers,
// which touch no worker state; each() then throws the lowest failing item's error, as the loop
// does (docs/rollout.md, "The calling thread").
template <class Check>
void check_items(Pool &pool, int n, const int *periods, size_t values_per_period,
                 const Check &check) {
  const auto call = [&](int i, int w) {
    if constexpr (std::is_invocable_v<const Check &, int, int>) check(i, w);
    else check(i);
  };
  size_t values = 0;
  for (int i = 0; i < n; ++i) values += size_t(periods[i] > 0 ? periods[i] : 0);
  const size_t w = size_t(pool.workers());
  if (w > 1 && values_per_period * values >= kParallelCheckValuesPerWorker * w)
    pool.each(n, [&](int i, int worker, mjData *) { call(i, worker); });
  else
    for (int i = 0; i < n; ++i) call(i, 0);
}

// Throws unless the width * periods values at v are finite, naming the item and period.
void check_finite(const double *v, int periods, int i, const char *what, int width = 7) {
  for (int k = 0; k < width * periods; ++k)
    if (!std::isfinite(v[k]))
      throw std::invalid_argument("item " + std::to_string(i) + "'s " + what + " at period " +
                                  std::to_string(k / width) + " is not finite");
}

// Throws unless item i's periods law targets at t (width values each) are finite and law accepts
// each (TorqueLaw::check_target), naming the item and period.
void check_law_targets(const TorqueLaw &law, const double *t, int periods, int i, int width) {
  check_finite(t, periods, i, "law target", width);
  for (int k = 0; k < periods; ++k) {
    const std::string why = law.check_target(t + size_t(width) * k);
    if (!why.empty())
      throw std::invalid_argument("item " + std::to_string(i) + "'s law target at period " +
                                  std::to_string(k) + " is rejected by its law: " + why);
  }
}

std::string hex(std::uint64_t v) {
  char s[17];
  std::snprintf(s, sizeof s, "%016llx", static_cast<unsigned long long>(v));
  return s;
}

// A kernel's laws (one per worker), checked before any worker is built: config_name's
// external_torque set, at least one law, none null or given twice, one target width, and each
// declaring its state (state_size() >= 0; a law with state also a state_id() other than 0), with
// law 0's state_size() and state_id() (docs/outcomes.md, "Stateful native laws"). Returns the
// worker count.
int checked_laws(std::span<TorqueLaw *const> laws, bool external_torque, const char *config_name) {
  if (!external_torque)
    throw std::invalid_argument(std::string("laws need ") + config_name + ".external_torque");
  if (laws.empty())
    throw std::invalid_argument("a batch with an external torque needs one law per worker");
  for (size_t i = 0; i < laws.size(); ++i) {
    const std::string law = "law " + std::to_string(i);
    if (!laws[i]) throw std::invalid_argument(law + " is null");
    for (size_t j = 0; j < i; ++j)
      if (laws[j] == laws[i])
        throw std::invalid_argument(law + " is law " + std::to_string(j) +
                                    ": each worker needs its own law");
    const int size = laws[i]->state_size();
    if (size < 0)
      throw std::invalid_argument(law + " does not declare its state (state_size " +
                                  std::to_string(size) +
                                  "), which a batch cannot checkpoint: a law without state "
                                  "declares 0, and a law with state its size and a state_id "
                                  "(docs/outcomes.md)");
    const std::uint64_t id = laws[i]->state_id();
    if (size > 0 && id == 0)
      throw std::invalid_argument(law + " declares state (state_size " + std::to_string(size) +
                                  ") with state_id 0: a law with state needs a state_id that "
                                  "names what its state means (docs/outcomes.md)");
    if (size != laws[0]->state_size() || id != laws[0]->state_id())
      throw std::invalid_argument(law + "'s state (state_size " + std::to_string(size) +
                                  ", state_id " + hex(id) + ") is not law 0's (state_size " +
                                  std::to_string(laws[0]->state_size()) + ", state_id " +
                                  hex(laws[0]->state_id()) + ")");
    if (laws[i]->target_width() != laws[0]->target_width())
      throw std::invalid_argument(law + "'s target width (" +
                                  std::to_string(laws[i]->target_width()) + ") is not law 0's (" +
                                  std::to_string(laws[0]->target_width()) + ")");
  }
  return static_cast<int>(laws.size());
}

// Worker w's law: its own (in a test build with kShareLaw planted, law 0 for every worker).
TorqueLaw &law_of(std::span<TorqueLaw *const> laws, int w) {
#ifdef MJF_TEST_PLANTS
  if (test_plants::defect == test_plants::kShareLaw) return *laws[0];
#endif
  return *laws[w];
}

#ifdef MJF_TEST_PLANTS
// The history a defect zeroes: the last published torque (the filter's, the limiter's and the
// rate check's reference), or the reflex controller's history.
void zero_history(TorqueControl &, const mjData *, std::vector<double> &,
                  std::vector<double> &control) {
  std::fill(control.begin() + 2, control.begin() + 9, 0.0);
}
void zero_history(JointImpedance &ji, const mjData *d, std::vector<double> &controller,
                  std::vector<double> &) {
  const PandaModel &one = detail::CheckpointAccess::one(ji);
  Controller c(one);
  double q[7];
  for (int j = 0; j < 7; ++j) q[j] = d->qpos[one.qadr[j]];
  c.reset(q);
  c.save(controller.data());
}
// Where a motion's own part (32 values, its status first) of its control block starts: after
// the plant's and the torque stream's under the internal Cartesian impedance controller (layout
// motion), else at 0. Every other control's block starts with its status.
template <class Control>
size_t status_index(const Control &, size_t) { return 0; }
size_t status_index(const Motion &, size_t control_size) { return control_size - 32; }
void zero_history(Motion &m, const mjData *, std::vector<double> &, std::vector<double> &control) {
  // The previous desired velocity and acceleration: the limiter's and the differentiation's.
  const size_t o = status_index(m, control.size()) + 4 + 7;
  std::fill(control.begin() + o, control.begin() + o + 14, 0.0);
}
// A Cartesian motion's own part (100 values, its status first) starts at 0 (cartesian_motion),
// or after the plant's and the torque stream's (cartesian_motion_external: 9 + 93).
size_t status_index(const CartesianMotion &, size_t control_size) {
  return control_size == 100 ? 0 : 9 + 93;
}
void zero_history(CartesianMotion &m, const mjData *, std::vector<double> &,
                  std::vector<double> &control) {
  // The previous desired twist and its acceleration: the limiter's and the differentiation's.
  const size_t o = status_index(m, control.size()) + 4 + 16;
  std::fill(control.begin() + o, control.begin() + o + 12, 0.0);
}
// A control's external torque law (the motions'), or null.
template <class Control>
TorqueLaw *law_of_control(Control &) { return nullptr; }
TorqueLaw *law_of_control(Motion &m) { return detail::KernelAccess::law(m); }
TorqueLaw *law_of_control(CartesianMotion &m) { return detail::KernelAccess::law(m); }
#endif

// A trace row's joints and load: the step row's, or for a period that rejected its command
// before its physics step (stepped false) zero load, since its step row has none of its own. A
// Motion's period carries no load: its row holds the reflex's load at the period's physics step,
// and the joints measured after the period (the step row's after a physics step; MotionPeriod
// keeps its previous q when it has none).
template <class Control, class Step>
const std::array<double, 7> &q_of(const Control &, const Step &s, const mjData *,
                                  std::array<double, 7> &) {
  return s.q;
}
const std::array<double, 7> &q_of(const Motion &m, const MotionPeriod &, const mjData *d,
                                  std::array<double, 7> &q) {
  for (int j = 0; j < 7; ++j) q[j] = d->qpos[m.panda().qadr[j]];
  return q;
}
constexpr std::array<double, 13> kNoLoad{};
template <class Control, class Step>
const std::array<double, 13> &load_of(const Control &, const Step &s, bool stepped) {
  return stepped ? s.load : kNoLoad;
}
const std::array<double, 13> &load_of(const Motion &m, const MotionPeriod &, bool stepped) {
  return stepped ? detail::KernelAccess::load(m) : kNoLoad;
}
// A CartesianPeriod's q is the measured joints already (before the physics step on a fault).
const std::array<double, 13> &load_of(const CartesianMotion &m, const CartesianPeriod &,
                                      bool stepped) {
  return stepped ? detail::KernelAccess::load(m) : kNoLoad;
}

// What ended a candidate (docs/api.md, "The terminal record"): the callback's stop, else the
// control's status, with load its last physics step's. A motion's stop() has no force.
template <class Control>
StopCause cause_of(const Control &c, bool judged, const PandaConfig &config,
                   const std::array<double, 13> &load) {
  if (judged) return StopCause{RolloutCause::kApplication};
  switch (c.status()) {
    case MotionStatus::kReflex: return detail::reflex_cause(config, load);
    case MotionStatus::kStopped: return StopCause{RolloutCause::kStopForce};
    case MotionStatus::kFault: return c.fault_cause();
    default: return StopCause{};
  }
}

// The worker's restore of the parent (with a planted defect in a test build).
template <class Control>
void restore_worker(Control &ctl, mjData *d, const Checkpoint &parent) {
#ifndef MJF_TEST_PLANTS
  ctl.restore(d, parent);
#else
  namespace tp = test_plants;
  if (tp::defect == tp::kNone) return ctl.restore(d, parent);
  const PandaModel &one = detail::CheckpointAccess::one(ctl);
  const mjModel *m = one.model();
  Checkpoint before;  // the worker's leftover state
  ctl.capture_into(d, before);
  const std::vector<double> warm(d->qacc_warmstart, d->qacc_warmstart + m->nv);
  ctl.restore(d, parent);
  std::vector<double> controller(parent.controller().begin(), parent.controller().end());
  std::vector<double> control(parent.control().begin(), parent.control().end());
  switch (tp::defect) {
    case tp::kSkipWarmstart: std::copy(warm.begin(), warm.end(), d->qacc_warmstart); return;
    case tp::kSkipLawState:  // the law keeps what the worker's previous candidate left
      if (TorqueLaw *law = law_of_control(ctl); law && !before.law().empty())
        law->restore_state(before.law().data());
      return;
    case tp::kSkipController:
      controller.assign(before.controller().begin(), before.controller().end());
      break;
    case tp::kSkipControl: {  // all but the status, which would refuse every step
      const size_t k = status_index(ctl, control.size());
      control.assign(before.control().begin(), before.control().end());
      control[k] = parent.control()[k];
      break;
    }
    case tp::kZeroHistory: zero_history(ctl, d, controller, control); break;
  }
  ctl.restore(d, detail::CheckpointAccess::compose(one, parent.layout(), parent.control_config_id(),
                                                   parent.world(), controller, control, {},
                                                   parent.law(), parent.law_id()));
#endif
}

// A trace row's applied torque and desired state (docs/outcomes.md, "Selective traces"): the step
// row's, the desired state laid out in buf (null for a control that has none). pose_row_major:
// a CartesianPeriod's desired pose 4 x 4 row-major (the Python form), else column-major.
const double *tau_of(const TorqueStep &s) { return s.applied.data(); }
const double *tau_of(const JointImpedanceStep &s) { return s.tau.data(); }
const double *tau_of(const MotionPeriod &s) { return s.tau.data(); }
const double *tau_of(const CartesianPeriod &s) { return s.tau.data(); }
template <class Step>
const double *desired_of(const Step &, bool, double *) {
  return nullptr;
}
const double *desired_of(const MotionPeriod &s, bool, double *buf) {
  std::copy(s.q_d.begin(), s.q_d.end(), buf);
  std::copy(s.dq_d.begin(), s.dq_d.end(), buf + 7);
  std::copy(s.ddq_d.begin(), s.ddq_d.end(), buf + 14);
  return buf;
}
const double *desired_of(const CartesianPeriod &s, bool pose_row_major, double *buf) {
  for (int r = 0; r < 4; ++r)
    for (int c = 0; c < 4; ++c)
      buf[pose_row_major ? 4 * r + c : 4 * c + r] = s.O_T_EE_c[4 * c + r];
  std::copy(s.O_dP_EE_c.begin(), s.O_dP_EE_c.end(), buf + 16);
  std::copy(s.O_ddP_EE_c.begin(), s.O_ddP_EE_c.end(), buf + 22);
  return buf;
}
constexpr int kMotionDesired = 21, kCartesianDesired = 28;

// The batch on the workers, after its checks: candidate i restores the parent, then step(ctl, d,
// i, k) runs its period k (returning the control's step row) while the control runs. A period
// steps physics once (steps_per_period 1), unless the control rejects its command first (a
// fault): it then counts in periods, not in steps, and a stop there has stop_step 0
// (docs/rollout.md, "Steps and stop_step").
//
// With outcomes, candidate i's terminal record is written from its worker's state after its last
// period, its load the last period's (zero if it ran no physics step), its message the control's
// reason on a fault; a zero-period candidate's is the parent's, restored on the worker. An empty
// children span captures none (children=False). The trace holds the groups of layout (spec's
// columns), command(i, k, buf) giving period k's command; spec's bodies are computed on each
// worker's kinematics scratch, and its terminal body block written like the terminal record.
//
// With terminate (docs/outcomes.md, "Application termination"; already checked), each worker's
// copy is checked after each period's physics step, after the control's own checks: a nonzero
// code ends a still running candidate with judge (stop_step 1, branchable: one physics step per
// period, so never judge_step); if the control stopped at that step, its status wins and the code
// is the terminal record's app_reason.
template <class Control, class Step, class Command>
void run_items(Pool &pool, std::vector<std::unique_ptr<Control>> &ctl, const PandaModel &panda,
               const std::vector<char> &arm, const std::array<double, 16> &F_T_EE,
               const Checkpoint &parent, const int *periods, int n,
               std::span<Checkpoint> children, RolloutResult *results, double *trace,
               size_t trace_stride, RolloutOutcome *outcomes, const TraceSpec &spec,
               const TraceLayout &layout, bool pose_row_major, const Step &step,
               const Command &command, const Terminate *terminate,
               std::span<const std::int64_t> ids) {
  const mjModel *m = panda.model();
  const bool keep = !children.empty();
  const pk::Pose F = pk::from_array(F_T_EE);
  const size_t nb = spec.bodies.size();
  if (nb) detail::PoolAccess::prepare_kinematics(pool);
  const detail::PoolAccess::TerminateCopies copies(pool, terminate);
  const bool pose = layout.has(TraceGroup::kEe) || layout.has(TraceGroup::kEeRotation);
  const auto nan_rows = [&](double *row, int from) {
    if (row && from < spec.rows)
      std::fill(row, row + size_t(spec.rows - from) * size_t(layout.row),
                std::numeric_limits<double>::quiet_NaN());
  };
  pool.each(n, [&](int i, int w, mjData *d) {
    double *row = trace ? trace + i * trace_stride : nullptr;
    double *bodies = spec.terminal_bodies && nb
                         ? spec.terminal_bodies + size_t(i) * nb * kBodyValues
                         : nullptr;
    mjData *kin = nb || terminate ? detail::PoolAccess::kinematics(pool, w) : nullptr;
    if (periods[i] == 0) {  // an identity rollout: the parent, bit for bit
      if (keep) children[i] = parent;
      if (outcomes) detail::parent_outcome(panda, d, parent.world(), arm, F_T_EE, outcomes[i]);
      if (bodies) {
        if (!outcomes) detail::restore_world(m, d, parent.world());
        detail::body_block(m, d, kin, spec.bodies, bodies);
      }
      if (results) results[i] = RolloutResult{};
      nan_rows(row, 0);
      return;
    }
    Control &c = *ctl[w];
    restore_worker(c, d, parent);
    Terminate *term = detail::PoolAccess::terminate(pool, w);
    const std::int64_t id = ids.empty() ? std::int64_t(i) : ids[size_t(i)];
    if (term) term->begin(id);
    int app = 0;          // the callback's code at the last period's step
    bool judged = false;  // it stopped the candidate, still running
    int k = 0;
    long long steps = 0;
    bool stepped = false;  // whether the last period ran its physics step
    const std::array<double, 13> *load = &kNoLoad;  // the last period's
    for (; k < periods[i] && c.status() == MotionStatus::kRunning; ++k) {
      const double t0 = d->time;
      const auto &s = step(c, d, i, k);
      stepped = d->time != t0;
      steps += stepped;
      load = &load_of(c, s, stepped);
      if (row) {
        std::array<double, 7> measured;
        std::array<double, 16> T;
        double command_buf[16], desired_buf[kCartesianDesired];
        detail::RowValues v;
        v.t = s.time;
        v.q = &q_of(c, s, d, measured);
        if (pose) T = pk::to_array(pk::forward(*v.q, F)), v.pose = &T;
        v.load = load;
        v.tau = tau_of(s);
        if (layout.has(TraceGroup::kCommand)) v.command = command(i, k, command_buf);
        if (layout.has(TraceGroup::kDesired))
          v.desired = desired_of(s, pose_row_major, desired_buf);
        detail::write_row(layout, panda, d, kin, arm, spec.bodies, v, row);
        row += layout.row;
      }
      if (term && stepped) {  // after the control's own checks for this step
        app = term->check(StepView(m, d, kin, id, i, k, 1, 1));
        if (app != 0) {
          judged = c.status() == MotionStatus::kRunning;
          ++k;
          break;
        }
      }
    }
    nan_rows(row, k);
    if (keep) c.capture_into(d, children[i]);
    if (outcomes) {
      detail::write_outcome(panda, d, arm, F_T_EE, *load,
                            c.status() == MotionStatus::kFault ? c.reason().c_str() : nullptr,
                            outcomes[i]);
      outcomes[i].app_reason = app;
      detail::write_cause(cause_of(c, judged, panda.config(), *load), outcomes[i]);
    }
    if (bodies) detail::body_block(m, d, kin, spec.bodies, bodies);
    if (results) {
      const MotionStatus st = c.status();
      RolloutResult r;
      r.status = judged ? RolloutStatus::kJudge : rollout_status(st);
      r.reason = judged ? app : 0;
      r.periods = k;
      r.steps = steps;
      r.stop_step = judged ? 1 : st == MotionStatus::kRunning ? 0 : stepped ? 1 : 0;
      results[i] = r;
    }
  });
}

// The parent's body block on the kernel's scratch (parent_outcome's).
void parent_bodies(const PandaModel &panda, Pool &pool, const Checkpoint &parent,
                   std::span<const int> bodies, double *out) {
  if (!out || bodies.empty()) return;
  detail::check_bodies(panda.model(), bodies);
  mjData *d = detail::PoolAccess::scratch(pool);
  detail::restore_world(panda.model(), d, parent.world());
  detail::body_block(panda.model(), d, d, bodies, out);
}

}  // namespace

// ---- TorquePool ----

TorquePool::TorquePool(const PandaModel &panda, TorqueConfig config, bool check_rate, int workers,
                       bool pin)
    : panda_(panda), c_(detail::checked(config)), check_rate_(check_rate),
      pool_(panda, workers, pin),
      arm_(detail::arm_bodies(panda)), F_T_EE_(hand_F_T_EE()) {
  for (int w = 0; w < workers; ++w)
    ctl_.push_back(prepared(panda, std::make_unique<TorqueControl>(panda, c_, check_rate_)));
}

std::span<const char *const> TorquePool::trace_columns() { return kColumns; }

void TorquePool::rollout(const Checkpoint &parent, const double *torques, size_t torques_stride,
                         const int *periods, int n, std::span<Checkpoint> children,
                         RolloutResult *results, double *trace, size_t trace_stride,
                         RolloutOutcome *outcomes, const TraceSpec *spec,
                         const Terminate *terminate, std::span<const std::int64_t> ids) {
  run(parent, torques, torques_stride, periods, n, children, results, trace, trace_stride,
      outcomes, spec ? *spec : TraceSpec{}, terminate, ids);
}

TraceLayout TorquePool::trace_layout(TraceColumns columns, int bodies) const {
  return detail::trace_layout("TorquePool", columns, 7, 0, true, bodies);
}

RolloutOutcome TorquePool::parent_outcome(const Checkpoint &parent, std::span<const int> bodies,
                                          double *body_block) {
  const TorqueControl &tc = *ctl_[0];
  parent.check(detail::CheckpointAccess::one(tc), Layout::kTorque,
               detail::CheckpointAccess::config_id(tc));
  RolloutOutcome out;
  detail::parent_outcome(panda_, pool_.scratch(), parent.world(), arm_, F_T_EE_, out);
  parent_bodies(panda_, pool_, parent, bodies, body_block);
  return out;
}

void TorquePool::run(const Checkpoint &parent, const double *torques, size_t torques_stride,
                     const int *periods, int n, std::span<Checkpoint> children,
                     RolloutResult *results, double *trace, size_t trace_stride,
                     RolloutOutcome *outcomes, const TraceSpec &spec,
                     const Terminate *terminate, std::span<const std::int64_t> ids) {
  // Every check before a worker is touched (docs/rollout.md).
  if (n < 0) throw std::invalid_argument("a batch cannot have a negative size");
  const TraceLayout layout = trace_layout(spec.columns, int(spec.bodies.size()));
  detail::check_bodies(panda_.model(), spec.bodies);
  detail::PoolAccess::check_terminate(pool_, terminate, ids, n);
  const TorqueControl &tc = *ctl_[0];
  parent.check(detail::CheckpointAccess::one(tc), Layout::kTorque,
               detail::CheckpointAccess::config_id(tc));
  check_branchable(parent);
  if (!children.empty() && static_cast<int>(children.size()) < n)
    throw std::invalid_argument("fewer children than items");
  if (n > 0 && !periods) throw std::invalid_argument("a batch needs period counts");
  check_items(pool_, n, periods, 7, [&](int i) {
    if (periods[i] < 0)
      throw std::invalid_argument("item " + std::to_string(i) + " has a negative period count");
    if (periods[i] > 0 && !torques) throw std::invalid_argument("a batch needs torques");
    if (periods[i] > 0) check_finite(torques + i * torques_stride, periods[i], i, "torque");
  });
  run_items(pool_, ctl_, panda_, arm_, F_T_EE_, parent, periods, n, children, results, trace,
            trace_stride, outcomes, spec, layout, false,
            [&](TorqueControl &c, mjData *d, int i, int k) -> const TorqueStep & {
              return c.step(d, torques + i * torques_stride + 7 * size_t(k));
            },
            [&](int i, int k, double *) { return torques + i * torques_stride + 7 * size_t(k); },
            terminate, ids);
}

// ---- JointImpedancePool ----

JointImpedancePool::JointImpedancePool(const PandaModel &panda, int workers, bool pin)
    : panda_(panda), pool_(panda, workers, pin), arm_(detail::arm_bodies(panda)),
      F_T_EE_(hand_F_T_EE()) {
  for (int w = 0; w < workers; ++w)
    ctl_.push_back(prepared(panda, std::make_unique<JointImpedance>(panda)));
}

std::span<const char *const> JointImpedancePool::trace_columns() { return kColumns; }

void JointImpedancePool::rollout(const Checkpoint &parent, const double *q_d, size_t q_d_stride,
                                 const double *dq_d, size_t dq_d_stride, const int *periods, int n,
                                 std::span<Checkpoint> children, RolloutResult *results,
                                 double *trace, size_t trace_stride,
                                 RolloutOutcome *outcomes, const TraceSpec *spec,
                                 const Terminate *terminate,
                                 std::span<const std::int64_t> ids) {
  run(parent, q_d, q_d_stride, dq_d, dq_d_stride, periods, n, children, results, trace,
      trace_stride, outcomes, spec ? *spec : TraceSpec{}, terminate, ids);
}

TraceLayout JointImpedancePool::trace_layout(TraceColumns columns, int bodies) const {
  return detail::trace_layout("JointImpedancePool", columns, 14, 0, true, bodies);
}

RolloutOutcome JointImpedancePool::parent_outcome(const Checkpoint &parent,
                                                  std::span<const int> bodies,
                                                  double *body_block) {
  parent.check(detail::CheckpointAccess::one(*ctl_[0]), Layout::kJointImpedance, 0);
  RolloutOutcome out;
  detail::parent_outcome(panda_, pool_.scratch(), parent.world(), arm_, F_T_EE_, out);
  parent_bodies(panda_, pool_, parent, bodies, body_block);
  return out;
}

void JointImpedancePool::run(const Checkpoint &parent, const double *q_d, size_t q_d_stride,
                             const double *dq_d, size_t dq_d_stride, const int *periods, int n,
                             std::span<Checkpoint> children, RolloutResult *results,
                             double *trace, size_t trace_stride, RolloutOutcome *outcomes,
                             const TraceSpec &spec, const Terminate *terminate,
                             std::span<const std::int64_t> ids) {
  if (n < 0) throw std::invalid_argument("a batch cannot have a negative size");
  const TraceLayout layout = trace_layout(spec.columns, int(spec.bodies.size()));
  detail::check_bodies(panda_.model(), spec.bodies);
  detail::PoolAccess::check_terminate(pool_, terminate, ids, n);
  parent.check(detail::CheckpointAccess::one(*ctl_[0]), Layout::kJointImpedance, 0);
  check_branchable(parent);
  if (!children.empty() && static_cast<int>(children.size()) < n)
    throw std::invalid_argument("fewer children than items");
  if (n > 0 && !periods) throw std::invalid_argument("a batch needs period counts");
  check_items(pool_, n, periods, 14, [&](int i) {
    if (periods[i] < 0)
      throw std::invalid_argument("item " + std::to_string(i) + " has a negative period count");
    if (periods[i] > 0 && (!q_d || !dq_d))
      throw std::invalid_argument("a batch needs q_d and dq_d");
    if (periods[i] > 0) {
      check_finite(q_d + i * q_d_stride, periods[i], i, "q_d");
      check_finite(dq_d + i * dq_d_stride, periods[i], i, "dq_d");
    }
  });
  run_items(pool_, ctl_, panda_, arm_, F_T_EE_, parent, periods, n, children, results, trace,
            trace_stride, outcomes, spec, layout, false,
            [&](JointImpedance &c, mjData *d, int i, int k) -> const JointImpedanceStep & {
              return c.step(d, q_d + i * q_d_stride + 7 * size_t(k),
                            dq_d + i * dq_d_stride + 7 * size_t(k));
            },
            [&](int i, int k, double *buf) {  // q_d, then dq_d
              const double *q = q_d + i * q_d_stride + 7 * size_t(k);
              const double *dq = dq_d + i * dq_d_stride + 7 * size_t(k);
              std::copy(q, q + 7, buf), std::copy(dq, dq + 7, buf + 7);
              return static_cast<const double *>(buf);
            },
            terminate, ids);
}

// ---- MotionPool ----

MotionPool::MotionPool(const PandaModel &panda, MotionConfig config, int workers, bool pin)
    : panda_(panda), c_(detail::checked(config)), pool_(panda, workers, pin),
      arm_(detail::arm_bodies(panda)),
      F_T_EE_(end_effector(config.F_T_NE, config.NE_T_EE)) {
  for (int w = 0; w < workers; ++w)
    ctl_.push_back(prepared(panda, std::make_unique<Motion>(panda, c_)));
}

MotionPool::MotionPool(const PandaModel &panda, MotionConfig config,
                       std::span<TorqueLaw *const> laws, bool pin)
    : panda_(panda), c_(detail::checked(config)), laws_(laws.begin(), laws.end()),
      pool_(panda, checked_laws(laws, config.external_torque, "MotionConfig"), pin),
      arm_(detail::arm_bodies(panda)), F_T_EE_(end_effector(config.F_T_NE, config.NE_T_EE)) {
  for (int w = 0; w < pool_.workers(); ++w)
    ctl_.push_back(prepared(panda, std::make_unique<Motion>(panda, c_, law_of(laws, w))));
}

std::span<const char *const> MotionPool::trace_columns() { return kColumns; }

void MotionPool::rollout(const Checkpoint &parent, const double *commands, size_t commands_stride,
                         const int *periods, int n, std::span<Checkpoint> children,
                         RolloutResult *results, const double *law_targets, size_t law_stride,
                         const bool *finish, double *trace, size_t trace_stride,
                         RolloutOutcome *outcomes, const TraceSpec *spec,
                         const Terminate *terminate, std::span<const std::int64_t> ids) {
  run(parent, commands, commands_stride, periods, n, children, results, law_targets, law_stride,
      finish, trace, trace_stride, outcomes, spec ? *spec : TraceSpec{}, terminate, ids);
}

TraceLayout MotionPool::trace_layout(TraceColumns columns, int bodies) const {
  return detail::trace_layout("MotionPool", columns, 7, kMotionDesired, true, bodies);
}

RolloutOutcome MotionPool::parent_outcome(const Checkpoint &parent, std::span<const int> bodies,
                                          double *body_block) {
  const Layout layout = !c_.external_torque && c_.controller == InternalController::kJointImpedance
                            ? Layout::kMotionJointImpedance
                            : Layout::kMotion;
  parent.check(detail::CheckpointAccess::one(*ctl_[0]), layout, motion_config_id(c_),
               detail::KernelAccess::law_size(*ctl_[0]), detail::KernelAccess::law_id(*ctl_[0]));
  RolloutOutcome out;
  detail::parent_outcome(panda_, pool_.scratch(), parent.world(), arm_, F_T_EE_, out);
  parent_bodies(panda_, pool_, parent, bodies, body_block);
  return out;
}

void MotionPool::run(const Checkpoint &parent, const double *commands, size_t commands_stride,
                     const int *periods, int n, std::span<Checkpoint> children,
                     RolloutResult *results, const double *law_targets, size_t law_stride,
                     const bool *finish, double *trace, size_t trace_stride,
                     RolloutOutcome *outcomes, const TraceSpec &spec,
                     const Terminate *terminate, std::span<const std::int64_t> ids) {
  if (n < 0) throw std::invalid_argument("a batch cannot have a negative size");
  const TraceLayout trace_cols = trace_layout(spec.columns, int(spec.bodies.size()));
  detail::check_bodies(panda_.model(), spec.bodies);
  detail::PoolAccess::check_terminate(pool_, terminate, ids, n);
  if (laws_.empty() && law_targets)
    throw std::invalid_argument("law targets need a pool with laws (an external torque, #97)");
  const Layout layout = !c_.external_torque && c_.controller == InternalController::kJointImpedance
                            ? Layout::kMotionJointImpedance
                            : Layout::kMotion;
  parent.check(detail::CheckpointAccess::one(*ctl_[0]), layout, motion_config_id(c_),
               detail::KernelAccess::law_size(*ctl_[0]), detail::KernelAccess::law_id(*ctl_[0]));
  check_branchable(parent);
  if (!children.empty() && static_cast<int>(children.size()) < n)
    throw std::invalid_argument("fewer children than items");
  if (n > 0 && !periods) throw std::invalid_argument("a batch needs period counts");
  const int width = laws_.empty() ? 0 : laws_[0]->target_width();
  check_items(pool_, n, periods, size_t(7 + width), [&](int i, int w) {
    if (periods[i] < 0)
      throw std::invalid_argument("item " + std::to_string(i) + " has a negative period count");
    if (periods[i] > 0 && !commands) throw std::invalid_argument("a batch needs commands");
    if (periods[i] > 0 && width && !law_targets)
      throw std::invalid_argument("a batch with laws needs law targets");
    if (periods[i] > 0) check_finite(commands + i * commands_stride, periods[i], i, "command");
    if (periods[i] > 0 && width)
      check_law_targets(*laws_[w], law_targets + i * law_stride, periods[i], i, width);
  });
  run_items(pool_, ctl_, panda_, arm_, F_T_EE_, parent, periods, n, children, results, trace,
            trace_stride, outcomes, spec, trace_cols, false,
            [&](Motion &c, mjData *d, int i, int k) -> const MotionPeriod & {
              const bool last = finish && finish[i] && k == periods[i] - 1;
              const double *cmd = commands + i * commands_stride + 7 * size_t(k);
              if (width)
                return c.step(d, cmd, law_targets + i * law_stride + size_t(width) * k,
                              last ? MotionFinish::kGenerator : MotionFinish::kNone);
              return c.step(d, cmd, last);
            },
            [&](int i, int k, double *) { return commands + i * commands_stride + 7 * size_t(k); },
            terminate, ids);
}

// ---- CartesianMotionPool ----

CartesianMotionPool::CartesianMotionPool(const PandaModel &panda, CartesianConfig config,
                                         int workers, bool pin)
    : panda_(panda), c_(detail::checked(config)), pool_(panda, workers, pin),
      arm_(detail::arm_bodies(panda)),
      F_T_EE_(end_effector(config.F_T_NE, config.NE_T_EE)) {
  for (int w = 0; w < workers; ++w)
    ctl_.push_back(prepared(panda, std::make_unique<CartesianMotion>(panda, c_)));
}

CartesianMotionPool::CartesianMotionPool(const PandaModel &panda, CartesianConfig config,
                                         std::span<TorqueLaw *const> laws, bool pin)
    : panda_(panda), c_(detail::checked(config)), laws_(laws.begin(), laws.end()),
      pool_(panda, checked_laws(laws, config.external_torque, "CartesianConfig"), pin),
      arm_(detail::arm_bodies(panda)), F_T_EE_(end_effector(config.F_T_NE, config.NE_T_EE)) {
  for (int w = 0; w < pool_.workers(); ++w)
    ctl_.push_back(
        prepared(panda, std::make_unique<CartesianMotion>(panda, c_, law_of(laws, w))));
}

std::span<const char *const> CartesianMotionPool::trace_columns() { return kColumns; }

void CartesianMotionPool::rollout(const Checkpoint &parent, const double *commands,
                                  size_t commands_stride, const double *elbows,
                                  size_t elbows_stride, const int *periods, int n,
                                  std::span<Checkpoint> children, RolloutResult *results,
                                  const double *law_targets, size_t law_stride,
                                  const bool *finish, double *trace, size_t trace_stride,
                                  RolloutOutcome *outcomes, const TraceSpec *spec,
                                  const Terminate *terminate,
                                  std::span<const std::int64_t> ids) {
  run(parent, commands, commands_stride, false, elbows, elbows_stride, periods, n, children,
      results, law_targets, law_stride, finish, trace, trace_stride, outcomes,
      spec ? *spec : TraceSpec{}, terminate, ids);
}

TraceLayout CartesianMotionPool::trace_layout(TraceColumns columns, int bodies) const {
  return detail::trace_layout("CartesianMotionPool", columns,
                              c_.type == CartesianType::kPose ? 16 : 6, kCartesianDesired, true,
                              bodies);
}

RolloutOutcome CartesianMotionPool::parent_outcome(const Checkpoint &parent,
                                                   std::span<const int> bodies,
                                                   double *body_block) {
  const Layout layout = !c_.external_torque && c_.controller == InternalController::kJointImpedance
                            ? Layout::kCartesianMotion
                            : Layout::kCartesianMotionExternal;
  parent.check(detail::CheckpointAccess::one(*ctl_[0]), layout, cartesian_config_id(c_),
               detail::KernelAccess::law_size(*ctl_[0]), detail::KernelAccess::law_id(*ctl_[0]));
  RolloutOutcome out;
  detail::parent_outcome(panda_, pool_.scratch(), parent.world(), arm_, F_T_EE_, out);
  parent_bodies(panda_, pool_, parent, bodies, body_block);
  return out;
}

void CartesianMotionPool::run(const Checkpoint &parent, const double *commands,
                              size_t commands_stride, bool row_major, const double *elbows,
                              size_t elbows_stride, const int *periods, int n,
                              std::span<Checkpoint> children, RolloutResult *results,
                              const double *law_targets, size_t law_stride, const bool *finish,
                              double *trace, size_t trace_stride, RolloutOutcome *outcomes,
                              const TraceSpec &spec, const Terminate *terminate,
                              std::span<const std::int64_t> ids) {
  if (n < 0) throw std::invalid_argument("a batch cannot have a negative size");
  const TraceLayout trace_cols = trace_layout(spec.columns, int(spec.bodies.size()));
  detail::check_bodies(panda_.model(), spec.bodies);
  detail::PoolAccess::check_terminate(pool_, terminate, ids, n);
  if (laws_.empty() && law_targets)
    throw std::invalid_argument("law targets need a pool with laws (an external torque, #97)");
  const Layout layout = !c_.external_torque && c_.controller == InternalController::kJointImpedance
                            ? Layout::kCartesianMotion
                            : Layout::kCartesianMotionExternal;
  parent.check(detail::CheckpointAccess::one(*ctl_[0]), layout, cartesian_config_id(c_),
               detail::KernelAccess::law_size(*ctl_[0]), detail::KernelAccess::law_id(*ctl_[0]));
  check_branchable(parent);
  if (!children.empty() && static_cast<int>(children.size()) < n)
    throw std::invalid_argument("fewer children than items");
  if (n > 0 && !periods) throw std::invalid_argument("a batch needs period counts");
  const bool pose = c_.type == CartesianType::kPose;
  const int width = pose ? 16 : 6;
  const int law_width = laws_.empty() ? 0 : laws_[0]->target_width();
  check_items(pool_, n, periods, size_t(width + (elbows ? 2 : 0) + law_width), [&](int i, int w) {
    if (periods[i] < 0)
      throw std::invalid_argument("item " + std::to_string(i) + " has a negative period count");
    if (periods[i] > 0 && !commands) throw std::invalid_argument("a batch needs commands");
    if (periods[i] > 0 && law_width && !law_targets)
      throw std::invalid_argument("a batch with laws needs law targets");
    if (periods[i] > 0) {
      check_finite(commands + i * commands_stride, periods[i], i, pose ? "pose" : "twist", width);
      if (elbows) check_finite(elbows + i * elbows_stride, periods[i], i, "elbow", 2);
      if (law_width)
        check_law_targets(*laws_[w], law_targets + i * law_stride, periods[i], i, law_width);
    }
  });
  run_items(pool_, ctl_, panda_, arm_, F_T_EE_, parent, periods, n, children, results, trace,
            trace_stride, outcomes, spec, trace_cols, row_major,
            [&](CartesianMotion &c, mjData *d, int i, int k) -> const CartesianPeriod & {
              const double *cmd = commands + i * commands_stride + width * size_t(k);
              std::array<double, 16> cols;
              if (row_major && pose) {  // NumPy's 4 x 4 to the column-major 16, exactly
                for (int r = 0; r < 4; ++r)
                  for (int col = 0; col < 4; ++col) cols[4 * col + r] = cmd[4 * r + col];
                cmd = cols.data();
              }
              const double *elbow = elbows ? elbows + i * elbows_stride + 2 * size_t(k) : nullptr;
              const bool last = finish && finish[i] && k == periods[i] - 1;
              if (law_width)
                return c.step(d, cmd, elbow,
                              law_targets + i * law_stride + size_t(law_width) * k,
                              last ? MotionFinish::kGenerator : MotionFinish::kNone);
              return c.step(d, cmd, elbow, last);
            },
            [&](int i, int k, double *) {  // as the caller laid it out
              return commands + i * commands_stride + width * size_t(k);
            },
            terminate, ids);
}

}  // namespace mj_franka
