#include "mj_franka/pool.hpp"

#include "cartesian_desired.hpp"
#include "mj_franka/motion.hpp"
#include "outcome.hpp"
#include "test_plants.hpp"
#include "trace_rows.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#endif

namespace mj_franka {

Pool::Worker::Worker(const PandaModel &p, int index)
    : data(mj_makeData(p.model())), controller(p), index(index) {
  if (!data) throw std::runtime_error("mj_makeData failed");
}
Pool::Worker::~Worker() {
  mj_deleteData(data);
  if (kin) mj_deleteData(kin);
}

void Pool::prepare_kinematics() {
  for (auto &w : workers_)
    if (!w->kin && !(w->kin = mj_makeData(p_.model())))
      throw std::runtime_error("mj_makeData failed");
}

Pool::Pool(const PandaModel &panda, int workers, bool pin)
    : p_(panda), nint_(mj_stateSize(panda.model(), mjSTATE_INTEGRATION)),
      arm_(detail::arm_bodies(panda)), F_T_EE_(end_effector(kFrankaHandF_T_NE, kIdentityTransform)) {
  if (workers < 1) throw std::invalid_argument("a pool needs at least one worker");
  for (int i = 0; i < workers; ++i) workers_.push_back(std::make_unique<Worker>(panda, i));
  staged_.resize(workers_.size());
  if (workers == 1) return;  // the caller runs every item itself
  std::vector<int> cpus;
#ifdef __linux__
  cpu_set_t allowed;
  if (pin && sched_getaffinity(0, sizeof(allowed), &allowed) == 0)
    for (int c = 0; c < CPU_SETSIZE; ++c)
      if (CPU_ISSET(c, &allowed)) cpus.push_back(c);
#endif
  for (int i = 0; i < workers; ++i) {
    threads_.emplace_back(&Pool::work, this, i);
#ifdef __linux__
    if (!cpus.empty()) {
      cpu_set_t one;
      CPU_ZERO(&one);
      CPU_SET(cpus[i % cpus.size()], &one);
      pthread_setaffinity_np(threads_.back().native_handle(), sizeof(one), &one);
    }
#endif
  }
}

Pool::~Pool() {
  {
    std::lock_guard<std::mutex> hold(lock_);
    stop_ = true;
  }
  start_.notify_all();
  for (auto &t : threads_) t.join();
  if (scratch_) mj_deleteData(scratch_);
}

// The contract's composition (docs/contract.md): mj_resetData, mj_setState(INTEGRATION),
// mj_forward, then the controller block.
void Pool::restore_item(const Batch &b, int i, Worker &w) const {
#ifdef MJF_TEST_PLANTS
  namespace tp = test_plants;
  // volatile: the compiler may not elide the new. thread_local: every worker runs this at once,
  // and a pointer they shared would be freed twice (a heap corruption in the planted build).
  static thread_local double *volatile allocated;
  if (tp::defect == tp::kPoolAllocate) allocated = new double(0.0), delete allocated;
  std::vector<double> before;  // what the previous candidate left on the worker
  if (tp::defect == tp::kPoolKeepWarmstart)
    before.assign(w.data->qacc_warmstart, w.data->qacc_warmstart + p_.model()->nv);
  if (tp::defect == tp::kPoolKeepController) {
    before.resize(kStateSize);
    w.controller.save(before.data());
  }
#endif
  restore_state(p_, w.data, w.controller, b.parent_world + i * b.parent_world_stride,
                b.parent_controller + i * b.parent_controller_stride);
#ifdef MJF_TEST_PLANTS
  if (tp::defect == tp::kPoolKeepWarmstart)
    std::copy(before.begin(), before.end(), w.data->qacc_warmstart);
  if (tp::defect == tp::kPoolKeepController) w.controller.restore(before.data());
#endif
}

void Pool::save_item(const Batch &b, int i, Worker &w, const RunResult &r) const {
  if (b.child_world)
    mj_getState(p_.model(), w.data, b.child_world + static_cast<size_t>(i) * nint_,
                mjSTATE_INTEGRATION);
  if (b.child_controller) w.controller.save(b.child_controller + static_cast<size_t>(i) * kStateSize);
  if (b.rollout_results) b.rollout_results[i] = rollout_result(r);
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  if (b.results) b.results[i] = r;
#pragma GCC diagnostic pop
}

RolloutResult Pool::rollout_result(const RunResult &r, bool within) {
  RolloutResult out;
  switch (r.stop) {
    case Stop::kNone: out.status = RolloutStatus::kComplete; break;
    case Stop::kReflex: out.status = RolloutStatus::kReflex; break;
    case Stop::kTask: out.status = RolloutStatus::kJudge; break;
    case Stop::kLimit: out.status = RolloutStatus::kLimit; break;
  }
  out.reason = r.stop == Stop::kTask ? r.task_code : 0;
  out.periods = r.ticks;
  out.steps = r.steps;
  out.stop_step = r.stop == Stop::kNone ? 0 : r.stop_substep;
  if (within && r.stop == Stop::kTask) out.status = RolloutStatus::kJudgeStep;
  return out;
}

void Pool::check_terminate(const Terminate *t, std::span<const std::int64_t> ids, int n) const {
  if (!ids.empty() && static_cast<int>(ids.size()) != n)
    throw std::invalid_argument("ids must have one entry per item (" + std::to_string(ids.size()) +
                                " for " + std::to_string(n) + ")");
  if (t && t->model_id() != 0 && t->model_id() != p_.model_id())
    throw std::invalid_argument(
        "the terminate callback was built for another model (its model_id does not match the "
        "pool's)");
}

// Strongly exception-safe: every copy is made before any worker holds one, so a clone() that
// throws or returns null leaves every worker as it was (no copy attached), and the exception
// reaches the caller. Only the kinematics scratch may have been made, which holds no state.
void Pool::clone_terminate(const Terminate &t) {
  prepare_kinematics();
  try {
    for (auto &s : staged_) {
      s = t.clone();
      if (!s) throw std::invalid_argument("the terminate callback's clone() returned null");
    }
  } catch (...) {
    for (auto &s : staged_) s.reset();
    throw;
  }
  for (size_t i = 0; i < workers_.size(); ++i) workers_[i]->term = std::move(staged_[i]);
}

void Pool::release_terminate() noexcept {
  for (auto &w : workers_) w->term.reset();
}

// Controller::tick's steps and run()'s decisions, with the callback after each physics step. The
// physics is call for call tick()'s, so that a callback that never stops changes nothing.
Pool::Checked Pool::checked_tick(Worker &w, const double *q, int tick, int candidate,
                                 std::int64_t id, bool forward, bool fresh) const {
  const mjModel *m = p_.model();
  mjData *d = w.data;
  Controller &ctl = w.controller;
  Terminate &term = *w.term;
  const int substeps = p_.config().substeps;
  const bool each = term.every_step();
  ctl.begin_tick(d, q);
  int steps = 0, code = 0;
  bool reflex = false;
  for (int s = 0; s < substeps; ++s) {
    if (s > 0 || !fresh) mj_step1(m, d);
    ctl.after_step1(d);
    mj_step2(m, d);
    reflex = ctl.after_step2(d);  // the robot's check at this step comes first
    ++steps;
    if (each || s == substeps - 1)
      code = term.check(StepView(m, d, w.kin, id, candidate, tick, s + 1, substeps));
    if (reflex || code != 0) break;
  }
  if (forward) mj_forward(m, d);
  const double use = ctl.limit_use(d);  // the monitored limit, over the steps the tick ran
  Checked out;
  out.r.ticks = 1;
  out.r.steps = steps;
  out.r.stop_substep = steps;
  out.app_reason = code;
  if (reflex) {
    out.r.stop = Stop::kReflex;
  } else if (use > 1.0) {
    out.r.stop = Stop::kLimit;
  } else if (code != 0) {
    out.r.stop = Stop::kTask;
    out.r.task_code = code;
    out.within = steps < substeps;
  }
  return out;
}

void Pool::prepare(const Checkpoint &parent, const double *targets, size_t targets_stride,
                   const int *ticks, int n, std::span<Checkpoint> children,
                   const TraceSpec &spec, const Terminate *terminate,
                   std::span<const std::int64_t> ids) {
  if (n < 0) throw std::invalid_argument("a batch cannot have a negative size");
  detail::check_bodies(p_.model(), spec.bodies);
  check_terminate(terminate, ids, n);
  parent.check(p_, Layout::kTick, 0);
  const RolloutStatus s = parent.status();
  if (!branchable(s))
    throw std::invalid_argument(std::string("the parent ended with status ") + to_string(s) +
                                " and cannot be branched from (docs/rollout.md)");
  if (!children.empty() && static_cast<int>(children.size()) < n)
    throw std::invalid_argument("fewer children than items");
  if (n > 0 && !ticks) throw std::invalid_argument("a batch needs tick counts");
  for (int i = 0; i < n; ++i) {
    if (ticks[i] < 0)
      throw std::invalid_argument("item " + std::to_string(i) + " has a negative tick count");
    if (ticks[i] > 0 && !targets) throw std::invalid_argument("a batch needs targets");
    const double *t = targets ? targets + i * targets_stride : nullptr;
    for (int k = 0; k < 7 * ticks[i]; ++k)
      if (!std::isfinite(t[k]))
        throw std::invalid_argument("item " + std::to_string(i) + "'s target at tick " +
                                    std::to_string(k / 7) + " is not finite");
  }
  for (int i = 0; i < (children.empty() ? 0 : n); ++i) {
    Checkpoint &c = children[i];
    if (!c.compatible(p_, Layout::kTick, 0) || c.extra_size() != parent.extra_size() ||
        c.control_size() != parent.control_size())
      c = Checkpoint(p_, parent.extra_size());
    std::copy(parent.extra().begin(), parent.extra().end(), c.extra().begin());
  }
  if (!spec.bodies.empty()) prepare_kinematics();
}

void Pool::copy_parent(const Checkpoint &parent, Checkpoint &child) const {
  std::copy(parent.buf_.begin(), parent.buf_.end(), child.buf_.begin());
}

void Pool::save_child(Worker &w, const RunResult &r, bool within, Checkpoint &child) const {
  mj_getState(p_.model(), w.data, child.buf_.data(), mjSTATE_INTEGRATION);
  w.controller.save(child.buf_.data() + nint_);
  // The control's state, not the result: a judge's stop leaves the controller running. A stop
  // inside the tick (judge_step) leaves it mid-tick, which no batch may branch from.
  const RolloutStatus s = r.stop == Stop::kReflex  ? RolloutStatus::kReflex
                          : r.stop == Stop::kLimit ? RolloutStatus::kLimit
                          : within                 ? RolloutStatus::kJudgeStep
                                                   : RolloutStatus::kComplete;
  child.control_mut()[0] = static_cast<double>(s);
}

void Pool::save_outcome(const Worker &w, const RunResult &r, RolloutOutcome &out) const {
  const std::array<double, 13> &load = w.controller.last_tick().load;
  detail::write_outcome(p_, w.data, arm_, F_T_EE_, load, nullptr, out);
  switch (r.stop) {
    case Stop::kNone: break;
    case Stop::kReflex: detail::write_cause(detail::reflex_cause(p_.config(), load), out); break;
    case Stop::kLimit:
      detail::write_cause(detail::limit_cause(w.controller.last_limits()), out);
      break;
    case Stop::kTask: detail::write_cause(StopCause{RolloutCause::kApplication}, out); break;
  }
}

void Pool::zero_outcome(const Checkpoint &parent, Worker &w, RolloutOutcome &out) const {
  detail::parent_outcome(p_, w.data, parent.world(), arm_, F_T_EE_, out);
}

mjData *Pool::scratch() {
  if (!scratch_ && !(scratch_ = mj_makeData(p_.model())))
    throw std::runtime_error("mj_makeData failed");
  return scratch_;
}

RolloutOutcome Pool::parent_outcome(const Checkpoint &parent, std::span<const int> bodies,
                                    double *body_block) {
  parent.check(p_, Layout::kTick, 0);
  RolloutOutcome out;
  mjData *d = scratch();
  detail::parent_outcome(p_, d, parent.world(), arm_, F_T_EE_, out);
  if (body_block && !bodies.empty()) {
    detail::check_bodies(p_.model(), bodies);
    detail::body_block(p_.model(), d, d, bodies, body_block);
  }
  return out;
}

std::span<const char *const> Pool::trace_columns() {
  static constexpr const char *kColumns[] = {
      "t",     "q0",    "q1",    "q2",     "q3",     "q4",     "q5",     "q6",    "x",
      "y",     "z",     "contact", "load0", "load1", "load2", "load3", "load4", "load5",
      "load6", "load7", "load8", "load9",  "load10", "load11", "load12"};
  return kColumns;
}

TraceLayout Pool::trace_layout(TraceColumns columns, int bodies) const {
  return detail::trace_layout("Pool", columns, 7, 0, false, bodies);
}

void Pool::trace_tick(Worker &w, const double *target, const TraceSpec &spec,
                      const TraceLayout &layout, double *row) const {
  const mjData *d = w.data;
  std::array<double, 7> q;
  for (int j = 0; j < 7; ++j) q[j] = d->qpos[p_.qadr[j]];
  std::array<double, 16> T;
  detail::RowValues v;
  v.t = d->time;
  v.q = &q;
  if (layout.has(TraceGroup::kEe) || layout.has(TraceGroup::kEeRotation))
    T = detail::pose(p_, d, F_T_EE_), v.pose = &T;
  v.load = &w.controller.last_tick().load;
  v.command = target;
  detail::write_row(layout, p_, d, w.kin, arm_, spec.bodies, v, row);
}

void Pool::end_item(const Checkpoint &parent, int i, Worker &w, const TraceSpec &spec,
                    const TraceLayout &layout, double *row, int ticks, bool restore) const {
  if (row && ticks < spec.rows)
    std::fill(row, row + size_t(spec.rows - ticks) * size_t(layout.row),
              std::numeric_limits<double>::quiet_NaN());
  const size_t nb = spec.bodies.size();
  if (!spec.terminal_bodies || !nb) return;
  if (restore) detail::restore_world(p_.model(), w.data, parent.world());
  detail::body_block(p_.model(), w.data, w.kin, spec.bodies,
                     spec.terminal_bodies + size_t(i) * nb * kBodyValues);
}

void Pool::run_items(const Batch &b, void *context, Item item) {
  if (b.size <= 0) return;
  if (!b.parent_world || !b.parent_controller || !b.targets || !b.ticks)
    throw std::invalid_argument("a batch needs parents, targets and tick counts");
  run_items(b.size, context, item);
}

void Pool::run_items(int n, void *context, Item item) {
  if (n <= 0) return;
  errors_.assign(n, nullptr);
  if (workers_.size() == 1) {  // no hand-off at all
    for (int i = 0; i < n; ++i) {
      try {
        item(context, i, *workers_[0]);
      } catch (...) {
        errors_[i] = std::current_exception();
      }
    }
  } else {
    {
      std::lock_guard<std::mutex> hold(lock_);
      item_ = item;
      context_ = context;
      batch_size_ = n;
      next_.store(0, std::memory_order_relaxed);
      busy_ = static_cast<int>(workers_.size());
      ++generation_;
    }
    start_.notify_all();
    std::unique_lock<std::mutex> hold(lock_);
    done_.wait(hold, [this] { return busy_ == 0; });
    item_ = nullptr;
    context_ = nullptr;
  }
  for (auto &e : errors_)
    if (e) std::rethrow_exception(e);
}

// Each pool thread loops here for the pool's lifetime; the caller waits in run_items.
void Pool::work(int worker) {
  long seen = 0;
  for (;;) {
    {
      std::unique_lock<std::mutex> hold(lock_);
      start_.wait(hold, [&] { return stop_ || generation_ != seen; });
      if (stop_) return;
      seen = generation_;
    }
    for (int i; (i = next_.fetch_add(1, std::memory_order_relaxed)) < batch_size_;) {
      try {
        item_(context_, i, *workers_[worker]);
      } catch (...) {
        errors_[i] = std::current_exception();
      }
    }
    {
      std::lock_guard<std::mutex> hold(lock_);
      if (--busy_ == 0) done_.notify_one();
    }
  }
}

}  // namespace mj_franka
