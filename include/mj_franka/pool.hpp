// Batched rollouts on a persistent pool of workers (docs/api.md).
//
// Each worker owns one mjData and one Controller over the shared, read-only model; the pool is
// built once and reused for every batch, so a batch allocates nothing. An item restores its
// parent (the world as docs/contract.md composes it, then the controller block), runs its targets
// to the first failing tick, and writes its child and result into caller-provided buffers. Items
// are independent: the result of an item does not depend on the worker that ran it, the batch's
// other items, or their order.
#pragma once

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <condition_variable>
#include <exception>
#include <memory>
#include <mutex>
#include <span>
#include <stdexcept>
#include <thread>
#include <type_traits>
#include <vector>

#include "mj_franka/checkpoint.hpp"
#include "mj_franka/controller.hpp"
#include "mj_franka/outcome.hpp"
#include "mj_franka/rollout.hpp"
#include "mj_franka/terminate.hpp"
#include "mj_franka/trace.hpp"

namespace mj_franka {

namespace detail {
struct PoolAccess;  // the batch kernels' shared loop (src/pool_access.hpp)
}

// One batch. Strides are in doubles between consecutive items; a stride of 0 shares one parent
// across all items (the siblings of an expansion). Output pointers may be null.
struct Batch {
  int size = 0;
  const double *parent_world = nullptr;  // mjSTATE_INTEGRATION, state_size() each
  size_t parent_world_stride = 0;
  const double *parent_controller = nullptr;  // kStateSize each
  size_t parent_controller_stride = 0;
  const double *targets = nullptr;  // up to max_ticks x 7 each
  size_t targets_stride = 0;
  const int *ticks = nullptr;  // each item's number of target rows
  double *child_world = nullptr;       // size x state_size()
  double *child_controller = nullptr;  // size x kStateSize
  RolloutResult *rollout_results = nullptr;  // size
  // 0.4's result form (deprecated; removal targeted for 0.6, docs/rollout.md).
  [[deprecated("use rollout_results (docs/rollout.md)")]] RunResult *results = nullptr;
  bool forward = true;                 // each tick's closing mj_forward (see Controller::run)
};

class Pool {
 public:
  // workers >= 1. One worker runs every item on the calling thread. More start that many threads,
  // which wait between batches while the caller waits during one. With pin (Linux), thread i is
  // bound to the i-th CPU the process may run on (wrapping around): unbound threads migrate
  // between the CPU's cache domains, and on a 32-core Threadripper that made an 18-worker batch
  // 1.35x slower. Pass pin = false when several pools or other busy threads share those CPUs.
  // The calling thread's own affinity is never changed.
  Pool(const PandaModel &panda, int workers, bool pin = true);
  ~Pool();
  Pool(const Pool &) = delete;
  Pool &operator=(const Pool &) = delete;

  int workers() const { return static_cast<int>(workers_.size()); }
  // The world state size of one item: mj_stateSize(model, mjSTATE_INTEGRATION).
  int state_size() const { return nint_; }

  // Run a batch with no task judgement (the controller's reflex and limits only).
  void rollout(const Batch &b) {
    rollout(b, [](const mjData *) { return 0; });
  }
  // Run a batch with judge, any callable int(const mjData*) that is safe to call concurrently
  // from several workers (0 = the tick passes). It is inlined into each worker's tick loop.
  template <class Judge>
  void rollout(const Batch &b, const Judge &judge) {
    struct Context {
      Pool *pool;
      const Batch *b;
      const Judge *judge;
    } ctx{this, &b, &judge};
    run_items(b, &ctx, [](void *p, int i, Worker &w) {
      const auto &c = *static_cast<Context *>(p);
      const Batch &b = *c.b;
      c.pool->restore_item(b, i, w);
      const RunResult r = w.controller.run(w.data, b.targets + i * b.targets_stride, b.ticks[i],
                                           *c.judge, b.forward, /*fresh=*/true);
      c.pool->save_item(b, i, w, r);
    });
  }

  // Branch n children from one parent checkpoint (docs/rollout.md): item i runs targets +
  // i * targets_stride (ticks[i] rows of 7, ticks[i] >= 0) and writes children[i], a tick
  // checkpoint carrying the parent's extra, and results[i] (may be null). Before any worker is
  // touched it throws std::invalid_argument unless the parent is a tick checkpoint of this pool's
  // model that may be branched from (its status complete), there are enough children, every
  // ticks[i] is >= 0 and every target row to be run is finite; the pool is then unchanged. A
  // candidate of 0 ticks is an identity rollout: its child is the parent, bit for bit. Children of
  // another shape are reshaped first (that allocates); reusing them allocates nothing. An empty
  // children span asks for none (docs/outcomes.md, children=False): no child is captured. The
  // parent is only read. outcomes, if given, gets each candidate's terminal record
  // (docs/outcomes.md): the state its child is captured from, the end effector the Franka Hand's;
  // a zero-period candidate's is the parent's (parent_outcome()). trace, if given, gets ticks[i]
  // rows from trace + i * trace_stride, one per tick, of spec's groups (TorquePool's, torque.hpp;
  // trace_layout() gives their offsets), after the tick (and its closing mj_forward): t the
  // simulated time, q and dq mjData's, the end effector the Franka Hand's, contact mjData's
  // contact list, load the tick's last step's, command the tick's 7 targets; no tau or desired.
  // A tick the reflex stops ends early: its row is at the step it stopped at. The
  // physics, children and results are the same with a trace or without.
  //
  // terminate (the form without a judge; docs/outcomes.md, "Application termination"), if given,
  // is cloned once per worker on the calling thread and checked after each physics step (or each
  // tick's last, with every_step() false), with ids[i] (default i) as candidate i's id; ids, if
  // not empty, has n entries. At each step the robot's checks come first: the reflex at the step,
  // then, after the tick, the monitored limit over the steps the tick ran; either wins over the
  // callback, whose code is then outcomes[i].app_reason. A callback's stop at a tick's last step
  // is judge (branchable); before it, judge_step: the tick ends at that step (and its closing
  // mj_forward), the child is the state after it and is not branchable, and stop_step names it.
  // Throws std::invalid_argument, before any worker is touched, for a callback built for another
  // model or ids of another size. Without terminate the batch is unchanged, and with one that
  // never stops it is bitwise the same.
  template <class Judge>
  void rollout(const Checkpoint &parent, const double *targets, size_t targets_stride,
               const int *ticks, int n, std::span<Checkpoint> children, RolloutResult *results,
               const Judge &judge, bool forward = true, RolloutOutcome *outcomes = nullptr,
               double *trace = nullptr, size_t trace_stride = 0,
               const TraceSpec *spec = nullptr) {
    branch(parent, targets, targets_stride, ticks, n, children, judge, forward, outcomes,
           [results](int i, const RunResult &r, bool within) {
             if (results) results[i] = rollout_result(r, within);
           },
           trace, trace_stride, spec ? *spec : TraceSpec{});
  }
  void rollout(const Checkpoint &parent, const double *targets, size_t targets_stride,
               const int *ticks, int n, std::span<Checkpoint> children,
               RolloutResult *results = nullptr, bool forward = true,
               RolloutOutcome *outcomes = nullptr, double *trace = nullptr,
               size_t trace_stride = 0, const TraceSpec *spec = nullptr,
               const Terminate *terminate = nullptr, std::span<const std::int64_t> ids = {}) {
    branch(parent, targets, targets_stride, ticks, n, children, [](const mjData *) { return 0; },
           forward, outcomes,
           [results](int i, const RunResult &r, bool within) {
             if (results) results[i] = rollout_result(r, within);
           },
           trace, trace_stride, spec ? *spec : TraceSpec{}, terminate, ids);
  }
  // 0.4's form, with RunResult (deprecated; removal targeted for 0.6, docs/rollout.md). R is
  // deduced, so a literal nullptr picks the RolloutResult form above.
  template <class R, class Judge, std::enable_if_t<std::is_same_v<R, RunResult>, int> = 0>
  [[deprecated("use RolloutResult (docs/rollout.md)")]] void rollout(
      const Checkpoint &parent, const double *targets, size_t targets_stride, const int *ticks,
      int n, std::span<Checkpoint> children, R *results, const Judge &judge,
      bool forward = true) {
    branch(parent, targets, targets_stride, ticks, n, children, judge, forward, nullptr,
           [results](int i, const RunResult &r, bool) {
             if (results) results[i] = r;
           });
  }
  template <class R, std::enable_if_t<std::is_same_v<R, RunResult>, int> = 0>
  [[deprecated("use RolloutResult (docs/rollout.md)")]] void rollout(
      const Checkpoint &parent, const double *targets, size_t targets_stride, const int *ticks,
      int n, std::span<Checkpoint> children, R *results, bool forward = true) {
    branch(parent, targets, targets_stride, ticks, n, children, [](const mjData *) { return 0; },
           forward, nullptr, [results](int i, const RunResult &r, bool) {
             if (results) results[i] = r;
           });
  }

  // The command period: one tick of steps_per_period() physics steps.
  double period_s() const { return p_.config().tick; }
  int steps_per_period() const { return p_.config().substeps; }
  // The default trace's columns: ImpedancePool's 25, one row per tick.
  static std::span<const char *const> trace_columns();
  // The trace's layout for columns, following bodies bodies (TraceSpec, docs/outcomes.md).
  // std::invalid_argument for tau or desired, which Pool's trace has not.
  TraceLayout trace_layout(TraceColumns columns, int bodies = 0) const;

  // A RunResult as the contract's result; within: a Terminate stopped it inside its last tick
  // (judge_step).
  static RolloutResult rollout_result(const RunResult &r, bool within = false);

  // The parent's terminal record (docs/outcomes.md, batch.start), as a zero-period candidate's:
  // its world restored as a worker restores it, on a scratch mjData the pool makes on first use,
  // with zero load. On the calling thread, between batches. Throws std::invalid_argument for a
  // parent of another model or layout, as rollout does.
  // With bodies and body_block, also body_block (bodies.size() x kBodyValues) := the parent's
  // bodies, as TraceSpec::terminal_bodies.
  RolloutOutcome parent_outcome(const Checkpoint &parent, std::span<const int> bodies = {},
                                double *body_block = nullptr);

  // Run f(i, worker, data) for every item i in [0, n) on the pool's workers: worker is the
  // index (in [0, workers())) of the worker running the item, data its mjData over the pool's
  // model. For work other than joint-target runs (CartesianImpedance's batches, impedance.hpp).
  // f must be safe to call concurrently for different workers. Allocates nothing.
  template <class F>
  void each(int n, const F &f) {
    run_items(n, const_cast<F *>(&f), [](void *p, int i, Worker &w) {
      (*static_cast<const F *>(p))(i, w.index, w.data);
    });
  }

 private:
  // The kernels built on a pool share its scratch mjData for their parent_outcome().
  friend class ImpedancePool;
  friend class TorquePool;
  friend class JointImpedancePool;
  friend class MotionPool;
  friend class CartesianMotionPool;
  friend struct detail::PoolAccess;
  mjData *scratch();  // made on first use
  // Each worker's scratch mjData for post-integration body kinematics (TraceSpec::bodies), made
  // on the calling thread, before the first batch that follows bodies.
  void prepare_kinematics();
  mjData *kinematics(int worker) const { return workers_[size_t(worker)]->kin; }
  // Before a batch with terminate (on the calling thread, after its checks): each worker's own
  // copy (clone()) and its kinematics scratch for StepView::body(). release_terminate() destroys
  // the copies; a TerminateCopies does both around a batch.
  void clone_terminate(const Terminate &t);
  void release_terminate() noexcept;
  Terminate *terminate(int worker) const { return workers_[size_t(worker)]->term.get(); }
  // Throws std::invalid_argument for a callback of another model or ids of another size than n.
  void check_terminate(const Terminate *t, std::span<const std::int64_t> ids, int n) const;
  struct TerminateCopies {
    TerminateCopies(Pool &pool, const Terminate *t) : pool(pool), on(t != nullptr) {
      if (t) pool.clone_terminate(*t);
    }
    ~TerminateCopies() {
      if (on) pool.release_terminate();
    }
    TerminateCopies(const TerminateCopies &) = delete;
    TerminateCopies &operator=(const TerminateCopies &) = delete;
    Pool &pool;
    bool on;
  };
  struct Worker {
    Worker(const PandaModel &p, int index);
    ~Worker();
    mjData *data;
    mjData *kin = nullptr;  // prepare_kinematics()'s
    std::unique_ptr<Terminate> term;  // the batch's copy (clone_terminate)
    Controller controller;
    int index;
  };
  // One tick of run() with term checked after its physics steps (rollout's terminate): the same
  // physics, call for call, as Controller::tick and run(); a robot stop wins over the callback.
  struct Checked {
    RunResult r;
    bool within = false;  // the callback stopped it before the tick's last step (judge_step)
    int app_reason = 0;   // the callback's code at the tick's last step run
  };
  Checked checked_tick(Worker &w, const double *q, int tick, int candidate, std::int64_t id,
                       bool forward, bool fresh) const;
  // The checks before a branch touches any worker, and the children's shapes; with bodies, the
  // workers' kinematics scratch.
  void prepare(const Checkpoint &parent, const double *targets, size_t targets_stride,
               const int *ticks, int n, std::span<Checkpoint> children,
               const TraceSpec &spec = {}, const Terminate *terminate = nullptr,
               std::span<const std::int64_t> ids = {});
  // A traced tick's row (rollout's trace), after the tick.
  void trace_tick(Worker &w, const double *target, const TraceSpec &spec,
                  const TraceLayout &layout, double *row) const;
  // After item i: its rows from ticks to spec.rows NaN (row its next row, or null), and its
  // terminal bodies (restore: the parent's world restored on the worker first).
  void end_item(const Checkpoint &parent, int i, Worker &w, const TraceSpec &spec,
                const TraceLayout &layout, double *row, int ticks, bool restore) const;
  template <class Judge, class Out>
  void branch(const Checkpoint &parent, const double *targets, size_t targets_stride,
              const int *ticks, int n, std::span<Checkpoint> children, const Judge &judge,
              bool forward, RolloutOutcome *outcomes, const Out &out, double *trace = nullptr,
              size_t trace_stride = 0, const TraceSpec &spec = {},
              const Terminate *terminate = nullptr, std::span<const std::int64_t> ids = {}) {
    const TraceLayout layout = trace_layout(spec.columns, int(spec.bodies.size()));
    prepare(parent, targets, targets_stride, ticks, n, children, spec, terminate, ids);
    const TerminateCopies copies(*this, terminate);
    Batch b;
    b.size = n;
    b.parent_world = parent.world().data(), b.parent_world_stride = 0;
    b.parent_controller = parent.controller().data(), b.parent_controller_stride = 0;
    b.targets = targets, b.targets_stride = targets_stride;
    b.ticks = ticks;
    b.forward = forward;
    struct Context {
      Pool *pool;
      const Checkpoint *parent;
      const Batch *b;
      const Judge *judge;
      Checkpoint *children;  // null: none (an empty span)
      RolloutOutcome *outcomes;
      const Out *out;
      double *trace;
      size_t trace_stride;
      const TraceSpec *spec;
      const TraceLayout *layout;
      std::span<const std::int64_t> ids;
    } ctx{this,     &parent,  &b,           &judge, children.empty() ? nullptr : children.data(),
          outcomes, &out,     trace,        trace_stride, &spec, &layout, ids};
    run_items(n, &ctx, [](void *p, int i, Worker &w) {
      const auto &c = *static_cast<Context *>(p);
      const Batch &b = *c.b;
      const TraceSpec &spec = *c.spec;
      double *row = c.trace ? c.trace + i * c.trace_stride : nullptr;
      if (b.ticks[i] == 0) {  // an identity rollout: the parent, bit for bit
        if (c.children) c.pool->copy_parent(*c.parent, c.children[i]);
        if (c.outcomes) c.pool->zero_outcome(*c.parent, w, c.outcomes[i]);
        c.pool->end_item(*c.parent, i, w, spec, *c.layout, row, 0, !c.outcomes);
        (*c.out)(i, RunResult{}, false);
        return;
      }
      c.pool->restore_item(b, i, w);
      const double *targets = b.targets + i * b.targets_stride;
      Terminate *term = w.term.get();
      const std::int64_t id = c.ids.empty() ? std::int64_t(i) : c.ids[size_t(i)];
      if (term) term->begin(id);
      RunResult r;
      bool within = false;
      int app_reason = 0;
      if (!row && !term) {
        r = w.controller.run(w.data, targets, b.ticks[i], *c.judge, b.forward, /*fresh=*/true);
      } else {  // tick by tick, as run() steps them, a row after each
        for (int k = 0; k < b.ticks[i]; ++k) {
          const bool fresh = k == 0 ? true : b.forward;
          RunResult t;
          if (term) {
            const Checked ct =
                c.pool->checked_tick(w, targets + 7 * size_t(k), k, i, id, b.forward, fresh);
            t = ct.r, within = ct.within, app_reason = ct.app_reason;
          } else {
            t = w.controller.run(w.data, targets + 7 * size_t(k), 1, *c.judge, b.forward, fresh);
          }
          r.ticks += t.ticks, r.steps += t.steps, r.stop_substep = t.stop_substep;
          r.stop = t.stop, r.task_code = t.task_code;
          if (row) {
            c.pool->trace_tick(w, targets + 7 * size_t(k), spec, *c.layout, row);
            row += c.layout->row;
          }
          if (t.stop != Stop::kNone) break;
        }
      }
      if (c.children) c.pool->save_child(w, r, within, c.children[i]);
      if (c.outcomes) {
        c.pool->save_outcome(w, r, c.outcomes[i]);
        c.outcomes[i].app_reason = app_reason;
      }
      c.pool->end_item(*c.parent, i, w, spec, *c.layout, row, r.ticks, false);
      (*c.out)(i, r, within);
    });
  }
  void copy_parent(const Checkpoint &parent, Checkpoint &child) const;
  void save_child(Worker &w, const RunResult &r, bool within, Checkpoint &child) const;
  // A candidate's terminal record from its worker's state after its run r, with r's cause; a
  // zero-period one's, the parent's restored on its worker.
  void save_outcome(const Worker &w, const RunResult &r, RolloutOutcome &out) const;
  void zero_outcome(const Checkpoint &parent, Worker &w, RolloutOutcome &out) const;
  void restore_item(const Batch &b, int i, Worker &w) const;
  void save_item(const Batch &b, int i, Worker &w, const RunResult &r) const;
  // Run item(context, i, worker) for every item; a plain function pointer, so that starting a
  // batch allocates nothing.
  using Item = void (*)(void *, int, Worker &);
  void run_items(const Batch &b, void *context, Item item);
  void run_items(int n, void *context, Item item);
  void work(int worker);

  const PandaModel &p_;
  int nint_;
  std::vector<char> arm_;            // per body: whether it belongs to the arm (contact flag)
  std::array<double, 16> F_T_EE_{};  // the terminal record's end effector: the Franka Hand's
  mjData *scratch_ = nullptr;        // parent_outcome()'s, made on first use
  std::vector<std::unique_ptr<Worker>> workers_;
  // clone_terminate's copies before they are committed to the workers: one per worker, made with
  // the pool, so that a batch allocates nothing beyond the copies themselves.
  std::vector<std::unique_ptr<Terminate>> staged_;
  std::vector<std::thread> threads_;
  // The batch in flight: items are claimed by an atomic counter (dynamic schedule).
  std::mutex lock_;
  std::condition_variable start_, done_;
  long generation_ = 0;
  int busy_ = 0;
  bool stop_ = false;
  int batch_size_ = 0;
  Item item_ = nullptr;
  void *context_ = nullptr;
  std::atomic<int> next_{0};
  std::vector<std::exception_ptr> errors_;
};

}  // namespace mj_franka
