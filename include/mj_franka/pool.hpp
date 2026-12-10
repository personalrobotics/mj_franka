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
#include <condition_variable>
#include <exception>
#include <memory>
#include <mutex>
#include <span>
#include <stdexcept>
#include <thread>
#include <vector>

#include "mj_franka/checkpoint.hpp"
#include "mj_franka/controller.hpp"

namespace mj_franka {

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
  RunResult *results = nullptr;        // size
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

  // Branch n children from one parent checkpoint: item i runs targets + i * targets_stride
  // (ticks[i] rows of 7) and writes children[i], a checkpoint carrying the parent's extra, and
  // results[i] (may be null). Throws std::invalid_argument unless the parent restores into this
  // pool's model. Children of another shape are reshaped first (that allocates); reusing them
  // allocates nothing. The parent is only read.
  template <class Judge>
  void rollout(const Checkpoint &parent, const double *targets, size_t targets_stride,
               const int *ticks, int n, std::span<Checkpoint> children, RunResult *results,
               const Judge &judge, bool forward = true) {
    parent.check(p_);
    if (static_cast<int>(children.size()) < n)
      throw std::invalid_argument("fewer children than items");
    for (int i = 0; i < n; ++i) {
      Checkpoint &c = children[i];
      if (!c.compatible(p_) || c.extra_size() != parent.extra_size())
        c = Checkpoint(p_, parent.extra_size());
      std::copy(parent.extra().begin(), parent.extra().end(), c.extra().begin());
    }
    Batch b;
    b.size = n;
    b.parent_world = parent.world().data(), b.parent_world_stride = 0;
    b.parent_controller = parent.controller().data(), b.parent_controller_stride = 0;
    b.targets = targets, b.targets_stride = targets_stride;
    b.ticks = ticks;
    b.results = results;
    b.forward = forward;
    struct Context {
      Pool *pool;
      const Batch *b;
      const Judge *judge;
      Checkpoint *children;
    } ctx{this, &b, &judge, children.data()};
    run_items(b, &ctx, [](void *p, int i, Worker &w) {
      const auto &c = *static_cast<Context *>(p);
      const Batch &b = *c.b;
      c.pool->restore_item(b, i, w);
      const RunResult r = w.controller.run(w.data, b.targets + i * b.targets_stride, b.ticks[i],
                                           *c.judge, b.forward, /*fresh=*/true);
      c.children[i].assign_state(c.pool->p_, w.data, w.controller);
      if (b.results) b.results[i] = r;
    });
  }
  void rollout(const Checkpoint &parent, const double *targets, size_t targets_stride,
               const int *ticks, int n, std::span<Checkpoint> children,
               RunResult *results = nullptr, bool forward = true) {
    rollout(parent, targets, targets_stride, ticks, n, children, results,
            [](const mjData *) { return 0; }, forward);
  }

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
  struct Worker {
    Worker(const PandaModel &p, int index);
    ~Worker();
    mjData *data;
    Controller controller;
    int index;
  };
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
  std::vector<std::unique_ptr<Worker>> workers_;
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
