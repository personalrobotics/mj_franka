#include "mj_franka/pool.hpp"

#include <stdexcept>

namespace mj_franka {

Pool::Worker::Worker(const PandaModel &p) : data(mj_makeData(p.model())), controller(p) {
  if (!data) throw std::runtime_error("mj_makeData failed");
}
Pool::Worker::~Worker() { mj_deleteData(data); }

Pool::Pool(const PandaModel &panda, int workers)
    : p_(panda), nint_(mj_stateSize(panda.model(), mjSTATE_INTEGRATION)) {
  if (workers < 1) throw std::invalid_argument("a pool needs at least one worker");
  for (int i = 0; i < workers; ++i) workers_.push_back(std::make_unique<Worker>(panda));
  for (int i = 1; i < workers; ++i) threads_.emplace_back(&Pool::work, this, i);
}

Pool::~Pool() {
  {
    std::lock_guard<std::mutex> hold(lock_);
    stop_ = true;
  }
  start_.notify_all();
  for (auto &t : threads_) t.join();
}

// The contract's composition (docs/contract.md): mj_resetData, mj_setState(INTEGRATION),
// mj_forward, then the controller block.
void Pool::restore_item(const Batch &b, int i, Worker &w) const {
  const mjModel *m = p_.model();
  mj_resetData(m, w.data);
  mj_setState(m, w.data, b.parent_world + i * b.parent_world_stride, mjSTATE_INTEGRATION);
  mj_forward(m, w.data);
  w.controller.restore(b.parent_controller + i * b.parent_controller_stride);
}

void Pool::save_item(const Batch &b, int i, Worker &w, const RunResult &r) const {
  if (b.child_world)
    mj_getState(p_.model(), w.data, b.child_world + static_cast<size_t>(i) * nint_,
                mjSTATE_INTEGRATION);
  if (b.child_controller) w.controller.save(b.child_controller + static_cast<size_t>(i) * kStateSize);
  if (b.results) b.results[i] = r;
}

void Pool::run_items(const Batch &b, void *context, Item item) {
  if (b.size <= 0) return;
  if (!b.parent_world || !b.parent_controller || !b.targets || !b.ticks)
    throw std::invalid_argument("a batch needs parents, targets and tick counts");
  errors_.assign(b.size, nullptr);
  if (workers_.size() == 1) {  // no hand-off at all
    for (int i = 0; i < b.size; ++i) {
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
      batch_size_ = b.size;
      next_.store(0, std::memory_order_relaxed);
      busy_ = static_cast<int>(workers_.size());
      ++generation_;
    }
    start_.notify_all();
    work(0);
    std::unique_lock<std::mutex> hold(lock_);
    done_.wait(hold, [this] { return busy_ == 0; });
    item_ = nullptr;
    context_ = nullptr;
  }
  for (auto &e : errors_)
    if (e) std::rethrow_exception(e);
}

// Worker 0 is the caller during run_items; the others loop here for the pool's lifetime.
void Pool::work(int worker) {
  long seen = 0;
  for (;;) {
    if (worker != 0) {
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
    if (worker == 0) return;
  }
}

}  // namespace mj_franka
