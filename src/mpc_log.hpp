// The bounded logs of SphereMpc and Mpc (mpc.hpp). Internal to the library; not installed.
#pragma once

#include <atomic>
#include <cstdint>
#include <vector>

namespace mj_franka::detail {

// A single-producer, single-consumer log of preallocated entries: push never allocates (it copies
// into an entry whose buffers already have their size) and never waits; a full log drops.
template <class T>
class Log {
 public:
  void init(int n, const T &shape) { buf_.assign(static_cast<size_t>(n), shape); }
  template <class F>
  bool push(F &&fill) {
    const std::int64_t w = written_.load(std::memory_order_relaxed);
    if (w - read_.load(std::memory_order_acquire) >= static_cast<std::int64_t>(buf_.size()))
      return false;
    fill(buf_[w % buf_.size()]);
    written_.store(w + 1, std::memory_order_release);
    return true;
  }
  // Apply f to every entry once, after init (e.g. to reserve capacity, so that push allocates no
  // more).
  template <class F>
  void prepare(F &&f) {
    for (T &x : buf_) f(x);
  }
  std::vector<T> drain() {
    const std::int64_t r = read_.load(std::memory_order_relaxed);
    const std::int64_t w = written_.load(std::memory_order_acquire);
    std::vector<T> out;
    out.reserve(static_cast<size_t>(w - r));
    for (std::int64_t k = r; k < w; ++k) out.push_back(buf_[k % buf_.size()]);
    read_.store(w, std::memory_order_release);
    return out;
  }

 private:
  std::vector<T> buf_;
  std::atomic<std::int64_t> written_{0}, read_{0};
};

}  // namespace mj_franka::detail
