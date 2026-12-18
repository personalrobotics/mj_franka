// Allocations counted while `counting` is set (issue #95): operator new on every platform, and
// on Linux (glibc) malloc, calloc and realloc too, which libraries' C allocations go through.
// Include in one translation unit of a test program only: it replaces the global allocators.
#pragma once

#include <atomic>
#include <cstdlib>
#include <new>

namespace count_alloc {
constinit inline std::atomic<long> news{0}, mallocs{0};
constinit inline std::atomic<bool> counting{false};
#if defined(__linux__) && defined(__GLIBC__)
constexpr bool kMallocCounted = true;
#else
constexpr bool kMallocCounted = false;
#endif
// Allocations since the last call.
inline long take() { return news.exchange(0) + mallocs.exchange(0); }
}  // namespace count_alloc

// On Linux the malloc below counts operator new's own allocation, so it is counted once.
void *operator new(size_t n) {
  if (!count_alloc::kMallocCounted && count_alloc::counting.load(std::memory_order_relaxed))
    ++count_alloc::news;
  if (void *p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}
void *operator new[](size_t n) { return operator new(n); }
void operator delete(void *p) noexcept { std::free(p); }
void operator delete[](void *p) noexcept { std::free(p); }
void operator delete(void *p, size_t) noexcept { std::free(p); }
void operator delete[](void *p, size_t) noexcept { std::free(p); }
#if defined(__linux__) && defined(__GLIBC__)
extern "C" {
void *__libc_malloc(size_t);
void *__libc_calloc(size_t, size_t);
void *__libc_realloc(void *, size_t);
void *malloc(size_t n) {
  if (count_alloc::counting.load(std::memory_order_relaxed)) ++count_alloc::mallocs;
  return __libc_malloc(n);
}
void *calloc(size_t a, size_t b) {
  if (count_alloc::counting.load(std::memory_order_relaxed)) ++count_alloc::mallocs;
  return __libc_calloc(a, b);
}
void *realloc(void *p, size_t n) {
  if (count_alloc::counting.load(std::memory_order_relaxed)) ++count_alloc::mallocs;
  return __libc_realloc(p, n);
}
}
#endif
