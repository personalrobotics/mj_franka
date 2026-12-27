// #105's amended G3 instrument: the bytes a rollout kernel allocates and retains, by phase
// (bench/RELEASE_0_5.md, "G3 amended"). Memory only, never timing.
//
//   rollout_memory <case> <robot.xml> <panda|fr3> <workers> <batches>
//
// The scene, parents, paths and batches are bench/rollout_bench.cpp's, so the same source builds
// against 0.4.0 and 0.5. Cases: pool-{free,contact}, impedance-{free,contact}[-trace], and #100's
// ten modes as bench/rollout_bench.cpp runs them, <mode>-{free,contact}[-trace]
// (bench/q100_modes.hpp; #100's qualification, Q4), whose parent and commands are set up in setup.
//
// Every allocation is counted by its usable size, with the bytes live at each phase:
// - On Linux (glibc), by replacing malloc, calloc, realloc, free, posix_memalign, aligned_alloc
//   and memalign, which operator new, MuJoCo and every other library go through. This is the
//   gate's form.
// - Elsewhere, by replacing operator new and delete and MuJoCo's mju_user_malloc hook, which
//   covers mj_franka (it makes no raw C allocations) but not other libraries' C allocations.
//
// Thread stacks and other mmaps that are not malloc's are not counted. The resident set is
// reported beside every phase as a secondary diagnostic.
//
// Phases, in one process:
//   setup   from main's entry to the scene, the parents, the paths and the caller's buffers
//           (children, results, trace): the fixed process overhead
//   build   constructing the kernel with `workers` workers
//   first   the first batch: children reshaped, any storage grown on first use
//   steady  `batches` more batches: allocations here break the no-allocation contract
//   destroy destroying the kernel
// Per phase: the allocations and frees made, the bytes allocated, the change in live bytes, and
// the live bytes' high-water mark within it above its start. Output: one JSON line.
#include <sys/resource.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <new>
#include <numbers>
#include <string>
#include <vector>

#if defined(__linux__) && defined(__GLIBC__)
#include <malloc.h>
#define MJF_MEM_MALLOC 1
#elif defined(__APPLE__)
#include <malloc/malloc.h>
#endif

#include "mj_franka/impedance.hpp"
#include "mj_franka/pool.hpp"
#include "q100_modes.hpp"

namespace mem {
constinit std::atomic<long long> allocs{0}, frees{0}, allocated{0}, live{0}, high{0};

inline void on_alloc(size_t n) {
  allocs.fetch_add(1, std::memory_order_relaxed);
  allocated.fetch_add(static_cast<long long>(n), std::memory_order_relaxed);
  const long long now = live.fetch_add(static_cast<long long>(n), std::memory_order_relaxed) + n;
  long long h = high.load(std::memory_order_relaxed);
  while (now > h && !high.compare_exchange_weak(h, now, std::memory_order_relaxed)) {
  }
}
inline void on_free(size_t n) {
  frees.fetch_add(1, std::memory_order_relaxed);
  live.fetch_sub(static_cast<long long>(n), std::memory_order_relaxed);
}

#if defined(MJF_MEM_MALLOC)
inline size_t usable(void *p) { return malloc_usable_size(p); }
#elif defined(__APPLE__)
inline size_t usable(void *p) { return malloc_size(p); }
#else
#error "rollout_memory needs glibc or macOS"
#endif
}  // namespace mem

#if defined(MJF_MEM_MALLOC)
extern "C" {
void *__libc_malloc(size_t);
void *__libc_calloc(size_t, size_t);
void *__libc_realloc(void *, size_t);
void *__libc_memalign(size_t, size_t);
void __libc_free(void *);

void *malloc(size_t n) {
  void *p = __libc_malloc(n);
  if (p) mem::on_alloc(mem::usable(p));
  return p;
}
void *calloc(size_t a, size_t b) {
  void *p = __libc_calloc(a, b);
  if (p) mem::on_alloc(mem::usable(p));
  return p;
}
void *realloc(void *q, size_t n) {
  const size_t old = q ? mem::usable(q) : 0;
  void *p = __libc_realloc(q, n);
  if (p || n == 0) {
    if (q) mem::on_free(old);
    if (p) mem::on_alloc(mem::usable(p));
  }
  return p;
}
void free(void *p) {
  if (!p) return;
  mem::on_free(mem::usable(p));
  __libc_free(p);
}
void *memalign(size_t a, size_t n) {
  void *p = __libc_memalign(a, n);
  if (p) mem::on_alloc(mem::usable(p));
  return p;
}
void *aligned_alloc(size_t a, size_t n) { return memalign(a, n); }
int posix_memalign(void **out, size_t a, size_t n) {
  void *p = memalign(a, n);
  if (!p) return ENOMEM;
  *out = p;
  return 0;
}
}
#else
void *operator new(size_t n) {
  void *p = std::malloc(n ? n : 1);
  if (!p) throw std::bad_alloc();
  mem::on_alloc(mem::usable(p));
  return p;
}
void *operator new[](size_t n) { return operator new(n); }
void operator delete(void *p) noexcept {
  if (!p) return;
  mem::on_free(mem::usable(p));
  std::free(p);
}
void operator delete[](void *p) noexcept { operator delete(p); }
void operator delete(void *p, size_t) noexcept { operator delete(p); }
void operator delete[](void *p, size_t) noexcept { operator delete(p); }
void *mem_mju_malloc(size_t n) {
  void *p = std::malloc(n ? n : 1);
  if (p) mem::on_alloc(mem::usable(p));
  return p;
}
void mem_mju_free(void *p) { operator delete(p); }
#endif

using namespace mj_franka;

namespace {

constexpr int kItems = 32, kPeriods = 1000, kMove = 800, kTick = 10, kTicks = kPeriods / kTick;

[[noreturn]] void fail(const std::string &why) {
  std::fprintf(stderr, "FAIL: %s\n", why.c_str());
  std::exit(1);
}

long rss_kb() {
#if defined(__linux__)
  std::ifstream f("/proc/self/statm");
  long size = 0, resident = 0;
  f >> size >> resident;
  return resident * 4;  // 4 kB pages
#else
  return -1;  // not read on other hosts
#endif
}

long peak_rss_kb() {
  rusage u{};
  getrusage(RUSAGE_SELF, &u);
#ifdef __APPLE__
  return u.ru_maxrss / 1024;
#else
  return u.ru_maxrss;
#endif
}

struct Mark {
  long long allocs, frees, allocated, live;
  long rss, peak;
};

Mark mark() {
  return {mem::allocs.load(), mem::frees.load(), mem::allocated.load(), mem::live.load(),
          rss_kb(), peak_rss_kb()};
}

std::string phase(const char *name, const Mark &a, const Mark &b, long long high) {
  char buf[400];
  std::snprintf(buf, sizeof buf,
                "\"%s\": {\"allocs\": %lld, \"frees\": %lld, \"allocated_bytes\": %lld, "
                "\"live_change_bytes\": %lld, \"high_above_start_bytes\": %lld, "
                "\"rss_kb\": %ld, \"rss_change_kb\": %ld, \"peak_rss_kb\": %ld}",
                name, b.allocs - a.allocs, b.frees - a.frees, b.allocated - a.allocated,
                b.live - a.live, high - a.live, b.rss, b.rss - a.rss, b.peak);
  return buf;
}

}  // namespace

int main(int argc, char **argv) {
  const Mark m0 = mark();
#if !defined(MJF_MEM_MALLOC)
  mju_user_malloc = mem_mju_malloc;
  mju_user_free = mem_mju_free;
#endif
  if (argc != 6) fail("usage: rollout_memory <case> <robot.xml> <panda|fr3> <workers> <batches>");
  const std::string kase = argv[1], robot = argv[3];
  const int workers = std::atoi(argv[4]), batches = std::atoi(argv[5]);
  if (robot != "panda" && robot != "fr3") fail("robot must be panda or fr3");
  if (workers < 1 || batches < 1) fail("workers >= 1, batches >= 1");
  const char *known[] = {"pool-free", "pool-contact", "impedance-free", "impedance-contact",
                         "impedance-free-trace", "impedance-contact-trace"};
  const size_t dash = kase.find('-');
  const std::string mode = kase.substr(0, dash);
  const std::string rest = dash == std::string::npos ? "" : kase.substr(dash);
  const bool mode_case = q100::is_mode(mode) && (rest == "-free" || rest == "-contact" ||
                                                 rest == "-free-trace" || rest == "-contact-trace");
  if (!mode_case &&
      std::none_of(std::begin(known), std::end(known), [&](const char *k) { return kase == k; }))
    fail("unknown case " + kase);
  const bool contact = kase.find("contact") != std::string::npos;
  const bool traced = kase.size() > 6 && kase.compare(kase.size() - 6, 6, "-trace") == 0;
  const bool pool_case = kase.rfind("pool-", 0) == 0;
  const PandaConfig cfg = robot == "panda" ? PandaConfig::panda() : PandaConfig::fr3();

  // ---- setup: bench/rollout_bench.cpp's scene, parents and paths ----
  char error[1000] = "";
  mjSpec *spec = mj_parseXML(argv[2], nullptr, error, sizeof error);
  if (!spec) fail(error);
  std::array<double, 7> q0;
  std::array<double, 16> T0;
  {
    mjModel *m0m = mj_compile(spec, nullptr);
    if (!m0m) fail(mjs_getError(spec));
    mjData *d0 = mj_makeData(m0m);
    mj_resetDataKeyframe(m0m, d0, mj_name2id(m0m, mjOBJ_KEY, "home"));
    mj_forward(m0m, d0);
    const PandaModel p0(m0m, cfg);
    for (int j = 0; j < 7; ++j) q0[j] = d0->qpos[p0.qadr[j]];
    T0 = CartesianImpedance(p0, {}).forward(q0);
    mj_deleteData(d0);
    mj_deleteModel(m0m);
  }
  if (contact) {
    mjsGeom *g = mjs_addGeom(mjs_findBody(spec, "world"), nullptr);
    g->type = mjGEOM_SPHERE;
    g->size[0] = 0.05;
    g->pos[0] = T0[12] + 0.20, g->pos[1] = T0[13], g->pos[2] = T0[14];
    g->contype = 1, g->conaffinity = 2;
  }
  mjModel *m = mj_compile(spec, nullptr);
  if (!m) fail(mjs_getError(spec));
  mjData *d = mj_makeData(m);
  const PandaModel panda(m, cfg);
  const int home = mj_name2id(m, mjOBJ_KEY, "home");
  mj_resetDataKeyframe(m, d, home);
  mj_forward(m, d);

  std::vector<double> targets(size_t(kItems) * kPeriods * 16);
  for (int i = 0; i < kItems; ++i) {
    const double y = -0.30 + 0.60 * i / (kItems - 1);
    for (int k = 1; k <= kPeriods; ++k) {
      const double s = std::pow(std::sin(std::numbers::pi / 2 * std::min(k, kMove) / kMove), 2);
      double *t = targets.data() + (size_t(i) * kPeriods + k - 1) * 16;
      std::copy(T0.begin(), T0.end(), t);
      t[12] += 0.30 * s, t[13] += y * s;
    }
  }
  const ImpedanceConfig config;
  CartesianImpedance ci(panda, config);
  ci.start(d);
  const Checkpoint ci_parent = ci.capture(d);
  mj_resetDataKeyframe(m, d, home);
  mj_forward(m, d);
  Controller ctl(panda);
  ctl.reset(q0.data());
  const Checkpoint joint_parent = Checkpoint::capture(panda, d, ctl);

  std::vector<int> periods(kItems, kPeriods), ticks(kItems);
  const size_t tw = size_t(kPeriods) * kImpedanceTraceWidth;
  std::vector<double> trace(size_t(kItems) * tw, NAN);
  std::vector<ImpedanceResult> iresults(kItems);
  std::vector<RunResult> jresults(kItems);
  std::vector<double> joints(size_t(kItems) * kTicks * 7);
  if (pool_case) {
    std::vector<Checkpoint> scratch(kItems);
    ImpedancePool pool(panda, config, 1, false);
    pool.rollout(ci_parent, targets.data(), size_t(kPeriods) * 16, periods.data(), kItems,
                 scratch, iresults.data(), nullptr, trace.data(), tw);
    for (int i = 0; i < kItems; ++i) {
      ticks[i] = std::max(1, iresults[i].periods / kTick);
      for (int t = 0; t < ticks[i]; ++t) {
        const int k = iresults[i].periods < kTick ? 0 : (t + 1) * kTick - 1;
        const double *row = trace.data() + size_t(i) * tw + size_t(k) * kImpedanceTraceWidth;
        std::copy(row + 1, row + 8, joints.data() + (size_t(i) * kTicks + t) * 7);
      }
    }
  }
  std::unique_ptr<q100::Mode> mb;
  std::vector<RolloutResult> mresults(kItems);
  if (mode_case)
    mb = std::make_unique<q100::Mode>(panda, mode, kItems, kPeriods, targets.data(), ci_parent,
                                      workers);
  std::vector<Checkpoint> children(kItems);  // empty: the first batch reshapes them
  const auto batch = [&](ImpedancePool *ip, Pool *jp) {
    if (traced) std::fill(trace.begin(), trace.end(), NAN);
    if (mb)
      mb->run(children, mresults.data(), traced ? trace.data() : nullptr, traced ? tw : 0);
    else if (jp)
      jp->rollout(joint_parent, joints.data(), size_t(kTicks) * 7, ticks.data(), kItems, children,
                  jresults.data());
    else
      ip->rollout(ci_parent, targets.data(), size_t(kPeriods) * 16, periods.data(), kItems,
                  children, iresults.data(), nullptr, traced ? trace.data() : nullptr,
                  traced ? tw : 0);
  };

  // Marks and high-water marks only between phases: formatting allocates, so it waits for the end.
  long long h[5];
  const Mark m1 = mark();
  h[0] = mem::high.load();

  mem::high.store(mem::live.load());
  ImpedancePool *ipool =
      pool_case || mode_case ? nullptr : new ImpedancePool(panda, config, workers);
  Pool *jpool = pool_case ? new Pool(panda, workers) : nullptr;
  if (mb) mb->make_kernel();
  const Mark m2 = mark();
  h[1] = mem::high.load();

  mem::high.store(mem::live.load());
  batch(ipool, jpool);
  const Mark m3 = mark();
  h[2] = mem::high.load();

  mem::high.store(mem::live.load());
  for (int b = 0; b < batches; ++b) batch(ipool, jpool);
  const Mark m4 = mark();
  h[3] = mem::high.load();

  long long early = 0;
  for (int i = 0; i < kItems; ++i)
    early += mode_case   ? mresults[i].periods < kPeriods
             : pool_case ? jresults[i].ticks < ticks[i]
                         : iresults[i].periods < kPeriods;

  mem::high.store(mem::live.load());
  delete ipool;
  delete jpool;
  if (mb) mb->drop_kernel();
  const Mark m5 = mark();
  h[4] = mem::high.load();
  const std::string out[] = {phase("setup", m0, m1, h[0]), phase("build", m1, m2, h[1]),
                             phase("first", m2, m3, h[2]), phase("steady", m3, m4, h[3]),
                             phase("destroy", m4, m5, h[4])};

#if defined(MJF_MEM_MALLOC)
  const char *counter = "glibc malloc";
#else
  const char *counter = "operator new and mju_user_malloc";
#endif
  std::printf("{\"case\": \"%s\", \"robot\": \"%s\", \"workers\": %d, \"batches\": %d, "
              "\"items\": %d, \"early\": %lld, \"counter\": \"%s\", \"mujoco\": \"%s\", "
              "\"phases\": {",
              kase.c_str(), robot.c_str(), workers, batches, kItems, early, counter,
              mj_versionString());
  for (size_t i = 0; i < std::size(out); ++i) std::printf("%s%s", i ? ", " : "", out[i].c_str());
  std::printf("}}\n");
  mb.reset();
  mj_deleteData(d);
  mj_deleteModel(m);
  mj_deleteSpec(spec);
  return 0;
}
