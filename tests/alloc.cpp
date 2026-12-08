// Steady state allocates nothing (issue #2): after a warmup batch, further batches through a pool
// (one worker, and several) and further ticks through a bare controller make no C++ allocation
// and no MuJoCo allocation, on free-motion, sustained-contact and reflex-terminated edges.
//
//   alloc <scene_dir> <reference_dir>
//
// C++ allocations are counted by replacing the global operator new; MuJoCo's by its
// mju_user_malloc hook. Exits 1 with the counts if any allocation happens.
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <new>

#include "mj_franka/pool.hpp"
#include "support.hpp"

namespace {
std::atomic<long> news{0}, mallocs{0};
std::atomic<bool> counting{false};
void *count_malloc(size_t n) {
  if (counting) ++mallocs;
  // MuJoCo's own allocator aligns to 64 bytes, and mjModel's buffer layout relies on it.
  return std::aligned_alloc(64, (n + 63) / 64 * 64);
}
void count_free(void *p) { std::free(p); }
}  // namespace

void *operator new(size_t n) {
  if (counting) ++news;
  if (void *p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}
void *operator new[](size_t n) { return operator new(n); }
void operator delete(void *p) noexcept { std::free(p); }
void operator delete[](void *p) noexcept { std::free(p); }
void operator delete(void *p, size_t) noexcept { std::free(p); }
void operator delete[](void *p, size_t) noexcept { std::free(p); }

namespace t = mjf_test;
using namespace mj_franka;

int main(int argc, char **argv) {
  if (argc != 3) {
    std::fprintf(stderr, "usage: alloc <scene_dir> <reference_dir>\n");
    return 2;
  }
  mju_user_malloc = count_malloc;
  mju_user_free = count_free;
  const std::string scene = argv[1], ref = argv[2];
  mjModel *m = mj_loadModel((scene + "/assembly.mjb").c_str(), nullptr);
  const t::AssemblyJudge judge(m, t::read_scene(scene + "/assembly.scene"));
  const PandaModel panda(m, PandaConfig::assembly_m1());
  const auto cases = t::read_scene(ref + "/bench_cases.txt");
  const t::Array parents = t::read_npy(ref + "/parents.npy");
  const t::Array targets = t::read_npy(ref + "/targets.npy");
  const size_t S = parents.shape[1], A = targets.shape[1], T = targets.shape[2];
  const int nint = mj_stateSize(m, mjSTATE_INTEGRATION);

  // Two expansions: the free parent's 18 children and the contact parent's 18, which include
  // the corpus's reflex-terminated edges.
  std::vector<double> pw, pc, q;
  std::vector<int> lens;
  int reflexes = 0;
  for (const char *key : {"free_parent", "contact_parent"}) {
    const size_t p = static_cast<size_t>(cases.at(key)[0]);
    const double *node = parents.f8.data() + p * S;
    for (size_t a = 0; a < A; ++a) {
      pw.insert(pw.end(), node, node + nint);
      double block[kStateSize];
      t::assembly_to_library(node + nint, block);
      pc.insert(pc.end(), block, block + kStateSize);
      const double *e = targets.f8.data() + (p * A + a) * T * 7;
      q.insert(q.end(), e, e + T * 7);
      int n = 0;
      while (n < static_cast<int>(T) && !std::isnan(e[7 * n])) ++n;
      lens.push_back(n);
    }
  }
  const int B = static_cast<int>(lens.size());
  std::vector<double> cw(pw.size()), cc(pc.size());
  std::vector<RunResult> res(B);
  Batch b;
  b.size = B;
  b.parent_world = pw.data(), b.parent_world_stride = nint;
  b.parent_controller = pc.data(), b.parent_controller_stride = kStateSize;
  b.targets = q.data(), b.targets_stride = T * 7;
  b.ticks = lens.data();
  b.child_world = cw.data(), b.child_controller = cc.data(), b.results = res.data();

  int failures = 0;
  {  // control: the counters see both kinds of allocation (a new pool makes mjData and threads)
    news = mallocs = 0;
    counting = true;
    { Pool fresh(panda, 2); }
    counting = false;
    std::printf("control: building a pool: %ld C++ and %ld MuJoCo allocations\n", news.load(),
                mallocs.load());
    if (news == 0 || mallocs == 0) {
      std::printf("FAIL: the allocation counters do not count\n");
      return 1;
    }
  }
  for (int workers : {1, 4}) {
    Pool pool(panda, workers);
    pool.rollout(b, judge);  // warmup
    reflexes = 0;
    for (const auto &r : res) reflexes += r.stop == Stop::kReflex;
    news = mallocs = 0;
    counting = true;
    for (int k = 0; k < 3; ++k) pool.rollout(b, judge);
    counting = false;
    std::printf("pool, %d worker(s): %d edges x 3 batches (%d reflex-terminated): %ld C++ and %ld "
                "MuJoCo allocations\n",
                workers, B, reflexes, news.load(), mallocs.load());
    failures += news != 0 || mallocs != 0;
  }

  // A bare controller on the caller's mjData, through the embedding path's tick.
  {
    mjData *d = mj_makeData(m);
    Controller c(panda);
    auto edge = [&](int i) {
      mj_resetData(m, d);
      mj_setState(m, d, pw.data() + static_cast<size_t>(i) * nint, mjSTATE_INTEGRATION);
      mj_forward(m, d);
      c.restore(pc.data() + static_cast<size_t>(i) * kStateSize);
      c.run(d, q.data() + static_cast<size_t>(i) * T * 7, lens[i], judge);
    };
    for (int i = 0; i < B; ++i) edge(i);
    news = mallocs = 0;
    counting = true;
    for (int i = 0; i < B; ++i) edge(i);
    counting = false;
    std::printf("controller: %d edges: %ld C++ and %ld MuJoCo allocations\n", B, news.load(),
                mallocs.load());
    failures += news != 0 || mallocs != 0;
    mj_deleteData(d);
  }
  if (reflexes == 0) {
    std::printf("FAIL: no reflex-terminated edge was covered\n");
    return 1;
  }
  std::printf(failures ? "FAIL\n" : "PASS\n");
  mj_deleteModel(m);
  return failures ? 1 : 0;
}
