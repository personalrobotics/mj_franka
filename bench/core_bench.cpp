// The library behind reference/baseline.cpp's bench interface, so reference/bench.py times the two
// against each other on identical inputs (docs/benchmark.md):
//
//   core_bench bench <scene_dir> <ref_dir> <case> <workers> <reps> <warmup>
//   cases: edge-free edge-contact batch-free batch-contact corpus (all edges, own parents), each with the prefix raw- (no
//          task judgement: the reflex and limits only, as Python's Pool.rollout runs; bench/py_bench.py
//          is the same benchmark through the Python package)
//
// A repetition is one Pool::rollout of the case's edges from their shared parent with mj_assembly's
// task judgement: restore, run, judge every tick, and write each child's world and controller
// state and result. The output digest is computed over the same bytes as the baseline's (verdict,
// then the child in mj_assembly's 318-scalar layout), so equal digests mean equal outputs.
#include <chrono>
#include <cinttypes>
#include <cstdio>

#include "../tests/support.hpp"
#include "mj_franka/pool.hpp"

namespace t = mjf_test;
using namespace mj_franka;

namespace {

int verdict_of(const RunResult &r) {
  switch (r.stop) {
    case Stop::kNone: return t::kOk;
    case Stop::kReflex: return t::kReflex;
    case Stop::kTask: return r.task_code;
    case Stop::kLimit: return t::kLimit;
  }
  return -1;
}

int bench(const std::string &scene, const std::string &ref, const std::string &name, int workers,
          int reps, int warmup) {
  using clock = std::chrono::steady_clock;
  const bool raw = name.rfind("raw-", 0) == 0;
  const std::string kase = raw ? name.substr(4) : name;
  const auto c0 = clock::now();
  mjModel *m = mj_loadModel((scene + "/assembly.mjb").c_str(), nullptr);
  if (!m) throw std::runtime_error("cannot load the model");
  const PandaModel panda(m, PandaConfig::assembly_m1());
  Pool pool(panda, workers);
  const double cold = std::chrono::duration<double>(clock::now() - c0).count();
  const t::AssemblyJudge judge(m, t::read_scene(scene + "/assembly.scene"));

  const auto cases = t::read_scene(ref + "/bench_cases.txt");
  const t::Array parents = t::read_npy(ref + "/parents.npy");
  const t::Array targets = t::read_npy(ref + "/targets.npy");
  const size_t S = parents.shape[1], A = targets.shape[1], T = targets.shape[2];
  const int nint = pool.state_size();
  if (S != static_cast<size_t>(nint) + 48) throw std::runtime_error("corpus does not match scene");

  // corpus: all P x A edges, each from its own parent; otherwise one edge or one expansion.
  const size_t P = parents.shape[0];
  int parent = 0, first = 0, n;
  const bool corpus = kase == "corpus";
  if (kase == "edge-free" || kase == "edge-contact") {
    const int e = static_cast<int>(cases.at(kase == "edge-free" ? "free_edge" : "contact_edge")[0]);
    parent = e / static_cast<int>(A), first = e % static_cast<int>(A), n = 1;
  } else if (kase == "batch-free" || kase == "batch-contact") {
    parent = static_cast<int>(cases.at(kase == "batch-free" ? "free_parent" : "contact_parent")[0]);
    first = 0, n = static_cast<int>(A);
  } else if (corpus) {
    n = static_cast<int>(P * A);
  } else {
    throw std::runtime_error("unknown case " + kase);
  }
  // Item i's parent node.
  auto node_of = [&](int i) { return parents.f8.data() + (corpus ? i / A : parent) * S; };
  std::vector<double> blocks(static_cast<size_t>(corpus ? P : 1) * kStateSize);
  for (size_t k = 0; k < (corpus ? P : 1); ++k)
    t::assembly_to_library(parents.f8.data() + (corpus ? k : parent) * S + nint,
                           blocks.data() + k * kStateSize);
  const double *q = targets.f8.data() + (parent * A + first) * T * 7;
  std::vector<int> ticks(n);
  for (int i = 0; i < n; ++i)
    while (ticks[i] < static_cast<int>(T) && !std::isnan(q[i * T * 7 + 7 * ticks[i]])) ++ticks[i];
  std::vector<double> world(static_cast<size_t>(n) * nint), ctrl(static_cast<size_t>(n) * kStateSize);
  std::vector<RunResult> results(n);
  std::vector<double> pw, pc;  // corpus: per-item parents
  Batch b;
  b.size = n;
  if (corpus) {
    // Per-item parents: each expansion's 18 items share one parent node; a Batch has one stride,
    // so lay the parents out per item.
    pw.resize(static_cast<size_t>(n) * nint), pc.resize(static_cast<size_t>(n) * kStateSize);
    for (int i = 0; i < n; ++i) {
      std::copy(node_of(i), node_of(i) + nint, pw.begin() + static_cast<size_t>(i) * nint);
      std::copy(blocks.begin() + (i / A) * kStateSize, blocks.begin() + (i / A + 1) * kStateSize,
                pc.begin() + static_cast<size_t>(i) * kStateSize);
    }
    b.parent_world = pw.data(), b.parent_world_stride = nint;
    b.parent_controller = pc.data(), b.parent_controller_stride = kStateSize;
  } else {
    b.parent_world = node_of(0), b.parent_world_stride = 0;
    b.parent_controller = blocks.data(), b.parent_controller_stride = 0;
  }
  b.targets = q, b.targets_stride = T * 7;
  b.ticks = ticks.data();
  b.child_world = world.data(), b.child_controller = ctrl.data(), b.results = results.data();

  auto rollout = [&] { raw ? pool.rollout(b) : pool.rollout(b, judge); };
  for (int w = 0; w < warmup; ++w) rollout();
  std::vector<double> seconds(reps);
  for (int k = 0; k < reps; ++k) {
    const auto t0 = clock::now();
    rollout();
    seconds[k] = std::chrono::duration<double>(clock::now() - t0).count();
  }

  // The baseline's digest: verdict, then integration state, command_q, the parent's commanded TCP
  // pose (a target edge leaves it unchanged), last_tau, reflex, previous targets.
  std::uint64_t h = 1469598103934665603ull;
  auto mix = [&h](const void *p, size_t len) {
    const auto *c = static_cast<const unsigned char *>(p);
    for (size_t i = 0; i < len; ++i) h = (h ^ c[i]) * 1099511628211ull;
  };
  for (int i = 0; i < n; ++i) {
    const int v = verdict_of(results[i]);
    mix(&v, sizeof(int));
    const double *cb = ctrl.data() + static_cast<size_t>(i) * kStateSize;
    mix(world.data() + static_cast<size_t>(i) * nint, nint * sizeof(double));
    mix(cb, 7 * sizeof(double));
    mix(node_of(i) + nint + 7, 12 * sizeof(double));
    mix(cb + 7, 29 * sizeof(double));
  }
  std::printf("{\"case\": \"%s\", \"workers\": %d, \"edges\": %d, \"cold_init_s\": %.9g, "
              "\"output_fnv1a\": \"%016" PRIx64 "\", \"seconds\": [",
              name.c_str(), workers, n, cold, h);
  for (int k = 0; k < reps; ++k) std::printf("%s%.9g", k ? ", " : "", seconds[k]);
  std::printf("]}\n");
  mj_deleteModel(m);
  return 0;
}

}  // namespace

int main(int argc, char **argv) {
  try {
    if (argc == 8 && std::string(argv[1]) == "bench")
      return bench(argv[2], argv[3], argv[4], std::atoi(argv[5]), std::atoi(argv[6]),
                   std::atoi(argv[7]));
    std::fprintf(stderr,
                 "usage: core_bench bench <scene_dir> <ref_dir> <case> <workers> <reps> <warmup>\n");
    return 2;
  } catch (const std::exception &e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }
}
