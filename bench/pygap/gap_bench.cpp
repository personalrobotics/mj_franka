// The Python/native gap study's native side (bench/pygap/README.md): #105's rollout instrument
// (bench/rollout_bench.cpp) with the candidate count and horizon as arguments and per-repetition
// process probes, written against 0.4's API.
//
//   gap_bench <pool|impedance> <free|contact> <robot.xml> <panda|fr3> <n> <T> <workers> <reps>
//             <warmup>
//
// The same scene, parents and paths as rollout_bench, with n candidates (lateral offsets spread
// over [-0.30, 0.30] m) of T periods of 1 ms; the move takes 0.8 T. The pool kernel runs T / 10
// ticks. No trace is timed. Output: one JSON line with every timed repetition's seconds, and per
// repetition the other threads' on-CPU and run-queue seconds, minor faults, voluntary and
// involuntary context switches, and the CPUs and average frequency of those threads; plus the
// process's affinity, thread count, MXCSR and mapped libraries, and an output digest.
#include <sys/resource.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <numbers>
#include <string>
#include <vector>

#include <mujoco/mujoco.h>

#include "mj_franka/impedance.hpp"
#include "mj_franka/pool.hpp"
#include "probe.hpp"

using namespace mj_franka;

namespace {

constexpr int kTick = 10;

struct Fnv {
  std::uint64_t h = 1469598103934665603ULL;
  void add(const void *p, size_t n) {
    const auto *b = static_cast<const unsigned char *>(p);
    for (size_t i = 0; i < n; ++i) h = (h ^ b[i]) * 1099511628211ULL;
  }
  template <class T>
  void add(const T &v) { add(&v, sizeof v); }
};

[[noreturn]] void fail(const std::string &why) {
  std::fprintf(stderr, "FAIL: %s\n", why.c_str());
  std::exit(1);
}

}  // namespace

int main(int argc, char **argv) {
  if (argc != 10)
    fail("usage: gap_bench <pool|impedance> <free|contact> <robot.xml> <panda|fr3> <n> <T> "
         "<workers> <reps> <warmup>");
  const std::string kernel = argv[1], scene = argv[2], robot = argv[4];
  const int n = std::atoi(argv[5]), T = std::atoi(argv[6]), workers = std::atoi(argv[7]);
  const int reps = std::atoi(argv[8]), warmup = std::atoi(argv[9]);
  if ((kernel != "pool" && kernel != "impedance") || (scene != "free" && scene != "contact"))
    fail("kernel pool|impedance, scene free|contact");
  if (robot != "panda" && robot != "fr3") fail("robot must be panda or fr3");
  if (n < 1 || T < kTick || T % kTick || workers < 1 || reps < 1 || warmup < 0)
    fail("n >= 1, T a positive multiple of 10, workers >= 1, reps >= 1, warmup >= 0");
  const bool pool_case = kernel == "pool", contact = scene == "contact";
  const int ticks_max = T / kTick, move = T * 4 / 5;
  const PandaConfig cfg = robot == "panda" ? PandaConfig::panda() : PandaConfig::fr3();

  using clock = std::chrono::steady_clock;
  char error[1000] = "";
  mjSpec *spec = mj_parseXML(argv[3], nullptr, error, sizeof error);
  if (!spec) fail(error);
  std::array<double, 7> q0;
  std::array<double, 16> T0;
  {
    mjModel *m0 = mj_compile(spec, nullptr);
    if (!m0) fail(mjs_getError(spec));
    mjData *d0 = mj_makeData(m0);
    mj_resetDataKeyframe(m0, d0, mj_name2id(m0, mjOBJ_KEY, "home"));
    mj_forward(m0, d0);
    const PandaModel p0(m0, cfg);
    for (int j = 0; j < 7; ++j) q0[j] = d0->qpos[p0.qadr[j]];
    T0 = CartesianImpedance(p0, {}).forward(q0);
    mj_deleteData(d0);
    mj_deleteModel(m0);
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

  std::vector<double> targets(size_t(n) * T * 16);
  for (int i = 0; i < n; ++i) {
    const double y = n == 1 ? 0.0 : -0.30 + 0.60 * i / (n - 1);
    for (int k = 1; k <= T; ++k) {
      const double s = std::pow(std::sin(std::numbers::pi / 2 * std::min(k, move) / move), 2);
      double *t = targets.data() + (size_t(i) * T + k - 1) * 16;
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

  std::vector<int> periods(n, T), ticks(n);
  const size_t tw = size_t(T) * kImpedanceTraceWidth;
  std::vector<Checkpoint> children(n);
  std::vector<ImpedanceResult> iresults(n);
  std::vector<RunResult> jresults(n);
  std::vector<double> joints(size_t(n) * ticks_max * 7);
  if (pool_case) {
    std::vector<double> trace(size_t(n) * tw, NAN);
    ImpedancePool pool(panda, config, 1, false);
    pool.rollout(ci_parent, targets.data(), size_t(T) * 16, periods.data(), n, children,
                 iresults.data(), nullptr, trace.data(), tw);
    for (int i = 0; i < n; ++i) {
      ticks[i] = std::max(1, iresults[i].periods / kTick);
      for (int t = 0; t < ticks[i]; ++t) {
        const int k = iresults[i].periods < kTick ? 0 : (t + 1) * kTick - 1;
        const double *row = trace.data() + size_t(i) * tw + size_t(k) * kImpedanceTraceWidth;
        std::copy(row + 1, row + 8, joints.data() + (size_t(i) * ticks_max + t) * 7);
      }
    }
  }
  ImpedancePool *ipool = pool_case ? nullptr : new ImpedancePool(panda, config, workers);
  Pool *jpool = pool_case ? new Pool(panda, workers) : nullptr;

  std::vector<double> seconds, run_s, wait_s, freq, self_run_s, self_wait_s, self_freq;
  std::vector<long> minflt, nvcsw, nivcsw;
  std::set<int> cpus;
  const std::string aff = pygap::affinity();
  for (int r = 0; r < warmup + reps; ++r) {
    rusage u0{}, u1{};
    getrusage(RUSAGE_SELF, &u0);
    const pygap::Threads p0 = pygap::threads();
    const pygap::Self s0 = pygap::self();
    const auto t = clock::now();
    if (pool_case)
      jpool->rollout(joint_parent, joints.data(), size_t(ticks_max) * 7, ticks.data(), n, children,
                     jresults.data());
    else
      ipool->rollout(ci_parent, targets.data(), size_t(T) * 16, periods.data(), n, children,
                     iresults.data(), nullptr, nullptr, 0);
    const double dt = std::chrono::duration<double>(clock::now() - t).count();
    const pygap::Self s1 = pygap::self();
    const pygap::Threads p1 = pygap::threads();
    getrusage(RUSAGE_SELF, &u1);
    if (r < warmup) continue;
    seconds.push_back(dt);
    run_s.push_back((p1.run_ns - p0.run_ns) * 1e-9);
    wait_s.push_back((p1.wait_ns - p0.wait_ns) * 1e-9);
    minflt.push_back(u1.ru_minflt - u0.ru_minflt);
    nvcsw.push_back(u1.ru_nvcsw - u0.ru_nvcsw);
    nivcsw.push_back(u1.ru_nivcsw - u0.ru_nivcsw);
    freq.push_back(double(pygap::avg_freq_khz(p1.cpus)));
    self_run_s.push_back((s1.run_ns - s0.run_ns) * 1e-9);
    self_wait_s.push_back((s1.wait_ns - s0.wait_ns) * 1e-9);
    self_freq.push_back(double(pygap::avg_freq_khz({s1.cpu})));
    cpus.insert(p1.cpus.begin(), p1.cpus.end());
  }
  const int nthreads = pygap::threads().count;

  Fnv digest;
  long long steps = 0;
  int early = 0;
  for (int i = 0; i < n; ++i) {
    const auto w = children[i].world();
    digest.add(w.data(), w.size() * sizeof(double));
    if (pool_case) {
      const RunResult &x = jresults[i];
      digest.add(static_cast<int>(x.stop)), digest.add(x.ticks), digest.add(x.steps),
          digest.add(x.stop_substep);
      steps += x.steps, early += x.ticks < ticks[i];
    } else {
      const ImpedanceResult &x = iresults[i];
      digest.add(static_cast<int>(x.status)), digest.add(x.periods);
      steps += x.periods, early += x.periods < T;
    }
  }

  auto list = [](const char *key, const auto &v, const char *fmt) {
    std::printf(", \"%s\": [", key);
    for (size_t i = 0; i < v.size(); ++i) {
      if (i) std::printf(", ");
      std::printf(fmt, v[i]);
    }
    std::printf("]");
  };
  std::printf("{\"side\": \"native\", \"kernel\": \"%s\", \"scene\": \"%s\", \"robot\": \"%s\", "
              "\"n\": %d, \"T\": %d, \"workers\": %d, \"reps\": %d, \"warmup\": %d, "
              "\"steps\": %lld, \"early\": %d, \"output_fnv1a\": \"%016" PRIx64 "\", "
              "\"affinity\": \"%s\", \"threads\": %d, \"mxcsr\": %u, \"mjcb_time_set\": %s",
              kernel.c_str(), scene.c_str(), robot.c_str(), n, T, workers, reps, warmup, steps,
              early, digest.h, aff.c_str(), nthreads, pygap::mxcsr(),
              mjcb_time ? "true" : "false");
  list("seconds", seconds, "%.9f");
  list("thread_run_s", run_s, "%.9f");
  list("thread_wait_s", wait_s, "%.9f");
  list("minflt", minflt, "%ld");
  list("nvcsw", nvcsw, "%ld");
  list("nivcsw", nivcsw, "%ld");
  list("avg_freq_khz", freq, "%.0f");
  list("self_run_s", self_run_s, "%.9f");
  list("self_wait_s", self_wait_s, "%.9f");
  list("self_freq_khz", self_freq, "%.0f");
  list("cpus", std::vector<int>(cpus.begin(), cpus.end()), "%d");
  std::printf(", \"libraries\": [");
  const auto libs = pygap::libraries();
  for (size_t i = 0; i < libs.size(); ++i) std::printf("%s\"%s\"", i ? ", " : "", libs[i].c_str());
  std::printf("]}\n");
  delete ipool;
  delete jpool;
  mj_deleteData(d);
  mj_deleteModel(m);
  mj_deleteSpec(spec);
  return 0;
}
