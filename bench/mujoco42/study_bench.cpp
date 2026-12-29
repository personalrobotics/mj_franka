// #154's added native units (bench/mujoco42/PROTOCOL.md), beside #105's frozen rollout_bench: the
// same command line and the same one-line JSON, so bench/rollout_compare.py drives both.
//
//   study_bench <case> <robot.xml> <panda|fr3> <workers> <reps> <warmup>
//
// Written against 0.4's public API only; the same source builds against MuJoCo 3.14.0 and 4.2.0.
//
// Cases:
//   sphere-mpc     the sphere MPC's first decision (docs/mpc.md): sphere_scene(robot.xml) from
//                  home, #38's approach (the reference moves to the task's start on a sin^2 profile
//                  over 1.5 s, then holds 2 s: 3500 periods) under the MPC's CartesianImpedance;
//                  the checkpoint there is the state the first decision branches from. One
//                  repetition is one ImpedancePool batch of SphereMpc::candidates(start): 15
//                  candidates of 3500 periods with their traces, as the planner runs them.
//   pusht-free     a batch of Push-T edges from mj_pusht's corpus (bench/mujoco42/export_pusht.py):
//   pusht-contact  every action of the classified kind, each from its own boundary state, with
//                  its 33 saved joint targets, through Pool on Push-T's profile (the bare Panda's,
//                  fingers none, reflex at "flange", limits monitored and not stopping, as mj_pusht
//                  runs it). robot.xml is ignored: the corpus directory is $MJF_STUDY_PUSHT, which
//                  holds items.txt, the f64 arrays and scene-<mujoco>.mjb, this engine's own
//                  compile of the exported sources (bench/mujoco42/build_pusht.py).
// The parents are built untimed in each process from engine-independent inputs: positions,
// velocities, controls and time (then mj_forward), and the controller's 36 scalars. No compiled
// model or checkpoint crosses engines. Output as rollout_bench's, plus "cases_digest" per item.
#include <sys/resource.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

#include "mj_franka/impedance.hpp"
#include "mj_franka/mpc.hpp"
#include "mj_franka/pool.hpp"

using namespace mj_franka;

namespace {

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

long peak_rss_kb() {
  rusage u{};
  getrusage(RUSAGE_SELF, &u);
#ifdef __APPLE__
  return u.ru_maxrss / 1024;
#else
  return u.ru_maxrss;
#endif
}

std::vector<double> read_f64(const std::string &path, size_t n) {
  std::ifstream f(path, std::ios::binary);
  if (!f) fail("cannot read " + path);
  std::vector<double> v(n);
  f.read(reinterpret_cast<char *>(v.data()), std::streamsize(n * sizeof(double)));
  if (size_t(f.gcount()) != n * sizeof(double) || f.peek() != EOF) fail(path + " has the wrong size");
  return v;
}

}  // namespace

int main(int argc, char **argv) {
  if (argc != 7) fail("usage: study_bench <case> <robot.xml> <panda|fr3> <workers> <reps> <warmup>");
  const std::string kase = argv[1], robot = argv[3];
  const int workers = std::atoi(argv[4]), reps = std::atoi(argv[5]), warmup = std::atoi(argv[6]);
  if (robot != "panda" && robot != "fr3") fail("robot must be panda or fr3");
  if (workers < 1 || reps < 1 || warmup < 0) fail("workers >= 1, reps >= 1, warmup >= 0");
  const bool sphere = kase == "sphere-mpc";
  const bool pusht = kase == "pusht-free" || kase == "pusht-contact";
  if (!sphere && !pusht) fail("unknown case " + kase);
  if (pusht && robot != "panda") fail("the Push-T corpus is the Panda's");

  using clock = std::chrono::steady_clock;
  const auto c0 = clock::now();
  mjModel *m = nullptr;
  mjData *d = nullptr;
  int items = 0;
  std::vector<double> seconds;
  long long steps = 0, total_periods = 0;
  int early = 0;
  Fnv digest;
  std::vector<std::uint64_t> per_item;

  if (sphere) {
    MpcConfig config;
    m = sphere_scene(argv[2], config.task);
    d = mj_makeData(m);
    const PandaModel panda(m, robot == "panda" ? PandaConfig::panda() : PandaConfig::fr3());
    CartesianImpedance ci(panda, config.impedance);
    mj_resetDataKeyframe(m, d, mj_name2id(m, mjOBJ_KEY, "home"));
    mj_forward(m, d);
    ci.start(d);
    std::array<double, 7> q;
    for (int j = 0; j < 7; ++j) q[j] = d->qpos[panda.qadr[j]];
    const std::array<double, 16> T0 = ci.forward(q);
    const std::array<double, 3> p = config.task.start();
    std::array<double, 16> T;
    for (int k = 1; k <= 3500; ++k) {  // src/mpc.cpp's approach
      const double v = std::sin(std::numbers::pi / 2 * std::min(k, 1500) / 1500);
      const double f = v * v;
      T = T0;
      for (int i = 0; i < 3; ++i) T[12 + i] = T0[12 + i] + f * (p[i] - T0[12 + i]);
      ci.step(d, T.data());
      if (ci.status() != MotionStatus::kRunning) fail("the approach stopped: " + ci.reason());
    }
    const Checkpoint parent = ci.capture(d);
    config.workers = 1;
    std::vector<double> cand;
    {
      SphereMpc mpc(panda, config);
      cand = mpc.candidates(p);  // the first decision's reference: the approach's last target
    }
    const int H = config.task.horizon;
    items = int(config.task.offsets.size());
    if (cand.size() != size_t(items) * H * 16) fail("unexpected candidate shape");
    std::vector<int> periods(items, H);
    const size_t tw = size_t(H) * kImpedanceTraceWidth;
    std::vector<double> trace(size_t(items) * tw, NAN);
    std::vector<Checkpoint> children(items);
    std::vector<ImpedanceResult> res(items);
    ImpedancePool pool(panda, config.impedance, workers);
    const double setup_s = std::chrono::duration<double>(clock::now() - c0).count();
    for (int r = 0; r < warmup + reps; ++r) {
      std::fill(trace.begin(), trace.end(), NAN);
      const auto t = clock::now();
      pool.rollout(parent, cand.data(), size_t(H) * 16, periods.data(), items, children, res.data(),
                   nullptr, trace.data(), tw);
      const double dt = std::chrono::duration<double>(clock::now() - t).count();
      if (r >= warmup) seconds.push_back(dt);
    }
    for (int i = 0; i < items; ++i) {
      Fnv one;
      const auto w = children[i].world();
      one.add(w.data(), w.size() * sizeof(double));
      one.add(static_cast<int>(res[i].status)), one.add(res[i].periods);
      one.add(trace.data() + size_t(i) * tw, size_t(res[i].periods) * kImpedanceTraceWidth * sizeof(double));
      per_item.push_back(one.h);
      digest.add(one.h);
      steps += res[i].periods, total_periods += res[i].periods;
      early += res[i].periods < H;
    }
    std::printf("{\"setup_s\": %.6f, ", setup_s);
  } else {
    const char *dir = std::getenv("MJF_STUDY_PUSHT");
    if (!dir) fail("set MJF_STUDY_PUSHT to the Push-T corpus directory");
    const std::string D(dir);
    // This engine's own compile of the exported sources (build_pusht.py, run with this build's
    // Python): scene-<mujoco version>.mjb. mj_loadModel refuses another version's file anyway.
    const std::string mjb = D + "/scene-" + mj_versionString() + ".mjb";
    m = mj_loadModel(mjb.c_str(), nullptr);
    if (!m) fail("cannot load " + mjb);
    d = mj_makeData(m);
    PandaConfig cfg = PandaConfig::panda();  // models.config("panda", hand=False), as mj_pusht runs it
    cfg.fingers = {"", ""};
    cfg.reflex_site = "flange";
    cfg.limits = false;  // Push-T monitors the limits and does not stop on them (mj_pusht#73)
    const PandaModel panda(m, cfg);
    // items.txt: "nq nv nu ticks n", then one line per item: "<kind> <action index>".
    std::ifstream f(D + "/items.txt");
    int nq, nv, nu, ticks, n;
    if (!(f >> nq >> nv >> nu >> ticks >> n)) fail("bad items.txt");
    if (nq != m->nq || nv != m->nv || nu != m->nu) fail("the corpus is not this scene's");
    std::vector<std::string> kind(n);
    std::vector<int> action(n);
    for (int i = 0; i < n; ++i)
      if (!(f >> kind[i] >> action[i])) fail("bad items.txt");
    const size_t phys = 1 + nq + nv + nu;
    const auto P = read_f64(D + "/physics.f64", size_t(n) * phys);
    const auto C = read_f64(D + "/controller.f64", size_t(n) * kStateSize);
    const auto Q = read_f64(D + "/targets.f64", size_t(n) * ticks * 7);
    const std::string want = kase == "pusht-free" ? "free" : "contact";
    std::vector<int> sel;
    for (int i = 0; i < n; ++i)
      if (kind[i] == want) sel.push_back(i);
    items = int(sel.size());
    if (!items) fail("no " + want + " items in the corpus");
    const int nint = mj_stateSize(m, mjSTATE_INTEGRATION);
    std::vector<double> pw(size_t(items) * nint), pc(size_t(items) * kStateSize),
        tg(size_t(items) * ticks * 7);
    for (int s = 0; s < items; ++s) {
      const int i = sel[s];
      const double *p = P.data() + size_t(i) * phys;
      mj_resetData(m, d);
      d->time = p[0];
      std::copy(p + 1, p + 1 + nq, d->qpos);
      std::copy(p + 1 + nq, p + 1 + nq + nv, d->qvel);
      std::copy(p + 1 + nq + nv, p + phys, d->ctrl);
      mj_forward(m, d);
      mj_getState(m, d, pw.data() + size_t(s) * nint, mjSTATE_INTEGRATION);
      std::copy(C.data() + size_t(i) * kStateSize, C.data() + size_t(i + 1) * kStateSize,
                pc.data() + size_t(s) * kStateSize);
      std::copy(Q.data() + size_t(i) * ticks * 7, Q.data() + size_t(i + 1) * ticks * 7,
                tg.data() + size_t(s) * ticks * 7);
    }
    std::vector<int> tk(items, ticks);
    std::vector<double> cw(size_t(items) * nint), cc(size_t(items) * kStateSize);
    std::vector<RunResult> res(items);
    Pool pool(panda, workers);
    Batch b;
    b.size = items;
    b.parent_world = pw.data(), b.parent_world_stride = nint;
    b.parent_controller = pc.data(), b.parent_controller_stride = kStateSize;
    b.targets = tg.data(), b.targets_stride = size_t(ticks) * 7;
    b.ticks = tk.data();
    b.child_world = cw.data(), b.child_controller = cc.data(), b.results = res.data();
    const double setup_s = std::chrono::duration<double>(clock::now() - c0).count();
    for (int r = 0; r < warmup + reps; ++r) {
      const auto t = clock::now();
      pool.rollout(b);
      const double dt = std::chrono::duration<double>(clock::now() - t).count();
      if (r >= warmup) seconds.push_back(dt);
    }
    for (int s = 0; s < items; ++s) {
      Fnv one;
      one.add(cw.data() + size_t(s) * nint, size_t(nint) * sizeof(double));
      const RunResult &x = res[s];
      one.add(static_cast<int>(x.stop)), one.add(x.ticks), one.add(x.steps), one.add(x.stop_substep);
      per_item.push_back(one.h);
      digest.add(one.h);
      steps += x.steps, total_periods += x.ticks;
      early += x.ticks < ticks;
    }
    std::printf("{\"setup_s\": %.6f, ", setup_s);
  }

  std::printf("\"case\": \"%s\", \"robot\": \"%s\", \"workers\": %d, \"reps\": %d, \"warmup\": %d, "
              "\"items\": %d, \"steps\": %lld, \"periods\": %lld, \"early\": %d, "
              "\"peak_rss_kb\": %ld, \"mujoco\": \"%s\", \"output_fnv1a\": \"%016" PRIx64 "\", "
              "\"cases_digest\": [",
              kase.c_str(), robot.c_str(), workers, reps, warmup, items, steps, total_periods,
              early, peak_rss_kb(), mj_versionString(), digest.h);
  for (size_t i = 0; i < per_item.size(); ++i)
    std::printf("%s\"%016" PRIx64 "\"", i ? ", " : "", per_item[i]);
  std::printf("], \"seconds\": [");
  for (size_t i = 0; i < seconds.size(); ++i) std::printf("%s%.9f", i ? ", " : "", seconds[i]);
  std::printf("]}\n");
  mj_deleteData(d);
  mj_deleteModel(m);
  return 0;
}
