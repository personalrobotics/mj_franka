// #105's frozen rollout instrument (bench/RELEASE_0_5.md): one case per process, for paired runs of
// two builds by bench/rollout_compare.py.
//
//   rollout_bench <case> <robot.xml> <panda|fr3> <workers> <reps> <warmup>
//
// Written against 0.5's public API, so the same source builds against 0.5 and 0.6; its output is
// the one it gave with 0.4's result forms (stop_of, motion_of).
// The scene is the packaged robot with the hand from its home keyframe; "contact" cases add a 5 cm
// sphere 20 cm ahead of the end effector (contype 1, conaffinity 2), which the near candidates hit
// and the wide ones clear. A batch is 32 candidates: the end effector's target moves 0.30 m along
// +x with a lateral offset from -0.30 to +0.30 m, on a sin^2 profile over 800 of 1000 periods
// (1 ms each), then holds (bench/impedance_bench.cpp's paths).
//
// Cases:
//   pool-{free,contact}            Pool::rollout from a Controller checkpoint: per candidate, the
//                                  joints its impedance rollout reached at every 10th period, as
//                                  10 ms ticks (100 ticks)
//   impedance-{free,contact}       ImpedancePool::rollout from a CartesianImpedance checkpoint
//   impedance-{free,contact}-trace the same with the 25-wide trace
//   capture-joint, restore-joint   Checkpoint::capture_into / restore of a Controller, 1000 times
//   capture-torque, restore-torque the same for a CartesianImpedance (TorqueControl) checkpoint
//   <mode>-{free,contact}[-trace]  one of #100's ten new modes (bench/q100_modes.hpp: torque,
//                                  joint_impedance, joint_position, joint_velocity,
//                                  joint_cartesian, pose, twist, pose_cartesian, joint_law,
//                                  pose_law) by its kernel, from its control started at home,
//                                  along the impedance paths (#100's qualification, Q3)
//   <mode>-{free,contact}-loop     the same mode's standalone control run per candidate in a loop
//                                  on this thread (restore the parent, step, capture the child):
//                                  Q3c's arm, whose digest is the kernel's without trace
// The cases above the new modes are #105's, unchanged.
// The parents and paths are set up untimed. One repetition is one batch (or 1000 captures or
// restores). Output: one JSON line with the case, the seconds of every timed repetition, the
// physics steps and periods the batch executed, the candidates that ended early, the process's
// peak resident memory, and an output digest: FNV-1a over each child's world state
// (mjSTATE_INTEGRATION), each result's status and length, and the trace when there is one. The
// digest leaves out the checkpoint's controller and control blocks, whose layout 0.5 changes
// (#99); the bitwise tests cover those on each build.
#include <sys/resource.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <numbers>
#include <string>
#include <vector>

#include "mj_franka/impedance.hpp"
#include "mj_franka/pool.hpp"
#include "q100_modes.hpp"

using namespace mj_franka;

namespace {

constexpr int kItems = 32, kPeriods = 1000, kMove = 800, kTick = 10, kTicks = kPeriods / kTick;
constexpr int kCaptures = 1000;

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
  return u.ru_maxrss / 1024;  // bytes on macOS
#else
  return u.ru_maxrss;  // kilobytes on Linux
#endif
}

// 0.4's RunResult values from the contract's result (Pool::rollout_result's inverse; a tick runs
// all its physics steps unless the reflex stops it), so the output is the one this instrument gave
// with 0.4's result form, which 0.6 removed.
Stop stop_of(const RolloutResult &r) {
  return r.status == RolloutStatus::kReflex  ? Stop::kReflex
         : r.status == RolloutStatus::kJudge ? Stop::kTask
         : r.status == RolloutStatus::kLimit ? Stop::kLimit
                                             : Stop::kNone;
}
int stop_substep_of(const RolloutResult &r, int substeps) {
  return stop_of(r) != Stop::kNone ? r.stop_step : r.periods > 0 ? substeps : 0;
}

// 0.4's ImpedanceResult status from the contract's, so the output is the one this instrument gave
// with 0.4's result form, which 0.6 removed.
MotionStatus motion_of(RolloutStatus s) {
  switch (s) {
    case RolloutStatus::kComplete: return MotionStatus::kRunning;
    case RolloutStatus::kFinished: return MotionStatus::kFinished;
    case RolloutStatus::kStopForce: return MotionStatus::kStopped;
    case RolloutStatus::kReflex: return MotionStatus::kReflex;
    default: return MotionStatus::kFault;
  }
}

}  // namespace

int main(int argc, char **argv) {
  if (argc != 7)
    fail("usage: rollout_bench <case> <robot.xml> <panda|fr3> <workers> <reps> <warmup>");
  const std::string kase = argv[1], robot = argv[3];
  const int workers = std::atoi(argv[4]), reps = std::atoi(argv[5]), warmup = std::atoi(argv[6]);
  if (robot != "panda" && robot != "fr3") fail("robot must be panda or fr3");
  if (workers < 1 || reps < 1 || warmup < 0) fail("workers >= 1, reps >= 1, warmup >= 0");
  const bool contact = kase.find("contact") != std::string::npos;
  const bool traced = kase.size() > 6 && kase.compare(kase.size() - 6, 6, "-trace") == 0;
  const bool pool_case = kase.rfind("pool-", 0) == 0, imp_case = kase.rfind("impedance-", 0) == 0;
  const bool cap_case = kase.rfind("capture-", 0) == 0 || kase.rfind("restore-", 0) == 0;
  const char *known[] = {"pool-free", "pool-contact", "impedance-free", "impedance-contact",
                         "impedance-free-trace", "impedance-contact-trace", "capture-joint",
                         "restore-joint", "capture-torque", "restore-torque"};
  // #100's modes: <mode>-<free|contact>[-trace|-loop]
  const size_t dash = kase.find('-');
  const std::string mode = kase.substr(0, dash);
  const std::string rest = dash == std::string::npos ? "" : kase.substr(dash);
  const bool mode_case =
      q100::is_mode(mode) && (rest == "-free" || rest == "-contact" || rest == "-free-trace" ||
                              rest == "-contact-trace" || rest == "-free-loop" ||
                              rest == "-contact-loop");
  const bool looped = mode_case && rest.ends_with("-loop");
  if (!mode_case &&
      std::none_of(std::begin(known), std::end(known), [&](const char *k) { return kase == k; }))
    fail("unknown case " + kase);
  const PandaConfig cfg = robot == "panda" ? PandaConfig::panda() : PandaConfig::fr3();

  using clock = std::chrono::steady_clock;
  const auto c0 = clock::now();
  char error[1000] = "";
  mjSpec *spec = mj_parseXML(argv[2], nullptr, error, sizeof error);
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

  // Each candidate's joint path for the pool cases, from one traced impedance batch (untimed).
  std::vector<int> periods(kItems, kPeriods), ticks(kItems);
  const size_t tw = size_t(kPeriods) * kImpedanceTraceWidth;
  std::vector<double> trace(size_t(kItems) * tw, NAN);
  std::vector<Checkpoint> children(kItems);
  std::vector<RolloutResult> iresults(kItems), jresults(kItems);
  std::vector<double> joints(size_t(kItems) * kTicks * 7);
  if (pool_case) {
    ImpedancePool pool(panda, config, 1, false);
    pool.rollout(ci_parent, targets.data(), size_t(kPeriods) * 16, periods.data(), kItems,
                 children, iresults.data(), nullptr, trace.data(), tw);
    for (int i = 0; i < kItems; ++i) {
      ticks[i] = std::max(1, iresults[i].periods / kTick);
      for (int t = 0; t < ticks[i]; ++t) {
        const int k = iresults[i].periods < kTick ? 0 : (t + 1) * kTick - 1;
        const double *row = trace.data() + size_t(i) * tw + size_t(k) * kImpedanceTraceWidth;
        std::copy(row + 1, row + 8, joints.data() + (size_t(i) * kTicks + t) * 7);
      }
    }
  }

  // The capture and restore cases start from the contact scene's state after 300 impedance periods
  // of the nearest candidate (in contact when the scene has the sphere).
  Checkpoint cap_out, cap_torque;
  if (cap_case) {
    ci.restore(d, ci_parent);
    const double *t = targets.data() + size_t(kItems / 2) * kPeriods * 16;
    for (int k = 0; k < 300; ++k) ci.step(d, t + size_t(k) * 16);
    cap_torque = ci.capture(d);
    ctl.reset(q0.data());
    cap_out = Checkpoint::capture(panda, d, ctl);
  }

  ImpedancePool *ipool = imp_case ? new ImpedancePool(panda, config, workers) : nullptr;
  Pool *jpool = pool_case ? new Pool(panda, workers) : nullptr;
  std::unique_ptr<q100::Mode> mb;
  std::vector<RolloutResult> mresults(kItems);
  if (mode_case) {
    mb = std::make_unique<q100::Mode>(panda, mode, kItems, kPeriods, targets.data(), ci_parent,
                                      workers);
    if (!looped) mb->make_kernel();
  }
  const double setup_s = std::chrono::duration<double>(clock::now() - c0).count();

  std::vector<double> seconds;
  long long steps = 0, total_periods = 0;
  int early = 0;
  Fnv digest;
  for (int r = 0; r < warmup + reps; ++r) {
    if (traced) std::fill(trace.begin(), trace.end(), NAN);
    const auto t = clock::now();
    if (mode_case && looped) {
      mb->loop(children, mresults.data());
    } else if (mode_case) {
      mb->run(children, mresults.data(), traced ? trace.data() : nullptr, traced ? tw : 0);
    } else if (pool_case) {
      jpool->rollout(joint_parent, joints.data(), size_t(kTicks) * 7, ticks.data(), kItems,
                     children, jresults.data());
    } else if (imp_case) {
      ipool->rollout(ci_parent, targets.data(), size_t(kPeriods) * 16, periods.data(), kItems,
                     children, iresults.data(), nullptr, traced ? trace.data() : nullptr,
                     traced ? tw : 0);
    } else if (kase == "capture-joint") {
      for (int k = 0; k < kCaptures; ++k) cap_out.capture_into(panda, d, ctl);
    } else if (kase == "restore-joint") {
      for (int k = 0; k < kCaptures; ++k) cap_out.restore(panda, d, ctl);
    } else if (kase == "capture-torque") {
      for (int k = 0; k < kCaptures; ++k) ci.capture_into(d, cap_torque);
    } else {
      for (int k = 0; k < kCaptures; ++k) ci.restore(d, cap_torque);
    }
    const double dt = std::chrono::duration<double>(clock::now() - t).count();
    if (r >= warmup) seconds.push_back(dt);
  }

  // The last repetition's outputs (every repetition must give the same; the driver compares
  // processes, and branching tests compare repetitions).
  if (pool_case || imp_case || mode_case) {
    for (int i = 0; i < kItems; ++i) {
      const auto w = children[i].world();
      digest.add(w.data(), w.size() * sizeof(double));
      if (mode_case) {
        const RolloutResult &x = mresults[i];
        digest.add(static_cast<int>(x.status)), digest.add(x.periods);
        steps += x.steps, total_periods += x.periods;
        early += x.periods < kPeriods;
      } else if (pool_case) {
        const RolloutResult &x = jresults[i];
        digest.add(static_cast<int>(stop_of(x))), digest.add(x.periods), digest.add(x.steps),
            digest.add(stop_substep_of(x, jpool->steps_per_period()));
        steps += x.steps, total_periods += x.periods;
        early += x.periods < ticks[i];
      } else {
        const RolloutResult &x = iresults[i];
        digest.add(static_cast<int>(motion_of(x.status))), digest.add(x.periods);
        steps += x.periods, total_periods += x.periods;
        early += x.periods < kPeriods;
      }
    }
    if (traced) digest.add(trace.data(), trace.size() * sizeof(double));
  } else {
    const Checkpoint &c = kase.find("torque") != std::string::npos ? cap_torque : cap_out;
    digest.add(c.world().data(), c.world().size() * sizeof(double));
    digest.add(d->qpos, m->nq * sizeof(double));
    digest.add(d->qvel, m->nv * sizeof(double));
    total_periods = kCaptures;
  }

  std::printf("{\"case\": \"%s\", \"robot\": \"%s\", \"workers\": %d, \"reps\": %d, \"warmup\": %d, "
              "\"items\": %d, \"steps\": %lld, \"periods\": %lld, \"early\": %d, "
              "\"setup_s\": %.6f, \"peak_rss_kb\": %ld, \"mujoco\": \"%s\", "
              "\"output_fnv1a\": \"%016" PRIx64 "\", \"seconds\": [",
              kase.c_str(), robot.c_str(), workers, reps, warmup, cap_case ? kCaptures : kItems,
              steps, total_periods, early, setup_s, peak_rss_kb(), mj_versionString(), digest.h);
  for (size_t i = 0; i < seconds.size(); ++i) std::printf("%s%.9f", i ? ", " : "", seconds[i]);
  std::printf("]}\n");
  delete ipool;
  delete jpool;
  mb.reset();
  mj_deleteData(d);
  mj_deleteModel(m);
  mj_deleteSpec(spec);
  return 0;
}
