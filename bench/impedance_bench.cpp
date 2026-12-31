// The latency of a batch of native Cartesian impedance rollouts against joint-target rollouts of
// the same paths (docs/impedance.md):
//
//   impedance_bench [<panda.xml>] [<workers, comma-separated>] [<reps>] [<warmup>]
//
// On the packaged Panda (1 ms physics) with CartesianImpedance's default configuration (the
// example's gains, libfranka's filter and limiter on), from the home keyframe, a batch is 32
// candidates of 1000 periods (1 s): the end effector's target moves 0.30 m along +x with a
// lateral offset from -0.30 to +0.30 m along y, on a sin^2 profile over 800 periods, then holds.
// Two scenes:
//   - free: the packaged Panda alone;
//   - sphere: a sphere of radius 5 cm, 20 cm ahead of the end effector at home, which the near
//     candidates hit and the wide ones clear (each item's status is printed).
// Two modes per batch, interleaved per repetition, with tracing off:
//   - impedance: ImpedancePool::rollout from a CartesianImpedance checkpoint;
//   - joint: Pool::rollout from a Controller checkpoint, each item commanding the joints that its
//     impedance rollout reached at every 10th period (one 10 ms tick), so the arm follows the same
//     path through the same physics steps.
// It prints one JSON object: per scene, workers and mode, the batch latency (ms: median, p95), the
// ns per physics step run (median, p95; items that stop early run fewer), and the impedance
// median over the joint median. Timing results belong to the host that measured them.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

#include "mj_franka/impedance.hpp"
#include "mj_franka/pool.hpp"

using namespace mj_franka;

namespace {

constexpr int kItems = 32, kPeriods = 1000, kMove = 800, kTick = 10, kTicks = kPeriods / kTick;

double quantile(std::vector<double> v, double f) {
  std::sort(v.begin(), v.end());
  const double i = f * (v.size() - 1);
  const size_t lo = static_cast<size_t>(i), hi = std::min(lo + 1, v.size() - 1);
  return v[lo] + (i - lo) * (v[hi] - v[lo]);
}

const char *status_name(MotionStatus s) { return to_string(s); }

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
  const char *xml = argc > 1 && *argv[1] ? argv[1] : MJF_PANDA_XML;
  std::vector<int> workers;
  {
    std::stringstream ss(argc > 2 ? argv[2] : "1,16");
    for (std::string w; std::getline(ss, w, ',');) workers.push_back(std::atoi(w.c_str()));
  }
  const int reps = argc > 3 ? std::atoi(argv[3]) : 30, warmup = argc > 4 ? std::atoi(argv[4]) : 3;

  std::printf("{\"items\": %d, \"periods\": %d, \"reps\": %d, \"warmup\": %d,\n \"scenes\": {",
              kItems, kPeriods, reps, warmup);
  const char *scenes[2] = {"free", "sphere"};
  for (int sc = 0; sc < 2; ++sc) {
    char error[1000] = "";
    mjSpec *spec = mj_parseXML(xml, nullptr, error, sizeof error);
    if (!spec) {
      std::fprintf(stderr, "FAIL: %s\n", error);
      return 1;
    }
    mjModel *m0 = mj_compile(spec, nullptr);
    mjData *d0 = mj_makeData(m0);
    mj_resetDataKeyframe(m0, d0, mj_name2id(m0, mjOBJ_KEY, "home"));
    mj_forward(m0, d0);
    std::array<double, 7> q0;
    {
      const PandaModel p0(m0, PandaConfig::panda());
      for (int j = 0; j < 7; ++j) q0[j] = d0->qpos[p0.qadr[j]];
    }
    std::array<double, 16> T0;
    {
      const PandaModel p0(m0, PandaConfig::panda());
      T0 = CartesianImpedance(p0, {}).forward(q0);
    }
    mj_deleteData(d0);
    mj_deleteModel(m0);
    if (sc == 1) {  // the arm's collision geoms: contype 2, conaffinity 1
      mjsGeom *g = mjs_addGeom(mjs_findBody(spec, "world"), nullptr);
      g->type = mjGEOM_SPHERE;
      g->size[0] = 0.05;
      g->pos[0] = T0[12] + 0.20, g->pos[1] = T0[13], g->pos[2] = T0[14];
      g->contype = 1, g->conaffinity = 2;
    }
    mjModel *m = mj_compile(spec, nullptr);
    if (!m) {
      std::fprintf(stderr, "FAIL: %s\n", mjs_getError(spec));
      return 1;
    }
    mjData *d = mj_makeData(m);
    const PandaModel panda(m, PandaConfig::panda());
    mj_resetDataKeyframe(m, d, mj_name2id(m, mjOBJ_KEY, "home"));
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
    mj_resetDataKeyframe(m, d, mj_name2id(m, mjOBJ_KEY, "home"));
    mj_forward(m, d);
    Controller ctl(panda);
    ctl.reset(q0.data());
    const Checkpoint joint_parent = Checkpoint::capture(panda, d, ctl);

    // Each item's joint path, from one traced impedance batch.
    std::vector<int> periods(kItems, kPeriods), ticks(kItems);
    std::vector<double> trace(size_t(kItems) * kPeriods * kImpedanceTraceWidth, NAN);
    std::vector<Checkpoint> children(kItems);
    std::vector<RolloutResult> results(kItems), joint_results(kItems);
    {
      ImpedancePool pool(panda, config, 1);
      pool.rollout(ci_parent, targets.data(), size_t(kPeriods) * 16, periods.data(), kItems,
                   children, results.data(), nullptr, trace.data(),
                   size_t(kPeriods) * kImpedanceTraceWidth);
    }
    std::vector<double> joints(size_t(kItems) * kTicks * 7);
    for (int i = 0; i < kItems; ++i) {
      ticks[i] = std::max(1, results[i].periods / kTick);
      for (int t = 0; t < ticks[i]; ++t) {
        const double *row = trace.data() + (size_t(i) * kPeriods + (t + 1) * kTick - 1) *
                                               kImpedanceTraceWidth;
        if (results[i].periods < kTick) row = trace.data() + size_t(i) * kPeriods * kImpedanceTraceWidth;
        std::copy(row + 1, row + 8, joints.data() + (size_t(i) * kTicks + t) * 7);
      }
    }
    std::printf("%s\n  \"%s\": {\"items\": [", sc ? "," : "", scenes[sc]);
    for (int i = 0; i < kItems; ++i)
      std::printf("%s[\"%s\", %d]", i ? ", " : "", status_name(motion_of(results[i].status)),
                  results[i].periods);
    std::printf("],\n   \"workers\": {");

    using clock = std::chrono::steady_clock;
    for (size_t wi = 0; wi < workers.size(); ++wi) {
      ImpedancePool ipool(panda, config, workers[wi]);
      Pool jpool(panda, workers[wi]);
      std::vector<double> ms[2], ns[2];
      for (int r = 0; r < warmup + reps; ++r) {
        for (int mode = 0; mode < 2; ++mode) {
          const auto t = clock::now();
          if (mode == 0)
            ipool.rollout(ci_parent, targets.data(), size_t(kPeriods) * 16, periods.data(),
                          kItems, children, results.data());
          else
            jpool.rollout(joint_parent, joints.data(), size_t(kTicks) * 7, ticks.data(), kItems,
                          children, joint_results.data());
          const double dt = std::chrono::duration<double, std::nano>(clock::now() - t).count();
          long long steps = 0;
          for (int i = 0; i < kItems; ++i)
            steps += mode == 0 ? results[i].periods : joint_results[i].steps;
          if (r >= warmup) ms[mode].push_back(dt * 1e-6), ns[mode].push_back(dt / steps);
        }
      }
      std::printf("%s\n    \"%d\": {", wi ? "," : "", workers[wi]);
      const char *modes[2] = {"impedance", "joint"};
      for (int mode = 0; mode < 2; ++mode)
        std::printf("\"%s\": {\"batch_ms\": [%.3f, %.3f], \"ns_per_step\": [%.1f, %.1f]}, ",
                    modes[mode], quantile(ms[mode], 0.5), quantile(ms[mode], 0.95),
                    quantile(ns[mode], 0.5), quantile(ns[mode], 0.95));
      std::printf("\"ratio\": %.3f}", quantile(ns[0], 0.5) / quantile(ns[1], 0.5));
    }
    std::printf("}}");
    mj_deleteData(d);
    mj_deleteModel(m);
    mj_deleteSpec(spec);
  }
  std::printf("}}\n");
  return 0;
}
