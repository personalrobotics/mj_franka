// Where an edge's time goes (issue #3): one expansion of siblings from a shared parent, single
// worker, timed with parts of the controller switched off.
//
//   profile <scene_dir> <ref_dir> <case: batch-free|batch-contact> <reps>
//
// Variants, each the median of reps repetitions of the whole batch (restore included):
//   floor           the physics steps alone: targets, grasp command, Coriolis feedforward
//   +monitor        plus the torque monitor and limit monitor (no reflex estimate, no forward)
//   +reflex         plus the reflex's external-load estimate every physics step
//   +forward        plus each tick's closing mj_forward
//   +judge          plus mj_assembly's task judgement: the complete planner-facing edge
// Only the complete edge is required to equal the reference; the others are partial work, timed
// on the same targets for attribution.
#include <algorithm>
#include <chrono>
#include <cstdio>

#include "../tests/support.hpp"
#include "mj_franka/controller.hpp"

namespace t = mjf_test;
using namespace mj_franka;

int main(int argc, char **argv) {
  if (argc != 5) {
    std::fprintf(stderr, "usage: profile <scene_dir> <ref_dir> <batch-free|batch-contact> <reps>\n");
    return 2;
  }
  const std::string scene = argv[1], ref = argv[2], kase = argv[3];
  const int reps = std::atoi(argv[4]);
  mjModel *m = mj_loadModel((scene + "/assembly.mjb").c_str(), nullptr);
  const t::AssemblyJudge judge(m, t::read_scene(scene + "/assembly.scene"));
  const auto cases = t::read_scene(ref + "/bench_cases.txt");
  const t::Array parents = t::read_npy(ref + "/parents.npy");
  const t::Array targets = t::read_npy(ref + "/targets.npy");
  const size_t S = parents.shape[1], A = targets.shape[1], T = targets.shape[2];
  const int nint = mj_stateSize(m, mjSTATE_INTEGRATION);
  const size_t p =
      static_cast<size_t>(cases.at(kase == "batch-free" ? "free_parent" : "contact_parent")[0]);
  const double *node = parents.f8.data() + p * S;
  double block[kStateSize];
  t::assembly_to_library(node + nint, block);
  std::vector<int> lens(A);
  for (size_t a = 0; a < A; ++a) {
    const double *q = targets.f8.data() + (p * A + a) * T * 7;
    while (lens[a] < static_cast<int>(T) && !std::isnan(q[7 * lens[a]])) ++lens[a];
  }
  mjData *d = mj_makeData(m);
  std::vector<double> child(nint);

  struct Variant {
    const char *name;
    bool reflex, forward, judge;
  };
  const Variant variants[] = {{"+monitor", false, false, false},
                              {"+reflex", true, false, false},
                              {"+forward", true, true, false},
                              {"+judge", true, true, true}};
  auto restore = [&] {
    mj_resetData(m, d);
    mj_setState(m, d, node, mjSTATE_INTEGRATION);
    mj_forward(m, d);
  };
  auto time_batch = [&](auto &&edge) {
    std::vector<double> s;
    for (int k = 0; k < reps + 2; ++k) {
      const auto t0 = std::chrono::steady_clock::now();
      for (size_t a = 0; a < A; ++a) edge(a);
      s.push_back(std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    }
    s.erase(s.begin(), s.begin() + 2);  // warmup
    std::nth_element(s.begin(), s.begin() + s.size() / 2, s.end());
    return s[s.size() / 2];
  };

  // The floor runs each edge's executed steps (a reflex-terminated edge stops early); take them
  // from the complete edge.
  PandaConfig full_cfg = PandaConfig::assembly_m1();
  const PandaModel full(m, full_cfg);
  Controller fc(full);
  std::vector<long long> steps(A);
  for (size_t a = 0; a < A; ++a) {
    restore();
    fc.restore(block);
    steps[a] = fc.run(d, targets.f8.data() + (p * A + a) * T * 7, lens[a], judge).steps;
  }
  const double floor = time_batch([&](size_t a) {
    restore();
    const double *q = targets.f8.data() + (p * A + a) * T * 7;
    long long done = 0;
    for (int k = 0; done < steps[a]; ++k) {
      for (int j = 0; j < 7; ++j) d->ctrl[full.actuators[j]] = q[7 * k + j];
      d->ctrl[full.fingers[0]] = d->ctrl[full.fingers[1]] = -full_cfg.grasp_force;
      for (int s = 0; s < full_cfg.substeps && done < steps[a]; ++s, ++done) {
        mj_step1(m, d);
        for (int j = 0; j < 7; ++j)
          d->qfrc_applied[full.dadr[j]] = d->qfrc_bias[full.dadr[j]] - d->qfrc_gravcomp[full.dadr[j]];
        mj_step2(m, d);
      }
    }
    mj_getState(m, d, child.data(), mjSTATE_INTEGRATION);
  });
  std::printf("%-10s %9.2f ms  %5.3f x floor\n", "floor", floor * 1e3, 1.0);
  for (const Variant &v : variants) {
    PandaConfig cfg = PandaConfig::assembly_m1();
    cfg.reflex = v.reflex;
    const PandaModel pm(m, cfg);
    Controller c(pm);
    const double s = time_batch([&](size_t a) {
      restore();
      c.restore(block);
      const double *q = targets.f8.data() + (p * A + a) * T * 7;
      if (v.judge)
        c.run(d, q, lens[a], judge, v.forward, /*fresh=*/true);
      else
        c.run(d, q, lens[a], v.forward, /*fresh=*/true);
      mj_getState(m, d, child.data(), mjSTATE_INTEGRATION);
    });
    std::printf("%-10s %9.2f ms  %5.3f x floor\n", v.name, s * 1e3, s / floor);
  }
  mj_deleteData(d);
  mj_deleteModel(m);
  return 0;
}
