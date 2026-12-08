// The library against the frozen reference (issue #2): every corpus edge and every reference
// trace, bitwise.
//
//   equivalence <scene_dir> <reference_dir>
//
// scene_dir holds assembly.mjb and assembly.scene (reference/export_scene.py); reference_dir holds
// what `baseline reference` wrote on the same build and platform (reference/data/siddh on siddh).
// From each edge's parent, the library runs the edge's joint targets with mj_assembly's task
// judgement and must reproduce:
//   per edge   the child's integration state and controller state, verdict, ticks and physics
//              steps;
//   per trace  at every tick: the integration state, controller state, external load, verdict
//              and the physics steps the tick ran (a reflex ends a tick early).
// Exits 1 at the first difference, naming it.
#include <cstdio>
#include <filesystem>
#include <regex>

#include "mj_franka/pool.hpp"
#include "support.hpp"

using mj_franka::Controller;
using mj_franka::PandaConfig;
using mj_franka::PandaModel;
using mj_franka::Stop;
namespace t = mjf_test;

namespace {

int fail(const std::string &what) {
  std::fprintf(stderr, "FAIL: %s\n", what.c_str());
  return 1;
}

// Restore an assembly node (integration state, then the 48 controller scalars): the contract's
// composition.
void restore(const mjModel *m, mjData *d, Controller &c, const double *node, int nint) {
  mj_resetData(m, d);
  mj_setState(m, d, node, mjSTATE_INTEGRATION);
  mj_forward(m, d);
  double block[mj_franka::kStateSize];
  t::assembly_to_library(node + nint, block);
  c.restore(block);
}

int verdict_of(const mj_franka::RunResult &r) {
  switch (r.stop) {
    case Stop::kNone: return t::kOk;
    case Stop::kReflex: return t::kReflex;
    case Stop::kTask: return r.task_code;
    case Stop::kLimit: return t::kLimit;
  }
  return -1;
}

struct CorpusEdge {
  std::string parent, verdict;
  int action, ticks;
  long long steps;
};
std::vector<CorpusEdge> read_edges(const std::string &path) {
  std::ifstream f(path);
  std::vector<CorpusEdge> out;
  std::string line;
  const std::regex re(
      R"re(\{"parent": "([^"]+)", "action": (\d+), "verdict": "([^"]+)", "ticks": (\d+), "physics_steps": (\d+))re");
  std::smatch mt;
  while (std::getline(f, line))
    if (std::regex_search(line, mt, re))
      out.push_back({mt[1], mt[3], std::stoi(mt[2]), std::stoi(mt[4]), std::stoll(mt[5])});
  return out;
}

}  // namespace

int main(int argc, char **argv) {
  if (argc != 3) {
    std::fprintf(stderr, "usage: equivalence <scene_dir> <reference_dir>\n");
    return 2;
  }
  const std::string scene = argv[1], ref = argv[2];
  mjModel *m = mj_loadModel((scene + "/assembly.mjb").c_str(), nullptr);
  if (!m) return fail("cannot load " + scene + "/assembly.mjb");
  const auto k = t::read_scene(scene + "/assembly.scene");
  const t::AssemblyJudge judge(m, k);
  const PandaModel panda(m, PandaConfig::assembly_m1());
  Controller c(panda);
  mjData *d = mj_makeData(m);
  const int nint = mj_stateSize(m, mjSTATE_INTEGRATION);
  const int S = nint + 48;
  std::vector<double> state(nint), block(mj_franka::kStateSize);

  // ---- every corpus edge ----
  const t::Array parents = t::read_npy(ref + "/parents.npy");
  const t::Array targets = t::read_npy(ref + "/targets.npy");
  const t::Array children = t::read_npy(ref + "/children.npy");
  const auto edges = read_edges(ref + "/corpus.json");
  const size_t P = parents.shape[0], A = targets.shape[1], T = targets.shape[2];
  if (static_cast<int>(parents.shape[1]) != S || edges.size() != P * A)
    return fail("the reference does not match this scene's state size or corpus");
  for (size_t i = 0; i < P * A; ++i) {
    const CorpusEdge &e = edges[i];
    const double *q = targets.f8.data() + i * T * 7;
    int len = 0;
    while (len < static_cast<int>(T) && !std::isnan(q[7 * len])) ++len;
    restore(m, d, c, parents.f8.data() + (i / A) * S, nint);
    const auto r = c.run(d, q, len, judge, true, /*fresh=*/true);
    // The command generator's verdicts (no_ik, bounds, unfinished) leave the ticks run accepted.
    const std::string want = e.verdict == "no_ik" || e.verdict == "bounds" ||
                                     e.verdict == "unfinished"
                                 ? "ok"
                                 : e.verdict;
    const std::string where = "edge " + std::to_string(i) + " (" + e.parent + ", action " +
                              std::to_string(e.action) + ")";
    if (t::verdict_name(verdict_of(r)) != want)
      return fail(where + ": verdict " + t::verdict_name(verdict_of(r)) + ", reference " + want);
    if (r.ticks != e.ticks || r.steps != e.steps)
      return fail(where + ": ran " + std::to_string(r.ticks) + " ticks / " +
                  std::to_string(r.steps) + " steps, reference " + std::to_string(e.ticks) +
                  " / " + std::to_string(e.steps));
    mj_getState(m, d, state.data(), mjSTATE_INTEGRATION);
    const double *child = children.f8.data() + i * S;
    if (std::memcmp(state.data(), child, nint * 8) != 0)
      return fail(where + ": child integration state differs");
    c.save(block.data());
    if (!t::library_matches_assembly(block.data(), child + nint))
      return fail(where + ": child controller state differs");
  }
  std::printf("corpus: %zu edges equal bitwise (state, controller, verdict, ticks, steps)\n",
              P * A);

  // ---- the same edges as one batch on a pool of workers: equal to the serial runs ----
  {
    const int B = static_cast<int>(P * A);
    std::vector<double> pw(B * static_cast<size_t>(nint)), pc(B * size_t(mj_franka::kStateSize));
    std::vector<int> lens(B);
    for (int i = 0; i < B; ++i) {
      const double *node = parents.f8.data() + (i / A) * S;
      std::copy(node, node + nint, pw.begin() + static_cast<size_t>(i) * nint);
      t::assembly_to_library(node + nint, pc.data() + static_cast<size_t>(i) * mj_franka::kStateSize);
      const double *q = targets.f8.data() + i * T * 7;
      while (lens[i] < static_cast<int>(T) && !std::isnan(q[7 * lens[i]])) ++lens[i];
    }
    std::vector<double> cw(pw.size()), cc(pc.size());
    std::vector<mj_franka::RunResult> res(B);
    mj_franka::Batch b;
    b.size = B;
    b.parent_world = pw.data(), b.parent_world_stride = nint;
    b.parent_controller = pc.data(), b.parent_controller_stride = mj_franka::kStateSize;
    b.targets = targets.f8.data(), b.targets_stride = T * 7;
    b.ticks = lens.data();
    b.child_world = cw.data(), b.child_controller = cc.data(), b.results = res.data();
    mj_franka::Pool pool(panda, 4);
    pool.rollout(b, judge);
    for (int i = 0; i < B; ++i) {
      const double *child = children.f8.data() + i * S;
      if (std::memcmp(cw.data() + static_cast<size_t>(i) * nint, child, nint * 8) != 0 ||
          !t::library_matches_assembly(cc.data() + static_cast<size_t>(i) * mj_franka::kStateSize,
                                       child + nint) ||
          res[i].ticks != edges[i].ticks)
        return fail("pool: edge " + std::to_string(i) + " differs from the reference");
    }
    std::printf("pool: %d edges on 4 workers equal bitwise\n", B);
  }

  // ---- every reference trace, tick by tick ----
  int traces = 0, ticks = 0;
  for (const auto &entry : std::filesystem::directory_iterator(ref + "/traces")) {
    const std::string dir = entry.path().string(), name = entry.path().filename().string();
    const t::Array st = t::read_npy(dir + "/state.npy"), q = t::read_npy(dir + "/q.npy"),
                   load = t::read_npy(dir + "/external_load.npy"),
                   verdict = t::read_npy(dir + "/verdict.npy"),
                   substeps = t::read_npy(dir + "/substeps.npy");
    const size_t n = verdict.shape[0];
    restore(m, d, c, st.f8.data(), nint);
    for (size_t tk = 0; tk < n; ++tk) {
      const auto &tr = c.tick(d, q.f8.data() + 7 * tk);
      const double use = c.limit_use(d);
      int v = tr.reflex ? t::kReflex : judge(d);
      if (v == t::kOk && use > 1.0) v = t::kLimit;
      const std::string where = "trace " + name + " tick " + std::to_string(tk + 1);
      if (v != verdict.i4[tk]) return fail(where + ": verdict " + t::verdict_name(v));
      if (tr.substeps != substeps.i4[tk])
        return fail(where + ": ran " + std::to_string(tr.substeps) + " physics steps, reference " +
                    std::to_string(substeps.i4[tk]));
      if (std::memcmp(tr.load.data(), load.f8.data() + 13 * tk, 13 * 8) != 0)
        return fail(where + ": external load differs");
      mj_getState(m, d, state.data(), mjSTATE_INTEGRATION);
      const double *row = st.f8.data() + (tk + 1) * S;
      if (std::memcmp(state.data(), row, nint * 8) != 0)
        return fail(where + ": integration state differs");
      c.save(block.data());
      if (!t::library_matches_assembly(block.data(), row + nint))
        return fail(where + ": controller state differs");
      ++ticks;
    }
    ++traces;
  }
  std::printf("traces: %d traces, %d ticks equal bitwise (state, controller, load, verdict, "
              "substeps)\n",
              traces, ticks);

  // ---- control: without the Coriolis feedforward the first edge must differ ----
  {
    PandaConfig off = PandaConfig::assembly_m1();
    off.feedforward = false;
    const PandaModel p2(m, off);
    Controller c2(p2);
    const double *q = targets.f8.data();
    int len = 0;
    while (len < static_cast<int>(T) && !std::isnan(q[7 * len])) ++len;
    restore(m, d, c2, parents.f8.data(), nint);
    c2.run(d, q, len, judge);
    mj_getState(m, d, state.data(), mjSTATE_INTEGRATION);
    if (std::memcmp(state.data(), children.f8.data(), nint * 8) == 0)
      return fail("control: the edge without feedforward was not told apart");
    std::printf("control: without the feedforward, edge 0 differs, as it must\n");
  }
  std::printf("PASS\n");
  mj_deleteData(d);
  mj_deleteModel(m);
  return 0;
}
