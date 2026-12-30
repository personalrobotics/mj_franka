// Exact branching from checkpoints (issue #3), end to end on the packaged Panda and FR3 pressing on
// a table (packaged_scene.hpp: a free and a contact parent, 18 edges from each):
//
//   branching <artifact.json>
//
//   split     A run split at a tick boundary inside sustained contact (contact edge 0), and at
//             every boundary of a reflex-terminated run (contact edge 13), checkpointed, restored
//             into a different, already used mjData and Controller, and resumed equals the
//             uninterrupted run at every later tick: world state, controller state, the tick's
//             result (substeps, load, peaks), limit use, task verdict and the stop decision, bit
//             for bit. The checkpoint's extra block (the test's own: the parent's 7 joint targets)
//             comes back unchanged. Controls: resumes without the solver warmstart, or with the
//             controller's history reset, must differ.
//   aba       From the contact parent on one worker: A, then B, then A. Both A children equal A
//             run on a fresh worker, and the parent checkpoint's bytes are unchanged.
//   order     All 18 siblings of the free and the contact parent, in forward, reversed and
//             shuffled order, on pools of 1, 4 and 18 workers: each action's child and result
//             equals the serial run's (one Controller, one mjData, forward order).
//   compat    A checkpoint is refused by another controller configuration, another model, and a
//             pool of another model; an empty checkpoint is refused.
//
// Then, on the Panda, each defect planted in the library (src/test_plants.hpp) must fail the
// checks that protect against it, and the others must still pass on the clean build:
//   pool_keep_warmstart, pool_keep_controller   Pool's restore leaves the previous candidate's
//                                               solver warmstart or controller block: order
//   restore_flip_byte                           a restored world with one byte flipped: split
//   restore_keep_warmstart                      a restore that keeps the mjData's previous solver
//                                               warmstart (reused state not reset): split, aba
//
// Writes <artifact.json>: per arm and check, digests and pass flags, and per plant which checks
// failed; no timings, so two runs produce the same bytes (compare with cmp). Exits 1 if a check
// fails on the clean build or a plant is not caught.
#include <algorithm>
#include <cinttypes>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <numeric>
#include <random>
#include <sstream>

#include "mj_franka/checkpoint.hpp"
#include "mj_franka/pool.hpp"
#include "packaged_scene.hpp"

namespace mj_franka::test_plants {
extern int defect;  // src/kernels.cpp, in the MJF_TEST_PLANTS build (src/test_plants.hpp)
constexpr int kPoolKeepWarmstart = 8, kPoolKeepController = 9, kRestoreFlipByte = 10,
              kRestoreKeepWarmstart = 11;
}  // namespace mj_franka::test_plants

namespace sc = mjf_scene;
using namespace mj_franka;

namespace {

bool verbose = true;  // off while the planted defects run

struct Fnv {
  std::uint64_t h = 1469598103934665603ull;
  void bytes(const void *p, size_t n) {
    const auto *c = static_cast<const unsigned char *>(p);
    for (size_t i = 0; i < n; ++i) h = (h ^ c[i]) * 1099511628211ull;
  }
  template <class T>
  void value(const T &v) { bytes(&v, sizeof v); }
};
std::string hex(std::uint64_t v) {
  char s[17];
  std::snprintf(s, sizeof s, "%016" PRIx64, v);
  return s;
}

enum Verdict { kOk = 0, kReflex, kTask, kLimit };
const char *verdict_name(int v) {
  static const char *names[] = {"ok", "reflex", "task", "limit"};
  return names[v];
}

// One tick's observable outcome, digested: world, controller, tick result, limit use, verdict.
struct Tick {
  std::uint64_t digest;
  int verdict;
  bool in_contact;
};

// A worker: one mjData and one Controller over the shared model.
struct Worker {
  Worker(const PandaModel &p) : d(mj_makeData(p.model())), c(p) {}
  ~Worker() { mj_deleteData(d); }
  mjData *d;
  Controller c;
};

// The arm, its scene and its parents and edges.
struct Arm {
  const char *name;
  std::unique_ptr<mjModel, void (*)(mjModel *)> owned;  // first: destroyed last
  mjModel *m;
  PandaModel panda;
  sc::TableJudge judge;
  sc::Parent parents[2];             // free, contact
  std::vector<double> edges[2][sc::kSiblings];
  Arm(const char *name, mjModel *m, const PandaConfig &cfg)
      : name(name), owned(m, mj_deleteModel), m(m), panda(m, cfg), judge{m},
        parents{sc::parent(panda, false), sc::parent(panda, true)} {
    for (int p = 0; p < 2; ++p)
      for (int i = 0; i < sc::kSiblings; ++i) edges[p][i] = sc::edge(parents[p], p == 1, i);
  }
};

// Tick from the worker's current state (fresh: mj_forward ran since the last change) through
// targets q[0..n), recording each tick until the run stops.
std::vector<Tick> ticks_from(const Arm &a, Worker &w, const double *q, int n) {
  const PandaModel &p = a.panda;
  std::vector<Tick> out;
  std::vector<double> state(p.state_size()), block(kStateSize);
  for (int k = 0; k < n; ++k) {
    const TickResult &r = w.c.tick(w.d, q + 7 * k, /*forward=*/true, /*fresh=*/true);
    const double use = w.c.limit_use(w.d);
    int v = r.reflex ? kReflex : a.judge(w.d) ? kTask : kOk;
    if (v == kOk && use > 1.0) v = kLimit;
    Fnv f;
    mj_getState(p.model(), w.d, state.data(), mjSTATE_INTEGRATION);
    w.c.save(block.data());
    f.bytes(state.data(), state.size() * 8);
    f.bytes(block.data(), block.size() * 8);
    f.value(r.reflex), f.value(r.substeps), f.value(r.reflex_use);
    f.bytes(r.peak_torque.data(), 7 * 8), f.bytes(r.peak_torque_rate.data(), 7 * 8);
    f.bytes(r.load.data(), 13 * 8), f.value(use), f.value(v);
    out.push_back({f.h, v, sc::touching(p.model(), w.d)});
    if (v != kOk) break;
  }
  return out;
}

bool same(const RunResult &x, const RunResult &y) {
  return x.stop == y.stop && x.task_code == y.task_code && x.ticks == y.ticks &&
         x.steps == y.steps && x.stop_substep == y.stop_substep;
}
bool same(const RolloutResult &x, const RolloutResult &y) {
  return x.status == y.status && x.reason == y.reason && x.periods == y.periods &&
         x.steps == y.steps && x.stop_step == y.stop_step;
}

// Each check returns its first failure ("" if it holds) and appends its JSON to json.

std::string split(const Arm &a, std::ostringstream &json) {
  const PandaModel &panda = a.panda;
  const Checkpoint &start = a.parents[1].checkpoint;
  struct Run {
    const char *name;
    int edge;
  } runs[] = {{"contact_edge_0", 0}, {"contact_edge_13", 13}};
  Worker main_w(panda), other(panda);
  json << "    \"split\": [\n";
  for (int ri = 0; ri < 2; ++ri) {
    const Run &run = runs[ri];
    const std::string name = run.name;
    const double *q = a.edges[1][run.edge].data();
    const int n = sc::kTicks;
    start.restore(panda, main_w.d, main_w.c);
    const std::vector<Tick> whole = ticks_from(a, main_w, q, n);
    const bool reflex = whole.back().verdict == kReflex;
    if (reflex != (run.edge == 13))
      return name + ": stopped " + verdict_name(whole.back().verdict) + ", not as declared";
    // Split points: every tick boundary of the reflex-terminated run; for the contact edge, eight
    // evenly spaced boundaries among those inside sustained contact (contact before and after).
    std::vector<int> splits;
    if (reflex) {
      for (int k = 1; k < static_cast<int>(whole.size()); ++k) splits.push_back(k);
    } else {
      std::vector<int> sustained;
      for (int k = 1; k + 1 < static_cast<int>(whole.size()); ++k)
        if (whole[k - 1].in_contact && whole[k].in_contact) sustained.push_back(k);
      if (sustained.size() < 8) return name + ": too little sustained contact to split";
      for (int i = 0; i < 8; ++i) splits.push_back(sustained[i * (sustained.size() - 1) / 7]);
    }
    Fnv all;
    for (int k : splits) {
      start.restore(panda, main_w.d, main_w.c);
      const std::vector<Tick> head = ticks_from(a, main_w, q, k);
      if (static_cast<int>(head.size()) != k) return name + ": the head stopped early";
      const Checkpoint mid = Checkpoint::capture(panda, main_w.d, main_w.c, start.extra());
      // Dirty the other worker with an unrelated free edge first, then resume there.
      a.parents[0].checkpoint.restore(panda, other.d, other.c);
      ticks_from(a, other, a.edges[0][0].data(), 20);
      mid.restore(panda, other.d, other.c);
      const std::vector<Tick> tail = ticks_from(a, other, q + 7 * k, n - k);
      const std::string at = name + " split at " + std::to_string(k);
      if (head.size() + tail.size() != whole.size())
        return at + ": stopped at tick " + std::to_string(head.size() + tail.size()) +
               ", uninterrupted at " + std::to_string(whole.size());
      for (size_t i = 0; i < whole.size(); ++i) {
        const Tick &got = i < head.size() ? head[i] : tail[i - head.size()];
        if (got.digest != whole[i].digest)
          return at + ": tick " + std::to_string(i + 1) + " differs from the uninterrupted run";
      }
      if (!std::equal(mid.extra().begin(), mid.extra().end(), start.extra().begin()) ||
          !std::equal(start.extra().begin(), start.extra().end(), a.parents[1].q.begin()))
        return name + ": the checkpoint's extra block changed";
      all.value(k);
    }
    // Controls: the split check must see a checkpoint that drops state. Resume at the middle
    // split without the solver warmstart, and separately with the controller's history reset
    // (command_q kept); each must differ from the uninterrupted run at some later tick.
    const int km = splits[splits.size() / 2];
    auto resumed_differs = [&](auto &&damage) {
      start.restore(panda, main_w.d, main_w.c);
      ticks_from(a, main_w, q, km);
      const Checkpoint mid = Checkpoint::capture(panda, main_w.d, main_w.c, start.extra());
      mid.restore(panda, other.d, other.c);
      damage();
      const std::vector<Tick> tail = ticks_from(a, other, q + 7 * km, n - km);
      if (km + tail.size() != whole.size()) return true;
      for (size_t i = 0; i < tail.size(); ++i)
        if (tail[i].digest != whole[km + i].digest) return true;
      return false;
    };
    const bool warm = resumed_differs([&] {
      std::fill(other.d->qacc_warmstart, other.d->qacc_warmstart + a.m->nv, 0.0);
    });
    const bool hist = resumed_differs([&] {
      double q0[7];
      std::copy(other.c.command_q(), other.c.command_q() + 7, q0);
      other.c.reset(q0);
    });
    if (!warm || !hist)
      return name + ": a resume without the " + (warm ? "controller history" : "warmstart") +
             " was not told apart";
    for (const Tick &tk : whole) all.value(tk.digest);
    if (verbose)
      std::printf("  split: %s, %zu ticks (stop: %s), resumed at %zu boundaries: equal bitwise; "
                  "resumes without the warmstart or the controller history differ\n",
                  run.name, whole.size(), verdict_name(whole.back().verdict), splits.size());
    json << "      {\"run\": \"" << run.name << "\", \"ticks\": " << whole.size()
         << ", \"stop\": \"" << verdict_name(whole.back().verdict) << "\", \"splits\": [";
    for (size_t i = 0; i < splits.size(); ++i) json << (i ? ", " : "") << splits[i];
    json << "], \"digest\": \"" << hex(all.h)
         << "\", \"controls\": \"resumes without the warmstart or the controller history differ\""
         << ", \"pass\": true}" << (ri == 0 ? ",\n" : "\n");
  }
  json << "    ],\n";
  return "";
}

std::string aba(const Arm &a, std::ostringstream &json) {
  const PandaModel &panda = a.panda;
  const Checkpoint &parent = a.parents[1].checkpoint;
  const Checkpoint parent_copy = parent;
  const int ea = 1, eb = 2;
  auto run_edge = [&](Worker &w, int e, RunResult &r) {
    parent.restore(panda, w.d, w.c);
    r = w.c.run(w.d, a.edges[1][e].data(), sc::kTicks, a.judge, true, true);
    return Checkpoint::capture(panda, w.d, w.c, parent.extra());
  };
  Worker w(panda);
  RunResult r1, r2, r3, rf;
  const Checkpoint a1 = run_edge(w, ea, r1), bb = run_edge(w, eb, r2), a2 = run_edge(w, ea, r3);
  Worker fresh(panda);
  const Checkpoint af = run_edge(fresh, ea, rf);
  if (!(a1 == af) || !(a2 == af) || !same(r1, rf) || !same(r3, rf))
    return "aba: an A child differs from A on a fresh worker";
  if (a1 == bb) return "aba: A and B gave the same child (no control)";
  if (!(parent == parent_copy)) return "aba: the parent checkpoint changed";
  Fnv f;
  f.bytes(af.data().data(), af.data().size() * 8);
  if (verbose)
    std::printf("  aba: A, B, A from the contact parent on one worker: both A equal a fresh A; "
                "parent unchanged\n");
  json << "    \"aba\": {\"a\": \"contact_edge_" << ea << "\", \"b\": \"contact_edge_" << eb
       << "\", \"a_child\": \"" << hex(f.h) << "\", \"pass\": true},\n";
  return "";
}

std::string order(const Arm &a, std::ostringstream &json) {
  const PandaModel &panda = a.panda;
  constexpr int n = sc::kSiblings, T = sc::kTicks;
  const char *names[] = {"free", "contact"};
  std::string failure;
  json << "    \"order\": [\n";
  for (int pi = 0; pi < 2; ++pi) {
    const Checkpoint &parent = a.parents[pi].checkpoint;
    // Serial reference: one Controller and mjData, forward order.
    std::vector<Checkpoint> serial(n);
    std::vector<RunResult> serial_r(n);
    Worker w(panda);
    for (int i = 0; i < n; ++i) {
      parent.restore(panda, w.d, w.c);
      serial_r[i] = w.c.run(w.d, a.edges[pi][i].data(), T, a.judge, true, true);
      serial[i] = Checkpoint::capture(panda, w.d, w.c, parent.extra());
    }
    std::vector<int> fwd(n);
    std::iota(fwd.begin(), fwd.end(), 0);
    std::vector<std::vector<int>> orders{fwd, std::vector<int>(fwd.rbegin(), fwd.rend())};
    {
      // A seeded Fisher-Yates with std::mt19937 (portable, unlike std::shuffle).
      std::mt19937 g(0);
      std::vector<int> s = fwd;
      for (int i = n - 1; i > 0; --i) std::swap(s[i], s[g() % static_cast<unsigned>(i + 1)]);
      orders.push_back(s);
    }
    int batches = 0;
    for (int workers : {1, 4, 18}) {
      Pool pool(panda, workers);
      for (const auto &ord : orders) {
        std::vector<double> q(static_cast<size_t>(n) * T * 7);
        std::vector<int> ticks(n, T);
        for (int j = 0; j < n; ++j)
          std::copy(a.edges[pi][ord[j]].begin(), a.edges[pi][ord[j]].end(),
                    q.begin() + static_cast<size_t>(j) * T * 7);
        std::vector<Checkpoint> children(n);
        std::vector<RolloutResult> res(n);
        pool.rollout(parent, q.data(), T * 7, ticks.data(), n, children, res.data(), a.judge);
        for (int j = 0; j < n && failure.empty(); ++j)
          if (!(children[j] == serial[ord[j]]) ||
              !same(res[j], Pool::rollout_result(serial_r[ord[j]])))
            failure = std::string("order: ") + names[pi] + " parent, action " +
                      std::to_string(ord[j]) + " on " + std::to_string(workers) +
                      " workers differs from the serial run";
        ++batches;
      }
    }
    if (!failure.empty()) return failure;
    int stops[4] = {0, 0, 0, 0};
    Fnv f;
    for (int i = 0; i < n; ++i) {
      ++stops[static_cast<int>(serial_r[i].stop)];
      f.bytes(serial[i].data().data(), serial[i].data().size() * 8);
      f.value(serial_r[i].stop), f.value(serial_r[i].ticks), f.value(serial_r[i].steps);
    }
    if (pi == 1 && stops[static_cast<int>(Stop::kReflex)] == 0)
      return "order: no contact sibling was reflex-terminated";
    if (verbose)
      std::printf("  order: %s parent, %d siblings (%d complete, %d reflex, %d task, %d limit) x "
                  "3 orders x {1, 4, 18} workers equal the serial run\n",
                  names[pi], n, stops[0], stops[1], stops[2], stops[3]);
    json << "      {\"parent\": \"" << names[pi] << "\", \"siblings\": " << n
         << ", \"stops\": {\"none\": " << stops[0] << ", \"reflex\": " << stops[1]
         << ", \"task\": " << stops[2] << ", \"limit\": " << stops[3] << "}, \"batches\": "
         << batches << ", \"children\": \"" << hex(f.h) << "\", \"pass\": true}"
         << (pi == 0 ? ",\n" : "\n");
  }
  json << "    ],\n";
  return "";
}

std::string compat(const Arm &a, const PandaConfig &cfg, std::ostringstream &json) {
  const Checkpoint &parent = a.parents[1].checkpoint;
  auto refused = [&](auto &&f) {
    try {
      f();
    } catch (const std::invalid_argument &) {
      return true;
    }
    return false;
  };
  PandaConfig other_cfg = cfg;
  other_cfg.reflex_thresholds[0] += 1.0;
  const PandaModel other_config(a.m, other_cfg);
  mjModel *m2 = mj_copyModel(nullptr, a.m);
  m2->geom_friction[0] += 0.1;
  const PandaModel other_model(m2, cfg);
  Worker w2(other_model), w1(other_config), w0(a.panda);
  std::vector<Checkpoint> kids(1);
  const int one = 1;
  Pool other_pool(other_model, 1);
  const bool c = refused([&] { parent.restore(other_config, w1.d, w1.c); });
  const bool mdl = refused([&] { parent.restore(other_model, w2.d, w2.c); });
  const bool pool = refused([&] {
    other_pool.rollout(parent, a.edges[1][0].data(), sc::kTicks * 7, &one, 1, kids);
  });
  const bool empty = refused([&] { Checkpoint().restore(a.panda, w0.d, w0.c); });
  const bool ok = parent.compatible(a.panda);
  mj_deleteModel(m2);
  if (!c || !mdl || !pool || !empty || !ok)
    return "compat: an incompatible restore was accepted, or a compatible one refused";
  std::printf("  compat: another configuration, another model, a pool of another model and an "
              "empty checkpoint are refused\n");
  json << "    \"compat\": {\"other_config\": \"refused\", \"other_model\": \"refused\", "
          "\"other_pool\": \"refused\", \"empty\": \"refused\", \"pass\": true}\n";
  return "";
}

}  // namespace

int main(int argc, char **argv) {
  if (argc != 2) {
    std::fprintf(stderr, "usage: branching <artifact.json>\n");
    return 2;
  }
  const std::string artifact = argv[1];
  std::ostringstream json;
  json << "{\n  \"arms\": {\n";
  int failures = 0;
  struct Spec {
    const char *name, *xml;
    PandaConfig cfg;
  } specs[] = {{"panda", MJF_PANDA_XML, PandaConfig::panda()},
               {"fr3", MJF_FR3_XML, PandaConfig::fr3()}};
  for (int ai = 0; ai < 2; ++ai) {
    const Spec &s = specs[ai];
    const Arm arm(s.name, sc::table_scene(s.xml), s.cfg);
    std::printf("%s:\n", s.name);
    json << "    \"" << s.name << "\": {\n      \"model_id\": \"" << hex(arm.panda.model_id())
         << "\", \"config_id\": \"" << hex(arm.panda.config_id()) << "\",\n";
    std::ostringstream body;
    for (const std::string &f :
         {split(arm, body), aba(arm, body), order(arm, body), compat(arm, s.cfg, body)}) {
      if (!f.empty()) std::fprintf(stderr, "FAIL: %s: %s\n", s.name, f.c_str());
      failures += !f.empty();
    }
    // Indent the checks' JSON under the arm.
    std::istringstream lines(body.str());
    for (std::string line; std::getline(lines, line);) json << "  " << line << "\n";
    json << "    }" << (ai == 0 ? ",\n" : "\n");
  }
  json << "  },\n";

  // ---------------- planted defects, on the Panda ----------------
  {
    const Arm arm("panda", sc::table_scene(MJF_PANDA_XML), PandaConfig::panda());
    struct Plant {
      const char *name;
      int defect;
      bool split, aba, order;  // which checks must fail
    } plants[] = {{"pool_keep_warmstart", test_plants::kPoolKeepWarmstart, false, false, true},
                  {"pool_keep_controller", test_plants::kPoolKeepController, false, false, true},
                  {"restore_flip_byte", test_plants::kRestoreFlipByte, true, false, false},
                  {"restore_keep_warmstart", test_plants::kRestoreKeepWarmstart, true, true,
                   false}};
    std::printf("planted defects (panda):\n");
    verbose = false;
    json << "  \"plants\": {\n";
    for (size_t i = 0; i < std::size(plants); ++i) {
      const Plant &p = plants[i];
      std::ostringstream ignored;
      test_plants::defect = p.defect;
      // A defect may make a restore throw (a damaged state the controller refuses): a failure.
      auto fails = [&](auto &&check) {
        try {
          return !check().empty();
        } catch (const std::exception &) {
          return true;
        }
      };
      const bool sp = fails([&] { return split(arm, ignored); });
      const bool ab = fails([&] { return aba(arm, ignored); });
      const bool od = fails([&] { return order(arm, ignored); });
      test_plants::defect = 0;
      const bool caught = (!p.split || sp) && (!p.aba || ab) && (!p.order || od);
      std::printf("  %-22s split %-6s aba %-6s order %-6s %s\n", p.name, sp ? "fails" : "holds",
                  ab ? "fails" : "holds", od ? "fails" : "holds", caught ? "caught" : "NOT CAUGHT");
      if (!caught) std::fprintf(stderr, "FAIL: plant %s was not caught\n", p.name);
      failures += !caught;
      auto word = [](bool f) { return f ? "\"fails\"" : "\"holds\""; };
      json << "    \"" << p.name << "\": {\"split\": " << word(sp) << ", \"aba\": " << word(ab)
           << ", \"order\": " << word(od) << ", \"caught\": " << (caught ? "true" : "false") << "}"
           << (i + 1 < std::size(plants) ? ",\n" : "\n");
    }
    json << "  },\n";
  }

  json << "  \"pass\": " << (failures ? "false" : "true") << "\n}\n";
  {
    const std::string tmp = artifact + ".part";
    FILE *f = std::fopen(tmp.c_str(), "wb");
    if (!f) {
      std::fprintf(stderr, "FAIL: cannot write %s\n", tmp.c_str());
      return 1;
    }
    const std::string s = json.str();
    std::fwrite(s.data(), 1, s.size(), f);
    std::fclose(f);
    std::filesystem::rename(tmp, artifact);
  }
  std::printf("%s (artifact %s)\n", failures ? "FAIL" : "PASS", artifact.c_str());
  return failures ? 1 : 0;
}
