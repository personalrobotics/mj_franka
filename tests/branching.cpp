// Exact branching from checkpoints (issue #3), end to end on the frozen scene and corpus:
//
//   branching <scene_dir> <reference_dir> <artifact.json>
//
//   split     A run split at a tick boundary inside sustained contact (and inside the reflex
//             trace), checkpointed, restored into a different, already used mjData and
//             Controller, and resumed equals the uninterrupted run at every later tick: world
//             state, controller state, the tick's result (substeps, load, peaks), limit use, task
//             verdict and the stop decision, bit for bit. The checkpoint's extra block (the
//             parent's commanded TCP pose) comes back unchanged.
//   aba       From one parent on one worker: A, then B, then A. Both A children equal A run on a
//             fresh worker, and the parent checkpoint's bytes are unchanged.
//   order     All 18 siblings of the free and the contact parent, in forward, reversed and
//             shuffled order, on pools of 1, 4 and 18 workers: each action's child and result
//             equals the serial run's (one Controller, one mjData, forward order).
//   compat    A checkpoint is refused by another controller configuration, another model, and a
//             pool of another model; an empty checkpoint is refused.
//
// Writes <artifact.json>: per-check digests and pass flags, no timings, so two runs produce the
// same bytes (compare with cmp). Exits 1 on the first failure.
#include <algorithm>
#include <cinttypes>
#include <cstdio>
#include <filesystem>
#include <numeric>
#include <random>
#include <sstream>

#include "mj_franka/checkpoint.hpp"
#include "mj_franka/pool.hpp"
#include "support.hpp"

namespace t = mjf_test;
using namespace mj_franka;

namespace {

int fail(const std::string &what) {
  std::fprintf(stderr, "FAIL: %s\n", what.c_str());
  return 1;
}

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

// One tick's observable outcome, digested: world, controller, tick result, limit use, verdict.
struct Tick {
  std::uint64_t digest;
  int verdict;  // t::Verdict, with reflex and limit as run() decides them
  bool in_contact;
};

// A worker: one mjData and one Controller over the shared model.
struct Worker {
  Worker(const PandaModel &p) : d(mj_makeData(p.model())), c(p) {}
  ~Worker() { mj_deleteData(d); }
  mjData *d;
  Controller c;
};

// Tick from the worker's current state (fresh: mj_forward ran since the last change) through
// targets q[0..n), recording each tick until the run stops.
std::vector<Tick> ticks_from(const PandaModel &p, Worker &w, const t::AssemblyJudge &judge,
                             const double *q, int n) {
  std::vector<Tick> out;
  std::vector<double> state(p.state_size()), block(kStateSize);
  for (int k = 0; k < n; ++k) {
    const TickResult &r = w.c.tick(w.d, q + 7 * k, /*forward=*/true, /*fresh=*/true);
    const double use = w.c.limit_use(w.d);
    int v = r.reflex ? t::kReflex : judge(w.d);
    if (v == t::kOk && use > 1.0) v = t::kLimit;
    Fnv f;
    mj_getState(p.model(), w.d, state.data(), mjSTATE_INTEGRATION);
    w.c.save(block.data());
    f.bytes(state.data(), state.size() * 8);
    f.bytes(block.data(), block.size() * 8);
    f.value(r.reflex), f.value(r.substeps), f.value(r.reflex_use);
    f.bytes(r.peak_torque.data(), 7 * 8), f.bytes(r.peak_torque_rate.data(), 7 * 8);
    f.bytes(r.load.data(), 13 * 8), f.value(use), f.value(v);
    out.push_back({f.h, v, judge.contacts(w.d).peg_hole > 0});
    if (v != t::kOk) break;
  }
  return out;
}

int rows(const double *q, int T) {
  int n = 0;
  while (n < T && !std::isnan(q[7 * n])) ++n;
  return n;
}

}  // namespace

int main(int argc, char **argv) {
  if (argc != 4) {
    std::fprintf(stderr, "usage: branching <scene_dir> <reference_dir> <artifact.json>\n");
    return 2;
  }
  const std::string scene = argv[1], ref = argv[2], artifact = argv[3];
  mjModel *m = mj_loadModel((scene + "/assembly.mjb").c_str(), nullptr);
  if (!m) return fail("cannot load the model");
  const PandaModel panda(m, PandaConfig::assembly_m1());
  const t::AssemblyJudge judge(m, t::read_scene(scene + "/assembly.scene"));
  const int nint = panda.state_size();
  const auto cases = t::read_scene(ref + "/bench_cases.txt");
  const t::Array parents = t::read_npy(ref + "/parents.npy");
  const t::Array targets = t::read_npy(ref + "/targets.npy");
  const size_t S = parents.shape[1], A = targets.shape[1], T = targets.shape[2];
  if (S != static_cast<size_t>(nint) + 48) return fail("corpus does not match the scene");

  // A corpus node as a checkpoint; extra is assembly's commanded TCP pose (12).
  auto node_checkpoint = [&](size_t parent) {
    const double *node = parents.f8.data() + parent * S;
    double block[kStateSize];
    t::assembly_to_library(node + nint, block);
    return Checkpoint::from_state(panda, {node, size_t(nint)}, {block, size_t(kStateSize)},
                                  {node + nint + 7, 12});
  };
  const size_t free_parent = static_cast<size_t>(cases.at("free_parent")[0]);
  const size_t contact_parent = static_cast<size_t>(cases.at("contact_parent")[0]);
  const size_t contact_edge = static_cast<size_t>(cases.at("contact_edge")[0]);
  const size_t free_edge = static_cast<size_t>(cases.at("free_edge")[0]);
  const auto edge_q = [&](size_t e) { return targets.f8.data() + e * T * 7; };
  std::ostringstream json;
  json << "{\n  \"model_id\": \"" << hex(panda.model_id()) << "\",\n  \"config_id\": \""
       << hex(panda.config_id()) << "\",\n";

  // ---------------- split and resume ----------------
  // Runs: the contact edge from its corpus parent, and the reflex trace from its first state.
  struct Run {
    std::string name;
    Checkpoint start;
    const double *q;
    int n;
  };
  std::vector<Run> runs;
  runs.push_back({"contact_edge", node_checkpoint(contact_edge / A), edge_q(contact_edge),
                  rows(edge_q(contact_edge), static_cast<int>(T))});
  const t::Array rst = t::read_npy(ref + "/traces/reflex/state.npy");
  const t::Array rq = t::read_npy(ref + "/traces/reflex/q.npy");
  {
    double block[kStateSize];
    t::assembly_to_library(rst.f8.data() + nint, block);
    runs.push_back({"reflex_trace",
                    Checkpoint::from_state(panda, {rst.f8.data(), size_t(nint)},
                                           {block, size_t(kStateSize)}, {rst.f8.data() + nint + 7, 12}),
                    rq.f8.data(), static_cast<int>(rq.shape[0])});
  }
  Worker main_w(panda), other(panda);
  json << "  \"split\": [\n";
  for (size_t ri = 0; ri < runs.size(); ++ri) {
    const Run &run = runs[ri];
    run.start.restore(panda, main_w.d, main_w.c);
    const std::vector<Tick> whole = ticks_from(panda, main_w, judge, run.q, run.n);
    // Split points: every tick boundary for the reflex trace; for the contact edge, eight evenly
    // spaced boundaries among those inside sustained contact (contact before and after).
    std::vector<int> splits;
    if (run.name == "reflex_trace") {
      for (int k = 1; k < static_cast<int>(whole.size()); ++k) splits.push_back(k);
    } else {
      std::vector<int> sustained;
      for (int k = 1; k + 1 < static_cast<int>(whole.size()); ++k)
        if (whole[k - 1].in_contact && whole[k].in_contact) sustained.push_back(k);
      if (sustained.size() < 8) return fail(run.name + ": too little sustained contact to split");
      for (int i = 0; i < 8; ++i) splits.push_back(sustained[i * (sustained.size() - 1) / 7]);
    }
    Fnv all;
    for (int k : splits) {
      run.start.restore(panda, main_w.d, main_w.c);
      const std::vector<Tick> head = ticks_from(panda, main_w, judge, run.q, k);
      if (static_cast<int>(head.size()) != k) return fail(run.name + ": the head stopped early");
      const Checkpoint mid = Checkpoint::capture(panda, main_w.d, main_w.c, run.start.extra());
      // Dirty the other worker with an unrelated edge first, then resume there.
      node_checkpoint(free_edge / A).restore(panda, other.d, other.c);
      ticks_from(panda, other, judge, edge_q(free_edge), 20);
      mid.restore(panda, other.d, other.c);
      const std::vector<Tick> tail = ticks_from(panda, other, judge, run.q + 7 * k, run.n - k);
      if (head.size() + tail.size() != whole.size())
        return fail(run.name + " split at " + std::to_string(k) + ": stopped at tick " +
                    std::to_string(head.size() + tail.size()) + ", uninterrupted at " +
                    std::to_string(whole.size()));
      for (size_t i = 0; i < whole.size(); ++i) {
        const Tick &got = i < head.size() ? head[i] : tail[i - head.size()];
        if (got.digest != whole[i].digest)
          return fail(run.name + " split at " + std::to_string(k) + ": tick " +
                      std::to_string(i + 1) + " differs from the uninterrupted run");
      }
      if (!std::equal(mid.extra().begin(), mid.extra().end(), run.start.extra().begin()))
        return fail(run.name + ": the checkpoint's extra block changed");
      all.value(k);
    }
    // Controls: the split check must see a checkpoint that drops state. Resume at the middle
    // split without the solver warmstart, and separately with the controller's history reset
    // (command_q kept); each must differ from the uninterrupted run at some later tick.
    const int km = splits[splits.size() / 2];
    auto resumed_differs = [&](auto &&damage) {
      run.start.restore(panda, main_w.d, main_w.c);
      ticks_from(panda, main_w, judge, run.q, km);
      const Checkpoint mid = Checkpoint::capture(panda, main_w.d, main_w.c, run.start.extra());
      mid.restore(panda, other.d, other.c);
      damage();
      const std::vector<Tick> tail = ticks_from(panda, other, judge, run.q + 7 * km, run.n - km);
      if (km + tail.size() != whole.size()) return true;
      for (size_t i = 0; i < tail.size(); ++i)
        if (tail[i].digest != whole[km + i].digest) return true;
      return false;
    };
    const bool warm = resumed_differs([&] {
      std::fill(other.d->qacc_warmstart, other.d->qacc_warmstart + m->nv, 0.0);
    });
    const bool hist = resumed_differs([&] {
      double q0[7];
      std::copy(other.c.command_q(), other.c.command_q() + 7, q0);
      other.c.reset(q0);
    });
    if (!warm || !hist)
      return fail(run.name + ": a resume without the " + (warm ? "controller history" : "warmstart") +
                  " was not told apart");
    for (const Tick &tk : whole) all.value(tk.digest);
    std::printf("split: %s, %zu ticks (stop: %s), resumed at %zu boundaries: equal bitwise; "
                "resumes without the warmstart or the controller history differ\n",
                run.name.c_str(), whole.size(), t::verdict_name(whole.back().verdict), splits.size());
    json << "    {\"run\": \"" << run.name << "\", \"ticks\": " << whole.size() << ", \"stop\": \""
         << t::verdict_name(whole.back().verdict) << "\", \"splits\": [";
    for (size_t i = 0; i < splits.size(); ++i) json << (i ? ", " : "") << splits[i];
    json << "], \"digest\": \"" << hex(all.h)
         << "\", \"controls\": \"resumes without the warmstart or the controller history differ\""
         << ", \"pass\": true}"
         << (ri + 1 < runs.size() ? ",\n" : "\n");
  }
  json << "  ],\n";

  // ---------------- A, B, A on one worker ----------------
  {
    const Checkpoint parent = node_checkpoint(contact_parent);
    const Checkpoint parent_copy = parent;
    const size_t a = contact_edge, b = contact_parent * A + (contact_edge % A + 1) % A;
    auto run_edge = [&](Worker &w, size_t e, RunResult &r) {
      parent.restore(panda, w.d, w.c);
      r = w.c.run(w.d, edge_q(e), rows(edge_q(e), static_cast<int>(T)), judge, true, true);
      return Checkpoint::capture(panda, w.d, w.c, parent.extra());
    };
    Worker w(panda);
    RunResult r1, r2, r3, rf;
    const Checkpoint a1 = run_edge(w, a, r1), bb = run_edge(w, b, r2), a2 = run_edge(w, a, r3);
    Worker fresh(panda);
    const Checkpoint af = run_edge(fresh, a, rf);
    auto same = [](const RunResult &x, const RunResult &y) {
      return x.stop == y.stop && x.task_code == y.task_code && x.ticks == y.ticks &&
             x.steps == y.steps && x.stop_substep == y.stop_substep;
    };
    if (!(a1 == af) || !(a2 == af) || !same(r1, rf) || !same(r3, rf))
      return fail("aba: an A child differs from A on a fresh worker");
    if (a1 == bb) return fail("aba: A and B gave the same child (no control)");
    if (!(parent == parent_copy)) return fail("aba: the parent checkpoint changed");
    Fnv f;
    f.bytes(af.data().data(), af.data().size() * 8);
    std::printf("aba: A, B, A from the contact parent on one worker: both A equal a fresh A; parent "
                "unchanged\n");
    json << "  \"aba\": {\"a\": " << a << ", \"b\": " << b << ", \"a_child\": \"" << hex(f.h)
         << "\", \"pass\": true},\n";
  }

  // ---------------- order and parallelism ----------------
  json << "  \"order\": [\n";
  const size_t order_parents[] = {free_parent, contact_parent};
  for (size_t pi = 0; pi < 2; ++pi) {
    const size_t parent_i = order_parents[pi];
    const Checkpoint parent = node_checkpoint(parent_i);
    const int n = static_cast<int>(A);
    // Serial reference: one Controller and mjData, forward order.
    std::vector<Checkpoint> serial(n);
    std::vector<RunResult> serial_r(n);
    Worker w(panda);
    for (int i = 0; i < n; ++i) {
      parent.restore(panda, w.d, w.c);
      const double *q = edge_q(parent_i * A + i);
      serial_r[i] = w.c.run(w.d, q, rows(q, static_cast<int>(T)), judge, true, true);
      serial[i] = Checkpoint::capture(panda, w.d, w.c, parent.extra());
    }
    std::vector<int> order(n);
    std::iota(order.begin(), order.end(), 0);
    std::vector<std::vector<int>> orders{order, std::vector<int>(order.rbegin(), order.rend())};
    {
      // A seeded Fisher-Yates with std::mt19937 (portable, unlike std::shuffle).
      std::mt19937 g(0);
      std::vector<int> s = order;
      for (int i = n - 1; i > 0; --i) std::swap(s[i], s[g() % static_cast<unsigned>(i + 1)]);
      orders.push_back(s);
    }
    int runs_checked = 0;
    for (int workers : {1, 4, 18}) {
      Pool pool(panda, workers);
      for (const auto &ord : orders) {
        std::vector<double> q(static_cast<size_t>(n) * T * 7);
        std::vector<int> ticks(n);
        for (int j = 0; j < n; ++j) {
          const double *src = edge_q(parent_i * A + ord[j]);
          std::copy(src, src + T * 7, q.begin() + static_cast<size_t>(j) * T * 7);
          ticks[j] = rows(src, static_cast<int>(T));
        }
        std::vector<Checkpoint> children(n);
        std::vector<RunResult> res(n);
        pool.rollout(parent, q.data(), T * 7, ticks.data(), n, children, res.data(), judge);
        for (int j = 0; j < n; ++j) {
          const int act = ord[j];
          const RunResult &x = res[j], &y = serial_r[act];
          if (!(children[j] == serial[act]) || x.stop != y.stop || x.task_code != y.task_code ||
              x.ticks != y.ticks || x.steps != y.steps || x.stop_substep != y.stop_substep)
            return fail("order: parent " + std::to_string(parent_i) + ", action " +
                        std::to_string(act) + " on " + std::to_string(workers) +
                        " workers differs from the serial run");
        }
        ++runs_checked;
      }
    }
    Fnv f;
    for (int i = 0; i < n; ++i) {
      f.bytes(serial[i].data().data(), serial[i].data().size() * 8);
      f.value(serial_r[i].stop), f.value(serial_r[i].ticks), f.value(serial_r[i].steps);
    }
    std::printf("order: parent %zu, %d siblings x 3 orders x {1, 4, 18} workers equal the serial "
                "run\n", parent_i, n);
    json << "    {\"parent\": " << parent_i << ", \"siblings\": " << n << ", \"batches\": "
         << runs_checked << ", \"children\": \"" << hex(f.h) << "\", \"pass\": true}"
         << (pi == 0 ? ",\n" : "\n");
  }
  json << "  ],\n";

  // ---------------- compatibility ----------------
  {
    const Checkpoint parent = node_checkpoint(contact_parent);
    auto refused = [&](auto &&f) {
      try {
        f();
      } catch (const std::invalid_argument &) {
        return true;
      }
      return false;
    };
    PandaConfig other_cfg = PandaConfig::assembly_m1();
    other_cfg.reflex_thresholds[0] = 21.0;
    const PandaModel other_config(m, other_cfg);
    mjModel *m2 = mj_copyModel(nullptr, m);
    m2->geom_friction[0] += 0.1;
    const PandaModel other_model(m2, PandaConfig::assembly_m1());
    Worker w2(other_model), w1(other_config);
    std::vector<Checkpoint> kids(1);
    const int one = 1;
    Pool other_pool(other_model, 1);
    const bool cfg = refused([&] { parent.restore(other_config, w1.d, w1.c); });
    const bool mdl = refused([&] { parent.restore(other_model, w2.d, w2.c); });
    const bool pool = refused([&] {
      other_pool.rollout(parent, edge_q(contact_edge), T * 7, &one, 1, kids);
    });
    const bool empty = refused([&] { Checkpoint().restore(panda, main_w.d, main_w.c); });
    const bool same = parent.compatible(panda);
    mj_deleteModel(m2);
    if (!cfg || !mdl || !pool || !empty || !same)
      return fail("compat: an incompatible restore was accepted, or a compatible one refused");
    std::printf("compat: another configuration, another model, a pool of another model and an "
                "empty checkpoint are refused\n");
    json << "  \"compat\": {\"other_config\": \"refused\", \"other_model\": \"refused\", "
            "\"other_pool\": \"refused\", \"empty\": \"refused\", \"pass\": true},\n";
  }

  json << "  \"pass\": true\n}\n";
  {
    const std::string tmp = artifact + ".part";
    FILE *f = std::fopen(tmp.c_str(), "wb");
    if (!f) return fail("cannot write " + tmp);
    const std::string s = json.str();
    std::fwrite(s.data(), 1, s.size(), f);
    std::fclose(f);
    std::filesystem::rename(tmp, artifact);
  }
  std::printf("PASS (artifact %s)\n", artifact.c_str());
  mj_deleteModel(m);
  return 0;
}
