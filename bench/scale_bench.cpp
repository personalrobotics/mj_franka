// How batched rollouts scale with workers (issue #106 stage 2, docs/benchmark.md): one process
// per (case, workers) trial, driven by bench/scale.py.
//
//   scale_bench replay <model.mjb> <corpus.phys> <i,j,...> <items> <workers> <warmup> <reps>
//   scale_bench pool <model.xml> <panda|fr3> <workload> <items> <workers> <warmup> <reps> [solo]
//
// replay: physics only, no controller. step_profile's corpus (bench/step_profile.cpp) replayed
// through Pool::each: item k replays candidate idx[k % len(idx)] from its parent (mj_resetData,
// mj_setState, then per step mj_step1, the recorded ctrl and qfrc_applied, mj_step2) and must end
// in its recorded final state bit for bit, or the program exits 1. Each item's time is taken
// inside the worker that ran it, so idle time = workers x wall - the items' sum.
//
// pool: Pool::rollout, the library's batch, on a packaged model with its robot profile
// (PandaConfig::panda or fr3, without the fingers for a hand-less model, as
// mj_franka.models.config(robot, hand=False); the model's timestep must be 1 ms). Workloads,
// every item 100 ticks (1 s) unless stated, all from one parent checkpoint:
//   free     the model as given, from its home keyframe: joint targets
//            home + a (1 - cos(pi t / 1 s)) / 2, a = 0.3 rad times a sign pattern from the
//            item's index on joints 1-7
//   contact  the model plus examples/downstream/press.cpp's table, from its contact checkpoint
//            (fingertips on the table): press joint 2 by 0.006 rad x (1 + k % 2) over 50 ticks
//            and hold 50, presses that hold (press.cpp's two shallowest depths)
//   mixed    as contact, depth 0.006 rad x (1 + k % 8): press.cpp's eight depths, the deeper of
//            which the collision reflex stops early
//   zero     as contact, 0 ticks: restore and save only (dispatch and restore cost)
//   one      as contact, 1 tick
// A repetition is one Pool::rollout of all items; its time is the call's wall time. With solo
// (one worker only), each item is also timed alone, as a batch of one, median of 3: the
// uncontended item times from which bench/scale.py simulates the pool's dynamic schedule.
//
// Both modes print one JSON line: the cold start (model, pool), the repetitions' wall seconds,
// the steps executed, the stop reasons, and an FNV-1a digest of every item's output (final state;
// for pool, child world and controller state and result) in item order, which must be equal for
// every worker count.
#include <mj_franka/checkpoint.hpp>
#include <mj_franka/pool.hpp>

#include <algorithm>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

namespace mjf = mj_franka;

namespace {

using Clock = std::chrono::steady_clock;
double since(Clock::time_point t0) {
  return std::chrono::duration<double>(Clock::now() - t0).count();
}

constexpr int kInt = mjSTATE_INTEGRATION;
constexpr std::uint64_t kFnv0 = 1469598103934665603ULL;

std::uint64_t fnv(std::uint64_t h, const void *p, size_t n) {
  const auto *b = static_cast<const unsigned char *>(p);
  for (size_t i = 0; i < n; ++i) h = (h ^ b[i]) * 1099511628211ULL;
  return h;
}

// 0.4's RunResult values from the contract's result (Pool::rollout_result's inverse; a tick runs
// all its physics steps unless the reflex stops it), so the output is the one this program gave
// with 0.4's result form, which 0.6 removed.
mjf::Stop stop_of(const mjf::RolloutResult &r) {
  using S = mjf::RolloutStatus;
  return r.status == S::kReflex  ? mjf::Stop::kReflex
         : r.status == S::kJudge ? mjf::Stop::kTask
         : r.status == S::kLimit ? mjf::Stop::kLimit
                                 : mjf::Stop::kNone;
}
int stop_substep_of(const mjf::RolloutResult &r, int substeps) {
  return stop_of(r) != mjf::Stop::kNone ? r.stop_step : r.periods > 0 ? substeps : 0;
}

template <class T>
void read(std::FILE *f, T *p, size_t n, const char *what) {
  if (std::fread(p, sizeof(T), n, f) != n)
    throw std::runtime_error(std::string("short read: ") + what);
}

struct Candidate {
  long long steps = 0;
  std::vector<mjtNum> ctrl, qfrc, final_state;
};

struct Corpus {
  int nint = 0, nu = 0, nv = 0;
  std::vector<mjtNum> parent;
  std::vector<Candidate> candidates;
};

Corpus load(const char *path, const mjModel *m) {
  std::FILE *f = std::fopen(path, "rb");
  if (!f) throw std::runtime_error(std::string("cannot open ") + path);
  char magic[8];
  read(f, magic, 8, "magic");
  if (std::memcmp(magic, "MJFPHYS1", 8) != 0) throw std::runtime_error("not a physics corpus");
  int32_t head[4];
  read(f, head, 4, "header");
  Corpus c;
  c.nint = head[0], c.nu = head[1], c.nv = head[2];
  const int count = head[3];
  if (c.nint != mj_stateSize(m, kInt) || c.nu != m->nu || c.nv != m->nv)
    throw std::runtime_error("the corpus does not match the model");
  std::vector<int64_t> steps(count);
  read(f, steps.data(), count, "steps");
  c.parent.resize(c.nint);
  read(f, c.parent.data(), c.nint, "parent");
  c.candidates.resize(count);
  for (int i = 0; i < count; ++i) {
    Candidate &k = c.candidates[i];
    k.steps = steps[i];
    k.ctrl.resize(k.steps * c.nu);
    k.qfrc.resize(k.steps * c.nv);
    k.final_state.resize(c.nint);
    read(f, k.ctrl.data(), k.ctrl.size(), "ctrl");
    read(f, k.qfrc.data(), k.qfrc.size(), "qfrc_applied");
    read(f, k.final_state.data(), c.nint, "final state");
  }
  if (std::fgetc(f) != EOF) throw std::runtime_error("trailing bytes in the corpus");
  std::fclose(f);
  return c;
}

std::vector<int> parse_list(const char *p) {
  std::vector<int> idx;
  while (*p) {
    char *end;
    const long i = std::strtol(p, &end, 10);
    if (end == p || i < 0) throw std::runtime_error("bad candidate list");
    idx.push_back(static_cast<int>(i));
    if (*end && *end != ',') throw std::runtime_error("bad candidate list");
    p = *end == ',' ? end + 1 : end;
  }
  if (idx.empty()) throw std::runtime_error("empty candidate list");
  return idx;
}

// The robot's profile as mj_franka.models.config(robot, hand) gives it: a model without the
// hand's finger motors pairs with hand=False (no fingers; the reflex's wrench at "flange").
mjf::PandaConfig profile(const mjModel *m, const std::string &robot) {
  mjf::PandaConfig c = robot == "fr3" ? mjf::PandaConfig::fr3() : mjf::PandaConfig::panda();
  if (mj_name2id(m, mjOBJ_ACTUATOR, c.fingers[0].c_str()) < 0) {
    c.fingers = {"", ""};
    c.reflex_site = "flange";
  }
  return c;
}

void print_list(const char *name, const std::vector<double> &v) {
  std::printf(",\"%s\":[", name);
  for (size_t i = 0; i < v.size(); ++i) std::printf("%s%.9g", i ? "," : "", v[i]);
  std::printf("]");
}

int replay(char **argv) {
  const auto c0 = Clock::now();
  mjModel *m = mj_loadModel(argv[2], nullptr);
  if (!m) throw std::runtime_error(std::string("cannot load ") + argv[2]);
  const Corpus c = load(argv[3], m);
  const std::vector<int> idx = parse_list(argv[4]);
  for (int i : idx)
    if (i >= static_cast<int>(c.candidates.size())) throw std::runtime_error("bad candidate list");
  const int items = std::atoi(argv[5]), workers = std::atoi(argv[6]);
  const int warmup = std::atoi(argv[7]), reps = std::atoi(argv[8]);
  if (items < 1 || workers < 1 || warmup < 0 || reps < 1) throw std::runtime_error("bad sizes");
  const mjf::PandaModel panda(m, profile(m, "panda"));
  mjf::Pool pool(panda, workers);
  const double cold = since(c0);

  std::vector<double> item_s(items), wall(reps), busy(reps);
  std::vector<int> item_worker(items);
  std::vector<std::vector<mjtNum>> out(items, std::vector<mjtNum>(c.nint));
  long long steps = 0;
  for (int k = 0; k < items; ++k) steps += c.candidates[idx[k % idx.size()]].steps;
  for (int r = 0; r < warmup + reps; ++r) {
    const auto t0 = Clock::now();
    pool.each(items, [&](int k, int w, mjData *d) {
      const auto s0 = Clock::now();
      const Candidate &cand = c.candidates[idx[k % idx.size()]];
      mj_resetData(m, d);
      mj_setState(m, d, c.parent.data(), kInt);
      const mjtNum *u = cand.ctrl.data(), *q = cand.qfrc.data();
      for (long long s = 0; s < cand.steps; ++s, u += c.nu, q += c.nv) {
        mj_step1(m, d);
        std::memcpy(d->ctrl, u, sizeof(mjtNum) * c.nu);
        std::memcpy(d->qfrc_applied, q, sizeof(mjtNum) * c.nv);
        mj_step2(m, d);
      }
      mj_getState(m, d, out[k].data(), kInt);
      item_s[k] = since(s0);
      item_worker[k] = w;
    });
    const double dt = since(t0);
    for (int k = 0; k < items; ++k)
      if (out[k] != c.candidates[idx[k % idx.size()]].final_state)
        throw std::runtime_error("item " + std::to_string(k) +
                                 ": the replay differs from its recorded final state");
    if (r >= warmup) {
      wall[r - warmup] = dt;
      double sum = 0;
      for (double s : item_s) sum += s;
      busy[r - warmup] = sum;
    }
  }
  std::uint64_t h = kFnv0;
  for (const auto &o : out) h = fnv(h, o.data(), sizeof(mjtNum) * o.size());
  std::printf("{\"mode\":\"replay\",\"items\":%d,\"workers\":%d,\"steps\":%lld,\"cold_s\":%.6f,"
              "\"digest\":\"%016" PRIx64 "\"",
              items, workers, steps, cold, h);
  print_list("wall_s", wall);
  print_list("busy_s", busy);
  std::printf("}\n");
  mj_deleteModel(m);
  return 0;
}

// examples/downstream/press.cpp's scene: the packaged arm and a table whose top is 1.2 cm below
// the fingertips at home.
mjModel *table_scene(const char *path) {
  char err[1000] = "";
  mjSpec *spec = mj_parseXML(path, nullptr, err, sizeof(err));
  if (!spec) throw std::runtime_error(std::string("cannot load ") + path + ": " + err);
  mjsGeom *table = mjs_addGeom(mjs_findBody(spec, "world"), nullptr);
  mjs_setName(table->element, "table");
  table->type = mjGEOM_BOX;
  table->size[0] = 0.2, table->size[1] = 0.2, table->size[2] = 0.245;
  table->pos[0] = 0.55, table->pos[1] = 0.0, table->pos[2] = 0.245;
  mjModel *m = mj_compile(spec, nullptr);
  mj_deleteSpec(spec);
  if (!m) throw std::runtime_error("cannot compile the table scene");
  return m;
}

int pool_case(int argc, char **argv) {
  const auto c0 = Clock::now();
  const std::string robot = argv[3], workload = argv[4];
  const int items = std::atoi(argv[5]), workers = std::atoi(argv[6]);
  const int warmup = std::atoi(argv[7]), reps = std::atoi(argv[8]);
  const bool solo = argc == 10 && std::strcmp(argv[9], "solo") == 0;
  if (argc == 10 && !solo) throw std::runtime_error("the 9th argument is solo");
  if (solo && workers != 1) throw std::runtime_error("solo needs one worker");
  if (robot != "panda" && robot != "fr3") throw std::runtime_error("robot is panda or fr3");
  if (items < 1 || workers < 1 || warmup < 0 || reps < 1) throw std::runtime_error("bad sizes");
  const bool free = workload == "free";
  if (!free && workload != "contact" && workload != "mixed" && workload != "zero" &&
      workload != "one")
    throw std::runtime_error("unknown workload " + workload);
  mjModel *m = free ? mj_loadXML(argv[2], nullptr, nullptr, 0) : table_scene(argv[2]);
  if (!m) throw std::runtime_error(std::string("cannot load ") + argv[2]);
  const mjf::PandaModel panda(m, profile(m, robot));

  // The parent: home, or press.cpp's contact checkpoint.
  mjData *d = mj_makeData(m);
  mj_resetDataKeyframe(m, d, mj_name2id(m, mjOBJ_KEY, "home"));
  mj_forward(m, d);
  mjf::Controller controller(panda);
  double q[7];
  std::copy(d->qpos, d->qpos + 7, q);
  controller.reset(q);
  if (!free) {
    const int table = mj_name2id(m, mjOBJ_GEOM, "table");
    auto tick = [&] {
      if (controller.tick(d, q).reflex) throw std::runtime_error("the reflex stopped the approach");
      controller.limit_use(d);
    };
    auto touching = [&] {
      for (int i = 0; i < d->ncon; ++i)
        if (d->contact[i].geom[0] == table || d->contact[i].geom[1] == table) return true;
      return false;
    };
    for (int k = 0; k < 35; ++k) q[1] += 0.001, tick();
    for (int k = 0; k < 30; ++k) tick();
    while (!touching()) q[1] += 0.0001, tick();
    for (int k = 0; k < 20; ++k) tick();
  }
  const mjf::Checkpoint cp = mjf::Checkpoint::capture(panda, d, controller);
  mj_deleteData(d);

  const int T = workload == "zero" ? 0 : workload == "one" ? 1 : 100;
  const int rows = std::max(T, 1);
  std::vector<double> targets(static_cast<size_t>(items) * rows * 7);
  for (int i = 0; i < items; ++i)
    for (int k = 0; k < rows; ++k) {
      double *t = targets.data() + (static_cast<size_t>(i) * rows + k) * 7;
      std::copy(q, q + 7, t);
      if (free) {
        const double s = (1.0 - std::cos(std::numbers::pi * (k + 1) / 100.0)) / 2.0;
        for (int j = 0; j < 7; ++j) t[j] += 0.3 * ((i >> j) & 1 ? 1.0 : -1.0) * s;
      } else {
        const double depth = 0.006 * (1 + i % (workload == "mixed" ? 8 : 2));
        const double s = std::min(1.0, (k + 1) / 50.0);
        t[1] += depth * (1.0 - std::cos(std::numbers::pi * s)) / 2.0;
      }
    }
  std::vector<int> ticks(items, T);
  mjf::Pool pool(panda, workers);
  const double cold = since(c0);
  std::vector<mjf::Checkpoint> children(items);
  std::vector<mjf::RolloutResult> results(items);
  std::vector<double> wall(reps);
  for (int r = 0; r < warmup + reps; ++r) {
    const auto t0 = Clock::now();
    pool.rollout(cp, targets.data(), static_cast<size_t>(rows) * 7, ticks.data(), items, children,
                 results.data());
    const double dt = since(t0);
    if (r >= warmup) wall[r - warmup] = dt;
  }
  std::uint64_t h = kFnv0;
  long long steps = 0;
  int stops[4] = {0, 0, 0, 0};
  for (int i = 0; i < items; ++i) {
    const auto &w = children[i].world();
    const auto &cs = children[i].controller();
    h = fnv(h, w.data(), sizeof(double) * w.size());
    h = fnv(h, cs.data(), sizeof(double) * cs.size());
    const mjf::RolloutResult &r = results[i];
    const mjf::Stop stop = stop_of(r);
    const long long rec[4] = {static_cast<long long>(stop), r.periods, r.steps,
                              stop_substep_of(r, pool.steps_per_period())};
    h = fnv(h, rec, sizeof(rec));
    steps += r.steps;
    ++stops[static_cast<int>(stop)];
  }
  std::vector<double> item_s;
  if (solo) {
    std::vector<mjf::Checkpoint> one(1);
    for (int i = 0; i < items; ++i) {
      double t[3];
      for (double &x : t) {
        const auto t0 = Clock::now();
        pool.rollout(cp, targets.data() + static_cast<size_t>(i) * rows * 7, 0, ticks.data() + i,
                     1, one, nullptr);
        x = since(t0);
      }
      std::sort(t, t + 3);
      item_s.push_back(t[1]);
    }
  }
  std::printf("{\"mode\":\"pool\",\"robot\":\"%s\",\"workload\":\"%s\",\"items\":%d,"
              "\"workers\":%d,\"ticks\":%d,\"steps\":%lld,\"stops\":{\"none\":%d,\"reflex\":%d,"
              "\"task\":%d,\"limit\":%d},\"cold_s\":%.6f,\"digest\":\"%016" PRIx64 "\"",
              robot.c_str(), workload.c_str(), items, workers, T, steps, stops[0], stops[1],
              stops[2], stops[3], cold, h);
  print_list("wall_s", wall);
  if (solo) print_list("item_s", item_s);
  std::printf("}\n");
  mj_deleteModel(m);
  return 0;
}

}  // namespace

int main(int argc, char **argv) {
  try {
    if (argc == 9 && std::strcmp(argv[1], "replay") == 0) return replay(argv);
    if ((argc == 9 || argc == 10) && std::strcmp(argv[1], "pool") == 0)
      return pool_case(argc, argv);
    std::fprintf(stderr,
                 "usage: scale_bench replay <model.mjb> <corpus.phys> <i,j,...> <items> <workers> "
                 "<warmup> <reps>\n"
                 "       scale_bench pool <model.xml> <panda|fr3> <free|contact|mixed|zero|one> "
                 "<items> <workers> <warmup> <reps> [solo]\n");
    return 2;
  } catch (const std::exception &e) {
    std::fprintf(stderr, "scale_bench: %s\n", e.what());
    return 1;
  }
}
