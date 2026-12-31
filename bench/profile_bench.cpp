// The Panda and FR3 profiles on one workload (docs/fr3.md, issue #17): the cost of a physics step
// in contact, per robot, on the host that runs it.
//
//   profile_bench [--out log.json] [--reps N] [--warmup W] [<panda.xml> <fr3.xml>]
//
// Each robot's packaged model with the press scene of examples/downstream/press.cpp (a table
// 1.2 cm below the fingertips at home): the same approach to a contact checkpoint, then from
// that checkpoint presses of joint 2 by 0.002, 0.004, ..., 0.050 rad over 50 ticks, held for 50
// (100 ticks of 10 physics steps). Cases, all through Pool::rollout:
//   edge     one press, 0.010 rad (it holds on both robots), 1 worker: latency;
//   batch1   the 25 presses, 1 worker;
//   batch25  the 25 presses, 25 workers: throughput.
// A press the reflex stops ends early, so the cost compared is per physics step stepped: the
// batch's wall time over the physics steps its children ran.
// Repetitions alternate the robots (Panda, FR3, FR3, Panda, ...) so that drift on the host falls
// on both. Per case and robot: the median and p95 repetition, and the steps per second; per case:
// the median paired ratio FR3 / Panda per step with its 95% interval (percentile bootstrap over
// repetitions, 10000 resamples, seed 0). Timing results belong to the host that measured them.
//
// Every repetition must give its robot's same children (an FNV-1a digest over each child's
// world and controller state and its result), and batch25 the same as batch1, or the program
// exits 1: otherwise the times are not of one workload.
//
// Declared before the first run (predictions for siddh, quiet, one process; reported, not gates):
//   Q1  the FR3's cost per step is within 0.80-1.25 of the Panda's on every case (the same
//       solver and step; the FR3 adds 7 joint-friction rows, and its meshes differ).
//   Q2  batch25 runs the 25 presses at least 10x faster than batch1 on both robots.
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
#include <random>
#include <string>
#include <vector>

#include <sys/utsname.h>

namespace mjf = mj_franka;

namespace {

constexpr int kSiblings = 25, kPress = 50, kHold = 50, kTicks = kPress + kHold;

mjModel *scene(const char *path) {  // press.cpp's
  char err[1000] = "";
  mjSpec *spec = mj_parseXML(path, nullptr, err, sizeof(err));
  if (!spec) {
    std::fprintf(stderr, "cannot load %s: %s\n", path, err);
    std::exit(1);
  }
  mjsGeom *table = mjs_addGeom(mjs_findBody(spec, "world"), nullptr);
  mjs_setName(table->element, "table");
  table->type = mjGEOM_BOX;
  table->size[0] = 0.2, table->size[1] = 0.2, table->size[2] = 0.245;
  table->pos[0] = 0.55, table->pos[1] = 0.0, table->pos[2] = 0.245;
  mjModel *m = mj_compile(spec, nullptr);
  mj_deleteSpec(spec);
  if (!m) std::exit(1);
  return m;
}

std::uint64_t fnv(std::uint64_t h, const void *p, size_t n) {
  const unsigned char *b = static_cast<const unsigned char *>(p);
  for (size_t i = 0; i < n; ++i) h = (h ^ b[i]) * 1099511628211ull;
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

struct Robot {
  std::string name;
  mjModel *m = nullptr;
  mjf::PandaModel *panda = nullptr;
  mjf::Checkpoint split;
  double contact[7]{};
};

// press.cpp's approach: joint 2 down quickly, then creep until the fingertips touch, hold 20
// ticks, capture.
void approach(Robot &r) {
  const mjModel *m = r.m;
  const int table = mj_name2id(m, mjOBJ_GEOM, "table");
  mjData *d = mj_makeData(m);
  mj_resetDataKeyframe(m, d, mj_name2id(m, mjOBJ_KEY, "home"));
  mj_forward(m, d);
  mjf::Controller c(*r.panda);
  double q[7];
  std::copy(d->qpos, d->qpos + 7, q);
  c.reset(q);
  auto tick = [&] {
    if (c.tick(d, q).reflex) {
      std::fprintf(stderr, "FAIL %s: the reflex stopped the approach\n", r.name.c_str());
      std::exit(1);
    }
    c.limit_use(d);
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
  std::copy(q, q + 7, r.contact);
  r.split = mjf::Checkpoint::capture(*r.panda, d, c);
  mj_deleteData(d);
}

std::vector<double> presses(const Robot &r, const std::vector<double> &depths) {
  std::vector<double> t(depths.size() * kTicks * 7);
  for (size_t i = 0; i < depths.size(); ++i)
    for (int k = 0; k < kTicks; ++k) {
      double *p = t.data() + (i * kTicks + k) * 7;
      std::copy(r.contact, r.contact + 7, p);
      const double s = std::min(1.0, (k + 1) / static_cast<double>(kPress));
      p[1] = r.contact[1] + depths[i] * (1.0 - std::cos(std::numbers::pi * s)) / 2.0;
    }
  return t;
}

struct Case {
  std::string name;
  std::vector<double> depths;
  int workers;
};

struct Sample {
  double seconds;
  long long steps;
  std::uint64_t digest;
};

Sample run(const Robot &r, mjf::Pool &pool, const std::vector<double> &targets, int n) {
  std::vector<mjf::Checkpoint> children(n);
  std::vector<mjf::RolloutResult> results(n);
  std::vector<int> ticks(n, kTicks);
  const auto t0 = std::chrono::steady_clock::now();
  pool.rollout(r.split, targets.data(), kTicks * 7, ticks.data(), n, children, results.data());
  const auto t1 = std::chrono::steady_clock::now();
  Sample s{std::chrono::duration<double>(t1 - t0).count(), 0, 14695981039346656037ull};
  for (int i = 0; i < n; ++i) {
    const mjf::RolloutResult &x = results[i];
    const mjf::Stop stop = stop_of(x);
    const int stop_substep = stop_substep_of(x, pool.steps_per_period());
    s.steps += x.steps;
    s.digest = fnv(s.digest, &stop, sizeof stop);
    s.digest = fnv(s.digest, &x.periods, sizeof x.periods);
    s.digest = fnv(s.digest, &stop_substep, sizeof stop_substep);
    s.digest = fnv(s.digest, children[i].world().data(), children[i].world().size() * 8);
    s.digest = fnv(s.digest, children[i].controller().data(),
                   children[i].controller().size() * 8);
  }
  return s;
}

double quantile(std::vector<double> v, double q) {
  std::sort(v.begin(), v.end());
  const double x = q * (v.size() - 1);
  const size_t i = static_cast<size_t>(x);
  return i + 1 < v.size() ? v[i] + (x - i) * (v[i + 1] - v[i]) : v[i];
}

}  // namespace

int main(int argc, char **argv) {
  const char *out = nullptr;
  int reps = 30, warmup = 3;
  std::vector<const char *> paths;
  for (int i = 1; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--out") && i + 1 < argc) out = argv[++i];
    else if (!std::strcmp(argv[i], "--reps") && i + 1 < argc) reps = std::atoi(argv[++i]);
    else if (!std::strcmp(argv[i], "--warmup") && i + 1 < argc) warmup = std::atoi(argv[++i]);
    else paths.push_back(argv[i]);
  }
  if ((paths.size() != 0 && paths.size() != 2) || reps < 2 || warmup < 0) {
    std::fprintf(stderr,
                 "usage: profile_bench [--out log.json] [--reps N] [--warmup W] "
                 "[<panda.xml> <fr3.xml>]\n");
    return 2;
  }
  if (paths.empty()) paths = {MJF_PANDA_XML, MJF_FR3_XML};

  Robot robots[2];
  for (int k = 0; k < 2; ++k) {
    Robot &r = robots[k];
    r.name = k == 0 ? "panda" : "fr3";
    r.m = scene(paths[k]);
    r.panda = new mjf::PandaModel(r.m, k == 0 ? mjf::PandaConfig::panda() : mjf::PandaConfig::fr3());
    approach(r);
  }
  std::vector<double> all;
  for (int i = 1; i <= kSiblings; ++i) all.push_back(0.002 * i);
  const std::vector<Case> cases{{"edge", {0.010}, 1}, {"batch1", all, 1}, {"batch25", all, 25}};

  struct Series {
    std::vector<double> seconds;
    long long steps = -1;
    std::uint64_t digest = 0;
  };
  std::vector<Series> series(cases.size() * 2);
  for (size_t c = 0; c < cases.size(); ++c) {
    const Case &cs = cases[c];
    std::vector<double> targets[2] = {presses(robots[0], cs.depths),
                                      presses(robots[1], cs.depths)};
    mjf::Pool *pools[2] = {new mjf::Pool(*robots[0].panda, cs.workers),
                           new mjf::Pool(*robots[1].panda, cs.workers)};
    const int n = static_cast<int>(cs.depths.size());
    for (int rep = -warmup; rep < reps; ++rep) {
      for (int j = 0; j < 2; ++j) {
        const int k = (rep & 1) ? 1 - j : j;  // Panda first on even repetitions
        const Sample s = run(robots[k], *pools[k], targets[k], n);
        Series &ser = series[2 * c + k];
        if (ser.steps < 0) ser.steps = s.steps, ser.digest = s.digest;
        if (s.steps != ser.steps || s.digest != ser.digest) {
          std::printf("FAIL %s %s: repetition %d gave other children\n", cs.name.c_str(),
                      robots[k].name.c_str(), rep);
          return 1;
        }
        if (rep >= 0) ser.seconds.push_back(s.seconds);
      }
    }
    delete pools[0];
    delete pools[1];
  }
  for (int k = 0; k < 2; ++k)
    if (series[2 * 1 + k].digest != series[2 * 2 + k].digest) {
      std::printf("FAIL %s: 25 workers gave other children than 1\n", robots[k].name.c_str());
      return 1;
    }

  struct utsname u;
  uname(&u);
  std::string json = "{\"host\": \"" + std::string(u.nodename) + "\", \"reps\": " +
                     std::to_string(reps) + ", \"warmup\": " + std::to_string(warmup) +
                     ", \"cases\": [";
  std::printf("%-8s %-6s %7s %10s %10s %12s %10s\n", "case", "robot", "steps", "median ms",
              "p95 ms", "us/step", "steps/s");
  for (size_t c = 0; c < cases.size(); ++c) {
    // The paired ratio FR3 / Panda per step, and its bootstrap interval.
    const Series &p = series[2 * c], &f = series[2 * c + 1];
    std::vector<double> ratio(reps);
    for (int i = 0; i < reps; ++i)
      ratio[i] = (f.seconds[i] / f.steps) / (p.seconds[i] / p.steps);
    std::mt19937_64 rng(0);
    std::uniform_int_distribution<int> pick(0, reps - 1);
    std::vector<double> med(10000), b(reps);
    for (double &x : med) {
      for (double &y : b) y = ratio[pick(rng)];
      x = quantile(b, 0.5);
    }
    const double r50 = quantile(ratio, 0.5), lo = quantile(med, 0.025), hi = quantile(med, 0.975);
    char buf[600];
    std::snprintf(buf, sizeof buf, "%s{\"case\": \"%s\", \"workers\": %d, \"presses\": %zu, "
                  "\"fr3_over_panda_per_step\": {\"median\": %.4f, \"ci95\": [%.4f, %.4f]}, "
                  "\"robots\": [",
                  c ? ", " : "", cases[c].name.c_str(), cases[c].workers, cases[c].depths.size(),
                  r50, lo, hi);
    json += buf;
    for (int k = 0; k < 2; ++k) {
      const Series &s = series[2 * c + k];
      const double m50 = quantile(s.seconds, 0.5), m95 = quantile(s.seconds, 0.95);
      std::printf("%-8s %-6s %7lld %10.2f %10.2f %12.3f %10.0f\n", cases[c].name.c_str(),
                  robots[k].name.c_str(), s.steps, 1e3 * m50, 1e3 * m95, 1e6 * m50 / s.steps,
                  s.steps / m50);
      std::snprintf(buf, sizeof buf, "%s{\"robot\": \"%s\", \"steps\": %lld, "
                    "\"output_fnv1a\": \"%016" PRIx64 "\", \"median_s\": %.6g, \"p95_s\": %.6g, "
                    "\"seconds\": [",
                    k ? ", " : "", robots[k].name.c_str(), s.steps, s.digest, m50, m95);
      json += buf;
      for (int i = 0; i < reps; ++i) {
        std::snprintf(buf, sizeof buf, "%s%.6g", i ? ", " : "", s.seconds[i]);
        json += buf;
      }
      json += "]}";
    }
    json += "]}";
    std::printf("%-8s FR3 / Panda per step: %.3f [%.3f, %.3f]\n", cases[c].name.c_str(), r50, lo,
                hi);
  }
  for (int k = 0; k < 2; ++k) {
    const double t1 = quantile(series[2 * 1 + k].seconds, 0.5);
    const double t25 = quantile(series[2 * 2 + k].seconds, 0.5);
    std::printf("%s: 25 workers run the 25 presses %.1fx faster than 1\n", robots[k].name.c_str(),
                t1 / t25);
  }
  json += "]}\n";
  if (out) {
    const std::string tmp = std::string(out) + ".tmp";
    FILE *f = std::fopen(tmp.c_str(), "w");
    if (!f || std::fputs(json.c_str(), f) < 0 || std::fclose(f) != 0 ||
        std::rename(tmp.c_str(), out) != 0) {
      std::fprintf(stderr, "cannot write %s\n", out);
      return 1;
    }
  }
  return 0;
}
