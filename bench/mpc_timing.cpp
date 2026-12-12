// SphereMpc's timing on the wall clock (docs/mpc.md, issue #52): how long a decision takes from
// its snapshot to a plan ready to switch, how much of the lead is left at its handoff, and how
// late the executor starts its 1 ms ticks.
//
//   mpc_timing [--out log.json] [--reps N] [--cases a,b,...] [<panda.xml>]
//
// #38's sphere reach on the real-time clock (lead 100 ticks = 100 ms), one SphereMpc at a time.
// Cases:
//   alone         the executor alone: one decision (max_decisions 1), and only the ticks before
//                 its snapshot count (the approach, about 3.4 s, while the planner waits).
//   w1, w4, w8,   the nominal reach with that many pool workers. Pinned (Linux): workers on the
//   w15           first CPUs the process may use, the executor on the last.
//   w15-unpinned  15 workers, nothing pinned.
//   w1-reserved,  as w1 and w15, and the executor's CPU is reserved for it: the process's other
//   w15-reserved  threads (the planner, the pool, the caller draining the logs) may not run there.
// Each run ends at the goal, a reflex, the decision budget, or 20 s of wall time.
// Repetitions go round-robin over the cases. Per run, from the native logs:
//   - latency: a decision's snapshot tick's start to its plan published, split into noticed (the
//     planner sees the snapshot), predicted (the state at T), rolled out (the candidates), and
//     ready (judged and copied);
//   - slack: T's scheduled start (T ms after the run's start) minus the plan's ready time, and
//     each plan's outcome (switched, late, ...);
//   - tick lateness: each tick's start after its schedule (tick ms after the run's start), and
//     overruns (a tick that starts 1 ms or more late, when the next was already due).
// Timing results belong to the host that measured them; the logs carry it.
//
// Declared before the first run (predictions for siddh, quiet, one process; reported, not gates):
//   P1  w15: no decision late; snapshot-to-ready median under 50 ms and every one under the
//       lead (100 ms).
//   P2  alone and w15: tick lateness p99 under 0.1 ms and max under 1 ms (no overrun).
//   P3  w1: the median decision takes longer than the lead, so its plans are late and the arm
//       does not reach the goal within 20 s.
//   w4, w8 and w15-unpinned carry no prediction.
// Declared after the first siddh run (runs/20261211T235653Z-mpc-timing), before the reserved
// cases ran: P2 failed there with the executor pinned (w15: 4 overruns of 86530 ticks, max
// 3.07 ms; w1: 33), and held unpinned (0, max 0.42 ms). Each overrun was one stall of 2-3 ms.
// The hypothesis: the process's own unpinned threads ran on the executor's CPU, and the pinned
// executor could not move away.
//   P4  w1-reserved and w15-reserved: no overrun, and tick lateness max under 1 ms.
// The program fails (exit 1) only when a run's logs are not usable: a log dropped entries, the
// ticks are not consecutive, or the executor thread allocated.
#include <mj_franka/mpc.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#endif

namespace mjf = mj_franka;

namespace {
thread_local bool g_counting = false;
std::atomic<std::int64_t> g_allocations{0};
}  // namespace

void *operator new(std::size_t n) {
  if (g_counting) g_allocations.fetch_add(1, std::memory_order_relaxed);
  if (void *p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}
void *operator new[](std::size_t n) { return operator new(n); }
void operator delete(void *p) noexcept { std::free(p); }
void operator delete[](void *p) noexcept { std::free(p); }
void operator delete(void *p, std::size_t) noexcept { std::free(p); }
void operator delete[](void *p, std::size_t) noexcept { std::free(p); }

namespace {

struct Case {
  std::string name;
  int workers = 15;
  bool pin = true;
  bool decide = true;
  bool reserve = false;  // keep the process's other threads off the executor's CPU
};

// The last CPU this process may run on (-1: none known, or not Linux).
int last_cpu() {
#ifdef __linux__
  cpu_set_t allowed;
  if (sched_getaffinity(0, sizeof(allowed), &allowed) != 0) return -1;
  int last = -1;
  for (int c = 0; c < CPU_SETSIZE; ++c)
    if (CPU_ISSET(c, &allowed)) last = c;
  return last;
#else
  return -1;
#endif
}

int allowed_cpus() {
#ifdef __linux__
  cpu_set_t allowed;
  if (sched_getaffinity(0, sizeof(allowed), &allowed) == 0) return CPU_COUNT(&allowed);
#endif
  return static_cast<int>(std::thread::hardware_concurrency());
}

struct Decision {
  std::int64_t generation, snapshot, handoff, delivered;
  double tick_ms, noticed_ms, predicted_ms, rolled_ms, ready_ms;  // since the run's start
  int outcome;  // MpcEventKind, or -1: unresolved when the run ended
};

struct Run {
  std::string name;
  int rep = 0;
  bool pinned = false;  // the executor's affinity was set
  mjf::MpcStatus status = mjf::MpcStatus::kRunning;
  std::int64_t ticks = 0, allocations = 0, dropped = 0;
  bool consecutive = true;
  std::vector<std::int64_t> late_ns;  // per tick
  std::vector<Decision> decisions;
};

Run run(const Case &c, int rep, const mjf::PandaModel &panda) {
  mjf::MpcConfig config;
  config.clock = mjf::MpcClock::kRealTime;
  config.workers = c.workers;
  config.pin = c.pin;
  if (!c.decide) config.timing.max_decisions = 1;
  const int cpu = c.pin ? last_cpu() : -1;
  std::atomic<bool> pinned{false};
  config.on_executor_start = [cpu, &pinned] {
#ifdef __linux__
    if (cpu >= 0) {
      cpu_set_t one;
      CPU_ZERO(&one);
      CPU_SET(cpu, &one);
      pinned = pthread_setaffinity_np(pthread_self(), sizeof(one), &one) == 0;
    }
#else
    (void)cpu;
#endif
    g_counting = true;
  };
  g_allocations = 0;
#ifdef __linux__
  cpu_set_t process;  // the caller's mask, restored after the run
  sched_getaffinity(0, sizeof(process), &process);
  if (c.reserve && cpu >= 0) {
    cpu_set_t others = process;
    CPU_CLR(cpu, &others);
    sched_setaffinity(0, sizeof(others), &others);  // the threads created below inherit it
  }
#endif
  Run r{c.name, rep};
  std::vector<mjf::MpcTick> ticks;
  std::vector<mjf::MpcEvent> events;
  std::vector<mjf::MpcDecision> decisions;
  {
    mjf::SphereMpc mpc(panda, config);
    ticks.reserve(32768);
    mpc.start();
    auto drain = [&] {
      for (auto &x : mpc.ticks()) ticks.push_back(x);
      for (auto &x : mpc.events()) events.push_back(x);
      for (auto &x : mpc.decisions()) decisions.push_back(std::move(x));
    };
    const auto t0 = std::chrono::steady_clock::now();
    const double cap = 20.0;
    while (!mpc.wait(0.05)) {
      drain();
      if (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() >= cap) {
        mpc.stop();
        mpc.wait();
      }
    }
    drain();
    r.status = mpc.status();
    r.dropped = mpc.dropped_ticks() + mpc.dropped_events() + mpc.dropped_decisions();
  }
#ifdef __linux__
  sched_setaffinity(0, sizeof(process), &process);
#endif
  r.allocations = g_allocations.load();
  r.pinned = pinned.load();
  r.ticks = static_cast<std::int64_t>(ticks.size());
  // alone: the ticks before the decision's snapshot, and no decision.
  const size_t counted = c.decide || decisions.empty()
                             ? ticks.size()
                             : std::min(ticks.size(), static_cast<size_t>(decisions[0].snapshot));
  if (!c.decide) decisions.clear();
  r.late_ns.reserve(counted);
  for (size_t i = 0; i < ticks.size(); ++i) {
    r.consecutive = r.consecutive && ticks[i].tick == static_cast<std::int64_t>(i);
    if (i < counted) r.late_ns.push_back(ticks[i].wall_ns - ticks[i].tick * 1000000);
  }
  for (const auto &d : decisions) {
    Decision o{d.generation, d.snapshot, d.handoff, d.delivered, 0, 0, 0, 0, 0, -1};
    if (d.snapshot >= 0 && d.snapshot < r.ticks) o.tick_ms = ticks[d.snapshot].wall_ns * 1e-6;
    o.noticed_ms = d.wall_snapshot_ns * 1e-6, o.predicted_ms = d.wall_predicted_ns * 1e-6;
    o.rolled_ms = d.wall_rolled_ns * 1e-6, o.ready_ms = d.wall_ready_ns * 1e-6;
    for (const auto &e : events)
      if (e.generation == d.generation && e.kind != mjf::MpcEventKind::kStale)
        o.outcome = static_cast<int>(e.kind);
    r.decisions.push_back(o);
  }
  return r;
}

double quantile(std::vector<double> v, double q) {
  if (v.empty()) return NAN;
  std::sort(v.begin(), v.end());
  const double x = q * (v.size() - 1);
  const size_t i = static_cast<size_t>(x);
  return i + 1 < v.size() ? v[i] + (x - i) * (v[i + 1] - v[i]) : v[i];
}

std::string stats(const std::vector<double> &v) {
  std::ostringstream s;
  s.precision(6);
  auto num = [&](double x) {
    if (std::isnan(x))
      s << "null";
    else
      s << x;
  };
  s << "{\"n\": " << v.size() << ", \"median\": ";
  num(quantile(v, 0.5));
  s << ", \"p95\": ";
  num(quantile(v, 0.95));
  s << ", \"p99\": ";
  num(quantile(v, 0.99));
  s << ", \"max\": ";
  num(v.empty() ? NAN : *std::max_element(v.begin(), v.end()));
  s << "}";
  return s.str();
}

struct Pooled {
  std::vector<double> late_ms, latency, noticed, predicted, rolled, ready, slack;
  int outcomes[6] = {0, 0, 0, 0, 0, 0};  // switched, late, stale, invalid, no winner, unresolved
  int overruns = 0, reached = 0, runs = 0;
  double reach_s_sum = 0;
};

void pool_into(Pooled &p, const Run &r) {
  ++p.runs;
  for (std::int64_t l : r.late_ns) {
    p.late_ms.push_back(l * 1e-6);
    p.overruns += l >= 1000000;
  }
  if (r.status == mjf::MpcStatus::kReached) ++p.reached, p.reach_s_sum += r.ticks * 1e-3;
  for (const Decision &d : r.decisions) {
    p.latency.push_back(d.ready_ms - d.tick_ms);
    p.noticed.push_back(d.noticed_ms - d.tick_ms);
    p.predicted.push_back(d.predicted_ms - d.noticed_ms);
    p.rolled.push_back(d.rolled_ms - d.predicted_ms);
    p.ready.push_back(d.ready_ms - d.rolled_ms);
    p.slack.push_back(static_cast<double>(d.handoff) - d.ready_ms);
    ++p.outcomes[d.outcome < 0 ? 5 : d.outcome];
  }
}

}  // namespace

int main(int argc, char **argv) {
  const char *out = nullptr, *xml = MJF_PANDA_XML;
  int reps = 5;
  std::string only;
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--out") == 0 && i + 1 < argc)
      out = argv[++i];
    else if (std::strcmp(argv[i], "--reps") == 0 && i + 1 < argc)
      reps = std::atoi(argv[++i]);
    else if (std::strcmp(argv[i], "--cases") == 0 && i + 1 < argc)
      only = argv[++i];
    else if (argv[i][0] == '-') {
      std::fprintf(stderr,
                   "usage: mpc_timing [--out log.json] [--reps N] [--cases a,b] [<panda.xml>]\n");
      return 2;
    } else
      xml = argv[i];
  }
  std::vector<Case> cases = {{"alone", 15, true, false}, {"w1", 1, true, true},
                             {"w4", 4, true, true},      {"w8", 8, true, true},
                             {"w15", 15, true, true},    {"w15-unpinned", 15, false, true},
                             {"w1-reserved", 1, true, true, true},
                             {"w15-reserved", 15, true, true, true}};
  if (!only.empty()) {
    std::vector<Case> kept;
    for (const Case &c : cases)
      if (("," + only + ",").find("," + c.name + ",") != std::string::npos) kept.push_back(c);
    cases = kept;
  }
  if (cases.empty() || reps < 1) {
    std::fprintf(stderr, "no cases\n");
    return 2;
  }
  mjf::MpcConfig base;
  mjModel *m = mjf::sphere_scene(xml, base.task);
  const mjf::PandaModel panda(m, mjf::PandaConfig::panda());
  std::fprintf(stderr, "allowed CPUs %d, executor CPU when pinned %d, lead %d ms\n",
               allowed_cpus(), last_cpu(), base.timing.lead);

  std::vector<Run> runs;
  int failures = 0;
  for (int rep = 0; rep < reps; ++rep)
    for (const Case &c : cases) {
      const auto w0 = std::chrono::system_clock::now();
      runs.push_back(run(c, rep, panda));
      const Run &r = runs.back();
      int late = 0, switched = 0;
      double worst = 0;
      for (const Decision &d : r.decisions) {
        late += d.outcome == static_cast<int>(mjf::MpcEventKind::kLate);
        switched += d.outcome == static_cast<int>(mjf::MpcEventKind::kSwitched);
        worst = std::max(worst, d.ready_ms - d.tick_ms);
      }
      const double max_late =
          r.late_ns.empty() ? 0 : *std::max_element(r.late_ns.begin(), r.late_ns.end()) * 1e-6;
      std::fprintf(stderr,
                   "%lld rep %d %-13s %s at tick %lld, %zu decisions (%d switched, %d late), "
                   "slowest %.1f ms, tick lateness max %.3f ms, pinned %d\n",
                   static_cast<long long>(std::chrono::duration_cast<std::chrono::seconds>(
                                              w0.time_since_epoch())
                                              .count()),
                   rep, c.name.c_str(), mjf::to_string(r.status), static_cast<long long>(r.ticks),
                   r.decisions.size(), switched, late, worst, max_late, r.pinned);
      std::fflush(stderr);
      if (r.dropped || !r.consecutive || r.allocations) {
        ++failures;
        std::fprintf(stderr, "FAIL %s rep %d: dropped %lld, consecutive %d, allocations %lld\n",
                     c.name.c_str(), rep, static_cast<long long>(r.dropped), r.consecutive,
                     static_cast<long long>(r.allocations));
      }
    }

  // The summary, per case, pooled over its repetitions.
  std::ostringstream js;
  js << "{\n  \"allowed_cpus\": " << allowed_cpus() << ", \"lead_ms\": " << base.timing.lead
     << ", \"reps\": " << reps << ",\n  \"cases\": [";
  for (size_t ci = 0; ci < cases.size(); ++ci) {
    const Case &c = cases[ci];
    Pooled p;
    for (const Run &r : runs)
      if (r.name == c.name) pool_into(p, r);
    std::printf("%-13s reached %d/%d (mean %.2f s), decisions: %d switched, %d late, %d invalid, "
                "%d no winner, %d unresolved\n",
                c.name.c_str(), p.reached, p.runs, p.reached ? p.reach_s_sum / p.reached : 0.0,
                p.outcomes[0], p.outcomes[1], p.outcomes[3], p.outcomes[4], p.outcomes[5]);
    if (!p.latency.empty())
      std::printf("              snapshot to ready (ms): median %.1f, p95 %.1f, max %.1f; "
                  "rollout median %.1f; slack at T min %.1f\n",
                  quantile(p.latency, 0.5), quantile(p.latency, 0.95),
                  *std::max_element(p.latency.begin(), p.latency.end()), quantile(p.rolled, 0.5),
                  *std::min_element(p.slack.begin(), p.slack.end()));
    std::printf("              tick lateness (ms): median %.4f, p99 %.4f, max %.3f; overruns %d "
                "of %zu ticks\n",
                quantile(p.late_ms, 0.5), quantile(p.late_ms, 0.99),
                *std::max_element(p.late_ms.begin(), p.late_ms.end()), p.overruns,
                p.late_ms.size());
    js << (ci ? "," : "") << "\n    {\"name\": \"" << c.name << "\", \"workers\": " << c.workers
       << ", \"pin\": " << (c.pin ? "true" : "false")
       << ", \"decide\": " << (c.decide ? "true" : "false") << ", \"runs\": " << p.runs
       << ", \"reached\": " << p.reached << ",\n     \"outcomes\": {\"switched\": "
       << p.outcomes[0] << ", \"late\": " << p.outcomes[1] << ", \"stale\": " << p.outcomes[2]
       << ", \"invalid\": " << p.outcomes[3] << ", \"no_winner\": " << p.outcomes[4]
       << ", \"unresolved\": " << p.outcomes[5] << "},\n     \"latency_ms\": " << stats(p.latency)
       << ",\n     \"noticed_ms\": " << stats(p.noticed)
       << ",\n     \"predicted_ms\": " << stats(p.predicted)
       << ",\n     \"rolled_ms\": " << stats(p.rolled) << ",\n     \"ready_ms\": "
       << stats(p.ready) << ",\n     \"slack_ms\": " << stats(p.slack)
       << ",\n     \"tick_late_ms\": " << stats(p.late_ms) << ", \"overruns\": " << p.overruns
       << "}";
  }
  js << "\n  ],\n  \"runs\": [";
  for (size_t i = 0; i < runs.size(); ++i) {
    const Run &r = runs[i];
    js << (i ? "," : "") << "\n    {\"case\": \"" << r.name << "\", \"rep\": " << r.rep
       << ", \"pinned\": " << (r.pinned ? "true" : "false") << ", \"status\": \""
       << mjf::to_string(r.status) << "\", \"ticks\": " << r.ticks << ",\n     \"decisions\": [";
    js.precision(10);
    for (size_t j = 0; j < r.decisions.size(); ++j) {
      const Decision &d = r.decisions[j];
      js << (j ? ", " : "") << "[" << d.generation << ", " << d.snapshot << ", " << d.handoff
         << ", " << d.delivered << ", " << d.tick_ms << ", " << d.noticed_ms << ", "
         << d.predicted_ms << ", " << d.rolled_ms << ", " << d.ready_ms << ", " << d.outcome
         << "]";
    }
    js << "],\n     \"late_us\": [";
    for (size_t j = 0; j < r.late_ns.size(); ++j)
      js << (j ? "," : "") << (r.late_ns[j] + 500) / 1000;
    js << "]}";
  }
  js << "\n  ],\n  \"decision_columns\": [\"generation\", \"snapshot\", \"handoff\", "
        "\"delivered\", \"tick_ms\", \"noticed_ms\", \"predicted_ms\", \"rolled_ms\", "
        "\"ready_ms\", \"outcome\"],\n  \"failures\": "
     << failures << "\n}\n";
  if (out) {
    const std::string tmp = std::string(out) + ".tmp";
    FILE *f = std::fopen(tmp.c_str(), "w");
    if (!f || std::fputs(js.str().c_str(), f) < 0 || std::fclose(f) != 0 ||
        std::rename(tmp.c_str(), out) != 0) {
      std::perror(out);
      return 2;
    }
  }
  return failures ? 1 : 0;
}
