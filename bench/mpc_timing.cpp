// The task-independent Mpc on the wall clock, with #38's sphere planner in C++ (docs/async_mpc.md,
// "Qualification", #102 PR 7): how long each part of a decision takes, how much of the lead is
// left when the executor sees the plan, and how late the executor starts its 1 ms ticks.
// Reported, never gated. bench/mpc_timing.py runs the Python cases with the same measures.
//
//   mpc_timing [--out log.json] [--reps N] [--cases a,b,...] [--ticks N] [<panda.xml>]
//
// The planner is examples/downstream/mpc_sphere.cpp's (SphereMpc's, as an application of
// Mpc<CartesianImpedance>): #38's sphere reach on the real-time clock, lead 100 ticks = 100 ms,
// horizon 3500, the hold fallback, at most 100 decisions, ended by the application's Terminate at
// the goal, or after --ticks ticks (default 20000: 20 s). One Mpc at a time. Cases:
//   w15, w8, w1         that many pool workers, pinned (Linux): the pool's workers on the first
//                       CPUs the process may use, the executor on the last.
//   w15-unpinned, ...   the same, nothing pinned.
// Repetitions go round-robin over the cases, in one process. Per run, from the native records
// (MpcRecord, MpcEvent, MpcTickRecord), each case reported on its own and never pooled with
// another:
//   prediction  the snapshot at tick k (the tick's start) to next_request returning the request
//   planning    the request returned to the planner's answer (submit or decline): its rollouts,
//               scoring and choice
//   submission  the answer to the start of the executor's tick whose poll first saw it (the
//               event's delivered tick). That start is read just before the poll, so an answer
//               published in between shows as a few microseconds negative.
//   slack       T's scheduled start (T ms after the run's start) minus that tick's start: negative
//               when the plan was first seen after T's schedule (a plan first seen at T itself is
//               on time, and shows T's own lateness)
//   lateness    each tick's start after its schedule (tick ms after the run's start): median,
//               p95, p99, max, and overruns (ticks that start 1 ms or more late)
//   decisions   by outcome: switched; and the missed ones, each counted separately: late,
//               invalid, declined (no winner), failed (error); also stale, cancelled at the end,
//               and unresolved
// The environment (host, kernel, CPU, governor, load, compiler, MuJoCo) is recorded in the log.
// Timing results belong to the host that measured them.
// The program fails (exit 1) only when a run's records are not usable: a log dropped entries, the
// ticks are not consecutive, or the executor thread allocated.
#include <mj_franka/impedance.hpp>
#include <mj_franka/mpc.hpp>
#include <mj_franka/select.hpp>
#include <mj_franka/terminate.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <memory>
#include <new>
#include <numbers>
#include <span>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <sys/utsname.h>
#include <unistd.h>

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

constexpr int kApproach = 3500;  // #38's approach: 1.5 s to the start, then 2 s holding it
constexpr int kGoal = 1;         // GoalReached's reason code

double norm3(const double *a) { return std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]); }

// #38's candidate arcs from reference r0 (n x horizon x 16), as examples/downstream/mpc_sphere.cpp.
void sphere_arcs(const mjf::SphereTask &k, const std::array<double, 16> &T0, const double *r0,
                 std::vector<double> &out) {
  const std::array<double, 3> goal = k.goal();
  const int n = static_cast<int>(k.offsets.size()), H = k.horizon;
  double chord[3], u[3], normal[3];
  for (int i = 0; i < 3; ++i) chord[i] = goal[i] - r0[i];
  const double cn = std::max(norm3(chord), 1e-12);
  for (int i = 0; i < 3; ++i) u[i] = chord[i] / cn;
  const double h = std::max(std::hypot(u[0], u[1]), 1e-12);
  normal[0] = -u[1] / h, normal[1] = u[0] / h, normal[2] = 0.0 / h;
  for (int c = 0; c < n; ++c) {
    const double b = k.offsets[c];
    double length = 0.0, prev[3] = {0, 0, 0};
    for (int j = 0; j <= 200; ++j) {
      const double x = j * (1.0 / 200.0), w = b * std::sin(std::numbers::pi * x);
      double p[3];
      for (int i = 0; i < 3; ++i) p[i] = r0[i] + x * chord[i] + w * normal[i];
      if (j > 0) {
        const double dd[3] = {p[0] - prev[0], p[1] - prev[1], p[2] - prev[2]};
        length += norm3(dd);
      }
      std::copy(p, p + 3, prev);
    }
    for (int t = 0; t < H; ++t) {
      const double s = std::min((t + 1) * 0.001 * k.speed / std::max(length, 1e-12), 1.0);
      const double w = b * std::sin(std::numbers::pi * s);
      double *T = out.data() + (static_cast<size_t>(c) * H + t) * 16;
      std::copy(T0.begin(), T0.end(), T);
      for (int i = 0; i < 3; ++i) T[12 + i] = r0[i] + s * chord[i] + w * normal[i];
    }
  }
}

// #38's rule on each candidate's realized states, as examples/downstream/mpc_sphere.cpp.
void sphere_cost(const mjf::SphereTask &task, const double *start, const std::vector<double> &trace,
                 const std::vector<mjf::RolloutResult> &results, std::vector<double> &score,
                 bool *ok) {
  constexpr int Wt = mjf::kImpedanceTraceWidth;
  const int n = static_cast<int>(results.size()), H = task.horizon;
  const std::array<double, 3> goal = task.goal();
  const double dg[3] = {start[0] - goal[0], start[1] - goal[1], start[2] - goal[2]};
  const double start_distance = norm3(dg);
  for (int c = 0; c < n; ++c) {
    const double *rows = trace.data() + static_cast<size_t>(c) * H * Wt;
    const int periods = results[c].periods;
    auto ee = [&](int i) { return rows + static_cast<size_t>(i) * Wt + 8; };
    const bool stopped = results[c].status != mjf::RolloutStatus::kComplete;
    double force = 0.0, path = 0.0;
    for (int i = 0; i < periods; ++i) {
      force += norm3(rows + static_cast<size_t>(i) * Wt + 12 + 7);
      if (i > 0) {
        const double *a = ee(i - 1), *b = ee(i);
        const double dd[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
        path += norm3(dd);
      }
    }
    force /= std::max(periods, 1);
    const double *p = ee(std::max(periods - 1, 0));
    const double de[3] = {p[0] - goal[0], p[1] - goal[1], p[2] - goal[2]};
    const double end = norm3(de);
    score[c] = 0.0 + end / 0.1 + task.w_contact * force + task.w_motion * path;
    const bool stall = end > task.goal_tolerance && start_distance - end < task.stall;
    ok[c] = !stopped && !stall;
  }
}

// The tool within goal_tolerance of the goal after a physics step, once a decision has been
// executed: SphereMpc's goal, as examples/downstream/mpc_sphere.cpp's GoalReached.
class GoalReached final : public mjf::Terminate {
 public:
  GoalReached(const mjf::PandaModel &panda, const mjf::ImpedanceConfig &c,
              const mjf::SphereTask &task)
      : near_(panda, c.F_T_NE, c.NE_T_EE, task.goal(), task.goal_tolerance, kGoal) {}
  std::unique_ptr<mjf::Terminate> clone() const override {
    return std::make_unique<GoalReached>(*this);
  }
  int check(const mjf::StepView &v) noexcept override { return v.id > 0 ? near_.check(v) : 0; }
  std::uint64_t model_id() const noexcept override { return near_.model_id(); }

 private:
  mjf::NearStop near_;
};

struct Case {
  std::string name;
  int workers = 15;
  bool pin = true;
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

std::string read_line(const char *path) {
  std::ifstream f(path);
  std::string s;
  if (f) std::getline(f, s);
  return s;
}

std::string num(double x) {
  if (std::isnan(x)) return "null";
  std::ostringstream s;
  s.precision(6);
  s << x;
  return s.str();
}

std::string json_str(const std::string &s) {
  std::string o = "\"";
  for (char c : s) {
    if (c == '"' || c == '\\')
      o += '\\', o += c;
    else if (static_cast<unsigned char>(c) < 0x20)
      o += ' ';
    else
      o += c;
  }
  return o + "\"";
}

// #105's environment record, as far as one process can read it.
std::string environment() {
  utsname u{};
  uname(&u);
  char host[256] = {};
  gethostname(host, sizeof host - 1);
  std::string cpu;
  {
    std::ifstream f("/proc/cpuinfo");
    for (std::string line; f && std::getline(f, line);)
      if (line.rfind("model name", 0) == 0) {
        cpu = line.substr(line.find(':') + 2);
        break;
      }
  }
  std::ostringstream s;
  s << "{\"host\": " << json_str(host) << ", \"kernel\": " << json_str(u.release)
    << ", \"machine\": " << json_str(u.machine) << ", \"cpu\": " << json_str(cpu)
    << ", \"hardware_concurrency\": " << std::thread::hardware_concurrency()
    << ", \"allowed_cpus\": " << allowed_cpus() << ", \"executor_cpu_when_pinned\": " << last_cpu()
    << ", \"governor\": "
    << json_str(read_line("/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor"))
    << ", \"compiler\": " << json_str(__VERSION__) << ", \"mujoco\": " << json_str(mj_versionString())
    << "}";
  return s.str();
}

// The 1, 5 and 15 minute load averages.
std::string loadavg() {
  double l[3] = {NAN, NAN, NAN};
  if (getloadavg(l, 3) != 3) return "null";
  return "[" + num(l[0]) + ", " + num(l[1]) + ", " + num(l[2]) + "]";
}

// One decision's measures, ms; NaN where the run ended first.
struct Decision {
  std::int64_t decision = 0, tick = 0, handoff = 0, seen = -1;
  int answer = 0;    // MpcAnswer
  int outcome = -1;  // MpcEventKind, or -1: unresolved when the run ended
  double prediction = NAN, planning = NAN, submission = NAN, slack = NAN;
};

struct Run {
  std::string name;
  int rep = 0;
  bool pinned = false;  // the executor's affinity was set
  mjf::MpcStatus status = mjf::MpcStatus::kRunning;
  int reason = 0;
  std::int64_t ticks = 0, allocations = 0, dropped = 0;
  bool consecutive = true;
  std::vector<std::int64_t> late_ns;  // per tick
  std::vector<Decision> decisions;
  int stale = 0;
};

struct Scene {
  const mjf::PandaModel &panda;
  mjf::MpcConfig base;
  mjf::Checkpoint parent;
  std::array<double, 16> T0{};
  std::vector<double> approach;
};

Run run(const Case &c, int rep, const Scene &s, std::int64_t max_ticks) {
  const mjf::SphereTask &task = s.base.task;
  const int lead = s.base.timing.lead;
  mjf::MpcOptions o;
  o.lead = lead, o.horizon = task.horizon, o.fallback = mjf::MpcFallback::kHold;
  o.clock = mjf::MpcClock::kRealTime;
  o.max_decisions = s.base.timing.max_decisions;
  o.max_ticks = max_ticks;
  const GoalReached goal(s.panda, s.base.impedance, task);
  o.terminate = &goal;  // cloned at start
  const int cpu = c.pin ? last_cpu() : -1;
  std::atomic<bool> pinned{false};
  o.on_executor_start = [cpu, &pinned] {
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
  Run r{c.name, rep};
  std::vector<mjf::MpcTickRecord> ticks;
  std::vector<mjf::MpcEvent> events;
  std::vector<mjf::MpcRecord> records;
  ticks.reserve(static_cast<size_t>(max_ticks) + 16);
  {
    mjf::Mpc<mjf::CartesianImpedance> mpc(s.panda, o, s.base.impedance);
    mjf::ImpedancePool pool(s.panda, s.base.impedance, c.workers, c.pin);
    const int n = static_cast<int>(task.offsets.size()), H = task.horizon;
    std::vector<double> targets(static_cast<size_t>(n) * H * 16),
        trace(static_cast<size_t>(n) * H * mjf::kImpedanceTraceWidth), score(n);
    std::vector<int> periods(n, H);
    std::vector<mjf::RolloutResult> results(n);
    std::unique_ptr<bool[]> ok(new bool[n]);
    mpc.start(s.parent, s.approach.data(), kApproach);
    std::thread planner([&] {
      mjf::PlanRequest request;
      for (;;) {
        const mjf::RequestStatus got = mpc.next_request(request, 0.1);
        if (got == mjf::RequestStatus::kEnded) break;
        if (got == mjf::RequestStatus::kTimeout) continue;
        if (!request.running) {
          mpc.decline(request.decision);
          continue;
        }
        sphere_arcs(task, s.T0, request.committed.data() + 16 * (lead - 1) + 12, targets);
        pool.rollout(request.predicted, targets.data(), static_cast<size_t>(H) * 16,
                     periods.data(), n, {}, results.data(), nullptr, trace.data(),
                     static_cast<size_t>(H) * mjf::kImpedanceTraceWidth);
        sphere_cost(task, request.start.O_T_EE.data() + 12, trace, results, score, ok.get());
        const int best = mjf::select(score, {}, std::span<const bool>(ok.get(), n));
        if (best < 0)
          mpc.decline(request.decision);
        else
          mpc.submit(request.decision, targets.data() + static_cast<size_t>(best) * H * 16, H);
      }
    });
    auto drain = [&] {
      for (auto &x : mpc.ticks()) ticks.push_back(x);
      for (auto &x : mpc.events()) events.push_back(x);
      for (auto &x : mpc.decisions()) records.push_back(x);
    };
    while (!mpc.wait(0.05)) drain();
    planner.join();  // next_request has returned kEnded
    drain();
    r.status = mpc.status();
    r.reason = mpc.reason();
    r.dropped = mpc.dropped();
  }
  r.allocations = g_allocations.load();
  r.pinned = pinned.load();
  r.ticks = static_cast<std::int64_t>(ticks.size());
  constexpr std::int64_t period_ns = 1000000;
  r.late_ns.reserve(ticks.size());
  for (size_t i = 0; i < ticks.size(); ++i) {
    r.consecutive = r.consecutive && ticks[i].tick == static_cast<std::int64_t>(i);
    r.late_ns.push_back(ticks[i].wall_ns - ticks[i].tick * period_ns);
  }
  auto tick_ns = [&](std::int64_t t) {
    return t >= 0 && t < r.ticks ? ticks[t].wall_ns : static_cast<std::int64_t>(-1);
  };
  std::map<std::int64_t, const mjf::MpcEvent *> resolved;
  for (const auto &e : events) {
    if (e.kind == mjf::MpcEventKind::kStale)
      ++r.stale;
    else
      resolved[e.generation] = &e;
  }
  for (const auto &x : records) {
    Decision d;
    d.decision = x.decision, d.tick = x.tick, d.handoff = x.handoff;
    d.answer = static_cast<int>(x.answer);
    d.prediction = (x.wall_request_ns - x.wall_snapshot_ns) * 1e-6;
    d.planning = (x.wall_answer_ns - x.wall_request_ns) * 1e-6;
    const auto e = resolved.find(x.decision);
    if (e != resolved.end()) {
      d.outcome = static_cast<int>(e->second->kind);
      d.seen = e->second->delivered;
      const std::int64_t w = tick_ns(d.seen);
      if (w >= 0) {
        d.submission = (w - x.wall_answer_ns) * 1e-6;
        d.slack = (d.handoff * period_ns - w) * 1e-6;
      }
    }
    r.decisions.push_back(d);
  }
  return r;
}

double quantile(std::vector<double> v, double q) {
  v.erase(std::remove_if(v.begin(), v.end(), [](double x) { return std::isnan(x); }), v.end());
  if (v.empty()) return NAN;
  std::sort(v.begin(), v.end());
  const double x = q * (v.size() - 1);
  const size_t i = static_cast<size_t>(x);
  return i + 1 < v.size() ? v[i] + (x - i) * (v[i + 1] - v[i]) : v[i];
}

std::string stats(const std::vector<double> &v) {
  size_t n = 0;
  for (double x : v) n += !std::isnan(x);
  std::ostringstream s;
  s << "{\"n\": " << n << ", \"median\": " << num(quantile(v, 0.5))
    << ", \"p95\": " << num(quantile(v, 0.95)) << ", \"p99\": " << num(quantile(v, 0.99))
    << ", \"max\": " << num(quantile(v, 1.0)) << ", \"min\": " << num(quantile(v, 0.0)) << "}";
  return s.str();
}

// Outcome names, indexed by MpcEventKind; "unresolved" last.
const char *kOutcomes[] = {"switched", "late",  "stale",     "invalid",
                           "no_winner", "error", "cancelled", "unresolved"};

struct Pooled {
  std::vector<double> late_ms, prediction, planning, submission, slack;
  int outcomes[8] = {};
  int overruns = 0, reached = 0, runs = 0;
  std::int64_t ticks = 0;
};

void pool_into(Pooled &p, const Run &r) {
  ++p.runs;
  p.ticks += r.ticks;
  for (std::int64_t l : r.late_ns) {
    p.late_ms.push_back(l * 1e-6);
    p.overruns += l >= 1000000;
  }
  p.reached += r.status == mjf::MpcStatus::kTerminated && r.reason == kGoal;
  p.outcomes[2] += r.stale;
  for (const Decision &d : r.decisions) {
    p.prediction.push_back(d.prediction);
    p.planning.push_back(d.planning);
    p.submission.push_back(d.submission);
    p.slack.push_back(d.slack);
    ++p.outcomes[d.outcome < 0 ? 7 : d.outcome];
  }
}

}  // namespace

int main(int argc, char **argv) {
  const char *out = nullptr, *xml = MJF_PANDA_XML;
  int reps = 10;
  std::int64_t max_ticks = 20000;
  std::string only;
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--out") == 0 && i + 1 < argc)
      out = argv[++i];
    else if (std::strcmp(argv[i], "--reps") == 0 && i + 1 < argc)
      reps = std::atoi(argv[++i]);
    else if (std::strcmp(argv[i], "--ticks") == 0 && i + 1 < argc)
      max_ticks = std::atoll(argv[++i]);
    else if (std::strcmp(argv[i], "--cases") == 0 && i + 1 < argc)
      only = argv[++i];
    else if (argv[i][0] == '-') {
      std::fprintf(stderr, "usage: mpc_timing [--out log.json] [--reps N] [--cases a,b] "
                           "[--ticks N] [<panda.xml>]\n");
      return 2;
    } else
      xml = argv[i];
  }
  std::vector<Case> cases = {{"w15", 15, true}, {"w15-unpinned", 15, false},
                             {"w8", 8, true},   {"w8-unpinned", 8, false},
                             {"w1", 1, true},   {"w1-unpinned", 1, false}};
  if (!only.empty()) {
    std::vector<Case> kept;
    for (const Case &c : cases)
      if (("," + only + ",").find("," + c.name + ",") != std::string::npos) kept.push_back(c);
    cases = kept;
  }
  if (cases.empty() || reps < 1 || max_ticks < kApproach) {
    std::fprintf(stderr, "no cases, or --ticks below the approach (%d)\n", kApproach);
    return 2;
  }
  mjf::MpcConfig base;
  mjModel *m = mjf::sphere_scene(xml, base.task);
  const mjf::PandaModel panda(m, mjf::PandaConfig::panda());

  // The home checkpoint and #38's approach, as examples/downstream/mpc_sphere.cpp.
  mjData *home = mj_makeData(m);
  mj_resetDataKeyframe(m, home, mj_name2id(m, mjOBJ_KEY, "home"));
  mj_forward(m, home);
  mjf::CartesianImpedance control(panda, base.impedance);
  control.start(home);
  std::array<double, 7> q0;
  for (int j = 0; j < 7; ++j) q0[j] = home->qpos[panda.qadr[j]];
  Scene scene{panda, base, control.capture(home), control.forward(q0), {}};
  mj_deleteData(home);
  scene.approach.resize(static_cast<size_t>(kApproach) * 16);
  const std::array<double, 3> p = base.task.start();
  for (int k = 1; k <= kApproach; ++k) {
    const double v = std::sin(std::numbers::pi / 2 * std::min(k, 1500) / 1500);
    const double f = v * v;
    double *T = scene.approach.data() + 16 * (k - 1);
    std::copy(scene.T0.begin(), scene.T0.end(), T);
    for (int i = 0; i < 3; ++i) T[12 + i] = scene.T0[12 + i] + f * (p[i] - scene.T0[12 + i]);
  }
  const std::string env = environment(), load_before = loadavg();
  std::fprintf(stderr, "%s\nload %s, lead %d ms, %d reps, at most %lld ticks a run\n", env.c_str(),
               load_before.c_str(), base.timing.lead, reps, static_cast<long long>(max_ticks));

  std::vector<Run> runs;
  int failures = 0;
  for (int rep = 0; rep < reps; ++rep)
    for (const Case &c : cases) {
      const auto w0 = std::chrono::system_clock::now();
      runs.push_back(run(c, rep, scene, max_ticks));
      const Run &r = runs.back();
      int late = 0, switched = 0;
      double worst = 0;
      for (const Decision &d : r.decisions) {
        late += d.outcome == static_cast<int>(mjf::MpcEventKind::kLate);
        switched += d.outcome == static_cast<int>(mjf::MpcEventKind::kSwitched);
        if (!std::isnan(d.planning)) worst = std::max(worst, d.prediction + d.planning);
      }
      const double max_late =
          r.late_ns.empty() ? 0 : *std::max_element(r.late_ns.begin(), r.late_ns.end()) * 1e-6;
      std::fprintf(stderr,
                   "%lld rep %d %-13s %s (reason %d) at tick %lld, %zu decisions (%d switched, "
                   "%d late), slowest snapshot to answer %.1f ms, tick lateness max %.3f ms, "
                   "pinned %d\n",
                   static_cast<long long>(std::chrono::duration_cast<std::chrono::seconds>(
                                              w0.time_since_epoch())
                                              .count()),
                   rep, c.name.c_str(), mjf::to_string(r.status), r.reason,
                   static_cast<long long>(r.ticks), r.decisions.size(), switched, late, worst,
                   max_late, r.pinned);
      std::fflush(stderr);
      if (r.dropped || !r.consecutive || r.allocations) {
        ++failures;
        std::fprintf(stderr, "FAIL %s rep %d: dropped %lld, consecutive %d, allocations %lld\n",
                     c.name.c_str(), rep, static_cast<long long>(r.dropped), r.consecutive,
                     static_cast<long long>(r.allocations));
      }
    }

  std::ostringstream js;
  js << "{\n  \"instrument\": \"bench/mpc_timing.cpp\", \"planner\": \"cpp\",\n  \"environment\": "
     << env << ",\n  \"load_before\": " << load_before << ", \"load_after\": " << loadavg()
     << ",\n  \"lead_ms\": " << base.timing.lead << ", \"horizon\": " << base.task.horizon
     << ", \"candidates\": " << base.task.offsets.size()
     << ", \"max_decisions\": " << base.timing.max_decisions << ", \"max_ticks\": " << max_ticks
     << ", \"reps\": " << reps << ",\n  \"cases\": [";
  for (size_t ci = 0; ci < cases.size(); ++ci) {
    const Case &c = cases[ci];
    Pooled p;
    for (const Run &r : runs)
      if (r.name == c.name) pool_into(p, r);
    std::printf("%-13s reached %d/%d; decisions: %d switched, %d late, %d invalid, %d declined, "
                "%d failed, %d stale, %d cancelled, %d unresolved\n",
                c.name.c_str(), p.reached, p.runs, p.outcomes[0], p.outcomes[1], p.outcomes[3],
                p.outcomes[4], p.outcomes[5], p.outcomes[2], p.outcomes[6], p.outcomes[7]);
    std::printf("              median ms: prediction %.2f, planning %.1f, submission %.3f; "
                "slack min %.1f ms; tick lateness median %.4f, p99 %.4f, max %.3f ms, "
                "%d overruns of %lld ticks\n",
                quantile(p.prediction, 0.5), quantile(p.planning, 0.5),
                quantile(p.submission, 0.5), quantile(p.slack, 0.0), quantile(p.late_ms, 0.5),
                quantile(p.late_ms, 0.99), quantile(p.late_ms, 1.0), p.overruns,
                static_cast<long long>(p.ticks));
    js << (ci ? "," : "") << "\n    {\"name\": \"" << c.name << "\", \"planner\": \"cpp\", "
       << "\"workers\": " << c.workers << ", \"pin\": " << (c.pin ? "true" : "false")
       << ", \"gil_holder\": false, \"runs\": " << p.runs << ", \"reached\": " << p.reached
       << ", \"ticks\": " << p.ticks << ",\n     \"outcomes\": {";
    for (int k = 0; k < 8; ++k) js << (k ? ", " : "") << "\"" << kOutcomes[k] << "\": " << p.outcomes[k];
    js << "},\n     \"prediction_ms\": " << stats(p.prediction)
       << ",\n     \"planning_ms\": " << stats(p.planning)
       << ",\n     \"submission_ms\": " << stats(p.submission)
       << ",\n     \"slack_ms\": " << stats(p.slack)
       << ",\n     \"tick_late_ms\": " << stats(p.late_ms) << ", \"overruns\": " << p.overruns
       << "}";
  }
  js << "\n  ],\n  \"runs\": [";
  for (size_t i = 0; i < runs.size(); ++i) {
    const Run &r = runs[i];
    js << (i ? "," : "") << "\n    {\"case\": \"" << r.name << "\", \"rep\": " << r.rep
       << ", \"pinned\": " << (r.pinned ? "true" : "false") << ", \"status\": \""
       << mjf::to_string(r.status) << "\", \"reason\": " << r.reason << ", \"ticks\": " << r.ticks
       << ", \"stale\": " << r.stale << ",\n     \"decisions\": [";
    for (size_t j = 0; j < r.decisions.size(); ++j) {
      const Decision &d = r.decisions[j];
      js << (j ? ", " : "") << "[" << d.decision << ", " << d.tick << ", " << d.handoff << ", "
         << d.seen << ", " << d.answer << ", " << d.outcome << ", " << num(d.prediction) << ", "
         << num(d.planning) << ", " << num(d.submission) << ", " << num(d.slack) << "]";
    }
    js << "],\n     \"late_us\": [";
    for (size_t j = 0; j < r.late_ns.size(); ++j)
      js << (j ? "," : "") << (r.late_ns[j] + 500) / 1000;
    js << "]}";
  }
  js << "\n  ],\n  \"decision_columns\": [\"decision\", \"tick\", \"handoff\", \"seen\", "
        "\"answer\", \"outcome\", \"prediction_ms\", \"planning_ms\", \"submission_ms\", "
        "\"slack_ms\"],\n  \"outcome_names\": [\"switched\", \"late\", \"stale\", \"invalid\", "
        "\"no_winner\", \"error\", \"cancelled\"],\n  \"failures\": "
     << failures << "\n}\n";
  mj_deleteModel(m);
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
