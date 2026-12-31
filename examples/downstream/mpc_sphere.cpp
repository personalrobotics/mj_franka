// #38's sphere reach as an application of the task-independent Mpc (docs/async_mpc.md, #102):
// its candidates, scoring and choice on the application's own planning thread, with the library's
// executor, prediction and handoff rules.
//
//   mpc_sphere [--out report.json] [<panda.xml>]
//
// Each of mpc_handoff's four deterministic runs (nominal, schedule, stale, perturbed) runs twice in
// this process: once with SphereMpc, once with Mpc<CartesianImpedance> and the planner below,
// ended by the application's Terminate at the goal (GoalReached, over the built-in NearStop).
// Declared checks (exit 1 on any failure):
//   - the two runs end after the same ticks, SphereMpc reached and Mpc terminated with the goal's
//     code (its final result judge, branchable), or both with the same other status; every tick is
//     the same: its plan, its index into it, its flags and its trace row, bitwise;
//   - every event is the same: kind, decision, tick, handoff, delivery and state errors;
//   - every resolved decision has the same observation and handoff ticks, the same predicted
//     state (the whole world, and q, dq and contact), and the same winner;
//   - the Mpc executor thread allocates nothing.
// The report holds no wall time, and neither side's deterministic wait is bounded by it: two runs
// on one host must be byte-identical whatever its load (a run not ended within 120 s fails).
#include <mj_franka/impedance.hpp>
#include <mj_franka/mpc.hpp>
#include <mj_franka/select.hpp>
#include <mj_franka/terminate.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <new>
#include <numbers>
#include <span>
#include <string>
#include <thread>
#include <vector>

namespace mjf = mj_franka;

// Allocation counting on the executor thread.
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

double norm3(const double *a) { return std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]); }

// The application: #38's candidate arcs from reference r0 (n x horizon x 16), as
// tests/mpc_reference.py's candidates().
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

// #38's rule on each candidate's realized states (tests/mpc_reference.py's judge): the score, and
// whether it is acceptable (not stopped, not stalled).
void sphere_cost(const mjf::SphereTask &task, const double *start, const std::vector<double> &trace,
                 const std::vector<mjf::RolloutResult> &results, std::vector<double> &score,
                 bool *ok) {
  constexpr int Wt = mjf::kImpedanceTraceWidth;
  const int n = static_cast<int>(results.size()), H = task.horizon;
  const std::array<double, 3> goal = task.goal();
  double reach[3] = {goal[0] - start[0], goal[1] - start[1], goal[2] - start[2]};
  const double rn = norm3(reach);
  for (double &x : reach) x /= rn;
  const double dg[3] = {start[0] - goal[0], start[1] - goal[1], start[2] - goal[2]};
  const double start_distance = norm3(dg);
  for (int c = 0; c < n; ++c) {
    const double *rows = trace.data() + static_cast<size_t>(c) * H * Wt;
    const int periods = results[c].periods;
    auto ee = [&](int i) { return rows + static_cast<size_t>(i) * Wt + 8; };
    int first = -1, last = -1, e0 = -1, e1 = -1;
    for (int i = 0; i < periods; ++i) {
      if (rows[static_cast<size_t>(i) * Wt + 11] != 1.0) continue;
      if (last >= 0 && i - last <= task.contact_gap)
        last = i;
      else
        first = last = i;
      if (e0 < 0 || last - first > e1 - e0) e0 = first, e1 = last;
    }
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

// The application's run termination: the tool within goal_tolerance of the goal after a physics
// step, once a decision has been executed (not during the approach), as SphereMpc's goal.
constexpr int kGoal = 1;  // its reason code
class GoalReached final : public mjf::Terminate {
 public:
  GoalReached(const mjf::PandaModel &panda, const mjf::ImpedanceConfig &c, const mjf::SphereTask &task)
      : near_(panda, c.F_T_NE, c.NE_T_EE, task.goal(), task.goal_tolerance, kGoal) {}
  std::unique_ptr<mjf::Terminate> clone() const override {
    return std::make_unique<GoalReached>(*this);
  }
  int check(const mjf::StepView &v) noexcept override { return v.id > 0 ? near_.check(v) : 0; }
  std::uint64_t model_id() const noexcept override { return near_.model_id(); }

 private:
  mjf::NearStop near_;
};

struct Runs {
  std::string name;
  // SphereMpc's
  mjf::MpcStatus sphere_status = mjf::MpcStatus::kIdle;
  std::vector<mjf::MpcTick> sticks;
  std::vector<mjf::MpcEvent> sevents;
  std::vector<mjf::MpcDecision> sdecisions;
  // Mpc's
  mjf::MpcStatus status = mjf::MpcStatus::kIdle;
  int reason = 0;
  std::vector<mjf::MpcTickRecord> ticks;
  std::vector<double> rows;
  std::vector<mjf::MpcEvent> events;
  std::vector<mjf::MpcRecord> decisions;
  std::map<std::int64_t, int> winners;
  std::map<std::int64_t, std::vector<double>> predicted;  // the world each decision branched from
  std::int64_t allocations = 0, dropped = 0;
  mjf::RolloutResult final;
};

void run_sphere(Runs &r, const mjf::PandaModel &panda, mjf::MpcConfig config) {
  mjf::SphereMpc mpc(panda, config);
  mpc.start();
  auto drain = [&] {
    for (auto &x : mpc.ticks()) r.sticks.push_back(x);
    for (auto &x : mpc.events()) r.sevents.push_back(x);
    for (auto &x : mpc.decisions()) r.sdecisions.push_back(std::move(x));
  };
  while (!mpc.wait(0.05)) drain();
  drain();
  r.sphere_status = mpc.status();
}

// The application's run: Mpc with #38's planner on its own thread.
void run_mpc(Runs &r, const mjf::PandaModel &panda, const mjf::MpcConfig &c) {
  const mjf::SphereTask &task = c.task;
  const mjModel *m = panda.model();
  mjf::MpcOptions o;
  o.lead = c.timing.lead, o.horizon = task.horizon, o.fallback = mjf::MpcFallback::kHold;
  o.clock = mjf::MpcClock::kDeterministic, o.default_delay = c.default_delay_ticks;
  // As SphereMpc's: no wall-time limit on the deterministic wait, so a slow or loaded host
  // delays the run but cannot end it early (#214). The 120 s bound below is the liveness check.
  o.deterministic_timeout_s = 1e9;
  o.delay = c.delay;
  o.max_decisions = c.timing.max_decisions;
  o.prediction = c.stale ? mjf::MpcPrediction::kNone : mjf::MpcPrediction::kExact;
  const GoalReached goal(panda, c.impedance, task);
  o.terminate = &goal;  // cloned at start
  for (int d : c.republish_stale_after) o.faults.republish_after.push_back(d + 1);
  o.faults.body = mj_name2id(m, mjOBJ_BODY, "link7");
  o.faults.force = c.perturb_force, o.faults.from = c.perturb_from, o.faults.to = c.perturb_to;
  o.on_executor_start = [] { g_counting = true; };
  g_allocations = 0;
  mjf::Mpc<mjf::CartesianImpedance> mpc(panda, o, c.impedance);

  // The home checkpoint and #38's approach.
  mjData *home = mj_makeData(m);
  mj_resetDataKeyframe(m, home, mj_name2id(m, mjOBJ_KEY, "home"));
  mj_forward(m, home);
  mjf::CartesianImpedance control(panda, c.impedance);
  control.start(home);
  std::array<double, 7> q0;
  for (int j = 0; j < 7; ++j) q0[j] = home->qpos[panda.qadr[j]];
  const std::array<double, 16> T0 = control.forward(q0);
  const mjf::Checkpoint parent = control.capture(home);
  mj_deleteData(home);
  std::vector<double> approach(static_cast<size_t>(kApproach) * 16);
  const std::array<double, 3> p = task.start();
  for (int k = 1; k <= kApproach; ++k) {
    const double v = std::sin(std::numbers::pi / 2 * std::min(k, 1500) / 1500);
    const double f = v * v;
    double *T = approach.data() + 16 * (k - 1);
    std::copy(T0.begin(), T0.end(), T);
    for (int i = 0; i < 3; ++i) T[12 + i] = T0[12 + i] + f * (p[i] - T0[12 + i]);
  }

  mjf::ImpedancePool pool(panda, c.impedance, c.workers, c.pin);
  const int n = static_cast<int>(task.offsets.size()), H = task.horizon;
  std::vector<double> targets(static_cast<size_t>(n) * H * 16),
      trace(static_cast<size_t>(n) * H * mjf::kImpedanceTraceWidth), score(n);
  std::vector<int> periods(n, H);
  std::vector<mjf::RolloutResult> results(n);
  std::unique_ptr<bool[]> ok(new bool[n]);

  mpc.start(parent, approach.data(), kApproach);
  std::thread planner([&] {
    mjf::PlanRequest request;
    for (;;) {
      const mjf::RequestStatus got = mpc.next_request(request, 0.1);
      if (got == mjf::RequestStatus::kEnded) break;
      if (got == mjf::RequestStatus::kTimeout) continue;  // the run goes on; ask again
      r.predicted[request.decision].assign(request.predicted.world().begin(),
                                           request.predicted.world().end());
      if (!request.running) {
        r.winners[request.decision] = -1;
        mpc.decline(request.decision);
        continue;
      }
      sphere_arcs(task, T0, request.committed.data() + 16 * (o.lead - 1) + 12, targets);
      pool.rollout(request.predicted, targets.data(), static_cast<size_t>(H) * 16, periods.data(),
                   n, {}, results.data(), nullptr, trace.data(),
                   static_cast<size_t>(H) * mjf::kImpedanceTraceWidth);
      sphere_cost(task, request.start.O_T_EE.data() + 12, trace, results, score, ok.get());
      const int best = mjf::select(score, {}, std::span<const bool>(ok.get(), n));
      r.winners[request.decision] = best;
      if (best < 0)
        mpc.decline(request.decision);
      else
        mpc.submit(request.decision, targets.data() + static_cast<size_t>(best) * H * 16, H);
    }
  });
  auto drain = [&] {
    std::vector<double> rows;
    for (auto &x : mpc.ticks(&rows)) r.ticks.push_back(x);
    r.rows.insert(r.rows.end(), rows.begin(), rows.end());
    for (auto &x : mpc.events()) r.events.push_back(x);
    for (auto &x : mpc.decisions()) r.decisions.push_back(x);
  };
  bool ended = false;
  for (int i = 0; i < 2400 && !(ended = mpc.wait(0.05)); ++i) drain();  // at most 120 s
  if (!ended) {
    std::fprintf(stderr, "%s: the run did not end within 120 s: stopping it\n", r.name.c_str());
    mpc.stop();
    mpc.wait(1.0);
  }
  planner.join();  // next_request has returned kEnded
  drain();
  r.status = ended ? mpc.status() : mjf::MpcStatus::kTimeout;
  r.reason = mpc.reason();
  r.allocations = g_allocations.load();
  r.dropped = mpc.dropped();
  r.final = mpc.final_result();
}

int failures = 0;
void check(bool ok, const std::string &what) {
  if (!ok) {
    ++failures;
    std::fprintf(stderr, "FAIL %s\n", what.c_str());
  }
}

std::uint64_t fnv(std::uint64_t h, const void *p, size_t n) {
  const auto *b = static_cast<const unsigned char *>(p);
  for (size_t i = 0; i < n; ++i) h = (h ^ b[i]) * 1099511628211ull;
  return h;
}

struct Compared {
  bool ticks = true, events = true, decisions = true;
  int resolved = 0, cancelled = 0;
  std::uint64_t digest = 1469598103934665603ull;
};

Compared compare(const Runs &r) {
  const std::string n = r.name + ": ";
  Compared out;
  constexpr int Wt = mjf::kImpedanceTraceWidth;
  check(r.allocations == 0, n + "the Mpc executor allocated " + std::to_string(r.allocations));
  check(r.dropped == 0, n + "a log dropped entries");
  const bool reached = r.sphere_status == mjf::MpcStatus::kReached;
  const mjf::MpcStatus want = reached ? mjf::MpcStatus::kTerminated : r.sphere_status;
  check(r.status == want && r.reason == (reached ? kGoal : 0),
        n + "ended " + mjf::to_string(r.status) + " (reason " + std::to_string(r.reason) +
            "), SphereMpc " + mjf::to_string(r.sphere_status));
  check(!reached || (r.final.status == mjf::RolloutStatus::kJudge && r.final.reason == kGoal &&
                     r.final.stop_step == 1 && mjf::branchable(r.final.status)),
        n + "the goal's final result is not judge with its code, branchable");
  out.ticks = r.ticks.size() == r.sticks.size() && r.rows.size() == r.ticks.size() * Wt;
  for (size_t i = 0; out.ticks && i < r.ticks.size(); ++i) {
    const auto &a = r.ticks[i];
    const auto &b = r.sticks[i];
    out.ticks = a.tick == b.tick && a.decision == b.generation && a.index == b.index &&
                a.flags == b.flags &&
                std::memcmp(r.rows.data() + i * Wt, b.row.data(), sizeof b.row) == 0;
    if (!out.ticks) std::fprintf(stderr, "%sticks first differ at %zu\n", n.c_str(), i);
  }
  for (size_t i = 0; i < r.ticks.size(); ++i) {
    const auto &k = r.ticks[i];
    out.digest = fnv(out.digest, &k.tick, sizeof k.tick);
    out.digest = fnv(out.digest, &k.decision, sizeof k.decision);
    out.digest = fnv(out.digest, &k.index, sizeof k.index);
    out.digest = fnv(out.digest, &k.flags, sizeof k.flags);
    out.digest = fnv(out.digest, r.rows.data() + i * Wt, sizeof(double) * Wt);
  }
  check(out.ticks, n + "the ticks differ from SphereMpc's");
  // A plan still pending when the run ends is cancelled: an event SphereMpc does not log.
  std::vector<mjf::MpcEvent> events;
  for (const auto &e : r.events)
    if (e.kind == mjf::MpcEventKind::kCancelled)
      ++out.cancelled;
    else
      events.push_back(e);
  check(out.cancelled <= 1, n + "more than one plan cancelled");
  out.events = events.size() == r.sevents.size();
  for (size_t i = 0; out.events && i < events.size(); ++i) {
    const auto &a = events[i], &b = r.sevents[i];
    out.events = a.kind == b.kind && a.generation == b.generation && a.tick == b.tick &&
                 a.handoff == b.handoff && a.delivered == b.delivered &&
                 std::memcmp(&a.q_error, &b.q_error, sizeof a.q_error) == 0 &&
                 std::memcmp(&a.dq_error, &b.dq_error, sizeof a.dq_error) == 0;
  }
  check(out.events, n + "the events differ from SphereMpc's");
  // Resolved decisions: those with an event other than stale (the run may end with one
  // outstanding, which either side may or may not have recorded).
  for (const auto &e : events) {
    if (e.kind == mjf::MpcEventKind::kStale) continue;
    ++out.resolved;
    const mjf::MpcDecision *s = nullptr;
    const mjf::MpcRecord *a = nullptr;
    for (const auto &x : r.sdecisions)
      if (x.generation == e.generation) s = &x;
    for (const auto &x : r.decisions)
      if (x.decision == e.generation) a = &x;
    const auto w = r.winners.find(e.generation);
    const auto pw = r.predicted.find(e.generation);
    bool same = s && a && w != r.winners.end() && pw != r.predicted.end();
    same = same && a->tick == s->snapshot && a->handoff == s->handoff &&
           a->delivered == s->delivered && w->second == s->winner && a->q == s->q &&
           a->dq == s->dq && a->contact == s->contact;
    // SphereMpc records the branched world only for a decision it rolled out.
    if (same && s->winner >= 0) same = pw->second == s->branched;
    if (!same) std::fprintf(stderr, "%sdecision %lld differs\n", n.c_str(),
                            static_cast<long long>(e.generation));
    out.decisions = out.decisions && same;
  }
  check(out.decisions, n + "the decisions differ from SphereMpc's");
  return out;
}

}  // namespace

int main(int argc, char **argv) {
  const char *out = nullptr, *xml = MJF_PANDA_XML;
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--out") == 0 && i + 1 < argc)
      out = argv[++i];
    else if (argv[i][0] == '-') {
      std::fprintf(stderr, "usage: mpc_sphere [--out report.json] [<panda.xml>]\n");
      return 2;
    } else
      xml = argv[i];
  }
  mjf::MpcConfig base;
  mjModel *m = mjf::sphere_scene(xml, base.task);
  const mjf::PandaModel panda(m, mjf::PandaConfig::panda());
  const int lead = base.timing.lead;

  // mpc_handoff's runs.
  std::vector<std::pair<std::string, mjf::MpcConfig>> configs;
  configs.emplace_back("nominal", base);
  mjf::MpcConfig schedule = base;
  schedule.delay = {40, lead, lead + 1, 40, 1200, 1200, 1200, 40};
  schedule.republish_stale_after = {3};
  configs.emplace_back("schedule", schedule);
  mjf::MpcConfig stale = base;
  stale.stale = true;
  configs.emplace_back("stale", stale);

  std::vector<Runs> runs;
  std::vector<Compared> results;
  for (size_t i = 0; i < 4; ++i) {
    if (i == 3) {  // a push after decision 3's snapshot in the nominal run, before its handoff
      mjf::MpcConfig perturbed = base;
      const auto &nd = runs[0].sdecisions;
      perturbed.perturb_force = {0, 0, 20};
      perturbed.perturb_from = nd.size() > 2 ? nd[2].snapshot + 1 : 0;
      perturbed.perturb_to = perturbed.perturb_from + 50;
      configs.emplace_back("perturbed", perturbed);
    }
    Runs r;
    r.name = configs[i].first;
    run_sphere(r, panda, configs[i].second);
    run_mpc(r, panda, configs[i].second);
    results.push_back(compare(r));
    const Compared &c = results.back();
    int counts[7] = {};
    for (const auto &e : r.events) ++counts[static_cast<int>(e.kind)];
    std::printf("%-10s SphereMpc %s, Mpc %s, after %zu ticks; %d decisions resolved (%d switched, "
                "%d late, %d stale, %d invalid, %d no winner); ticks %s, events %s, decisions %s; "
                "%lld executor allocations\n",
                r.name.c_str(), mjf::to_string(r.sphere_status), mjf::to_string(r.status),
                r.ticks.size(), c.resolved, counts[0], counts[1], counts[2], counts[3], counts[4],
                c.ticks ? "equal" : "DIFFER", c.events ? "equal" : "DIFFER",
                c.decisions ? "equal" : "DIFFER", static_cast<long long>(r.allocations));
    runs.push_back(std::move(r));
  }

  if (out) {
    FILE *f = std::fopen(out, "w");
    if (!f) {
      std::perror(out);
      return 2;
    }
    std::fprintf(f, "{\n  \"lead\": %d, \"horizon\": %d,\n  \"runs\": {", lead, base.task.horizon);
    for (size_t i = 0; i < runs.size(); ++i) {
      const Runs &r = runs[i];
      const Compared &c = results[i];
      std::fprintf(f,
                   "%s\n    \"%s\": {\"sphere_status\": \"%s\", \"status\": \"%s\", \"reason\": %d, \"ticks\": %zu, "
                   "\"digest\": \"%016llx\", \"events\": %zu, \"resolved\": %d, \"cancelled\": %d, "
                   "\"ticks_equal\": %s, \"events_equal\": %s, \"decisions_equal\": %s, "
                   "\"executor_allocations\": %lld, \"final\": {\"status\": \"%s\", "
                   "\"branchable\": %s, \"reason\": %d, \"periods\": %d, \"steps\": %lld}}",
                   i ? "," : "", r.name.c_str(), mjf::to_string(r.sphere_status),
                   mjf::to_string(r.status), r.reason, r.ticks.size(),
                   static_cast<unsigned long long>(c.digest), r.events.size(), c.resolved, c.cancelled,
                   c.ticks ? "true" : "false", c.events ? "true" : "false",
                   c.decisions ? "true" : "false", static_cast<long long>(r.allocations),
                   mjf::to_string(r.final.status), mjf::branchable(r.final.status) ? "true" : "false",
                   r.final.reason, r.final.periods, r.final.steps);
    }
    std::fprintf(f, "\n  },\n  \"failures\": %d\n}\n", failures);
    std::fclose(f);
  }
  mj_deleteModel(m);
  std::printf("%s\n", failures ? "FAILED" : "all checks passed");
  return failures ? 1 : 0;
}
