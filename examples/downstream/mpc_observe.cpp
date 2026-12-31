// Observation mode's schedule rules from C++ (docs/observations.md, #103): Mpc with prediction
// kObserved on the packaged Panda, a scripted planner (no rollouts) that builds each estimate with
// mj_franka::estimate and advances it with predict, on the deterministic clock.
//
//   mpc_observe [--out report.json] [<panda.xml>]
//
// Declared checks (exit 1 on any failure):
//   - delayed: records 3 ticks late, declared latency 3: each request's record is from k - 3, its
//     history the 3 commands applied over [k - 3, k) (the tick log's), and each handoff compares
//     fresh evidence measured at T - 3, the record's own tick, within 1e-9 rad and 1e-6 rad/s of
//     the prediction there (the prediction ran through the history); every plan switches;
//   - repeated: max_age 30, and the records measured over (m, T] of one decision dropped: its
//     handoff has only the estimate's own record, and is refused (invalid, stale, repeated);
//   - none: the records measured over (T - 13, T] of one decision dropped: no record within
//     max_age 10, refused (invalid, stale, none); a request due in that gap is deferred once
//     (stale) and issued at the first record after it;
//   - body: a camera on the hand every 7 ticks, 25 late: no frame falls inside the predicted
//     trajectory (m, T], so none is compared (bodies_unchecked 1) and the arm decides; every
//     tick and no delay: it is compared (0) and the plans switch;
//   - unobserved: a persistent -20 tick step in the records' clock from tick 100: every later
//     record is refused (clock), the requests are deferred, and when the plan runs out the run
//     ends kUnobserved;
//   - mismatch: a persistent 20 N push on the hand that no prediction has: three drift refusals
//     in a row, the last with reason mismatch, end the run kMismatch;
//   - ids: each refusal and deferral names a record that arrived with that id and measured tick;
//   - the executor thread allocates nothing, with the sensor and the camera on; no log drops.
// The report holds no wall time: two runs on one host must be byte-identical.
// Only while each planner answer arrives within the 60 s bound: docs/async_mpc.md, #216.
#include <mj_franka/impedance.hpp>
#include <mj_franka/mpc.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <memory>
#include <new>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace mjf = mj_franka;
using Mpc = mjf::Mpc<mjf::CartesianImpedance>;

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

int failures = 0;
void check(bool ok, const std::string &what) {
  if (!ok) {
    ++failures;
    std::fprintf(stderr, "FAIL %s\n", what.c_str());
  }
}

const char *reason_name(mjf::MpcReason r) {
  static const char *n[] = {"none", "drift", "stale", "mismatch"};
  return n[static_cast<int>(r)];
}
const char *evidence_name(mjf::MpcEvidence e) {
  static const char *n[] = {"exact", "fresh", "repeated", "none"};
  return n[static_cast<int>(e)];
}

struct Setup {
  mjModel *m = nullptr;
  std::unique_ptr<mjf::PandaModel> panda;
  mjf::ImpedanceConfig config;
  mjf::Checkpoint home;
  std::array<double, 16> T0{};
  int hand = -1;
};

// A plan: the home pose, moved along x by a millimetre or two that depend on its decision.
std::vector<double> plan(const Setup &s, std::int64_t decision, int n) {
  std::vector<double> out(static_cast<size_t>(n) * 16);
  for (int i = 0; i < n; ++i) {
    double *T = out.data() + 16 * i;
    std::copy(s.T0.begin(), s.T0.end(), T);
    T[12] += 0.001 * static_cast<double>(decision % 3) + 1e-5 * i;
  }
  return out;
}

struct Run {
  std::string name;
  mjf::MpcStatus status = mjf::MpcStatus::kIdle;
  std::vector<mjf::MpcTickRecord> ticks;
  std::vector<mjf::MpcEvent> events;
  std::vector<mjf::ObservationRecord> observations;
  std::vector<mjf::PlanRequest> requests;
  std::vector<std::vector<double>> plans;  // by decision; 0: the initial commands
  std::int64_t allocations = 0, dropped = 0;
};

constexpr int kLead = 20, kHorizon = 60, kInitial = 50, kMaxTicks = 600;

mjf::MpcOptions base(const Setup &s) {
  mjf::MpcOptions o;
  o.lead = kLead, o.horizon = kHorizon, o.fallback = mjf::MpcFallback::kHold;
  o.clock = mjf::MpcClock::kDeterministic, o.default_delay = 5, o.max_ticks = kMaxTicks;
  o.prediction = mjf::MpcPrediction::kObserved;
  o.check.q = 2e-3, o.check.dq = 5e-2;
  o.observe.bodies = {s.hand};
  o.observe.body_period = 1, o.observe.body_delay = 0;
  return o;
}

// Runs to the end, the planner on its own thread: next_observation, estimate, predict, submit.
Run run(const char *name, const Setup &s, mjf::MpcOptions o) {
  Run r;
  r.name = name;
  o.on_executor_start = [] { g_counting = true; };
  g_allocations = 0;
  Mpc mpc(*s.panda, o, s.config);
  std::vector<mjf::PlanRequest> requests;
  std::vector<std::vector<double>> plans{plan(s, 0, kInitial)};
  mpc.start(s.home, plans[0].data(), kInitial);
  std::thread planner([&] {
    for (;;) {
      mjf::PlanRequest q;
      const mjf::RequestStatus got = mpc.next_observation(q, 0.05);
      if (got == mjf::RequestStatus::kEnded) break;
      if (got != mjf::RequestStatus::kReady) continue;
      if (mpc.predict(q, mjf::estimate(*s.panda, q.record)) != mjf::RequestStatus::kReady) break;
      std::vector<double> p = plan(s, q.decision, kHorizon);
      if (plans.size() <= size_t(q.decision)) plans.resize(size_t(q.decision) + 1);
      plans[size_t(q.decision)] = p;
      requests.push_back(q);
      mpc.submit(q.decision, p.data(), kHorizon);  // kEnded if the run ends meanwhile
    }
  });
  std::vector<mjf::ObservationRecord> obs;
  bool ended = false;
  for (int i = 0; i < 600 && !ended; ++i) {
    ended = mpc.wait(0.05);
    for (auto &x : mpc.observations()) obs.push_back(std::move(x));
  }
  if (!ended) {
    std::fprintf(stderr, "%s: did not end within 30 s: stopping it\n", name);
    mpc.stop();
    mpc.wait(1.0);
    ++failures;
  }
  planner.join();
  for (auto &x : mpc.observations()) obs.push_back(std::move(x));
  r.status = mpc.status();
  r.ticks = mpc.ticks();
  r.events = mpc.events();
  r.observations = std::move(obs);
  r.requests = std::move(requests);
  r.plans = std::move(plans);
  r.allocations = g_allocations.load();
  r.dropped = mpc.dropped();
  return r;
}

std::vector<const mjf::MpcEvent *> of_kind(const Run &r, mjf::MpcEventKind k) {
  std::vector<const mjf::MpcEvent *> out;
  for (const auto &e : r.events)
    if (e.kind == k) out.push_back(&e);
  return out;
}

const mjf::MpcEvent *at_handoff(const Run &r, std::int64_t T) {
  for (const auto &e : r.events)
    if (e.handoff == T &&
        (e.kind == mjf::MpcEventKind::kSwitched || e.kind == mjf::MpcEventKind::kInvalid))
      return &e;
  return nullptr;
}

// The command applied at tick t, from the tick log's (decision, index).
const double *applied(const Run &r, std::int64_t t) {
  for (const auto &x : r.ticks)
    if (x.tick == t) {
      const auto &p = r.plans[size_t(x.decision)];
      const size_t n = p.size() / 16;
      return p.data() + 16 * std::min<size_t>(size_t(x.index), n - 1);
    }
  return nullptr;
}

void common(const Run &r) {
  check(r.allocations == 0, r.name + ": the executor allocated " + std::to_string(r.allocations));
  check(r.dropped == 0, r.name + ": a log dropped entries");
  // ids: every refusal and deferral names a record that arrived with that id and tick
  std::set<std::pair<std::int64_t, std::int64_t>> arrived;
  for (const auto &o : r.observations)
    if (o.arm) arrived.insert({o.id, o.tick});
  for (const auto &e : r.events)
    if (e.reason != mjf::MpcReason::kNone && e.record >= 0)
      check(arrived.count({e.record, e.measured}) == 1,
            r.name + ": event of decision " + std::to_string(e.generation) +
                " names a record that never arrived");
}

FILE *g_report = nullptr;
bool g_first = true;
void report(const Run &r) {
  if (!g_report) return;
  std::fprintf(g_report, "%s\n  \"%s\": {\"status\": \"%s\", \"ticks\": %zu, \"requests\": %zu, "
               "\"executor_allocations\": %lld, \"events\": [",
               g_first ? "" : ",", r.name.c_str(), mjf::to_string(r.status), r.ticks.size(),
               r.requests.size(), static_cast<long long>(r.allocations));
  g_first = false;
  for (size_t i = 0; i < r.events.size(); ++i) {
    const auto &e = r.events[i];
    std::fprintf(g_report,
                 "%s\n    [\"%s\", \"%s\", \"%s\", %lld, %lld, %lld, %lld, %lld, %d, %.17g]",
                 i ? "," : "", mjf::to_string(e.kind), reason_name(e.reason),
                 evidence_name(e.evidence), static_cast<long long>(e.generation),
                 static_cast<long long>(e.tick), static_cast<long long>(e.handoff),
                 static_cast<long long>(e.record), static_cast<long long>(e.measured),
                 e.bodies_unchecked, e.q_error);
  }
  std::fprintf(g_report, "]}");
}

void make_setup(Setup &s, mjModel *m) {
  s.m = m;
  s.panda = std::make_unique<mjf::PandaModel>(s.m, mjf::PandaConfig::panda());
  s.hand = mj_name2id(s.m, mjOBJ_BODY, "hand");
  mjData *d = mj_makeData(s.m);
  mj_resetDataKeyframe(s.m, d, mj_name2id(s.m, mjOBJ_KEY, "home"));
  mj_forward(s.m, d);
  mjf::CartesianImpedance control(*s.panda, s.config);
  control.start(d);
  std::array<double, 7> q;
  for (int j = 0; j < 7; ++j) q[j] = d->qpos[s.panda->qadr[j]];
  s.T0 = control.forward(q);
  s.home = control.capture(d);
  mj_deleteData(d);
}

}  // namespace

int main(int argc, char **argv) {
  const char *out = nullptr, *xml = MJF_PANDA_XML;
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--out") == 0 && i + 1 < argc)
      out = argv[++i];
    else if (argv[i][0] == '-') {
      std::fprintf(stderr, "usage: mpc_observe [--out report.json] [<panda.xml>]\n");
      return 2;
    } else
      xml = argv[i];
  }
  char error[1000] = "";
  mjModel *bare = mj_loadXML(xml, nullptr, error, sizeof error);
  if (!bare) {
    std::fprintf(stderr, "cannot load %s: %s\n", xml, error);
    return 2;
  }
  Setup s;
  make_setup(s, bare);
  if (out) {
    g_report = std::fopen(out, "w");
    if (!g_report) {
      std::perror(out);
      return 2;
    }
    std::fprintf(g_report, "{");
  }
  using K = mjf::MpcEventKind;
  using R = mjf::MpcReason;
  using E = mjf::MpcEvidence;

  // The ideal run: its requests' ticks place the drops below.
  const Run ideal = run("ideal", s, base(s));
  common(ideal);
  report(ideal);
  check(ideal.requests.size() >= 10 && of_kind(ideal, K::kSwitched).size() >= 10,
        "ideal: fewer than 10 switched plans");

  // delayed: the record from k - 3, its history the applied commands, fresh evidence at T - 3
  {
    mjf::MpcOptions o = base(s);
    o.observe.delay = 3, o.policy.latency = 3, o.observe.body_delay = 3;
    const Run r = run("delayed", s, o);
    common(r);
    report(r);
    bool ok = r.requests.size() >= 10;
    for (const auto &q : r.requests) {
      ok &= q.record.tick == q.tick - 3 && q.history.size() == 3 * 16;
      for (int j = 0; j < 3 && ok; ++j) {
        const double *c = applied(r, q.tick - 3 + j);
        ok &= c && std::equal(c, c + 16, q.history.data() + 16 * j);
      }
      const mjf::MpcEvent *e = at_handoff(r, q.handoff);
      ok &= !e || (e->kind == K::kSwitched && e->evidence == E::kFresh &&
                   e->measured == q.handoff - 3 && e->q_error <= 1e-9 && e->dq_error <= 1e-6);
    }
    check(ok, "delayed: a record, history or handoff not at the record's own tick");
  }

  // repeated, then none: drops around two of the ideal run's handoffs
  const mjf::PlanRequest &q3 = ideal.requests[3], &q6 = ideal.requests[6];
  {
    mjf::MpcOptions o = base(s);
    o.policy.max_age = 30;  // the estimate's own record, lead old, is within it
    o.observe.drop.assign(kMaxTicks + 1, 0);
    for (std::int64_t t = q3.record.tick + 1; t <= q3.handoff; ++t) o.observe.drop[size_t(t)] = 1;
    const Run r = run("repeated", s, o);
    common(r);
    report(r);
    const mjf::MpcEvent *e = at_handoff(r, q3.handoff);
    check(e && e->kind == K::kInvalid && e->reason == R::kStale && e->evidence == E::kRepeated &&
              e->measured == q3.record.tick,
          "repeated: the handoff with only its own record was not refused as repeated");
  }
  {
    mjf::MpcOptions o = base(s);
    o.observe.drop.assign(kMaxTicks + 1, 0);
    const std::int64_t T = q6.handoff;
    for (std::int64_t t = T - 12; t <= T + 2; ++t) o.observe.drop[size_t(t)] = 1;
    const Run r = run("none", s, o);
    common(r);
    report(r);
    const mjf::MpcEvent *e = at_handoff(r, T);
    check(e && e->kind == K::kInvalid && e->reason == R::kStale && e->evidence == E::kNone,
          "none: the handoff with no record within max_age was not refused as none");
    const auto deferred = of_kind(r, K::kDeferred);
    bool issued = false;
    for (const auto &q : r.requests)
      if (deferred.size() == 1 && q.decision == deferred[0]->generation)
        issued = q.tick == T + 3 && q.record.tick == T + 3;
    check(deferred.size() == 1 && deferred[0]->reason == R::kStale && issued,
          "none: the request due in the gap was not deferred once and issued after it");
  }

  // body: a slow, late camera is never inside the trajectory; a fast one is compared
  {
    mjf::MpcOptions o = base(s);
    o.observe.body_period = 7, o.observe.body_delay = 25;
    o.check.bodies = {s.hand}, o.check.position = 1e-3, o.check.orientation = 1e-2;
    const Run slow = run("body_slow", s, o);
    o.observe.body_period = 1, o.observe.body_delay = 0;
    const Run fast = run("body_fast", s, o);
    for (const Run *r : {&slow, &fast}) {
      common(*r);
      report(*r);
    }
    bool ok = !of_kind(slow, K::kSwitched).empty() && !of_kind(fast, K::kSwitched).empty();
    for (const auto *e : of_kind(slow, K::kSwitched)) ok &= e->bodies_unchecked == 1;
    for (const auto *e : of_kind(fast, K::kSwitched)) ok &= e->bodies_unchecked == 0;
    ok &= of_kind(fast, K::kInvalid).empty();
    check(ok, "body: a frame outside the trajectory was compared, or one inside was not");
  }

  // unobserved: a persistent clock step
  {
    mjf::MpcOptions o = base(s);
    o.observe.clock.assign(kMaxTicks + 1, 0);
    for (int t = 100; t <= kMaxTicks; ++t) o.observe.clock[size_t(t)] = -20;
    const Run r = run("unobserved", s, o);
    common(r);
    report(r);
    std::int64_t clocked = 0;
    for (const auto &x : r.observations)
      clocked += x.arm && x.tick >= 80 && x.verdict == mjf::ObservationVerdict::kClock;
    check(r.status == mjf::MpcStatus::kUnobserved && clocked > 0 &&
              !of_kind(r, K::kDeferred).empty(),
          std::string("unobserved: the run ended ") + mjf::to_string(r.status));
  }

  // mismatch: a persistent push on the hand
  {
    mjf::MpcOptions o = base(s);
    o.faults.body = s.hand, o.faults.force = {20.0, 0.0, 0.0};
    o.faults.from = 60, o.faults.to = kMaxTicks + 1;
    const Run r = run("mismatch", s, o);
    common(r);
    report(r);
    const auto invalid = of_kind(r, K::kInvalid);
    const size_t n = invalid.size();
    check(r.status == mjf::MpcStatus::kMismatch && n >= 3 &&
              invalid[n - 3]->reason == R::kDrift && invalid[n - 2]->reason == R::kDrift &&
              invalid[n - 1]->reason == R::kMismatch,
          std::string("mismatch: the run ended ") + mjf::to_string(r.status));
  }

  if (g_report) {
    std::fprintf(g_report, "\n}\n");
    std::fclose(g_report);
  }
  mj_deleteModel(bare);
  std::printf("mpc_observe: %s\n", failures ? "FAILED" : "all checks pass");
  return failures ? 1 : 0;
}
