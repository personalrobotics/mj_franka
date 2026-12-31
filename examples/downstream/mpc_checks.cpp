// The task-independent Mpc's executor rules (docs/async_mpc.md, #102) with a cheap scripted
// planner on the packaged Panda: no rollouts, so every run takes milliseconds.
//
//   mpc_checks [--out report.json] [<panda.xml>]
//
// Declared checks (exit 1 on any failure):
//   - schedule: each decision's request is issued at k_1 = len(initial) - lead, then at the tick
//     the previous one resolved (or period later than the last request, with period); its
//     handoff is lead ticks later; a plan on time or exactly at T switches at T, one tick late is
//     refused, a republished older plan is stale, a declined decision is no_winner and a failed
//     one error;
//   - every tick: ticks are consecutive, and each applies exactly the command its log names (a
//     replay of those commands on a fresh control from the same parent reproduces every trace row
//     bitwise); once a plan runs out under hold, its last command repeats, flagged exhausted;
//   - the stop fallback ends the run exhausted through a halt, and issues no request whose
//     committed window would run past the active plan;
//   - the handoff check: a push between k and T makes the plan invalid; with tolerances above
//     the push it switches; without prediction it switches with the error reported;
//   - the final checkpoint: complete and branchable after max_ticks, stop() and a planner error;
//     reflex and stop_force not branchable, and ImpedancePool then refuses it as a parent;
//     elapsed time is steps x timestep; a restart from a branchable one continues bitwise;
//   - run termination: a Terminate sees the active decision as StepView::id at every tick, and
//     its stop ends the run terminated with its code, the final result judge (stop_step 1) and a
//     parent from which a restart continues bitwise; NearStop ends it at the first tick whose
//     row is within its radius; a callback of another model is refused at start; at the
//     reflex's own step the reflex wins, and at the step before the Terminate does;
//   - shutdown without the planner: with a planner that never returns, stop() and wait(1.0) end
//     the executor, and so does destruction, on both clocks; a planner inside next_request when
//     the Mpc is destroyed (it signals so first) gets kEnded; a stuck planner's request stays
//     whole after the Mpc is gone; a shutdown during a request's prediction makes next_request
//     return kEnded at once; after the end, submit and next_request return kEnded; the
//     deterministic wait ends kTimeout at its bound;
//   - submit refuses an empty, too long or non-finite plan and answers obsolete for a decision
//     that is not outstanding;
//   - a stop that arrives while the executor waits for a tick applies no further command;
//   - a busy answer (a planted full slot table) changes nothing: the same answer retried is
//     queued, and the run equals one without the fault;
//   - a request's times, from a parent at a nonzero simulated time: observed_time is the
//     executor's data.time at the start of tick k, handoff_time at the start of tick T (bitwise,
//     and the prediction's), lead periods apart;
//   - the executor thread allocates nothing.
// The report holds no wall time: two runs on one host must be byte-identical.
// Only while each planner answer arrives within the 60 s bound: docs/async_mpc.md, #216.
#include <mj_franka/impedance.hpp>
#include <mj_franka/mpc.hpp>
#include <mj_franka/terminate.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <future>
#include <limits>
#include <map>
#include <memory>
#include <new>
#include <stdexcept>
#include <string>
#include <thread>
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

using Clock = std::chrono::steady_clock;
double seconds_since(Clock::time_point t) {
  return std::chrono::duration<double>(Clock::now() - t).count();
}

int failures = 0;
void check(bool ok, const std::string &what) {
  if (!ok) {
    ++failures;
    std::fprintf(stderr, "FAIL %s\n", what.c_str());
  }
}

struct Setup {
  mjModel *m = nullptr;
  std::unique_ptr<mjf::PandaModel> panda;
  mjf::ImpedanceConfig config;
  mjf::Checkpoint home;
  std::array<double, 16> T0{};
  int link7 = -1;
};

// A plan: the home pose, moved along x by a few millimetres that depend on its decision.
std::vector<double> plan(const Setup &s, std::int64_t decision, int n) {
  std::vector<double> out(static_cast<size_t>(n) * 16);
  for (int i = 0; i < n; ++i) {
    double *T = out.data() + 16 * i;
    std::copy(s.T0.begin(), s.T0.end(), T);
    T[12] += 0.001 * static_cast<double>(decision % 7) + 1e-5 * i;
    T[14] -= 0.0005 * static_cast<double>(decision % 3);
  }
  return out;
}

// A run's logs, and what the planner submitted.
struct Run {
  std::string name;
  mjf::MpcStatus status = mjf::MpcStatus::kIdle;
  int reason = 0;
  std::vector<mjf::MpcTickRecord> ticks;
  std::vector<double> rows;
  std::vector<mjf::MpcEvent> events;
  std::vector<mjf::MpcRecord> decisions;
  std::map<std::int64_t, std::vector<double>> plans;  // 0: the initial commands
  mjf::RolloutResult final;
  mjf::Checkpoint final_checkpoint;
  std::int64_t allocations = 0, dropped = 0;
};

// What the scripted planner does with decision n's request.
using Script = std::function<void(Mpc &, const mjf::PlanRequest &, Run &)>;

void submit_plan(Mpc &mpc, const mjf::PlanRequest &q, Run &r, const Setup &s, int n) {
  std::vector<double> p = plan(s, q.decision, n);
  const int executable =
      mpc.options().execute > 0 ? std::min(n, mpc.options().execute) : n;
  r.plans[q.decision].assign(p.begin(), p.begin() + 16 * executable);
  mpc.submit(q.decision, p.data(), n);  // kEnded if the run ends meanwhile
}

// Runs to the end with the script on a planning thread.
Run run(const char *name, const Setup &s, mjf::MpcOptions o, const std::vector<double> &initial,
        const Script &script, const mjf::Checkpoint *parent = nullptr) {
  Run r;
  r.name = name;
  o.on_executor_start = [] { g_counting = true; };
  g_allocations = 0;
  Mpc mpc(*s.panda, o, s.config);
  r.plans[0] = initial;
  mpc.start(parent ? *parent : s.home, initial.data(), static_cast<int>(initial.size() / 16));
  std::thread planner([&] {
    mjf::PlanRequest q;
    for (int after_end = 0;;) {
      const mjf::RequestStatus got = mpc.next_request(q, 0.05);
      if (got == mjf::RequestStatus::kEnded) break;
      if (got == mjf::RequestStatus::kTimeout) {
        // next_request must say kEnded once the run is over: give it 1 s.
        if (mpc.status() != mjf::MpcStatus::kRunning && ++after_end > 20) {
          check(false, std::string(name) + ": next_request did not return kEnded after the end");
          break;
        }
        continue;
      }
      script(mpc, q, r);
    }
  });
  bool ended = false;
  for (int i = 0; i < 600 && !(ended = mpc.wait(0.05)); ++i) {
  }
  if (!ended) {
    std::fprintf(stderr, "%s: did not end within 30 s: stopping it\n", name);
    mpc.stop();
    mpc.wait(1.0);
    ++failures;
  }
  planner.join();
  r.status = mpc.status();
  r.reason = mpc.reason();
  r.ticks = mpc.ticks(&r.rows);
  r.events = mpc.events();
  r.decisions = mpc.decisions();
  r.final = mpc.final_result();
  r.final_checkpoint = mpc.final_checkpoint();
  r.allocations = g_allocations.load();
  r.dropped = mpc.dropped();
  return r;
}

// An application's stop: code after the physics step of tick `at`. With ids, it records each
// step's StepView::id at its period (preallocated: the executor's copy writes, never allocates).
class AtTick final : public mjf::Terminate {
 public:
  AtTick(std::int64_t at, int code, std::vector<std::int64_t> *ids = nullptr)
      : at_(at), code_(code), ids_(ids) {}
  std::unique_ptr<mjf::Terminate> clone() const override { return std::make_unique<AtTick>(*this); }
  int check(const mjf::StepView &v) noexcept override {
    if (ids_ && v.period >= 0 && static_cast<size_t>(v.period) < ids_->size())
      (*ids_)[static_cast<size_t>(v.period)] = v.id;
    return v.period == at_ ? code_ : 0;
  }

 private:
  std::int64_t at_;
  int code_;
  std::vector<std::int64_t> *ids_;
};

// The arm's bodies: link1's subtree (the contact flag).
std::vector<char> arm_bodies(const Setup &s) {
  const mjModel *m = s.m;
  const int first = m->jnt_bodyid[m->actuator_trnid[2 * s.panda->actuators[0]]];
  std::vector<char> arm(m->nbody, 0);
  for (int b = 1; b < m->nbody; ++b) {
    int a = b;
    while (a > 0 && a != first) a = m->body_parentid[a];
    arm[b] = a == first;
  }
  return arm;
}

// Every tick applied exactly the command its log names: replaying those commands (the plan's
// command at the logged index, its last one once the index passes its end) on a fresh control
// from the same parent reproduces every trace row bitwise.
bool replay(const Setup &s, const Run &r, const mjf::MpcFaults &faults,
            const mjf::Checkpoint *parent = nullptr) {
  constexpr int Wt = mjf::kImpedanceTraceWidth;
  mjData *d = mj_makeData(s.m);
  mjf::CartesianImpedance control(*s.panda, s.config);
  control.restore(d, parent ? *parent : s.home);
  const std::vector<char> arm = arm_bodies(s);
  bool same = true;
  for (size_t i = 0; i < r.ticks.size() && same; ++i) {
    const mjf::MpcTickRecord &k = r.ticks[i];
    same = k.tick == static_cast<std::int64_t>(i);
    const auto p = r.plans.find(k.decision);
    if (!same || p == r.plans.end()) {
      same = false;
      break;
    }
    const std::int64_t length = static_cast<std::int64_t>(p->second.size() / 16);
    const bool exhausted = k.index >= length;
    same = exhausted == ((k.flags & mjf::kMpcExhausted) != 0);
    const double *c = p->second.data() + 16 * std::min(k.index, length - 1);
    if (k.tick == faults.from || k.tick == faults.to)
      for (int a = 0; a < 3; ++a)
        d->xfrc_applied[6 * faults.body + a] = k.tick == faults.from ? faults.force[a] : 0;
    const mjf::ImpedanceStep &st = control.step(d, c);
    double row[Wt] = {};
    row[0] = st.torque.time;
    std::copy(st.torque.q.begin(), st.torque.q.end(), row + 1);
    const std::array<double, 16> P = control.forward(st.torque.q);
    std::copy(P.begin() + 12, P.begin() + 15, row + 8);
    bool contact = false;
    for (int j = 0; j < d->ncon; ++j)
      contact = contact || arm[s.m->geom_bodyid[d->contact[j].geom[0]]] ||
                arm[s.m->geom_bodyid[d->contact[j].geom[1]]];
    row[11] = contact ? 1.0 : 0.0;
    std::copy(st.torque.load.begin(), st.torque.load.end(), row + 12);
    same = same && std::memcmp(row, r.rows.data() + i * Wt, sizeof row) == 0;
  }
  mj_deleteData(d);
  return same;
}

// Ticks: consecutive, the index advancing by one or restarting at a switch.
bool consecutive(const Run &r) {
  for (size_t i = 1; i < r.ticks.size(); ++i) {
    const auto &k = r.ticks[i], &p = r.ticks[i - 1];
    const bool ok = (k.flags & mjf::kMpcSwitch)
                        ? k.index == 0 && k.decision > p.decision
                        : k.index == p.index + 1 && k.decision == p.decision;
    if (!ok || k.tick != p.tick + 1) return false;
  }
  return true;
}

std::int64_t snapshot_tick(const Run &r, std::int64_t decision) {
  for (const auto &d : r.decisions)
    if (d.decision == decision) return d.tick;
  return -1;
}

// The event resolving decision n (any kind but stale), or nullptr.
const mjf::MpcEvent *resolution(const Run &r, std::int64_t decision) {
  for (const auto &e : r.events)
    if (e.generation == decision && e.kind != mjf::MpcEventKind::kStale) return &e;
  return nullptr;
}

// Whether a kernel accepts the checkpoint as a parent (ImpedancePool refuses a parent that is not
// branchable).
bool accepted_as_parent(const Setup &s, const mjf::Checkpoint &c) {
  mjf::ImpedancePool pool(*s.panda, s.config, 1, false);
  std::vector<double> target(s.T0.begin(), s.T0.end());
  const int periods = 1;
  mjf::RolloutResult result;
  try {
    pool.rollout(c, target.data(), 16, &periods, 1, {}, &result);
    return true;
  } catch (const std::invalid_argument &) {
    return false;
  }
}

std::string kinds(const Run &r) {
  std::string out;
  for (const auto &e : r.events) {
    if (!out.empty()) out += ", ";
    out += std::to_string(e.generation) + ":" + mjf::to_string(e.kind) + "@" +
           std::to_string(e.tick);
  }
  return out;
}

void common(const Run &r, const Setup &s, const mjf::MpcFaults &faults,
            const mjf::Checkpoint *parent = nullptr) {
  const std::string n = r.name + ": ";
  check(r.allocations == 0, n + "the executor allocated " + std::to_string(r.allocations));
  check(r.dropped == 0, n + "a log dropped entries");
  check(consecutive(r), n + "ticks not consecutive, or an index skipped");
  check(replay(s, r, faults, parent), n + "a tick did not apply the command its log names");
  check(r.final.periods == static_cast<int>(r.ticks.size()),
        n + "final periods differ from the ticks logged");
  // From home (time 0), the last row's time is the elapsed simulated time.
  const double elapsed =
      r.ticks.empty() ? 0 : r.rows[(r.ticks.size() - 1) * mjf::kImpedanceTraceWidth];
  check(parent || std::abs(elapsed - r.final.steps * s.m->opt.timestep) < 1e-9,
        n + "elapsed time is not steps x timestep");
}

FILE *g_report = nullptr;
bool g_first = true;
void report(const Run &r, const std::string &extra = "") {
  if (!g_report) return;
  std::fprintf(g_report,
               "%s\n    \"%s\": {\"status\": \"%s\", \"ticks\": %zu, \"final\": {\"status\": "
               "\"%s\", \"branchable\": %s, \"periods\": %d, \"steps\": %lld, \"stop_step\": %d}, "
               "\"events\": \"%s\", \"executor_allocations\": %lld%s}",
               g_first ? "" : ",", r.name.c_str(), mjf::to_string(r.status), r.ticks.size(),
               mjf::to_string(r.final.status), mjf::branchable(r.final.status) ? "true" : "false",
               r.final.periods, r.final.steps, r.final.stop_step, kinds(r).c_str(),
               static_cast<long long>(r.allocations), extra.c_str());
  g_first = false;
}

// The model's Panda at its home keyframe (with or without the collision reflex), under CartesianImpedance's default configuration.
void make_setup(Setup &s, mjModel *m, bool reflex = true) {
  s.m = m;
  mjf::PandaConfig config = mjf::PandaConfig::panda();
  config.reflex = reflex;
  s.panda = std::make_unique<mjf::PandaModel>(s.m, config);
  s.link7 = mj_name2id(s.m, mjOBJ_BODY, "link7");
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
      std::fprintf(stderr, "usage: mpc_checks [--out report.json] [<panda.xml>]\n");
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
    std::fprintf(g_report, "{\n  \"runs\": {");
  }
  using K = mjf::MpcEventKind;
  const int lead = 20;
  mjf::MpcOptions base;
  base.lead = lead, base.horizon = 60, base.fallback = mjf::MpcFallback::kHold;
  base.clock = mjf::MpcClock::kDeterministic, base.default_delay = 5;
  const std::vector<double> initial = plan(s, 0, 50);
  const Script submit60 = [&](Mpc &mpc, const mjf::PlanRequest &q, Run &r) {
    submit_plan(mpc, q, r, s, 60);
  };

  // 1. The schedule: on time, exactly at T, one tick late, on time with a republished older plan,
  // declined, failed without stopping, on time, late by 80 ticks (the active plan runs out and is
  // held), on time.
  {
    mjf::MpcOptions o = base;
    o.delay = {5, lead, lead + 1, 5, 5, 5, 5, 80, 5};
    o.faults.republish_after = {4};
    o.max_decisions = 9;
    const Run r = run("schedule", s, o, initial, [&](Mpc &mpc, const mjf::PlanRequest &q, Run &r) {
      if (q.decision == 5)
        mpc.decline(q.decision);
      else if (q.decision == 6)
        mpc.fail(q.decision, "planned failure", false);
      else
        submit_plan(mpc, q, r, s, 60);
    });
    common(r, s, o.faults);
    const K want[] = {K::kSwitched, K::kSwitched, K::kLate,     K::kSwitched, K::kNoWinner,
                      K::kError,    K::kSwitched, K::kLate,     K::kSwitched};
    std::int64_t previous_resolution = -1;
    for (int n = 1; n <= 9; ++n) {
      const std::string at = "schedule: decision " + std::to_string(n) + " ";
      const mjf::MpcEvent *e = resolution(r, n);
      const std::int64_t k = snapshot_tick(r, n);
      check(e && e->kind == want[n - 1],
            at + "resolved as " + (e ? mjf::to_string(e->kind) : "nothing") + ", expected " +
                mjf::to_string(want[n - 1]));
      if (!e) continue;
      check(e->handoff == k + lead, at + "hands off off its lead");
      check(k == (n == 1 ? 50 - lead : previous_resolution),
            at + "requested at " + std::to_string(k) + ", not when the previous resolved");
      check(e->delivered == k + o.delay[n - 1], at + "delivered off its declared delay");
      if (e->kind == K::kSwitched)
        check(e->tick == e->handoff && (r.ticks.at(e->tick).flags & mjf::kMpcSwitch),
              at + "did not switch at T");
      if (e->kind == K::kLate) check(e->tick == e->delivered && e->delivered > e->handoff, at + "late off-time");
      previous_resolution = e->tick;
    }
    int stale = 0, exhausted = 0;
    for (const auto &e : r.events) stale += e.kind == K::kStale && e.generation == 3;
    for (const auto &k : r.ticks) exhausted += (k.flags & mjf::kMpcExhausted) != 0;
    check(stale == 1, "schedule: the republished plan was not refused as stale");
    check(exhausted > 0, "schedule: the plan never ran out");
    check(r.status == mjf::MpcStatus::kExhausted, "schedule: did not end exhausted");
    check(r.final.status == mjf::RolloutStatus::kComplete && accepted_as_parent(s, r.final_checkpoint),
          "schedule: the final checkpoint is not a parent");
    report(r, ", \"exhausted_ticks\": " + std::to_string(exhausted));
  }

  // 2. period: the next request no earlier than period after the last.
  {
    mjf::MpcOptions o = base;
    o.period = 30, o.max_ticks = 200;
    const Run r = run("period", s, o, initial, submit60);
    common(r, s, o.faults);
    bool spaced = r.decisions.size() >= 3;
    for (size_t i = 1; i < r.decisions.size(); ++i)
      spaced = spaced && r.decisions[i].tick == r.decisions[i - 1].tick + 30;
    check(spaced, "period: requests are not 30 ticks apart");
    check(r.status == mjf::MpcStatus::kExhausted && r.ticks.size() == 200,
          "period: max_ticks did not end the run after 200 ticks");
    check(r.final.status == mjf::RolloutStatus::kComplete && r.final.steps == 200 &&
              accepted_as_parent(s, r.final_checkpoint),
          "period: the final checkpoint is not complete, or not a parent");
    report(r);
  }

  // 3. The stop fallback: a late decision lets the active plan run out, and the run ends
  // exhausted through a halt, not branchable.
  {
    mjf::MpcOptions o = base;
    o.fallback = mjf::MpcFallback::kStop;
    o.delay = {5, 80};
    const Run r = run("stop fallback", s, o, initial, submit60);
    common(r, s, o.faults);
    check(r.status == mjf::MpcStatus::kExhausted, "stop fallback: did not end exhausted");
    check(r.final.status == mjf::RolloutStatus::kStopForce && !mjf::branchable(r.final.status),
          "stop fallback: the final result is not a halt");
    check(!accepted_as_parent(s, r.final_checkpoint),
          "stop fallback: a kernel accepted the halted checkpoint");
    bool exhausted_tick = false;
    for (const auto &k : r.ticks) exhausted_tick = exhausted_tick || (k.flags & mjf::kMpcExhausted);
    check(!exhausted_tick, "stop fallback: a command was held");
    // Decision 1 switched at T1 (a 60-command plan); decision 2, late, never did: the plan ran
    // out at T1 + 60, and no request was issued whose window passed it.
    const mjf::MpcEvent *e1 = resolution(r, 1);
    check(e1 && e1->kind == K::kSwitched && r.ticks.size() == static_cast<size_t>(e1->tick + 60),
          "stop fallback: did not end where the active plan ran out");
    for (const auto &d : r.decisions)
      check(!e1 || d.decision < 3 || d.handoff <= e1->tick + 60,
            "stop fallback: a request's window passed the active plan");
    report(r);
  }

  // 4. The handoff check: a push between decision 3's request and its handoff.
  {
    mjf::MpcOptions o = base;
    o.max_ticks = 160;
    // Without faults, decision 3 is requested at 30 + 2 x 20 = 70 (each on time at T).
    o.faults.body = s.link7, o.faults.force = {0, 0, 20}, o.faults.from = 71, o.faults.to = 81;
    const Run exact = run("push, exact", s, o, initial, submit60);
    common(exact, s, o.faults);
    check(snapshot_tick(exact, 3) == 70, "push: decision 3 not requested at tick 70");
    const mjf::MpcEvent *e = resolution(exact, 3);
    check(e && e->kind == K::kInvalid && e->q_error > 0,
          "push, exact: the pushed plan was not refused as invalid");
    report(exact);
    o.check.q = 1.0, o.check.dq = 10.0, o.check.contact = false;
    const Run tolerant = run("push, tolerant", s, o, initial, submit60);
    common(tolerant, s, o.faults);
    e = resolution(tolerant, 3);
    check(e && e->kind == K::kSwitched && e->q_error > 0,
          "push, tolerant: the plan within tolerance did not switch");
    report(tolerant);
    o.check = {};
    o.prediction = mjf::MpcPrediction::kNone;
    const Run none = run("push, no prediction", s, o, initial, submit60);
    common(none, s, o.faults);
    e = resolution(none, 3);
    check(e && e->kind == K::kSwitched && e->q_error > 0,
          "push, no prediction: the plan did not switch with its error reported");
    report(none);
  }

  // 4b. The contact flag: a push between decision 3's request and its handoff brings the hand
  // onto a sphere 3 mm below it (from tick 79 on macOS arm64), which the prediction does not
  // touch. The reflex is off, so that the contact does not end the run. With loose joint
  // tolerances, the contact flag alone refuses the plan; without it, the plan switches.
  {
    mjf::SphereTask task;
    task.center = {s.T0[12], s.T0[13], s.T0[14] - task.radius - 0.003};
    Setup sphere;
    make_setup(sphere, mjf::sphere_scene(xml, task), false);  // contact without a reflex
    mjf::MpcOptions o = base;
    o.max_ticks = 120;
    o.faults.body = sphere.link7, o.faults.force = {0, 0, -160};
    o.faults.from = 71, o.faults.to = 90;
    o.check.q = 1.0, o.check.dq = 10.0;
    const std::vector<double> still = plan(sphere, 0, 50);
    const Script hold = [&](Mpc &mpc, const mjf::PlanRequest &q, Run &r) {
      r.plans[q.decision] = plan(sphere, 0, 60);  // the same pose: only the push moves the hand
      mpc.submit(q.decision, r.plans[q.decision].data(), 60);
    };
    const Run flagged = run("contact, checked", sphere, o, still, hold);
    common(flagged, sphere, o.faults);
    const mjf::MpcRecord *d3 = nullptr;
    for (const auto &d : flagged.decisions)
      if (d.decision == 3) d3 = &d;
    const mjf::MpcEvent *e = resolution(flagged, 3);
    const bool touching = flagged.rows.size() > 90 * mjf::kImpedanceTraceWidth &&
                          flagged.rows[89 * mjf::kImpedanceTraceWidth + 11] == 1.0;
    check(touching && d3 && !d3->contact && e && e->kind == K::kInvalid && e->q_error <= 1.0 &&
              e->dq_error <= 10.0,
          "contact, checked: a contact at T that the prediction lacks did not refuse the plan");
    report(flagged);
    o.check.contact = false;
    const Run unflagged = run("contact, unchecked", sphere, o, still, hold);
    common(unflagged, sphere, o.faults);
    e = resolution(unflagged, 3);
    check(e && e->kind == K::kSwitched, "contact, unchecked: the plan did not switch");
    report(unflagged);
    sphere.panda.reset();
    mj_deleteModel(sphere.m);
  }

  // 5. The reflex: the initial commands press the tool 0.3 m into a sphere below it (the
  // impedance's 150 N/m against the reflex's 20 N); the run ends with the robot's status, not
  // branchable. The planner declines.
  {
    mjf::SphereTask task;
    task.center = {s.T0[12], s.T0[13], s.T0[14] - 0.15};
    Setup sphere;
    make_setup(sphere, mjf::sphere_scene(xml, task));
    std::vector<double> press(static_cast<size_t>(1000) * 16);
    for (int i = 0; i < 1000; ++i) {
      double *T = press.data() + 16 * i;
      std::copy(sphere.T0.begin(), sphere.T0.end(), T);
      T[14] -= 0.3 * std::min(1.0, (i + 1) / 500.0);
    }
    mjf::MpcOptions o = base;
    o.max_ticks = 1000;
    const Run r = run("reflex", sphere, o, press,
                      [](Mpc &mpc, const mjf::PlanRequest &q, Run &) { mpc.decline(q.decision); });
    common(r, sphere, o.faults);
    check(r.status == mjf::MpcStatus::kReflex, "reflex: the run did not end in a reflex");
    check(r.final.status == mjf::RolloutStatus::kReflex && r.final.stop_step == 1 &&
              !accepted_as_parent(sphere, r.final_checkpoint),
          "reflex: the final checkpoint is not a reflex, or a kernel accepted it");
    check(!r.ticks.empty() && (r.ticks.back().flags & mjf::kMpcReflex), "reflex: no reflex tick");
    report(r);
    sphere.panda.reset();
    mj_deleteModel(sphere.m);
  }

  // 6. A planner error with stop: the run ends kError at its resolution, branchable.
  {
    mjf::MpcOptions o = base;
    const Run r = run("error", s, o, initial, [&](Mpc &mpc, const mjf::PlanRequest &q, Run &r) {
      if (q.decision == 2)
        mpc.fail(q.decision, "the planner gave up");
      else
        submit_plan(mpc, q, r, s, 60);
    });
    common(r, s, o.faults);
    const mjf::MpcEvent *e = resolution(r, 2);
    check(r.status == mjf::MpcStatus::kError && e && e->kind == K::kError &&
              r.ticks.size() == static_cast<size_t>(e->tick),
          "error: the run did not end kError where the failure resolved");
    check(r.final.status == mjf::RolloutStatus::kComplete, "error: the final result not complete");
    report(r);
  }

  // 7. Restart: a run ended by max_ticks, continued from its final checkpoint with the remaining
  // commands, equals the uninterrupted run bitwise.
  {
    mjf::MpcOptions o = base;
    o.lead = 100, o.max_decisions = 0;
    const std::vector<double> all = plan(s, 5, 300);
    const Script decline = [](Mpc &mpc, const mjf::PlanRequest &q, Run &) { mpc.decline(q.decision); };
    o.max_ticks = 300;
    const Run whole = run("whole", s, o, all, decline);
    common(whole, s, o.faults);
    o.max_ticks = 150;
    const Run first = run("first half", s, o, all, decline);
    common(first, s, o.faults);
    const std::vector<double> rest(all.begin() + 16 * 150, all.end());
    const Run second = run("second half", s, o, rest, decline, &first.final_checkpoint);
    common(second, s, o.faults, &first.final_checkpoint);
    constexpr int Wt = mjf::kImpedanceTraceWidth;
    const bool same = whole.rows.size() == 300 * Wt && second.rows.size() == 150 * Wt &&
                      std::memcmp(whole.rows.data() + 150 * Wt, second.rows.data(),
                                  150 * Wt * sizeof(double)) == 0;
    check(same, "restart: continuing from the final checkpoint differs from the whole run");
    report(second, std::string(", \"continues_bitwise\": ") + (same ? "true" : "false"));
  }

  // 8. submit's refusals, and obsolete answers.
  {
    mjf::MpcOptions o = base;
    o.max_decisions = 2;
    std::vector<std::string> seen;
    const Run r = run("refusals", s, o, initial, [&](Mpc &mpc, const mjf::PlanRequest &q, Run &r) {
      auto refused = [&](const std::vector<double> &p, int n) {
        try {
          mpc.submit(q.decision, p.data(), n);
          return false;
        } catch (const std::invalid_argument &) {
          return true;
        }
      };
      std::vector<double> p = plan(s, q.decision, 61);
      seen.push_back(std::string("empty ") + (refused(p, 0) ? "refused" : "ACCEPTED"));
      seen.push_back(std::string("too long ") + (refused(p, 61) ? "refused" : "ACCEPTED"));
      p[16 * 3 + 12] = std::numeric_limits<double>::quiet_NaN();
      seen.push_back(std::string("non-finite ") + (refused(p, 60) ? "refused" : "ACCEPTED"));
      seen.push_back(std::string("future id ") +
                     mjf::to_string(mpc.decline(q.decision + 1)));
      submit_plan(mpc, q, r, s, 60);
      seen.push_back(std::string("answered twice ") + mjf::to_string(mpc.decline(q.decision)));
    });
    common(r, s, o.faults);
    const std::vector<std::string> want = {"empty refused", "too long refused", "non-finite refused",
                                           "future id obsolete", "answered twice obsolete"};
    bool ok = seen.size() == 2 * want.size();
    for (size_t i = 0; ok && i < seen.size(); ++i) ok = seen[i] == want[i % want.size()];
    check(ok, "refusals: submit did not refuse or answer obsolete as declared");
    check(resolution(r, 1) && resolution(r, 1)->kind == K::kSwitched,
          "refusals: the valid plan after the refusals did not switch");
    report(r, std::string(", \"refusals_as_declared\": ") + (ok ? "true" : "false"));
  }

  // 9. Shutdown without the planner. A planner that takes a request and then never returns
  // (until released) on both clocks: stop() and wait(1.0) end the executor; its later submit
  // and next_request return kEnded.
  for (const mjf::MpcClock clock : {mjf::MpcClock::kDeterministic, mjf::MpcClock::kRealTime}) {
    const std::string name =
        clock == mjf::MpcClock::kRealTime ? "stuck planner, real time" : "stuck planner, deterministic";
    mjf::MpcOptions o = base;
    o.clock = clock;
    o.on_executor_start = [] { g_counting = true; };
    g_allocations = 0;
    auto mpc = std::make_shared<Mpc>(*s.panda, o, s.config);
    std::atomic<bool> got{false}, release{false};
    mjf::SubmitStatus late_submit = mjf::SubmitStatus::kQueued;
    mjf::RequestStatus late_request = mjf::RequestStatus::kReady;
    mpc->start(s.home, initial.data(), 50);
    std::thread planner([mpc, &got, &release, &late_submit, &late_request, &s] {  // a shared handle
      mjf::PlanRequest q;
      while (mpc->next_request(q, 0.05) != mjf::RequestStatus::kReady) {
      }
      got = true;
      while (!release) std::this_thread::sleep_for(std::chrono::milliseconds(1));  // "never"
      const std::vector<double> p = plan(s, q.decision, 60);
      late_submit = mpc->submit(q.decision, p.data(), 60);
      late_request = mpc->next_request(q, 0.05);
    });
    while (!got) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    // Let the executor run on (real time) or reach its wait (deterministic); the checks below
    // hold either way, so nothing depends on this sleep's length.
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    const auto t = Clock::now();
    mpc->stop();
    const bool ended = mpc->wait(1.0);
    const double took = seconds_since(t);
    const std::int64_t allocations = g_allocations.load();
    check(ended, name + ": stop() and wait(1.0) did not end the executor");
    check(mpc->status() == mjf::MpcStatus::kStopped, name + ": not stopped");
    check(mpc->final_result().status == mjf::RolloutStatus::kComplete,
          name + ": the final checkpoint after stop() is not complete");
    check(allocations == 0, name + ": the executor allocated");
    mpc.reset();  // the planner's handle keeps the Mpc
    release = true;
    planner.join();  // its handle goes last: the Mpc is destroyed on the planner's thread
    check(late_submit == mjf::SubmitStatus::kEnded && late_request == mjf::RequestStatus::kEnded,
          name + ": after the end, submit or next_request did not return kEnded");
    std::printf("%-30s stop() to joined: %.1f ms\n", name.c_str(), took * 1e3);
    if (g_report)
      std::fprintf(g_report,
                   ",\n    \"%s\": {\"ended_within_1s\": %s, \"late_submit\": \"%s\", "
                   "\"late_request\": \"%s\", \"executor_allocations\": %lld}",
                   name.c_str(), ended ? "true" : "false", mjf::to_string(late_submit),
                   mjf::to_string(late_request), static_cast<long long>(allocations));
  }

  // 10. Destruction without the planner, ordered by signals, not sleeps: a planner stuck in its
  // own code (holding a request, and nothing of the Mpc's), and one inside next_request. Each
  // signals where it is before destruction begins.
  {
    mjf::MpcOptions o = base;
    o.clock = mjf::MpcClock::kRealTime;
    auto mpc = std::make_unique<Mpc>(*s.panda, o, s.config);
    mpc->start(s.home, initial.data(), 50);
    Mpc *raw = mpc.get();
    std::promise<void> holding, release;
    std::shared_future<void> released = release.get_future().share();
    mjf::PlanRequest q;  // the planner's: it outlives the Mpc
    std::thread stuck([raw, &holding, released, &q] {
      while (raw->next_request(q, 0.05) != mjf::RequestStatus::kReady) {
      }
      holding.set_value();  // from here on it never touches the Mpc
      released.wait();
    });
    holding.get_future().wait();
    auto t = Clock::now();
    mpc.reset();
    const double stuck_took = seconds_since(t);
    release.set_value();
    stuck.join();
    check(stuck_took < 1.0, "destruction with a stuck planner took over 1 s");
    // The request is the caller's copy: still whole after the Mpc is gone.
    mjData *d = mj_makeData(s.m);
    mjf::CartesianImpedance control(*s.panda, s.config);
    control.restore(d, q.predicted);
    const bool request_whole = q.decision == 1 && d->time == q.handoff_time &&
                               q.committed.size() == static_cast<size_t>(16 * lead);
    mj_deleteData(d);
    check(request_whole, "destruction: the planner's request is not whole after the Mpc is gone");

    // Inside next_request: the hook runs once the call is counted in progress and waiting. It
    // signals, then stays inside the call for 20 ms after destruction begins. The destructor must
    // return only after the call has left: one that did not wait would return first, and free what
    // the call still reads (ASan reports the use). With a correct destructor the check holds for
    // any duration; the 20 ms only makes a wrong one lose the race.
    std::promise<void> inside;
    std::atomic<bool> armed{false}, destroying{false};
    std::atomic<std::int64_t> left{0};
    o.faults.on_request_wait = [&inside, &armed, &destroying, &left] {
      if (!armed.exchange(false)) return;
      inside.set_value();
      while (!destroying.load()) std::this_thread::yield();
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      left = Clock::now().time_since_epoch().count();
    };
    mpc = std::make_unique<Mpc>(*s.panda, o, s.config);
    mpc->start(s.home, initial.data(), 50);
    raw = mpc.get();
    mjf::RequestStatus last = mjf::RequestStatus::kReady;
    std::thread waiting([raw, &armed, &last] {
      mjf::PlanRequest r;
      while (raw->next_request(r, 0.05) != mjf::RequestStatus::kReady) {
      }
      armed = true;
      last = raw->next_request(r, 30.0);  // decision 1 unanswered: nothing comes until the end
    });
    inside.get_future().wait();
    destroying = true;
    t = Clock::now();
    mpc.reset();
    const std::int64_t destroyed = Clock::now().time_since_epoch().count();
    const double waiting_took = seconds_since(t);
    waiting.join();
    const bool waited = left.load() > 0 && destroyed >= left.load();
    check(waiting_took < 1.0 && last == mjf::RequestStatus::kEnded,
          "destruction during next_request did not end it with kEnded within 1 s");
    check(waited, "destruction returned before the next_request in progress left");
    std::printf("%-30s %.1f ms with a stuck planner, %.1f ms during next_request\n",
                "destruction:", stuck_took * 1e3, waiting_took * 1e3);
    if (g_report)
      std::fprintf(g_report,
                   ",\n    \"destruction\": {\"stuck_within_1s\": %s, \"request_whole\": %s, "
                   "\"next_request\": \"%s\", \"next_request_within_1s\": %s, "
                   "\"waited_for_the_call\": %s}",
                   stuck_took < 1.0 ? "true" : "false", request_whole ? "true" : "false",
                   mjf::to_string(last), waiting_took < 1.0 ? "true" : "false",
                   waited ? "true" : "false");
  }

  // 10b. Shutdown during a prediction, ordered by signals: decision 1's prediction stops inside
  // its period j (mid-way, then the last), the test stops the run and waits for the executor to
  // end, then lets the prediction go on. next_request must return kEnded at once: no further
  // period predicted, and no request returned.
  for (const int j_hold : {lead / 2, lead - 1}) {
    const std::string name = "shutdown in the prediction, period " + std::to_string(j_hold);
    mjf::MpcOptions o = base;
    std::promise<void> holding, release;
    std::shared_future<void> released = release.get_future().share();
    std::atomic<int> after{0};
    std::atomic<bool> held{false};
    o.faults.on_prediction_step = [&, j_hold, released](std::int64_t n, int j) {
      if (held) ++after;  // a period predicted after the release
      if (n != 1 || j != j_hold || held) return;
      held = true;
      holding.set_value();
      released.wait();
    };
    Mpc mpc(*s.panda, o, s.config);
    mpc.start(s.home, initial.data(), 50);
    mjf::RequestStatus got = mjf::RequestStatus::kTimeout;
    double took = -1;
    Clock::time_point freed;
    std::thread planner([&] {
      mjf::PlanRequest q;
      got = mpc.next_request(q, 30.0);
      took = seconds_since(freed);
    });
    holding.get_future().wait();
    mpc.stop();
    const bool ended = mpc.wait(1.0);
    freed = Clock::now();
    release.set_value();
    planner.join();
    const bool ok = ended && got == mjf::RequestStatus::kEnded && after == 0 && took < 1.0;
    check(ok, name + ": next_request did not return kEnded at once (" + mjf::to_string(got) +
                  ", " + std::to_string(after.load()) + " periods after the release)");
    if (g_report)
      std::fprintf(g_report,
                   ",\n    \"%s\": {\"next_request\": \"%s\", \"periods_after_release\": %d, "
                   "\"within_1s\": %s}",
                   name.c_str(), mjf::to_string(got), after.load(), took < 1.0 ? "true" : "false");
  }

  // 11. The deterministic wait's bound: a planner that never answers ends the run kTimeout.
  {
    mjf::MpcOptions o = base;
    o.deterministic_timeout_s = 0.2;
    const auto t = Clock::now();
    const Run r = run("timeout", s, o, initial, [&](Mpc &mpc, const mjf::PlanRequest &, Run &) {
      while (mpc.status() == mjf::MpcStatus::kRunning && seconds_since(t) < 5.0)  // "never"
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    });
    check(r.status == mjf::MpcStatus::kTimeout && seconds_since(t) < 5.0,
          "timeout: the deterministic wait did not end the run kTimeout");
    check(r.ticks.size() == static_cast<size_t>(50 - lead + 5),
          "timeout: the run did not end at the delivery tick");
    common(r, s, o.faults);
    report(r);
  }

  // 11b. A stop that arrives while the executor waits for tick 60 (planted after its first stop
  // check, before the real-time clock's wait): no command is applied after it, on both clocks.
  for (const mjf::MpcClock clock : {mjf::MpcClock::kDeterministic, mjf::MpcClock::kRealTime}) {
    const bool rt = clock == mjf::MpcClock::kRealTime;
    mjf::MpcOptions o = base;
    o.clock = clock;
    o.faults.stop_in_wait = 60;
    const Run r = run(rt ? "stop in the wait, real time" : "stop in the wait, deterministic", s, o,
                      initial, [](Mpc &mpc, const mjf::PlanRequest &q, Run &) { mpc.decline(q.decision); });
    common(r, s, o.faults);
    const bool ok = r.status == mjf::MpcStatus::kStopped && r.ticks.size() == 60 &&
                    r.final.periods == 60 && r.final.status == mjf::RolloutStatus::kComplete;
    check(ok, r.name + ": a command was applied after the stop, or the run did not end stopped");
    if (g_report)  // no events: on the real-time clock they depend on the planner's timing
      std::fprintf(g_report,
                   ",\n    \"%s\": {\"status\": \"%s\", \"ticks\": %zu, \"periods\": %d, "
                   "\"executor_allocations\": %lld}",
                   r.name.c_str(), mjf::to_string(r.status), r.ticks.size(), r.final.periods,
                   static_cast<long long>(r.allocations));
  }

  // 12b. A busy answer is a transaction. Decisions 2 (a submission) and 3 (a decline) find every
  // plan slot taken on their first answer (a planted fault): kBusy, then the same answer retried
  // is queued. The run equals one without the fault, tick for tick, with one record per decision.
  {
    mjf::MpcOptions o = base;
    o.max_decisions = 4;
    std::vector<std::string> answers;
    const auto busy_script = [&](Mpc &mpc, const mjf::PlanRequest &q, Run &r) {
      const std::vector<double> p = plan(s, q.decision, 60);
      auto answer = [&] {
        return q.decision == 3 ? mpc.decline(q.decision) : mpc.submit(q.decision, p.data(), 60);
      };
      if (q.decision != 3) r.plans[q.decision] = p;
      std::string a = std::to_string(q.decision) + ":" + mjf::to_string(answer());
      if (a.ends_with("busy")) a += std::string(" then ") + mjf::to_string(answer());
      answers.push_back(a);
    };
    const Run plain = run("busy, baseline", s, o, initial, busy_script);
    common(plain, s, o.faults);
    const std::vector<std::string> plain_answers = answers;
    answers.clear();
    o.faults.full_slots = {2, 3};
    const Run busy = run("busy, retried", s, o, initial, busy_script);
    common(busy, s, o.faults);
    const std::vector<std::string> want = {"1:queued", "2:busy then queued", "3:busy then queued",
                                           "4:queued"};
    check(answers == want, "busy: a busy answer was not retried successfully");
    check(plain_answers.size() == 4 && plain_answers[1] == "2:queued",
          "busy: the baseline's answers were not all queued");
    bool same = busy.ticks.size() == plain.ticks.size() && busy.rows.size() == plain.rows.size() &&
                std::memcmp(busy.rows.data(), plain.rows.data(),
                            busy.rows.size() * sizeof(double)) == 0 &&
                busy.events.size() == plain.events.size() &&
                busy.decisions.size() == plain.decisions.size() && busy.status == plain.status;
    for (size_t i = 0; same && i < busy.ticks.size(); ++i)
      same = busy.ticks[i].decision == plain.ticks[i].decision &&
             busy.ticks[i].index == plain.ticks[i].index &&
             busy.ticks[i].flags == plain.ticks[i].flags;
    for (size_t i = 0; same && i < busy.events.size(); ++i)
      same = busy.events[i].kind == plain.events[i].kind &&
             busy.events[i].generation == plain.events[i].generation &&
             busy.events[i].tick == plain.events[i].tick &&
             busy.events[i].delivered == plain.events[i].delivered &&
             busy.events[i].q_error == plain.events[i].q_error &&
             busy.events[i].dq_error == plain.events[i].dq_error;
    for (size_t i = 0; same && i < busy.decisions.size(); ++i) {
      const mjf::MpcRecord &a = busy.decisions[i], &b = plain.decisions[i];
      same = a.decision == static_cast<std::int64_t>(i + 1) && a.decision == b.decision &&
             a.tick == b.tick && a.handoff == b.handoff && a.answer == b.answer &&
             a.length == b.length && a.q == b.q && a.dq == b.dq;
    }
    check(same, "busy: the retried run differs from the run without the fault");
    std::string listed;
    for (const auto &a : answers) listed += (listed.empty() ? "" : ", ") + a;
    report(busy, ", \"answers\": \"" + listed + "\", \"equals_baseline\": " +
                     (same ? "true" : "false"));
  }

  // 12. A request's two times, from a parent at a nonzero simulated time: observed_time is the
  // executor's data.time at the start of tick k and handoff_time its data.time at the start of
  // tick T, bitwise, which is also the prediction's; they differ by lead periods; both carry the
  // parent's time, and elapsed time is the final checkpoint's time minus the parent's.
  {
    constexpr double t0 = 7.25;
    constexpr int Wt = mjf::kImpedanceTraceWidth;
    mjData *d = mj_makeData(s.m);
    mjf::CartesianImpedance control(*s.panda, s.config);
    control.restore(d, s.home);
    d->time = t0;
    const mjf::Checkpoint later = control.capture(d);
    auto time_of = [&](const mjf::Checkpoint &c) {
      control.restore(d, c);
      return d->time;
    };
    struct Times {
      std::int64_t tick, handoff;
      double observed, handoff_time, start, predicted;
    };
    std::vector<Times> times;
    mjf::MpcOptions o = base;
    o.max_ticks = 200;
    const Run r = run(
        "nonzero time", s, o, initial,
        [&](Mpc &mpc, const mjf::PlanRequest &q, Run &r) {
          times.push_back({q.tick, q.handoff, q.observed_time, q.handoff_time, q.start.time,
                           time_of(q.predicted)});
          submit_plan(mpc, q, r, s, 60);
        },
        &later);
    common(r, s, o.faults, &later);
    // The executor's data.time at the start of tick t: the parent's at 0, else the time after
    // tick t - 1's physics step, which its row records.
    auto at = [&](std::int64_t t) { return t == 0 ? t0 : r.rows[(t - 1) * Wt]; };
    const double dt = s.m->opt.timestep;
    bool ok = times.size() >= 3;
    for (const Times &t : times) {
      ok = ok && t.observed == at(t.tick) && t.observed > t0 && t.handoff == t.tick + lead &&
           t.handoff_time == t.start && t.handoff_time == t.predicted &&
           std::abs(t.handoff_time - t.observed - lead * dt) < 1e-9;
      if (t.handoff <= static_cast<std::int64_t>(r.ticks.size()))
        ok = ok && t.handoff_time == at(t.handoff);
    }
    const double elapsed = time_of(r.final_checkpoint) - t0;
    check(ok, "nonzero time: a request's observed_time or handoff_time is not the executor's");
    check(std::abs(elapsed - r.final.steps * dt) < 1e-9,
          "nonzero time: elapsed time is not steps x timestep");
    mj_deleteData(d);
    char extra[256] = "";
    if (!times.empty())
      std::snprintf(extra, sizeof extra,
                    ", \"requests\": %zu, \"times_as_declared\": %s, \"first\": {\"tick\": %lld, "
                    "\"observed_time\": %.17g, \"handoff\": %lld, \"handoff_time\": %.17g}",
                    times.size(), ok ? "true" : "false", static_cast<long long>(times[0].tick),
                    times[0].observed, static_cast<long long>(times[0].handoff),
                    times[0].handoff_time);
    report(r, extra);
  }

  // 13. Run termination: the application's Terminate on the executor.
  // 13a. Each tick's StepView names the active decision, and a stop at tick 149 ends the run
  // terminated with its code after 150 ticks: judge at the period boundary, branchable, and a
  // restart from it with the remaining commands continues bitwise as the run without the stop.
  {
    std::vector<std::int64_t> ids(400, -1);
    mjf::MpcOptions o = base;
    o.max_decisions = 0;
    const AtTick at149(149, 4, &ids);
    o.terminate = &at149;
    const Run r = run("terminate, at tick 149", s, o, initial, submit60);
    common(r, s, o.faults);
    bool named = r.ticks.size() == 150;
    for (size_t i = 0; named && i < r.ticks.size(); ++i) named = ids[i] == r.ticks[i].decision;
    check(named, "terminate: a StepView's id is not the tick's active decision");
    check(r.status == mjf::MpcStatus::kTerminated && r.ticks.size() == 150 &&
              r.final.status == mjf::RolloutStatus::kJudge && r.final.reason == 4 &&
              r.final.stop_step == 1 && r.final.periods == 150 && r.final.steps == 150 &&
              accepted_as_parent(s, r.final_checkpoint),
          "terminate: the run did not end terminated after tick 149, judge and a parent");
    // The restart, on the decline planner (one plan: the initial commands).
    mjf::MpcOptions w = base;
    w.lead = 100, w.max_decisions = 0;
    const std::vector<double> all = plan(s, 5, 300);
    const Script decline = [](Mpc &mpc, const mjf::PlanRequest &q, Run &) { mpc.decline(q.decision); };
    w.max_ticks = 300;
    const Run whole = run("terminate, whole", s, w, all, decline);
    common(whole, s, w.faults);
    w.max_ticks = 0;
    w.terminate = &at149;
    const Run first = run("terminate, first part", s, w, all, decline);
    common(first, s, w.faults);
    w.terminate = nullptr, w.max_ticks = 150;
    const std::vector<double> rest(all.begin() + 16 * 150, all.end());
    const Run second = run("terminate, continued", s, w, rest, decline, &first.final_checkpoint);
    common(second, s, w.faults, &first.final_checkpoint);
    constexpr int Wt = mjf::kImpedanceTraceWidth;
    const bool same = first.status == mjf::MpcStatus::kTerminated && first.ticks.size() == 150 &&
                      whole.rows.size() == 300 * Wt && second.rows.size() == 150 * Wt &&
                      std::memcmp(whole.rows.data() + 150 * Wt, second.rows.data(),
                                  150 * Wt * sizeof(double)) == 0;
    check(same, "terminate: continuing from the judge checkpoint differs from the whole run");
    report(r, std::string(", \"reason\": ") + std::to_string(r.final.reason) +
                  ", \"ids_are_decisions\": " + (named ? "true" : "false") +
                  ", \"continues_bitwise\": " + (same ? "true" : "false"));
  }

  // 13b. NearStop: the initial commands move the tool 2 cm along x; the run ends at the first tick
  // whose row (the control's forward kinematics after the step) is within 3 mm of the point 1 cm
  // along.
  {
    std::vector<double> move(static_cast<size_t>(400) * 16);
    for (int i = 0; i < 400; ++i) {
      double *T = move.data() + 16 * i;
      std::copy(s.T0.begin(), s.T0.end(), T);
      T[12] += 0.02 * std::min(1.0, (i + 1) / 200.0);
    }
    const std::array<double, 3> point{s.T0[12] + 0.01, s.T0[13], s.T0[14]};
    const mjf::NearStop near(*s.panda, s.config.F_T_NE, s.config.NE_T_EE, point, 0.003, 2);
    mjf::MpcOptions o = base;
    o.max_ticks = 400;
    o.terminate = &near;
    const Run r = run("stop_near", s, o, move,
                      [](Mpc &mpc, const mjf::PlanRequest &q, Run &) { mpc.decline(q.decision); });
    common(r, s, o.faults);
    constexpr int Wt = mjf::kImpedanceTraceWidth;
    auto within = [&](size_t i) {
      const double *p = r.rows.data() + i * Wt + 8;
      const double d[3] = {p[0] - point[0], p[1] - point[1], p[2] - point[2]};
      return std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) <= 0.003;
    };
    bool first = !r.ticks.empty() && r.ticks.size() < 400 && within(r.ticks.size() - 1);
    for (size_t i = 0; first && i + 1 < r.ticks.size(); ++i) first = !within(i);
    check(r.status == mjf::MpcStatus::kTerminated && r.final.reason == 2 && first,
          "stop_near: the run did not end at the first tick within the radius");
    report(r, std::string(", \"reason\": ") + std::to_string(r.final.reason) +
                  ", \"first_within\": " + (first ? "true" : "false"));
    // Refused at start for another model, before the run starts.
    mjf::SphereTask task;
    Setup other;
    make_setup(other, mjf::sphere_scene(xml, task));
    const mjf::NearStop foreign(*other.panda, s.config.F_T_NE, s.config.NE_T_EE, point, 0.005);
    o.terminate = &foreign;
    Mpc mpc(*s.panda, o, s.config);
    bool refused = false;
    try {
      mpc.start(s.home, move.data(), 400);
    } catch (const std::invalid_argument &) {
      refused = true;
    }
    check(refused && mpc.status() == mjf::MpcStatus::kIdle,
          "stop_near: a callback of another model was not refused at start");
    if (g_report)
      std::fprintf(g_report, ",\n    \"terminate of another model\": {\"refused\": %s}",
                   refused ? "true" : "false");
    other.panda.reset();
    mj_deleteModel(other.m);
  }

  // 13c. Precedence: the reflex run of 5, with a Terminate at the reflex's own tick (the robot's
  // status wins) and at the tick before (terminated, judge).
  {
    mjf::SphereTask task;
    task.center = {s.T0[12], s.T0[13], s.T0[14] - 0.15};
    Setup sphere;
    make_setup(sphere, mjf::sphere_scene(xml, task));
    std::vector<double> press(static_cast<size_t>(1000) * 16);
    for (int i = 0; i < 1000; ++i) {
      double *T = press.data() + 16 * i;
      std::copy(sphere.T0.begin(), sphere.T0.end(), T);
      T[14] -= 0.3 * std::min(1.0, (i + 1) / 500.0);
    }
    mjf::MpcOptions o = base;
    o.max_ticks = 1000;
    const Script decline = [](Mpc &mpc, const mjf::PlanRequest &q, Run &) { mpc.decline(q.decision); };
    const Run plain = run("precedence, reflex alone", sphere, o, press, decline);
    const std::int64_t reflex = plain.ticks.empty() ? -1 : plain.ticks.back().tick;
    const AtTick same_step(reflex, 5), before(reflex - 1, 5);
    o.terminate = &same_step;
    const Run both = run("precedence, same step", sphere, o, press, decline);
    common(both, sphere, o.faults);
    check(plain.status == mjf::MpcStatus::kReflex && both.status == mjf::MpcStatus::kReflex &&
              both.reason == 0 && both.final.status == mjf::RolloutStatus::kReflex &&
              both.ticks.size() == plain.ticks.size(),
          "precedence: a Terminate at the reflex's step overrode the reflex");
    report(both);
    o.terminate = &before;
    const Run earlier = run("precedence, the step before", sphere, o, press, decline);
    common(earlier, sphere, o.faults);
    check(earlier.status == mjf::MpcStatus::kTerminated && earlier.final.reason == 5 &&
              earlier.final.status == mjf::RolloutStatus::kJudge &&
              earlier.ticks.size() == plain.ticks.size() - 1,
          "precedence: a Terminate the step before the reflex did not end the run terminated");
    report(earlier);
    sphere.panda.reset();
    mj_deleteModel(sphere.m);
  }

  if (g_report) {
    std::fprintf(g_report, "\n  },\n  \"failures\": %d\n}\n", failures);
    std::fclose(g_report);
  }
  mj_deleteModel(s.m);
  std::printf("%s\n", failures ? "FAILED" : "all checks passed");
  return failures ? 1 : 0;
}
