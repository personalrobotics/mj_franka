// Planning while the arm moves (docs/mpc.md, issue #52): SphereMpc's handoff rules under the
// deterministic clock, checked tick by tick.
//
//   mpc_handoff [--realtime] [--out log.json] [<panda.xml>]
//
// Runs of #38's sphere reach with the deterministic clock (planner delays declared in ticks, so
// the result does not depend on the host's speed):
//   nominal    every decision on time.
//   schedule   decisions on time, exactly at T, one tick late, and three late in a row (the plan
//              that switched runs out of targets and its last one is held); one decision is
//              followed by a republished copy of the previous plan (a stale generation).
//   stale      every decision on time, branched at the snapshot's state as if it were T's (no
//              prediction): the state error at T is reported, not judged.
//   perturbed  a 20 N push on link7 of the executor's arm alone between one decision's snapshot
//              and its handoff: that plan must be refused (invalid).
// With --realtime, the nominal run also runs on the wall clock under the same checks (its timing
// is the host's: not part of the log's repeatable content).
//
// Declared checks (exit 1 on any failure):
//   - every tick applies exactly one target: ticks are consecutive, and the plan's index advances
//     by one, or restarts at 0 on a switch; a plan's targets run out only after its horizon, and
//     then its last target is held;
//   - each decision's snapshot is taken at the tick the previous one was resolved, and its
//     handoff is lead ticks later;
//   - a plan switches exactly at its handoff tick when it arrived by then, and never when late,
//     stale or invalid;
//   - each switched plan's prediction equals the executor's state at T exactly (q, dq), and its
//     executed ticks equal the winner's rollout trace bitwise (time, q, tool, contact, load);
//   - in the nominal run, contact begins between a snapshot and its handoff at least once, and
//     is predicted;
//   - the executor thread allocates nothing.
// The log's "digest" hashes every tick's deterministic fields; two runs on one host must match.
#include <mj_franka/mpc.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>
#include <string>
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

struct Run {
  std::string name;
  mjf::MpcStatus status;
  std::vector<mjf::MpcTick> ticks;
  std::vector<mjf::MpcEvent> events;
  std::vector<mjf::MpcDecision> decisions;
  std::int64_t allocations = 0, dropped = 0;
};

Run run(const char *name, const mjf::PandaModel &panda, mjf::MpcConfig config) {
  config.on_executor_start = [] { g_counting = true; };
  g_allocations = 0;
  mjf::SphereMpc mpc(panda, config);
  mpc.start();
  Run r{name, mjf::MpcStatus::kRunning};
  auto drain = [&] {  // the logs are bounded: copy them out while the run goes on
    for (auto &x : mpc.ticks()) r.ticks.push_back(x);
    for (auto &x : mpc.events()) r.events.push_back(x);
    for (auto &x : mpc.decisions()) r.decisions.push_back(std::move(x));
  };
  while (!mpc.wait(0.05)) drain();
  drain();
  r.status = mpc.status();
  r.allocations = g_allocations.load();
  r.dropped = mpc.dropped_ticks() + mpc.dropped_events() + mpc.dropped_decisions();
  return r;
}

std::uint64_t fnv(std::uint64_t h, const void *p, size_t n) {
  const auto *b = static_cast<const unsigned char *>(p);
  for (size_t i = 0; i < n; ++i) h = (h ^ b[i]) * 1099511628211ull;
  return h;
}

std::uint64_t digest(const Run &r) {
  std::uint64_t h = 1469598103934665603ull;
  for (const mjf::MpcTick &k : r.ticks) {  // everything but the wall time
    h = fnv(h, &k.tick, sizeof k.tick);
    h = fnv(h, &k.generation, sizeof k.generation);
    h = fnv(h, &k.index, sizeof k.index);
    h = fnv(h, &k.flags, sizeof k.flags);
    h = fnv(h, k.target.data(), sizeof k.target);
    h = fnv(h, k.row.data(), sizeof k.row);
  }
  return h;
}

int failures = 0;
void check(bool ok, const std::string &what) {
  if (!ok) {
    ++failures;
    std::fprintf(stderr, "FAIL %s\n", what.c_str());
  }
}

const mjf::MpcDecision *decision(const Run &r, std::int64_t generation) {
  for (const auto &d : r.decisions)
    if (d.generation == generation) return &d;
  return nullptr;
}

// The declared per-tick and per-plan checks, common to every run. expected: per decision, the
// event the schedule implies (switched, late, invalid), or -1 to skip.
struct Summary {
  int switched = 0, late = 0, stale = 0, invalid = 0, exhausted_ticks = 0, onsets = 0;
  double max_q_error = 0, max_dq_error = 0;
};

Summary verify(const Run &r, const mjf::MpcConfig &c, const std::vector<int> &expected) {
  const std::string n = r.name + ": ";
  Summary s;
  const int H = c.task.horizon;
  check(r.allocations == 0, n + "the executor allocated " + std::to_string(r.allocations));
  check(r.dropped == 0, n + "a log dropped entries");
  check(!r.ticks.empty(), n + "no ticks");
  // Ticks: consecutive; one target each; the index advances by one or restarts on a switch; once
  // a plan's targets run out (at index H), its last target is held.
  for (size_t i = 0; i < r.ticks.size(); ++i) {
    const mjf::MpcTick &k = r.ticks[i];
    check(k.tick == static_cast<std::int64_t>(i), n + "tick " + std::to_string(i) + " missing");
    if (i == 0) continue;
    const mjf::MpcTick &p = r.ticks[i - 1];
    if (k.flags & mjf::kMpcSwitch)
      check(k.index == 0 && k.generation > p.generation, n + "switch at " + std::to_string(i));
    else
      check(k.index == p.index + 1 && k.generation == p.generation,
            n + "index or plan changed without a switch at " + std::to_string(i));
    if (k.flags & mjf::kMpcExhausted) {
      ++s.exhausted_ticks;
      if (p.flags & mjf::kMpcExhausted)
        check(std::memcmp(k.target.data(), p.target.data(), sizeof k.target) == 0,
              n + "exhausted target not held at " + std::to_string(i));
      else
        check(k.index == H, n + "targets ran out before the horizon at " + std::to_string(i));
    }
  }
  // Decisions follow each other: each snapshot is taken at the tick the previous decision was
  // resolved (switched, refused, or without a winner), and hands off lead ticks later.
  std::vector<std::int64_t> resolved;  // per generation (1-based), the tick
  for (const mjf::MpcEvent &e : r.events)
    if (e.kind != mjf::MpcEventKind::kStale) {
      if (resolved.size() < static_cast<size_t>(e.generation))
        resolved.resize(static_cast<size_t>(e.generation), -1);
      resolved[e.generation - 1] = e.tick;
    }
  for (size_t i = 0; i < r.decisions.size(); ++i) {
    const mjf::MpcDecision &d = r.decisions[i];
    const std::string at = n + "decision " + std::to_string(d.generation) + " ";
    check(d.handoff == d.snapshot + c.timing.lead, at + "hands off off its lead");
    if (i == 0)
      check(d.snapshot == 3500 - c.timing.lead, at + "not lead ticks before the approach ends");
    else if (static_cast<size_t>(d.generation - 1) <= resolved.size())
      check(d.snapshot == resolved[d.generation - 2],
            at + "snapshot not at the tick the previous decision resolved");
  }
  // Events: on the schedule.
  for (const mjf::MpcEvent &e : r.events) {
    const int d = static_cast<int>(e.generation) - 1;  // the decision
    const std::string at = n + "generation " + std::to_string(e.generation) + " ";
    switch (e.kind) {
      case mjf::MpcEventKind::kSwitched: {
        ++s.switched;
        check(e.tick == e.handoff && e.delivered <= e.handoff, at + "switched off-time");
        check((e.q_error == 0 && e.dq_error == 0) || c.stale, at + "prediction differs at T");
        s.max_q_error = std::max(s.max_q_error, e.q_error);
        s.max_dq_error = std::max(s.max_dq_error, e.dq_error);
        const auto &k = r.ticks.at(e.tick);
        check((k.flags & mjf::kMpcSwitch) && k.generation == e.generation, at + "no switch tick");
        // The executed ticks equal the winner's rollout trace (up to an injected push, which
        // changes the executed ticks alone).
        const mjf::MpcDecision *dc = decision(r, e.generation);
        check(dc != nullptr, at + "no decision record");
        if (!dc) break;
        const std::int64_t until = c.perturb_from >= 0 ? c.perturb_from : INT64_MAX;
        int m = 0;
        bool same = true;
        for (std::int64_t i = e.tick; i < static_cast<std::int64_t>(r.ticks.size()) &&
                                      r.ticks[i].generation == e.generation && m < H && i < until;
             ++i, ++m)
          same = same && std::memcmp(r.ticks[i].row.data(),
                                     dc->winner_trace.data() + m * mjf::kImpedanceTraceWidth,
                                     sizeof r.ticks[i].row) == 0;
        if (!c.stale && e.tick < until)
          check(same && m > 0, at + "executed ticks differ from the winner's trace");
        // Contact onset between the snapshot and the handoff, predicted.
        if (dc->contact && dc->snapshot > 0 && r.ticks.at(dc->snapshot - 1).row[11] == 0.0)
          ++s.onsets;
        break;
      }
      case mjf::MpcEventKind::kLate:
        ++s.late;
        check(e.delivered > e.handoff && e.tick == e.delivered, at + "refused as late but on time");
        break;
      case mjf::MpcEventKind::kStale:
        ++s.stale;
        break;
      case mjf::MpcEventKind::kInvalid:
        ++s.invalid;
        check(e.tick == e.handoff && !(r.ticks.at(e.handoff).flags & mjf::kMpcSwitch),
              at + "invalid but switched");
        break;
      default:
        break;
    }
    if (e.kind != mjf::MpcEventKind::kStale && d < static_cast<int>(expected.size()) &&
        expected[d] >= 0)
      check(static_cast<int>(e.kind) == expected[d],
            at + "was " + mjf::to_string(e.kind) + ", expected " +
                mjf::to_string(static_cast<mjf::MpcEventKind>(expected[d])));
  }
  return s;
}

void write_run(FILE *f, const Run &r, const Summary &s, const mjf::SphereMpc *) {
  std::fprintf(f, "  \"%s\": {\"status\": \"%s\", \"ticks\": %zu, \"digest\": \"%016llx\",\n",
               r.name.c_str(), mjf::to_string(r.status), r.ticks.size(),
               static_cast<unsigned long long>(digest(r)));
  std::fprintf(f,
               "    \"switched\": %d, \"late\": %d, \"stale\": %d, \"invalid\": %d, "
               "\"exhausted_ticks\": %d, \"contact_onsets\": %d, \"executor_allocations\": %lld,\n",
               s.switched, s.late, s.stale, s.invalid, s.exhausted_ticks, s.onsets,
               static_cast<long long>(r.allocations));
  const auto &last = r.ticks.back().row;
  std::fprintf(f, "    \"final_tool\": [%.17g, %.17g, %.17g],\n", last[8], last[9], last[10]);
  std::fprintf(f, "    \"events\": [");
  for (size_t i = 0; i < r.events.size(); ++i) {
    const auto &e = r.events[i];
    std::fprintf(f,
                 "%s\n      {\"kind\": \"%s\", \"generation\": %lld, \"tick\": %lld, "
                 "\"handoff\": %lld, \"delivered\": %lld, \"q_error\": %.17g, \"dq_error\": %.17g}",
                 i ? "," : "", mjf::to_string(e.kind), static_cast<long long>(e.generation),
                 static_cast<long long>(e.tick), static_cast<long long>(e.handoff),
                 static_cast<long long>(e.delivered), e.q_error, e.dq_error);
  }
  std::fprintf(f, "],\n    \"decisions\": [");
  for (size_t i = 0; i < r.decisions.size(); ++i) {
    const auto &d = r.decisions[i];
    std::fprintf(f,
                 "%s\n      {\"generation\": %lld, \"snapshot\": %lld, \"handoff\": %lld, "
                 "\"delivered\": %lld, \"winner\": %d, \"contact\": %s, \"reference\": "
                 "[%.17g, %.17g, %.17g], \"behavior\": [",
                 i ? "," : "", static_cast<long long>(d.generation),
                 static_cast<long long>(d.snapshot), static_cast<long long>(d.handoff),
                 static_cast<long long>(d.delivered), d.winner, d.contact ? "true" : "false",
                 d.reference[0], d.reference[1], d.reference[2]);
    for (size_t c = 0; c < d.behavior.size(); ++c)
      std::fprintf(f, "%s%d", c ? ", " : "", d.behavior[c]);
    std::fprintf(f, "], \"rejected\": [");
    for (size_t c = 0; c < d.rejected.size(); ++c)
      std::fprintf(f, "%s%d", c ? ", " : "", d.rejected[c]);
    std::fprintf(f, "], \"score\": [");
    for (size_t c = 0; c < d.score.size(); ++c)
      std::fprintf(f, "%s%.17g", c ? ", " : "", d.score[c]);
    std::fprintf(f, "]}");
  }
  std::fprintf(f, "]}");
}

}  // namespace

int main(int argc, char **argv) {
  const char *out = nullptr, *xml = MJF_PANDA_XML;
  bool realtime = false;
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--out") == 0 && i + 1 < argc)
      out = argv[++i];
    else if (std::strcmp(argv[i], "--realtime") == 0)
      realtime = true;
    else if (argv[i][0] == '-') {
      std::fprintf(stderr, "usage: mpc_handoff [--realtime] [--out log.json] [<panda.xml>]\n");
      return 2;
    } else
      xml = argv[i];
  }
  mjf::MpcConfig base;
  mjModel *m = mjf::sphere_scene(xml, base.task);
  const mjf::PandaModel panda(m, mjf::PandaConfig::panda());
  const int lead = base.timing.lead;
  using K = mjf::MpcEventKind;
  const int sw = static_cast<int>(K::kSwitched), late = static_cast<int>(K::kLate),
            invalid = static_cast<int>(K::kInvalid);

  // Every decision on time (the deterministic clock's default delay, 40 ticks).
  const Run nominal = run("nominal", panda, base);
  const Summary sn = verify(nominal, base, {});
  check(nominal.status == mjf::MpcStatus::kReached, "nominal: the goal not reached");
  int due = 0;  // decisions whose handoff came before the run ended (at the goal)
  for (const auto &d : nominal.decisions)
    due += d.handoff < static_cast<std::int64_t>(nominal.ticks.size());
  check(sn.switched == due && due + 1 >= static_cast<int>(nominal.decisions.size()) &&
            sn.late == 0 && sn.invalid == 0,
        "nominal: every decision handed off before the end must switch");
  check(sn.onsets >= 1, "nominal: no contact began between a snapshot and its handoff");

  // The schedule: per decision, its delay in ticks after the snapshot. On time, exactly at T,
  // one tick late, on time (then a republished older plan), then three plans late by 1200 ticks
  // each: the plan that switched runs out of targets (its horizon) before the next one arrives.
  mjf::MpcConfig schedule = base;
  schedule.delay = {40, lead, lead + 1, 40, 1200, 1200, 1200, 40};
  schedule.republish_stale_after = {3};
  const Run a = run("schedule", panda, schedule);
  const Summary sa = verify(a, schedule, {sw, sw, late, sw, late, late, late, sw});
  check(sa.late == 4 && sa.stale == 1, "schedule: 4 late and 1 stale plan expected");
  check(sa.exhausted_ticks > 0, "schedule: the committed targets never ran out");

  // A repeat must be identical.
  const Run a2 = run("schedule (repeat)", panda, schedule);
  check(digest(a) == digest(a2), "schedule: a repeat differs");

  mjf::MpcConfig stale = base;
  stale.stale = true;
  const Run b = run("stale", panda, stale);
  const Summary sb = verify(b, stale, {});

  // A push on the executor's arm alone, after decision 3's snapshot (the nominal run's) and
  // before its handoff.
  mjf::MpcConfig perturbed = base;
  perturbed.perturb_force = {0, 0, 20};
  perturbed.perturb_from = nominal.decisions.size() > 2 ? nominal.decisions[2].snapshot + 1 : 0;
  perturbed.perturb_to = perturbed.perturb_from + 50;
  const Run cc = run("perturbed", panda, perturbed);
  const Summary sc = verify(cc, perturbed, {sw, sw, invalid, sw});

  // Optionally, the nominal run on the wall clock (1 ms ticks): plans arrive when the planner is
  // done, so which are late depends on the host, but every rule above still holds.
  Run rt;
  Summary srt;
  if (realtime) {
    mjf::MpcConfig wall = base;
    wall.clock = mjf::MpcClock::kRealTime;
    rt = run("realtime", panda, wall);
    srt = verify(rt, wall, {});
  }

  // The stale baseline's error at T.
  double stale_q = 0, stale_dq = 0;
  for (const auto &e : b.events)
    if (e.kind == K::kSwitched)
      stale_q = std::max(stale_q, e.q_error), stale_dq = std::max(stale_dq, e.dq_error);

  auto line = [](const char *name, const Run &r, const Summary &s) {
    std::printf("%-10s %s at tick %zu, %zu decisions: %d switched, %d late, %d stale, %d invalid, "
                "%d exhausted ticks, %d contact onsets in (k, T]\n",
                name, mjf::to_string(r.status), r.ticks.size(), r.decisions.size(), s.switched,
                s.late, s.stale, s.invalid, s.exhausted_ticks, s.onsets);
  };
  line("nominal:", nominal, sn);
  line("schedule:", a, sa);
  line("stale:", b, sb);
  std::printf("           stale baseline's largest state error at T: |q| %.3g rad, |dq| %.3g "
              "rad/s\n",
              stale_q, stale_dq);
  line("perturbed:", cc, sc);
  if (realtime) {
    line("realtime:", rt, srt);
    std::int64_t worst = 0;
    for (const auto &dc : rt.decisions)
      worst = std::max(worst, dc.wall_ready_ns - dc.wall_snapshot_ns);
    std::printf("           slowest decision %.1f ms (lead %d ms)\n", worst * 1e-6, lead);
  }

  if (out) {
    FILE *f = std::fopen(out, "w");
    if (!f) {
      std::perror(out);
      return 2;
    }
    std::fprintf(f, "{\n  \"timing\": {\"lead\": %d, \"horizon\": %d},\n", lead,
                 base.task.horizon);
    std::fprintf(f, "  \"stale_error_at_T\": {\"q\": %.17g, \"dq\": %.17g},\n", stale_q, stale_dq);
    write_run(f, nominal, sn, nullptr);
    std::fprintf(f, ",\n");
    write_run(f, a, sa, nullptr);
    std::fprintf(f, ",\n");
    write_run(f, b, sb, nullptr);
    std::fprintf(f, ",\n");
    write_run(f, cc, sc, nullptr);
    if (!rt.ticks.empty()) {
      std::fprintf(f, ",\n");
      write_run(f, rt, srt, nullptr);
    }
    std::fprintf(f, ",\n  \"failures\": %d\n}\n", failures);
    std::fclose(f);
  }
  mj_deleteModel(m);
  std::printf("%s\n", failures ? "FAILED" : "all checks passed");
  return failures ? 1 : 0;
}
