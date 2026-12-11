// Planning while the arm moves (docs/mpc.md, issue #52): SphereMpc's handoff rules under the
// deterministic clock, checked tick by tick.
//
//   mpc_handoff [--out log.json] [<panda.xml>]
//
// Three runs of #38's sphere reach, each with the deterministic clock (planner delays declared
// in ticks, so the result does not depend on the host's speed):
//   schedule   delays put decisions on time, exactly at the cutoff, one tick late, and late
//              twice in a row (the committed prefix runs out and its last target is held); one
//              decision is followed by a republished copy of the previous plan (a stale
//              generation).
//   stale      the same schedule, every decision on time, branched at the snapshot's state as if
//              it were T's (no prediction): the state error at T is reported, not judged.
//   perturbed  the schedule run, with a 20 N push on link7 of the executor's arm alone between
//              one decision's snapshot and its handoff: that plan must be refused (invalid).
//
// Declared checks (exit 1 on any failure):
//   - every tick applies exactly one target: ticks are consecutive, and the prefix index advances
//     by one, or restarts at 0 on a switch;
//   - a plan switches exactly at its handoff tick when delivered by T - cutoff (inclusive), and
//     never when late, stale or invalid; then the committed prefix continues, and once it runs
//     out its last target is held;
//   - each switched plan's prediction equals the executor's state at T bitwise (q, dq), and its
//     executed ticks equal the winner's rollout trace bitwise (time, q, tool, contact, load);
//   - the executor thread allocates nothing.
// With --realtime, the nominal run also runs on the wall clock, under the same checks (its
// timing is the host's: not part of the log's repeatable content).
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
  mpc.wait();
  Run r{name, mpc.status()};
  r.allocations = g_allocations.load();
  r.ticks = mpc.ticks();
  r.events = mpc.events();
  r.decisions = mpc.decisions();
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
  const auto &t = c.timing;
  check(r.allocations == 0, n + "the executor allocated " + std::to_string(r.allocations));
  check(r.dropped == 0, n + "a log dropped entries");
  check(!r.ticks.empty(), n + "no ticks");
  // Ticks: consecutive; one target each; the index advances by one or restarts on a switch.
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
    }
  }
  // Events: on the schedule.
  for (const mjf::MpcEvent &e : r.events) {
    const int d = static_cast<int>(e.generation) - 1;  // the decision
    const std::string at = n + "generation " + std::to_string(e.generation) + " ";
    switch (e.kind) {
      case mjf::MpcEventKind::kSwitched: {
        ++s.switched;
        check(e.tick == e.handoff && e.delivered <= e.handoff - t.cutoff, at + "switched off-time");
        check(e.q_error == 0 && e.dq_error == 0 || c.stale, at + "prediction differs at T");
        s.max_q_error = std::max(s.max_q_error, e.q_error);
        s.max_dq_error = std::max(s.max_dq_error, e.dq_error);
        const auto &k = r.ticks.at(e.tick);
        check((k.flags & mjf::kMpcSwitch) && k.generation == e.generation, at + "no switch tick");
        // The executed ticks equal the winner's rollout trace.
        const mjf::MpcDecision *dc = decision(r, e.generation);
        check(dc != nullptr, at + "no decision record");
        if (!dc) break;
        // (up to an injected push, which changes the executed ticks alone)
        const std::int64_t until = c.perturb_from >= 0 ? c.perturb_from : INT64_MAX;
        int m = 0;
        bool same = true;
        for (std::int64_t i = e.tick; i < static_cast<std::int64_t>(r.ticks.size()) &&
                                      r.ticks[i].generation == e.generation &&
                                      m < t.prefix_ticks && i < until;
             ++i, ++m)
          same = same && std::memcmp(r.ticks[i].row.data(),
                                     dc->winner_trace.data() + m * mjf::kImpedanceTraceWidth,
                                     sizeof r.ticks[i].row) == 0;
        if (!c.stale && e.tick < until) check(same && m > 0, at + "executed ticks differ from the winner's trace");
        // Contact onset between the snapshot and the handoff.
        if (dc->contact && dc->snapshot > 0 && r.ticks.at(dc->snapshot - 1).row[11] == 0.0)
          ++s.onsets;
        break;
      }
      case mjf::MpcEventKind::kLate:
        ++s.late;
        check(e.delivered > e.handoff - t.cutoff, at + "refused as late but on time");
        check(!(r.ticks.at(e.handoff).flags & mjf::kMpcSwitch), at + "late but switched");
        break;
      case mjf::MpcEventKind::kStale:
        ++s.stale;
        break;
      case mjf::MpcEventKind::kInvalid:
        ++s.invalid;
        check(!(r.ticks.at(e.handoff).flags & mjf::kMpcSwitch), at + "invalid but switched");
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
  const auto &t = base.timing;
  using K = mjf::MpcEventKind;
  const int sw = static_cast<int>(K::kSwitched), late = static_cast<int>(K::kLate),
            invalid = static_cast<int>(K::kInvalid);

  // The schedule: per decision, its delay in ticks after the snapshot.
  const int on_time = 40, at_cutoff = t.lead - t.cutoff, one_late = at_cutoff + 1;
  mjf::MpcConfig schedule = base;
  schedule.delay = {on_time, at_cutoff, one_late, on_time, one_late, one_late, on_time};
  schedule.republish_stale_after = {3};
  const std::vector<int> expected = {sw, sw, late, sw, late, late, sw};
  const Run a = run("schedule", panda, schedule);
  const Summary sa = verify(a, schedule, expected);
  check(sa.late == 3 && sa.stale == 1, "schedule: 3 late and 1 stale plan expected");
  check(sa.exhausted_ticks > 0, "schedule: the committed prefix never ran out");
  // The prefix ran out exactly at decision 5's handoff (decision 3's plan started at T_3).
  {
    const std::int64_t T5 = schedule.timing.switch_every * 5 + 3500;
    check(a.ticks.size() > static_cast<size_t>(T5) &&
              (a.ticks[T5].flags & mjf::kMpcExhausted) &&
              !(a.ticks[T5 - 1].flags & mjf::kMpcExhausted),
          "schedule: the prefix must run out at decision 5's handoff");
  }

  // A repeat must be identical.
  const Run a2 = run("schedule (repeat)", panda, schedule);
  check(digest(a) == digest(a2), "schedule: a repeat differs");

  mjf::MpcConfig stale = base;
  stale.stale = true;
  const Run b = run("stale", panda, stale);
  const Summary sb = verify(b, stale, {});

  mjf::MpcConfig perturbed = base;
  perturbed.perturb_force = {0, 0, 20};
  perturbed.perturb_from = 3500 + 2 * t.switch_every - t.lead + 1;  // after decision 2's snapshot
  perturbed.perturb_to = perturbed.perturb_from + 50;
  const Run cc = run("perturbed", panda, perturbed);
  const Summary sc = verify(cc, perturbed, {sw, sw, invalid, sw});

  // Contact onset inside (k, T]: with plans on time the prediction is exact, so the run does not
  // depend on lead. The nominal run gives the first tick that starts in contact; a run whose lead
  // puts that tick between a snapshot and its handoff must repeat the nominal run bitwise and
  // switch there.
  const Run nominal = run("nominal", panda, base);
  const Summary sn = verify(nominal, base, {});
  std::int64_t onset = -1;
  for (size_t i = 1; i < nominal.ticks.size() && onset < 0; ++i)
    if (nominal.ticks[i - 1].row[11] == 1.0) onset = static_cast<std::int64_t>(i);
  check(onset > 3500, "nominal: no contact after the approach");
  mjf::MpcConfig shifted = base;
  Run d;
  Summary sd;
  if (onset > 3500) {
    const std::int64_t T = 3500 + (onset - 3500 + t.switch_every - 1) / t.switch_every *
                                      t.switch_every;  // the first handoff at or after it
    shifted.timing.lead = std::max<int>(t.lead, static_cast<int>(T - onset) + 20);
    shifted.default_delay_ticks = shifted.timing.lead - t.cutoff - 20;
    check(shifted.timing.lead < t.switch_every, "onset: no lead fits");
    d = run("onset", panda, shifted);
    sd = verify(d, shifted, {});
    check(sd.onsets >= 1, "onset: no switched plan predicted contact that began after k");
    bool same = d.ticks.size() == nominal.ticks.size();
    for (size_t i = 0; same && i < d.ticks.size(); ++i)  // the snapshot flag moves with lead
      same = d.ticks[i].generation == nominal.ticks[i].generation &&
             d.ticks[i].index == nominal.ticks[i].index &&
             std::memcmp(d.ticks[i].row.data(), nominal.ticks[i].row.data(),
                         sizeof d.ticks[i].row) == 0;
    check(same, "onset: a different lead changed the run");
  }

  // Optionally, the nominal run on the wall clock (1 ms ticks): plans arrive when the planner is
  // done, so which are late depends on the host, but every rule above still holds.
  Run rt;
  Summary srt;
  if (realtime) {
    mjf::MpcConfig wall = base;
    wall.clock = mjf::MpcClock::kRealTime;
    rt = run("realtime", panda, wall);
    srt = verify(rt, wall, {});
    std::int64_t worst = 0;
    for (const auto &dc : rt.decisions)
      worst = std::max(worst, dc.wall_ready_ns - dc.wall_snapshot_ns);
    std::printf("realtime:  %s, %zu ticks, %d switched, %d late; slowest decision %.1f ms\n",
                mjf::to_string(rt.status), rt.ticks.size(), srt.switched, srt.late, worst * 1e-6);
  }

  // The stale baseline's error at T.
  double stale_q = 0, stale_dq = 0;
  for (const auto &e : b.events)
    if (e.kind == K::kSwitched)
      stale_q = std::max(stale_q, e.q_error), stale_dq = std::max(stale_dq, e.dq_error);

  std::printf("schedule:  %s, %zu ticks, %d switched, %d late, %d stale, %d exhausted ticks, "
              "%d contact onsets in (k, T]\n",
              mjf::to_string(a.status), a.ticks.size(), sa.switched, sa.late, sa.stale,
              sa.exhausted_ticks, sa.onsets);
  std::printf("stale:     %s, %zu ticks, %d switched; max state error at T |q| %.3g rad, |dq| "
              "%.3g rad/s\n",
              mjf::to_string(b.status), b.ticks.size(), sb.switched, stale_q, stale_dq);
  std::printf("nominal:   %s, %zu ticks, %d switched, first contact at tick %lld\n",
              mjf::to_string(nominal.status), nominal.ticks.size(), sn.switched,
              static_cast<long long>(onset));
  if (!d.ticks.empty())
    std::printf("onset:     lead %d, %d switched, %d contact onsets in (k, T]\n",
                shifted.timing.lead, sd.switched, sd.onsets);
  std::printf("perturbed: %s, %zu ticks, %d switched, %d invalid\n", mjf::to_string(cc.status),
              cc.ticks.size(), sc.switched, sc.invalid);

  if (out) {
    FILE *f = std::fopen(out, "w");
    if (!f) {
      std::perror(out);
      return 2;
    }
    std::fprintf(f, "{\n  \"timing\": {\"switch_every\": %d, \"lead\": %d, \"cutoff\": %d, "
                    "\"prefix_ticks\": %d},\n",
                 t.switch_every, t.lead, t.cutoff, t.prefix_ticks);
    std::fprintf(f, "  \"stale_error_at_T\": {\"q\": %.17g, \"dq\": %.17g},\n", stale_q, stale_dq);
    write_run(f, a, sa, nullptr);
    std::fprintf(f, ",\n");
    write_run(f, b, sb, nullptr);
    std::fprintf(f, ",\n");
    write_run(f, cc, sc, nullptr);
    std::fprintf(f, ",\n");
    write_run(f, nominal, sn, nullptr);
    if (!d.ticks.empty()) {
      std::fprintf(f, ",\n");
      write_run(f, d, sd, nullptr);
    }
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
