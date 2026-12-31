// The sprung-plate task (docs/plate.md, issue #104) through the task-independent executor
// Mpc<CartesianImpedance> (docs/async_mpc.md, #102): the scene, candidate family, objective and
// rollout termination are this file's; the executor, the prediction and the handoff rules are the
// library's. Written against the installed package's public headers only.
//
//   plate_mpc [--robot panda|fr3] [--out report.json]
//
// The same task as examples/plate_slide.py: a tool sphere below the hand presses on a plate tilted
// 5 degrees and sprung along x, and slides 15 cm along it holding a 10 N vertical force, with the
// configured profile's reflex enabled. The arm reaches contact with #29's approach and press on a
// standalone control. Then the executor runs from that state, on the deterministic clock: each
// decision observes the arm at tick k, the library predicts the state at T = k + 50, this
// program's planner thread branches 31 candidates there, scores them and submits the best, and the
// executor switches to it at T if the arm is where the prediction said. One decision is answered
// one tick late, and one batch has no eligible candidate; both leave the arm on its committed
// commands. Exits 1 unless every check in docs/plate.md's executor section passes. The report holds
// no wall time: two runs on one host are byte-identical.
// Only while each planner answer arrives within the 60 s bound: docs/async_mpc.md, #216.
#include <mj_franka/config.hpp>
#include <mj_franka/impedance.hpp>
#include <mj_franka/model.hpp>
#include <mj_franka/mpc.hpp>
#include <mj_franka/select.hpp>
#include <mj_franka/terminate.hpp>

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <memory>
#include <numbers>
#include <set>
#include <span>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace mjf = mj_franka;

namespace {

// The scene, controller, task and planner: docs/plate.md's values, as examples/plate_slide.py's.
constexpr double kToolRadius = 0.01, kToolOffset = 0.03, kGap = 0.03;
constexpr double kTiltDeg = 5.0;
constexpr double kPlateStiffness = 2000.0, kPlateDamping = 40.0, kPlateMass = 2.0;
constexpr double kWant = 10.0, kSpeed = 0.05, kLength = 0.15;
constexpr double kStandoff = 0.005, kPressSpeed = 0.002;
constexpr int kApproach = 1000, kSettle = 3000;
constexpr int kExecute = 50, kHorizon = 500, kBlend = 200;
constexpr double kDt = 1e-3;
constexpr int kWidth = mjf::kImpedanceTraceWidth;  // time, q (7), ee (3), contact, load (13)
constexpr int kEeX = 8, kFz = 12 + 9;              // columns: the tool's x; load's force along +z
// The executor.
constexpr int kLead = 50;       // periods from observation to handoff
constexpr int kInitial = 100;   // the first committed commands: the slide's first 100 periods
constexpr int kLateAt = 10;     // this decision's plan arrives at T + 1
constexpr int kRefuseAt = 20;   // this decision's family presses too hard: no eligible candidate
constexpr std::int64_t kMaxTicks = 4000;  // the run's tick budget; the slide needs about 3300
const char *const kForbidden[] = {"link5", "link6", "hand", "left_finger", "right_finger"};

std::vector<double> linspace(double a, double b, int n) {  // as numpy's
  std::vector<double> v(n);
  const double step = (b - a) / (n - 1);
  for (int i = 0; i < n; ++i) v[i] = i * step + a;
  v[n - 1] = b;
  return v;
}
const std::vector<double> kDeltas = linspace(-0.06, 0.09, 31);        // m, + is down
const std::vector<double> kRefuseDeltas = linspace(0.10, 0.15, 11);  // all past the reflex

mjf::ImpedanceConfig config() {
  mjf::ImpedanceConfig c;
  c.gains = mjf::compliance_gains({600.0, 600.0, 150.0}, {10.0, 10.0, 10.0});
  c.NE_T_EE[14] = kToolOffset;  // column-major: the end effector is the tool's center
  return c;
}

std::array<double, 7> home_q(const mjModel *m, const mjf::PandaModel &panda) {
  mjData *d = mj_makeData(m);
  mj_resetDataKeyframe(m, d, mj_name2id(m, mjOBJ_KEY, "home"));
  std::array<double, 7> q;
  for (int j = 0; j < 7; ++j) q[j] = d->qpos[panda.qadr[j]];
  mj_deleteData(d);
  return q;
}

// The packaged arm with the tool on link7 and the sprung, tilted plate, as plate_slide.py's
// scene(): placed from the end effector's home pose on the packaged model.
mjModel *scene(const char *xml, const mjf::PandaConfig &profile) {
  char err[1000] = "";
  mjModel *bare = mj_loadXML(xml, nullptr, err, sizeof(err));
  if (!bare) throw std::runtime_error(std::string("cannot load ") + xml + ": " + err);
  std::array<double, 16> home;
  {
    const mjf::PandaModel panda(bare, profile);
    const mjf::CartesianImpedance c(panda, config());
    home = c.forward(home_q(bare, panda));
  }
  mj_deleteModel(bare);

  mjSpec *spec = mj_parseXML(xml, nullptr, err, sizeof(err));
  if (!spec) throw std::runtime_error(std::string("cannot parse ") + xml + ": " + err);
  auto contact = [](mjsGeom *g) {
    g->condim = 1;  // #29's contact: frictionless, with the packaged arm's solver parameters
    g->solref[0] = 0.004;
    g->solref[1] = 1.0;
    const double imp[5] = {0.99, 0.999, 0.0005, 0.5, 2.0};
    std::copy(imp, imp + 5, g->solimp);
  };
  mjsBody *tool = mjs_addBody(mjs_findBody(spec, "link7"), nullptr);
  mjs_setName(tool->element, "tool");
  tool->pos[2] = 0.107 + 0.1034 + kToolOffset;
  mjsGeom *sphere = mjs_addGeom(tool, nullptr);
  mjs_setName(sphere->element, "tool");
  sphere->type = mjGEOM_SPHERE;
  sphere->size[0] = kToolRadius;
  sphere->density = 0;
  sphere->contype = 4;
  sphere->conaffinity = 0;
  contact(sphere);

  const double tilt = kTiltDeg * std::numbers::pi / 180.0;
  mjsBody *plate = mjs_addBody(mjs_findBody(spec, "world"), nullptr);
  mjs_setName(plate->element, "plate");
  plate->pos[0] = home[12];
  plate->pos[2] = home[14] - kToolRadius - kGap;
  const double axis[3] = {0.0, 1.0, 0.0};
  mju_axisAngle2Quat(plate->quat, axis, -tilt);
  mjsJoint *slide = mjs_addJoint(plate, nullptr);
  mjs_setName(slide->element, "plate_x");
  slide->type = mjJNT_SLIDE;
  slide->axis[0] = std::cos(tilt);  // world x, in the plate's tilted frame
  slide->axis[1] = 0.0;
  slide->axis[2] = -std::sin(tilt);
  slide->stiffness[0] = kPlateStiffness;
  slide->damping[0] = kPlateDamping;
  mjsGeom *box = mjs_addGeom(plate, nullptr);
  mjs_setName(box->element, "plate");
  box->type = mjGEOM_BOX;
  box->size[0] = 0.25;
  box->size[1] = 0.15;
  box->size[2] = 0.01;
  box->pos[0] = 0.1;
  box->pos[2] = -0.01;
  box->mass = kPlateMass;
  box->contype = 1;
  box->conaffinity = 2 | 4;
  contact(box);
  for (mjsElement *e = mjs_firstElement(spec, mjOBJ_KEY); e; e = mjs_nextElement(spec, e))
    mjs_asKey(e)->qpos->push_back(0.0);  // the plate starts at its spring's rest

  mjModel *m = mj_compile(spec, nullptr);
  if (!m) throw std::runtime_error(std::string("cannot compile: ") + mjs_getError(spec));
  mj_deleteSpec(spec);
  return m;
}

double slide_x(int j) {  // the slide's x offset at period j after it starts
  const double t = j * kDt, ramp = kBlend * kDt;
  return t < ramp ? kSpeed * t * t / (2 * ramp) : kSpeed * (t - ramp / 2);
}

// The candidate family, column-major: from the last target r0, at slide period j, one plan of
// kHorizon targets per height change, continuing the slide and blending to its height.
void candidates(const double *r0, int j, const std::vector<double> &deltas,
                std::vector<double> &out) {
  const int n = static_cast<int>(deltas.size());
  out.resize(static_cast<size_t>(n) * kHorizon * 16);
  for (int i = 0; i < n; ++i)
    for (int s = 1; s <= kHorizon; ++s) {
      double b = std::min(static_cast<double>(s) / kBlend, 1.0);
      b = b * b * (3 - 2 * b);
      double *T = out.data() + (static_cast<size_t>(i) * kHorizon + s - 1) * 16;
      std::copy(r0, r0 + 16, T);
      T[12] = r0[12] + slide_x(j + s) - slide_x(j);
      T[14] = r0[14] - deltas[i] * b;
    }
}

struct Decision {
  std::int64_t n = 0, k = 0, T = 0;
  std::string family;
  std::map<std::string, int> status;
  int forbidden = 0, selected = -1;
  double delta = 0, score = 0, shallowest_reflex = NAN;
  std::vector<double> rows;  // the winner's trace, kHorizon x kWidth
};

const char *status_name(mjf::RolloutStatus s) {
  switch (s) {
    case mjf::RolloutStatus::kComplete: return "complete";
    case mjf::RolloutStatus::kReflex: return "reflex";
    case mjf::RolloutStatus::kJudge: return "judge";
    case mjf::RolloutStatus::kFault: return "fault";
    case mjf::RolloutStatus::kLimit: return "limit";
    default: return "other";
  }
}

int failures = 0;
void check(bool ok, const std::string &name, std::FILE *out) {
  std::fprintf(stdout, "%s %s\n", ok ? "pass" : "FAIL", name.c_str());
  std::fprintf(out, "  \"%s\": %s,\n", name.c_str(), ok ? "true" : "false");
  if (!ok) ++failures;
}

}  // namespace

int main(int argc, char **argv) {
  std::string robot = "panda", out_path;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--robot" && i + 1 < argc) robot = argv[++i];
    else if (a == "--out" && i + 1 < argc) out_path = argv[++i];
    else {
      std::fprintf(stderr, "usage: plate_mpc [--robot panda|fr3] [--out report.json]\n");
      return 2;
    }
  }
  if (robot != "panda" && robot != "fr3") {
    std::fprintf(stderr, "robot must be panda or fr3, not %s\n", robot.c_str());
    return 2;
  }
  // The profile's name is the only change between the arms.
  const mjf::PandaConfig profile = robot == "panda" ? mjf::PandaConfig::panda()
                                                    : mjf::PandaConfig::fr3();
  mjModel *m = scene(robot == "panda" ? MJF_PANDA_XML : MJF_FR3_XML, profile);
  const mjf::PandaModel panda(m, profile);  // the reflex enabled, 20 N on every channel
  const mjf::ImpedanceConfig cfg = config();

  // #29's approach and press, on a standalone control: to WANT / K_z past the touching height.
  mjData *d = mj_makeData(m);
  mj_resetDataKeyframe(m, d, mj_name2id(m, mjOBJ_KEY, "home"));
  mj_forward(m, d);
  mjf::CartesianImpedance control(panda, cfg);
  control.start(d);
  const std::array<double, 16> T0 = control.forward(home_q(m, panda));
  const double reach = kGap - kStandoff, depth = kGap + kWant / 150.0;
  std::vector<double> press;
  auto push = [&](double down) {
    press.insert(press.end(), T0.begin(), T0.end());
    press[press.size() - 2] = T0[14] - down;
  };
  for (int k = 1; k <= kApproach; ++k) {
    const double s = std::sin(std::numbers::pi / 2 * k / kApproach);
    push(reach * (s * s));  // as NumPy rounds reach * sin(...) ** 2
  }
  for (int k = 0; k < kSettle; ++k) push(reach);
  const int n_press = static_cast<int>(std::lround((depth - reach) / kPressSpeed / kDt));
  for (int k = 1; k <= n_press; ++k) push(std::min(reach + kPressSpeed * kDt * k, depth));
  std::vector<mjf::ImpedanceStep> pressed;
  control.run(d, press.data(), static_cast<int>(press.size() / 16), &pressed);
  const bool press_running = control.status() == mjf::MotionStatus::kRunning;
  double press_use = 0;
  int first = -1;
  for (size_t i = 0; i < pressed.size(); ++i) {
    press_use = std::max(press_use, pressed[i].torque.reflex_use);
    if (first < 0 && pressed[i].torque.load[9] > 0) first = static_cast<int>(i);
  }
  const mjf::Checkpoint parent = control.capture(d);
  const double *r_press = press.data() + press.size() - 16;
  mj_deleteData(d);

  // The executor, from the pressed state; its first commands are the slide's first periods.
  std::vector<double> initial;
  candidates(r_press, 0, {0.0}, initial);
  initial.resize(static_cast<size_t>(kInitial) * 16);
  mjf::MpcOptions o;
  o.lead = kLead;
  o.period = kExecute;
  o.horizon = kHorizon;
  o.fallback = mjf::MpcFallback::kHold;
  o.clock = mjf::MpcClock::kDeterministic;
  o.delay.assign(kRefuseAt + 1, 1);
  o.delay[kLateAt - 1] = kLead + 1;  // delivered at T + 1: late
  o.max_ticks = kMaxTicks;
  mjf::Mpc<mjf::CartesianImpedance> mpc(panda, o, cfg);

  std::set<std::string> forbidden_bodies(std::begin(kForbidden), std::end(kForbidden));
  std::vector<int> a, b{mj_name2id(m, mjOBJ_GEOM, "plate")};
  for (int g = 0; g < m->ngeom; ++g) {
    const char *name = mj_id2name(m, mjOBJ_BODY, m->geom_bodyid[g]);
    if (name && forbidden_bodies.count(name)) a.push_back(g);
  }
  const mjf::ContactStop stop(m, a, b, /*reason=*/2);
  mjf::ImpedancePool pool(panda, cfg, 8, /*pin=*/false);

  std::map<std::int64_t, Decision> decisions;
  mpc.start(parent, initial.data(), kInitial);
  std::thread planner([&] {
    mjf::PlanRequest request;
    std::vector<double> targets, trace, score;
    std::vector<mjf::RolloutResult> results;
    for (;;) {
      const mjf::RequestStatus got = mpc.next_request(request, 0.1);
      if (got == mjf::RequestStatus::kEnded) break;
      if (got == mjf::RequestStatus::kTimeout) continue;
      Decision &x = decisions[request.decision];
      x.n = request.decision;
      x.k = request.tick;
      x.T = request.handoff;
      if (!request.running) {
        x.family = "not running";
        mpc.decline(request.decision);
        continue;
      }
      const bool refuse = request.decision == kRefuseAt;
      const std::vector<double> &deltas = refuse ? kRefuseDeltas : kDeltas;
      x.family = refuse ? "refusal" : "default";
      const int n = static_cast<int>(deltas.size());
      // From the last committed target, at the slide's period at T.
      const double *r0 = request.committed.data() + 16 * (kLead - 1);
      candidates(r0, static_cast<int>(request.handoff), deltas, targets);
      trace.assign(static_cast<size_t>(n) * kHorizon * kWidth, 0.0);
      results.assign(n, {});
      std::vector<int> periods(n, kHorizon);
      pool.rollout(request.predicted, targets.data(), static_cast<size_t>(kHorizon) * 16,
                   periods.data(), n, {}, results.data(), nullptr, trace.data(),
                   static_cast<size_t>(kHorizon) * kWidth, nullptr, nullptr, &stop);
      // The objective: the RMS error of the vertical force over each candidate's periods.
      score.assign(n, 0.0);
      std::unique_ptr<bool[]> ok(new bool[n]);
      for (int i = 0; i < n; ++i) {
        double e = 0;
        for (int p = 0; p < results[i].periods; ++p) {
          const double f = trace[(static_cast<size_t>(i) * kHorizon + p) * kWidth + kFz] - kWant;
          e += f * f;
        }
        score[i] = std::sqrt(e / std::max(results[i].periods, 1));
        ok[i] = results[i].status == mjf::RolloutStatus::kComplete;
        ++x.status[status_name(results[i].status)];
        if (results[i].status == mjf::RolloutStatus::kJudge && results[i].reason == 2)
          ++x.forbidden;
        if (results[i].status == mjf::RolloutStatus::kReflex)
          x.shallowest_reflex = std::isnan(x.shallowest_reflex)
                                    ? deltas[i] : std::min(x.shallowest_reflex, deltas[i]);
      }
      const int best = mjf::select(score, {}, std::span<const bool>(ok.get(), n));
      x.selected = best;
      if (best < 0) {
        mpc.decline(request.decision);
        continue;
      }
      x.delta = deltas[best];
      x.score = score[best];
      x.rows.assign(trace.begin() + static_cast<long>(best) * kHorizon * kWidth,
                    trace.begin() + static_cast<long>(best + 1) * kHorizon * kWidth);
      mpc.submit(request.decision, targets.data() + static_cast<size_t>(best) * kHorizon * 16,
                 kHorizon);
    }
  });
  std::vector<mjf::MpcTickRecord> ticks;
  std::vector<double> rows;
  std::vector<mjf::MpcEvent> events;
  auto drain = [&] {
    std::vector<double> r;
    for (auto &t : mpc.ticks(&r)) ticks.push_back(t);
    rows.insert(rows.end(), r.begin(), r.end());
    for (auto &e : mpc.events()) events.push_back(e);
    mpc.decisions();
  };
  bool ended = false;
  for (int i = 0; i < 6000 && !(ended = mpc.wait(0.05)); ++i) drain();  // at most 300 s
  if (!ended) {
    std::fprintf(stderr, "the run did not end within 300 s: stopping it\n");
    mpc.stop();
    mpc.wait(1.0);
  }
  planner.join();
  drain();
  const mjf::MpcStatus status = mpc.status();
  const mjf::RolloutResult final_result = mpc.final_result();

  // The measures (docs/plate.md): over the executed ticks until the tool passes the slide's end.
  const double x_end = T0[12] + kLength;
  std::int64_t end_tick = -1;
  for (size_t t = 0; t < ticks.size() && end_tick < 0; ++t)
    if (rows[t * kWidth + kEeX] >= x_end) end_tick = static_cast<std::int64_t>(t);
  const size_t span_ticks = end_tick < 0 ? ticks.size() : static_cast<size_t>(end_tick) + 1;
  double sum2 = 0, max_err = 0, max_settled = 0, min_force = INFINITY;
  std::int64_t max_tick = -1;
  for (size_t t = 0; t < span_ticks; ++t) {
    const double f = rows[t * kWidth + kFz], e = std::abs(f - kWant);
    sum2 += e * e;
    if (e > max_err) max_err = e, max_tick = static_cast<std::int64_t>(t);
    if (t >= 500) max_settled = std::max(max_settled, e);
    min_force = std::min(min_force, f);
  }
  const double rms = std::sqrt(sum2 / std::max<size_t>(span_ticks, 1));
  // Every tick of a submitted plan equals that plan's rollout row at its index, bitwise.
  bool replayed = true, ordered = true;
  for (size_t t = 0; t < ticks.size(); ++t) {
    ordered &= ticks[t].tick == static_cast<std::int64_t>(t);
    if (ticks[t].decision == 0) continue;
    const auto it = decisions.find(ticks[t].decision);
    replayed &= it != decisions.end() && ticks[t].index < kHorizon &&
                std::memcmp(&rows[t * kWidth], &it->second.rows[ticks[t].index * kWidth],
                            sizeof(double) * kWidth) == 0;
  }
  std::map<std::string, int> kinds;
  std::map<std::int64_t, std::string> kind_of;
  for (const auto &e : events) {
    ++kinds[mjf::to_string(e.kind)];
    kind_of[e.generation] = mjf::to_string(e.kind);
  }
  int pruned_min = 1 << 30, pruned_max = 0, forbidden_total = 0;
  for (const auto &[n, x] : decisions) {
    forbidden_total += x.forbidden;
    if (x.family != "default") continue;
    const auto it = x.status.find("reflex");
    const int c = it == x.status.end() ? 0 : it->second;
    pruned_min = std::min(pruned_min, c);
    pruned_max = std::max(pruned_max, c);
  }
  const Decision *refused = decisions.count(kRefuseAt) ? &decisions[kRefuseAt] : nullptr;
  // Every submitted plan switches at its T, except the late one and, at the run's end, a plan
  // still pending (cancelled).
  bool handoffs = !kinds.count("invalid") && !kinds.count("stale") && kind_of[kLateAt] == "late";
  const std::int64_t last = decisions.empty() ? 0 : decisions.rbegin()->first;
  for (const auto &[n, x] : decisions) {
    if (x.selected < 0 || n == kLateAt) continue;
    const std::string e = kind_of.count(n) ? kind_of[n] : "none";
    handoffs &= e == "switched" || (n == last && e == "cancelled");
  }

  std::FILE *out = std::fopen(out_path.empty() ? "/dev/null" : out_path.c_str(), "w");
  if (!out) {
    std::fprintf(stderr, "cannot write %s\n", out_path.c_str());
    return 1;
  }
  std::fprintf(out, "{\n \"robot\": \"%s\",\n \"mujoco\": \"%s\",\n", robot.c_str(),
               mj_versionString());
  std::fprintf(out, " \"press\": {\"periods\": %zu, \"first_contact_s\": %.17g, "
               "\"first_force\": %.17g, \"end_force\": %.17g, \"peak_reflex_use\": %.17g, "
               "\"running\": %s},\n",
               pressed.size(), first * kDt, first < 0 ? NAN : pressed[first].torque.load[9],
               pressed.back().torque.load[9], press_use, press_running ? "true" : "false");
  std::fprintf(out, " \"run\": {\"status\": \"%s\", \"robot_status\": \"%s\", \"ticks\": %zu, "
               "\"end_tick\": %lld, \"final_steps\": %lld},\n",
               mjf::to_string(status), status_name(final_result.status), ticks.size(),
               static_cast<long long>(end_tick), final_result.steps);
  std::fprintf(out, " \"force\": {\"rms\": %.17g, \"max\": %.17g, \"max_tick\": %lld, "
               "\"max_settled\": %.17g, \"min_force\": %.17g},\n", rms, max_err,
               static_cast<long long>(max_tick), max_settled, min_force);
  std::fprintf(out, " \"events\": {");
  for (auto it = kinds.begin(); it != kinds.end(); ++it)
    std::fprintf(out, "%s\"%s\": %d", it == kinds.begin() ? "" : ", ", it->first.c_str(),
                 it->second);
  std::fprintf(out, "},\n \"decisions\": [\n");
  for (auto it = decisions.begin(); it != decisions.end(); ++it) {
    const Decision &x = it->second;
    std::fprintf(out, "  {\"decision\": %lld, \"k\": %lld, \"T\": %lld, \"family\": \"%s\", "
                 "\"event\": \"%s\", \"selected\": %d, \"delta\": %.17g, \"score\": %.17g, "
                 "\"shallowest_reflex\": %.17g, \"forbidden\": %d, \"status\": {",
                 static_cast<long long>(x.n), static_cast<long long>(x.k),
                 static_cast<long long>(x.T), x.family.c_str(),
                 kind_of.count(x.n) ? kind_of[x.n].c_str() : "none", x.selected, x.delta, x.score,
                 x.shallowest_reflex, x.forbidden);
    for (auto s = x.status.begin(); s != x.status.end(); ++s)
      std::fprintf(out, "%s\"%s\": %d", s == x.status.begin() ? "" : ", ", s->first.c_str(),
                   s->second);
    std::fprintf(out, "}}%s\n", std::next(it) == decisions.end() ? "" : ",");
  }
  std::fprintf(out, " ],\n \"checks\": {\n");
  check(press_running && press_use < 1.0, "press", out);
  check(status == mjf::MpcStatus::kExhausted && final_result.status == mjf::RolloutStatus::kComplete
            && end_tick >= 0, "ends", out);
  check(min_force >= kWant / 2, "contact", out);
  check(rms <= 0.5 && max_settled <= 1.0, "force", out);
  check(pruned_min >= 1, "reflex_prunes", out);
  check(ordered && replayed, "replayed", out);
  check(handoffs, "handoffs", out);
  check(refused && refused->selected < 0 &&
            refused->status == std::map<std::string, int>{{"reflex", int(kRefuseDeltas.size())}} &&
            kind_of[kRefuseAt] == "no_winner",
        "refusal", out);
  std::fprintf(out, "  \"failures\": %d\n }\n}\n", failures);
  std::fclose(out);

  std::printf("%s: press first contact at %.3f s; run %s after %zu ticks, the tool past %.0f cm at "
              "tick %lld; force error RMS %.3f N, max %.3f N (%.3f N after 500 ticks); events:",
              robot.c_str(), first * kDt, mjf::to_string(status), ticks.size(), kLength * 100,
              static_cast<long long>(end_tick), rms, max_err, max_settled);
  for (const auto &[k, v] : kinds) std::printf(" %s %d", k.c_str(), v);
  std::printf("; reflex stops %d-%d of %zu a decision; forbidden-contact stops %d\n", pruned_min,
              pruned_max, kDeltas.size(), forbidden_total);
  mj_deleteModel(m);
  return failures ? 1 : 0;
}
