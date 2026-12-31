// The task-independent Mpc (docs/async_mpc.md, #102) on every control and both arms, against the
// controls' own rollout kernels, with a scene body in the handoff check.
//
//   mpc_controls [--out report.json]
//
// Each arm's packaged model gains a free box, gravity compensated and touching nothing, so that
// the arm's motion depends on it only through the constraint solver's rounding. Declared checks (exit 1 on any failure), on the Panda and
// the FR3:
//   - continuity, on each of the six controls: three decisions switch at their handoffs, and every
//     executed tick of each switched plan equals, bitwise, the trace row of that plan's rollout on
//     the control's own pool from the request's predicted state. Each plan continues the last
//     committed command smoothly (in position, velocity and acceleration), so no motion
//     generator's check refuses it; a CartesianMotion proposal 1 cm off at T (its rate limiter
//     off) faults in its rollout.
//     The hold fallback runs CartesianImpedance and Controller; the stop fallback the others,
//     whose final checkpoint is then not branchable;
//   - the scene body at handoff (CartesianImpedance): a push on the box between k and T, with the
//     arm unchanged, makes the plan invalid with the box in HandoffCheck::bodies, its position
//     error reported, and lets it switch without it or with a position tolerance above the push;
//     a strike at T - 1 leaves the box within its pose tolerances but moving, and the plan is
//     invalid with a velocity tolerance below its speed and switches with velocity not compared;
//   - JointImpedance's hold: a plan whose last dq_d is zero is held, (q_d, 0) repeated in the tick
//     log's command group and flagged exhausted, and a later plan still switches; a plan whose
//     last dq_d is not zero is refused at submit, and the run is the same as without it; so is
//     such an initial command at start;
//   - refusals at construction: the hold fallback with TorqueControl, Motion and CartesianMotion,
//     and a motion with an external torque;
//   - robot stops and run termination: a torque command over the rate limit ends the run kFault,
//     not branchable; a Terminate inside Controller's tick ends it kTerminated, judge_step at its
//     step, not branchable and refused by Pool as a parent; one at the tick's last step is judge,
//     branchable, and Pool branches from it;
//   - the executor thread allocates nothing.
// The report holds no wall time: two runs on one host must be byte-identical.
// Only while each planner answer arrives within the 60 s bound: docs/async_mpc.md, #216.
#include <mujoco/mujoco.h>

#include <mj_franka/cartesian_motion.hpp>
#include <mj_franka/controller.hpp>
#include <mj_franka/impedance.hpp>
#include <mj_franka/joint_impedance.hpp>
#include <mj_franka/motion.hpp>
#include <mj_franka/mpc.hpp>
#include <mj_franka/pool.hpp>
#include <mj_franka/terminate.hpp>
#include <mj_franka/torque.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <new>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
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

int failures = 0;
void check(bool ok, const std::string &what) {
  if (!ok) {
    ++failures;
    std::fprintf(stderr, "FAIL %s\n", what.c_str());
  }
}

// One arm: its packaged model with the free box, at the home keyframe.
struct Arm {
  std::string name;
  mjModel *m = nullptr;
  mjData *d = nullptr;  // home, forwarded
  std::unique_ptr<mjf::PandaModel> panda;
  std::array<double, 7> q0{};
  int box = -1;
};

constexpr double kBoxPos[3] = {0.0, 0.8, 0.4};

void make_arm(Arm &a, const char *name, const char *xml, const mjf::PandaConfig &config) {
  a.name = name;
  char error[1000] = "";
  mjSpec *spec = mj_parseXML(xml, nullptr, error, sizeof error);
  if (!spec) {
    std::fprintf(stderr, "cannot load %s: %s\n", xml, error);
    std::exit(2);
  }
  mjsBody *box = mjs_addBody(mjs_findBody(spec, "world"), nullptr);
  mjs_setName(box->element, "box");
  std::copy(kBoxPos, kBoxPos + 3, box->pos);
  box->gravcomp = 1;
  mjs_addFreeJoint(box);
  mjsGeom *g = mjs_addGeom(box, nullptr);
  g->type = mjGEOM_BOX;
  g->size[0] = g->size[1] = g->size[2] = 0.03;
  g->contype = g->conaffinity = 0;
  g->mass = 0.1;
  for (mjsElement *el = mjs_firstElement(spec, mjOBJ_KEY); el; el = mjs_nextElement(spec, el)) {
    mjsKey *k = mjs_asKey(el);
    if (!k->qpos->empty()) {
      std::vector<double> q(*k->qpos);
      q.insert(q.end(), {kBoxPos[0], kBoxPos[1], kBoxPos[2], 1, 0, 0, 0});
      mjs_setDouble(k->qpos, q.data(), static_cast<int>(q.size()));
    }
    if (!k->qvel->empty()) {
      std::vector<double> v(*k->qvel);
      v.insert(v.end(), 6, 0.0);
      mjs_setDouble(k->qvel, v.data(), static_cast<int>(v.size()));
    }
  }
  a.m = mj_compile(spec, nullptr);
  if (!a.m) {
    std::fprintf(stderr, "cannot compile %s: %s\n", xml, mjs_getError(spec));
    std::exit(2);
  }
  mj_deleteSpec(spec);
  a.panda = std::make_unique<mjf::PandaModel>(a.m, config);
  a.box = mj_name2id(a.m, mjOBJ_BODY, "box");
  a.d = mj_makeData(a.m);
  mj_resetDataKeyframe(a.m, a.d, mj_name2id(a.m, mjOBJ_KEY, "home"));
  mj_forward(a.m, a.d);
  for (int j = 0; j < 7; ++j) a.q0[j] = a.d->qpos[a.panda->qadr[j]];
}

// The commanded shape at tick k: a slow 1 - cos rise from rest at tick 0, plus, for each decision
// m planned so far (handoff T_m), +-0.02 of a smoothstep over 60 ticks from T_m whose first three
// derivatives vanish at both ends. A plan for decision n follows it with T_1 .. T_n, so it
// continues the previous plan's committed commands smoothly through T_n.
double smooth(double u) {
  if (u <= 0) return 0;
  if (u >= 1) return 1;
  return u * u * u * u * (35 + u * (-84 + u * (70 - 20 * u)));
}
double shape(std::int64_t k, double dt, const std::vector<std::int64_t> &handoffs) {
  double s = 0.5 * (1 - std::cos(M_PI * static_cast<double>(k) * dt));
  for (size_t m = 0; m < handoffs.size(); ++m)
    s += (m % 2 ? -0.02 : 0.02) * smooth(static_cast<double>(k - handoffs[m]) / 60.0);
  return s;
}

const mjf::TraceSpec kSpec{};  // the kernels' default trace, as Mpc's default tick log

// Per control: its home checkpoint, its command at a shape value, its pool and one rollout.
template <class C>
struct K;

template <>
struct K<mjf::CartesianImpedance> {
  static constexpr const char *kName = "CartesianImpedance";
  static constexpr bool kHold = true;
  mjf::ImpedanceConfig config{};
  std::array<double, 16> T0{};
  mjf::Checkpoint home(const Arm &a) {
    mjData *d = mj_copyData(nullptr, a.m, a.d);
    mjf::CartesianImpedance c(*a.panda, config);
    c.start(d);
    T0 = c.forward(a.q0);
    mjf::Checkpoint out = c.capture(d);
    mj_deleteData(d);
    return out;
  }
  int width() const { return 16; }
  void command(double s, double, double *out) const {
    std::copy(T0.begin(), T0.end(), out);
    out[12] += 0.02 * s;
  }
  std::unique_ptr<mjf::ImpedancePool> pool(const Arm &a) const {
    return std::make_unique<mjf::ImpedancePool>(*a.panda, config, 1, false);
  }
  void rollout(mjf::ImpedancePool &p, const mjf::Checkpoint &parent, const double *c, int n,
               double *trace, size_t stride, mjf::RolloutResult &r) const {
    p.rollout(parent, c, 16, &n, 1, {}, &r, nullptr, trace, stride, nullptr, &kSpec);
  }
  typename mjf::MpcControl<mjf::CartesianImpedance>::Config mpc_config() const { return config; }
};

template <>
struct K<mjf::Controller> {
  static constexpr const char *kName = "Controller";
  static constexpr bool kHold = true;
  std::array<double, 7> q0{};
  mjf::Checkpoint home(const Arm &a) {
    q0 = a.q0;
    mjf::Controller c(*a.panda);
    c.reset(a.q0.data());
    return mjf::Checkpoint::capture(*a.panda, a.d, c);
  }
  int width() const { return 7; }
  void command(double s, double, double *out) const {
    std::copy(q0.begin(), q0.end(), out);
    out[3] += 0.05 * s;
  }
  std::unique_ptr<mjf::Pool> pool(const Arm &a) const {
    return std::make_unique<mjf::Pool>(*a.panda, 1, false);
  }
  void rollout(mjf::Pool &p, const mjf::Checkpoint &parent, const double *c, int n, double *trace,
               size_t stride, mjf::RolloutResult &r) const {
    p.rollout(parent, c, 7, &n, 1, {}, &r, true, nullptr, trace, stride, &kSpec);
  }
  mjf::MpcNoConfig mpc_config() const { return {}; }
};

template <>
struct K<mjf::TorqueControl> {
  static constexpr const char *kName = "TorqueControl";
  static constexpr bool kHold = false;
  mjf::TorqueConfig config{false};  // no rate limiter: a jump over the rate limit faults
  mjf::Checkpoint home(const Arm &a) {
    mjData *d = mj_copyData(nullptr, a.m, a.d);
    mjf::TorqueControl c(*a.panda, config, true);
    c.start(d);
    mjf::Checkpoint out = c.capture(d);
    mj_deleteData(d);
    return out;
  }
  int width() const { return 7; }
  void command(double s, double, double *out) const {
    std::fill(out, out + 7, 0.0);
    out[3] = 1.0 * s;  // N m, without gravity
  }
  std::unique_ptr<mjf::TorquePool> pool(const Arm &a) const {
    return std::make_unique<mjf::TorquePool>(*a.panda, config, true, 1, false);
  }
  void rollout(mjf::TorquePool &p, const mjf::Checkpoint &parent, const double *c, int n,
               double *trace, size_t stride, mjf::RolloutResult &r) const {
    p.rollout(parent, c, 7, &n, 1, {}, &r, trace, stride, nullptr, &kSpec);
  }
  mjf::TorqueConfig mpc_config() const { return config; }
};

template <>
struct K<mjf::JointImpedance> {
  static constexpr const char *kName = "JointImpedance";
  static constexpr bool kHold = false;
  std::array<double, 7> q0{};
  mjf::Checkpoint home(const Arm &a) {
    q0 = a.q0;
    mjData *d = mj_copyData(nullptr, a.m, a.d);
    mjf::JointImpedance c(*a.panda);
    c.start(d);
    mjf::Checkpoint out = c.capture(d);
    mj_deleteData(d);
    return out;
  }
  int width() const { return 14; }
  void command(double s, double ds, double *out) const {  // q_d, then dq_d
    std::copy(q0.begin(), q0.end(), out);
    std::fill(out + 7, out + 14, 0.0);
    out[3] += 0.05 * s;
    out[7 + 3] = 0.05 * ds;
  }
  std::unique_ptr<mjf::JointImpedancePool> pool(const Arm &a) const {
    return std::make_unique<mjf::JointImpedancePool>(*a.panda, 1, false);
  }
  void rollout(mjf::JointImpedancePool &p, const mjf::Checkpoint &parent, const double *c, int n,
               double *trace, size_t stride, mjf::RolloutResult &r) const {
    std::vector<double> q_d(size_t(n) * 7), dq_d(size_t(n) * 7);  // n x 7 each
    for (int i = 0; i < n; ++i) {
      std::copy(c + 14 * i, c + 14 * i + 7, q_d.begin() + 7 * i);
      std::copy(c + 14 * i + 7, c + 14 * i + 14, dq_d.begin() + 7 * i);
    }
    p.rollout(parent, q_d.data(), 0, dq_d.data(), 0, &n, 1, {}, &r, trace, stride, nullptr,
              &kSpec);
  }
  mjf::MpcNoConfig mpc_config() const { return {}; }
};

template <>
struct K<mjf::Motion> {
  static constexpr const char *kName = "Motion";
  static constexpr bool kHold = false;
  // Joint positions, through the rate limiter: Motion's stop() holds the desired position and
  // decelerates through it (without it, the hold is a velocity discontinuity the robot rejects).
  mjf::MotionConfig config{};
  std::array<double, 7> q0{};
  mjf::Checkpoint home(const Arm &a) {
    q0 = a.q0;
    mjData *d = mj_copyData(nullptr, a.m, a.d);
    mjf::Motion c(*a.panda, config);
    c.start(d);
    mjf::Checkpoint out = c.capture(d);
    mj_deleteData(d);
    return out;
  }
  int width() const { return 7; }
  void command(double s, double, double *out) const {
    std::copy(q0.begin(), q0.end(), out);
    out[3] += 0.05 * s;
  }
  std::unique_ptr<mjf::MotionPool> pool(const Arm &a) const {
    return std::make_unique<mjf::MotionPool>(*a.panda, config, 1, false);
  }
  void rollout(mjf::MotionPool &p, const mjf::Checkpoint &parent, const double *c, int n,
               double *trace, size_t stride, mjf::RolloutResult &r) const {
    p.rollout(parent, c, 7, &n, 1, {}, &r, nullptr, 0, nullptr, trace, stride, nullptr, &kSpec);
  }
  mjf::MotionConfig mpc_config() const { return config; }
};

template <>
struct K<mjf::CartesianMotion> {
  static constexpr const char *kName = "CartesianMotion";
  static constexpr bool kHold = false;
  mjf::CartesianConfig config = [] {  // poses, unfiltered: a discontinuity faults
    mjf::CartesianConfig c;
    c.limit_rate = false;
    return c;
  }();
  std::array<double, 16> T0{};
  mjf::Checkpoint home(const Arm &a) {
    mjData *d = mj_copyData(nullptr, a.m, a.d);
    mjf::CartesianMotion c(*a.panda, config);
    c.start(d);
    T0 = c.O_T_EE_c();
    mjf::Checkpoint out = c.capture(d);
    mj_deleteData(d);
    return out;
  }
  int width() const { return 16; }
  void command(double s, double, double *out) const {
    std::copy(T0.begin(), T0.end(), out);
    out[12] += 0.02 * s;
  }
  std::unique_ptr<mjf::CartesianMotionPool> pool(const Arm &a) const {
    return std::make_unique<mjf::CartesianMotionPool>(*a.panda, config, 1, false);
  }
  void rollout(mjf::CartesianMotionPool &p, const mjf::Checkpoint &parent, const double *c, int n,
               double *trace, size_t stride, mjf::RolloutResult &r) const {
    p.rollout(parent, c, 16, nullptr, 0, &n, 1, {}, &r, nullptr, 0, nullptr, trace, stride,
              nullptr, &kSpec);
  }
  mjf::CartesianConfig mpc_config() const { return config; }
};

// n commands from tick k0 along the shape with the given handoffs.
template <class C>
std::vector<double> commands(const K<C> &k, double dt, std::int64_t k0, int n,
                             const std::vector<std::int64_t> &handoffs) {
  const int W = k.width();
  std::vector<double> out(static_cast<size_t>(n) * W);
  for (int i = 0; i < n; ++i) {
    const std::int64_t t = k0 + i;
    const double ds = (shape(t + 1, dt, handoffs) - shape(t - 1, dt, handoffs)) / (2 * dt);
    k.command(shape(t, dt, handoffs), ds, out.data() + size_t(i) * W);
  }
  return out;
}

// A run's logs.
struct Run {
  std::string name;
  mjf::MpcStatus status = mjf::MpcStatus::kIdle;
  int reason = 0;
  std::vector<mjf::MpcTickRecord> ticks;
  std::vector<double> rows;
  std::vector<mjf::MpcEvent> events;
  mjf::RolloutResult final;
  mjf::Checkpoint final_checkpoint;
  std::int64_t allocations = 0, dropped = 0;
  int row_width = 0;
  // Per switched decision: its rollout's trace rows and the number of periods rolled out.
  std::map<std::int64_t, std::vector<double>> rollouts;
  std::vector<std::string> notes;  // the planner's findings, checked after the run
};

template <class C>
using Script = std::function<void(mjf::Mpc<C> &, const mjf::PlanRequest &, Run &)>;

template <class C>
Run run(const std::string &name, const Arm &a, mjf::MpcOptions o,
        const typename mjf::MpcControl<C>::Config &config, const mjf::Checkpoint &parent,
        const std::vector<double> &initial, const Script<C> &script) {
  Run r;
  r.name = name;
  o.on_executor_start = [] { g_counting = true; };
  g_allocations = 0;
  mjf::Mpc<C> mpc(*a.panda, o, config);
  r.row_width = mpc.row_width();
  mpc.start(parent, initial.data(), static_cast<int>(initial.size() / mpc.command_width()));
  std::thread planner([&] {
    mjf::PlanRequest q;
    for (int after_end = 0;;) {
      const mjf::RequestStatus got = mpc.next_request(q, 0.05);
      if (got == mjf::RequestStatus::kEnded) break;
      if (got == mjf::RequestStatus::kTimeout) {
        if (mpc.status() != mjf::MpcStatus::kRunning && ++after_end > 20) {
          r.notes.push_back("next_request did not return kEnded after the end");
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
    r.notes.push_back("did not end within 30 s");
    mpc.stop();
    mpc.wait(1.0);
  }
  planner.join();
  r.status = mpc.status();
  r.reason = mpc.reason();
  r.ticks = mpc.ticks(&r.rows);
  r.events = mpc.events();
  r.final = mpc.final_result();
  r.final_checkpoint = mpc.final_checkpoint();
  r.allocations = g_allocations.load();
  r.dropped = mpc.dropped();
  return r;
}

std::uint64_t digest(const std::vector<double> &v) {
  std::uint64_t h = 1469598103934665603ull;  // FNV-1a
  const auto *p = reinterpret_cast<const unsigned char *>(v.data());
  for (size_t i = 0; i < v.size() * sizeof(double); ++i) h = (h ^ p[i]) * 1099511628211ull;
  return h;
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

const mjf::MpcEvent *resolution(const Run &r, std::int64_t decision) {
  for (const auto &e : r.events)
    if (e.generation == decision && e.kind != mjf::MpcEventKind::kStale) return &e;
  return nullptr;
}

void common(const Run &r) {
  const std::string n = r.name + ": ";
  for (const auto &note : r.notes) check(false, n + note);
  check(r.allocations == 0, n + "the executor allocated " + std::to_string(r.allocations));
  check(r.dropped == 0, n + "a log dropped entries");
  check(r.final.periods == static_cast<int>(r.ticks.size()),
        n + "final periods differ from the ticks logged");
}

FILE *g_report = nullptr;
bool g_first = true;
void report(const Run &r, const std::string &extra = "") {
  if (!g_report) return;
  std::fprintf(g_report,
               "%s\n    \"%s\": {\"status\": \"%s\", \"reason\": %d, \"ticks\": %zu, \"final\": "
               "{\"status\": \"%s\", \"branchable\": %s, \"periods\": %d, \"steps\": %lld, "
               "\"stop_step\": %d}, \"events\": \"%s\", \"rows\": \"%016llx\", "
               "\"executor_allocations\": %lld%s}",
               g_first ? "" : ",", r.name.c_str(), mjf::to_string(r.status), r.reason,
               r.ticks.size(), mjf::to_string(r.final.status),
               mjf::branchable(r.final.status) ? "true" : "false", r.final.periods,
               r.final.steps, r.final.stop_step, kinds(r).c_str(),
               static_cast<unsigned long long>(digest(r.rows)),
               static_cast<long long>(r.allocations), extra.c_str());
  g_first = false;
}

mjf::MpcOptions base_options(bool hold) {
  mjf::MpcOptions o;
  o.lead = 20, o.horizon = 60;
  o.fallback = hold ? mjf::MpcFallback::kHold : mjf::MpcFallback::kStop;
  o.clock = mjf::MpcClock::kDeterministic, o.default_delay = 5;
  return o;
}

template <class C>
double period_of(const Arm &a) {
  return std::is_same_v<C, mjf::Controller> ? a.panda->config().tick : a.m->opt.timestep;
}

// Continuity on control C: three decisions, each a 60-tick plan along the shape, rolled out on
// the control's pool from the request's predicted state; every executed tick of a switched plan
// equals its rollout's row.
template <class C>
void continuity(const Arm &a) {
  K<C> k;
  const mjf::Checkpoint home = k.home(a);
  const auto pool = k.pool(a);
  const double dt = period_of<C>(a);
  const int W = k.width(), H = 60;
  mjf::MpcOptions o = base_options(K<C>::kHold);
  // Under hold, the run ends once the third plan has run out. Under stop, a fourth decision is
  // delivered after it has, so the stop fallback ends the run through the control's stop.
  o.max_decisions = K<C>::kHold ? 3 : 4;
  if (!K<C>::kHold) o.delay = {5, 5, 5, 100};
  std::vector<std::int64_t> handoffs;
  const std::string name = a.name + " continuity " + K<C>::kName;
  const int row = pool->trace_layout(kSpec.columns).row;
  const Run r = run<C>(
      name, a, o, k.mpc_config(), home, commands(k, dt, 0, 50, {}),
      [&](mjf::Mpc<C> &mpc, const mjf::PlanRequest &q, Run &r) {
        handoffs.push_back(q.handoff);
        const std::vector<double> plan = commands(k, dt, q.handoff, H, handoffs);
        // The plan continues the committed commands: its first command is the next along the
        // shape after the last committed one.
        const std::vector<double> last = commands(k, dt, q.handoff - 1, 1, handoffs);
        if (!std::equal(last.begin(), last.end(), q.committed.end() - W))
          r.notes.push_back("decision " + std::to_string(q.decision) +
                            ": the committed commands are not the shape's");
        std::vector<double> trace(static_cast<size_t>(H) * row);
        mjf::RolloutResult res;
        try {
          k.rollout(*pool, q.predicted, plan.data(), H, trace.data(), row, res);
        } catch (const std::invalid_argument &e) {
          r.notes.push_back("decision " + std::to_string(q.decision) + "'s rollout: " + e.what());
        }
        r.rollouts[q.decision] = std::move(trace);
        if (res.status != mjf::RolloutStatus::kComplete)
          r.notes.push_back("decision " + std::to_string(q.decision) + "'s rollout ended " +
                            mjf::to_string(res.status));
        if constexpr (std::is_same_v<C, mjf::CartesianMotion>) {
          if (q.decision == 2) {  // a proposal discontinuous at T faults in its rollout
            std::vector<double> jump = plan;
            for (int i = 0; i < H; ++i) jump[size_t(i) * W + 12] += 0.01;  // 1 cm along x
            mjf::RolloutResult jr;
            k.rollout(*pool, q.predicted, jump.data(), H, nullptr, 0, jr);
            if (jr.status != mjf::RolloutStatus::kFault)
              r.notes.push_back(std::string("a discontinuous proposal's rollout ended ") +
                                mjf::to_string(jr.status));
          }
        }
        mpc.submit(q.decision, plan.data(), H);
      });
  common(r);
  check(r.row_width == row, name + ": the tick log's row is not the pool's trace row");
  check(r.status == mjf::MpcStatus::kExhausted,
        name + ": ended " + mjf::to_string(r.status) + ", not exhausted");
  int switched = 0;
  bool same = true;
  for (std::int64_t n = 1; n <= 3; ++n) {
    const mjf::MpcEvent *e = resolution(r, n);
    if (!e || e->kind != mjf::MpcEventKind::kSwitched) continue;
    ++switched;
    const std::vector<double> &trace = r.rollouts.at(n);
    int executed = 0;
    for (size_t i = 0; i < r.ticks.size(); ++i) {
      const mjf::MpcTickRecord &t = r.ticks[i];
      if (t.decision != n || (t.flags & mjf::kMpcExhausted)) continue;
      same = same && t.index < H &&
             std::memcmp(r.rows.data() + i * row, trace.data() + size_t(t.index) * row,
                         sizeof(double) * row) == 0;
      ++executed;
    }
    same = same && executed >= 20;
  }
  check(switched == 3, name + ": " + std::to_string(switched) + " of 3 decisions switched");
  check(same, name + ": an executed tick differs from its plan's rollout");
  check(mjf::branchable(r.final.status) == K<C>::kHold,
        name + ": final " + mjf::to_string(r.final.status) +
            (K<C>::kHold ? ", not branchable" : ", branchable after a halt"));
  report(r);
}

// The scene body at handoff, on CartesianImpedance: one decision (k 30, T 50), the box pushed
// by faults on the executor alone.
void scene(const Arm &a) {
  K<mjf::CartesianImpedance> k;
  const mjf::Checkpoint home = k.home(a);
  const double dt = a.m->opt.timestep;
  using CI = mjf::CartesianImpedance;
  struct Case {
    const char *name;
    bool bodies;
    double position, orientation;
    std::optional<std::array<double, 2>> velocity;
    std::int64_t from, to;
    double force;
    mjf::MpcEventKind expect;
  };
  const Case cases[] = {
      {"push, box checked", true, 0, 0, std::nullopt, 35, 40, 0.2, mjf::MpcEventKind::kInvalid},
      {"push, box not checked", false, 0, 0, std::nullopt, 35, 40, 0.2,
       mjf::MpcEventKind::kSwitched},
      {"push, below position tolerance", true, 1e-3, 1e-3, std::nullopt, 35, 40, 0.2,
       mjf::MpcEventKind::kSwitched},
      {"strike at T-1, velocity checked", true, 1e-3, 1e-3, std::array<double, 2>{0.005, 0.05}, 49,
       50, 1.0, mjf::MpcEventKind::kInvalid},
      {"strike at T-1, velocity not checked", true, 1e-3, 1e-3, std::nullopt, 49, 50, 1.0,
       mjf::MpcEventKind::kSwitched},
  };
  for (const Case &c : cases) {
    mjf::MpcOptions o = base_options(true);
    o.max_decisions = 1, o.max_ticks = 60;
    // The arm is unchanged by the push up to rounding: the constraint solver iterates over every
    // dof, the box's included (on the FR3, about 1e-15 rad at T).
    o.check.q = o.check.dq = 1e-9;
    if (c.bodies) o.check.bodies = {a.box};
    o.check.position = c.position, o.check.orientation = c.orientation;
    o.check.velocity = c.velocity;
    o.faults.body = a.box, o.faults.from = c.from, o.faults.to = c.to;
    o.faults.force = {0, c.force, 0};
    const std::string name = a.name + " scene " + c.name;
    const Run r = run<CI>(name, a, o, k.config, home, commands(k, dt, 0, 50, {}),
                          [&](mjf::Mpc<CI> &mpc, const mjf::PlanRequest &q, Run &) {
                            const std::vector<double> p =
                                commands(k, dt, q.handoff, 60, {q.handoff});
                            mpc.submit(q.decision, p.data(), 60);
                          });
    common(r);
    const mjf::MpcEvent *e = resolution(r, 1);
    char extra[200] = "";
    if (!e) {
      check(false, name + ": decision 1 not resolved");
    } else {
      check(e->kind == c.expect && e->tick == 50,
            name + ": decision 1 " + mjf::to_string(e->kind) + "@" + std::to_string(e->tick));
      check(e->q_error <= 1e-9 && e->dq_error <= 1e-9, name + ": the arm differs at T");
      // The errors are reported for the bodies checked, and only for them.
      check(c.bodies ? e->position_error > 0 : e->position_error == 0,
            name + ": position error " + std::to_string(e->position_error));
      check(!c.velocity || e->velocity_error[0] > (*c.velocity)[0],
            name + ": velocity error " + std::to_string(e->velocity_error[0]));
      check(c.velocity || e->velocity_error[0] == 0, name + ": velocity compared");
      if (c.position > 0)
        check(e->position_error < c.position && e->orientation_error < c.orientation,
              name + ": the box is not within its pose tolerances");
      std::snprintf(extra, sizeof extra,
                    ", \"position_error\": %.6e, \"orientation_error\": %.6e, "
                    "\"velocity_error\": [%.6e, %.6e]",
                    e->position_error, e->orientation_error, e->velocity_error[0],
                    e->velocity_error[1]);
    }
    report(r, extra);
  }
}

// JointImpedance's hold rule: decision 1's plan ends at rest and runs out at tick 110; decision 2
// is late (delivered at 130), so (q_d, 0) is held from 110; decision 3 switches at 150.
void joint_hold(const Arm &a) {
  using JI = mjf::JointImpedance;
  K<JI> k;
  const mjf::Checkpoint home = k.home(a);
  mjf::MpcOptions o = base_options(true);
  o.max_decisions = 3;
  o.delay = {5, 80, 5};
  o.trace.columns = mjf::kDefaultTrace | mjf::trace_bit(mjf::TraceGroup::kCommand);
  auto plan = [&](std::int64_t n) {  // q_d steps toward an offset, dq_d zero
    std::vector<double> p(60 * 14, 0.0);
    for (int i = 0; i < 60; ++i) {
      std::copy(k.q0.begin(), k.q0.end(), p.begin() + 14 * i);
      p[14 * i + 3] += 0.01 * static_cast<double>(n) * std::min(1.0, (i + 1) / 30.0);
    }
    return p;
  };
  auto moving = [&](std::vector<double> p) {  // the same, its last dq_d not zero
    p[14 * 59 + 7 + 3] = 1e-3;
    return p;
  };
  const std::vector<double> initial = plan(0);
  std::vector<double> init50(initial.begin(), initial.begin() + 50 * 14);
  auto script = [&](bool refuse) {
    return [&, refuse](mjf::Mpc<JI> &mpc, const mjf::PlanRequest &q, Run &r) {
      const std::vector<double> p = plan(q.decision);
      if (refuse && q.decision == 1) {
        const std::vector<double> bad = moving(p);
        bool threw = false;
        try {
          mpc.submit(q.decision, bad.data(), 60);
        } catch (const std::invalid_argument &) {
          threw = true;
        }
        if (!threw) r.notes.push_back("a plan ending with dq_d not zero was accepted under hold");
      }
      mpc.submit(q.decision, p.data(), 60);
    };
  };
  const Run clean = run<JI>(a.name + " joint hold", a, o, {}, home, init50, script(false));
  const Run refused =
      run<JI>(a.name + " joint hold, a moving plan refused", a, o, {}, home, init50, script(true));
  for (const Run *r : {&clean, &refused}) common(*r);
  const std::string n = clean.name + ": ";
  check(refused.rows == clean.rows && kinds(refused) == kinds(clean) &&
            refused.ticks.size() == clean.ticks.size(),
        refused.name + ": the run differs from one without the refused plan");
  check(kinds(clean) == "1:switched@50, 2:late@130, 3:switched@150", n + kinds(clean));
  const int W = clean.row_width;
  const int command = mjf::JointImpedancePool(*a.panda, 1, false)
                          .trace_layout(o.trace.columns)
                          .at(mjf::TraceGroup::kCommand);
  const std::vector<double> plan1 = plan(1);
  const std::vector<double> last(plan1.end() - 14, plan1.end());
  int held = 0;
  bool repeated = true;
  for (size_t i = 0; i < clean.ticks.size(); ++i) {
    const mjf::MpcTickRecord &t = clean.ticks[i];
    if (!(t.flags & mjf::kMpcExhausted)) continue;
    ++held;
    repeated = repeated && t.decision == 1 &&
               std::equal(last.begin(), last.end(), clean.rows.begin() + i * W + command);
  }
  check(held == 40 && repeated, n + std::to_string(held) + " held ticks, not 40 of (q_d, 0)");
  // At start, too: initial commands ending with dq_d not zero are refused under hold.
  bool threw = false;
  try {
    mjf::Mpc<JI> mpc(*a.panda, o);
    const std::vector<double> bad = moving(initial);
    mpc.start(home, bad.data(), 60);
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  check(threw, a.name + ": start accepted initial commands ending with dq_d not zero under hold");
  report(clean, ", \"held\": " + std::to_string(held));
  report(refused);
}

template <class C>
bool refused(const Arm &a, mjf::MpcOptions o, const typename mjf::MpcControl<C>::Config &c) {
  try {
    mjf::Mpc<C> mpc(*a.panda, o, c);
    return false;
  } catch (const std::invalid_argument &) {
    return true;
  }
}

void refusals(const Arm &a) {
  const mjf::MpcOptions hold = base_options(true), stop = base_options(false);
  check(refused<mjf::TorqueControl>(a, hold, {}), a.name + ": hold accepted with TorqueControl");
  for (mjf::MotionType t : {mjf::MotionType::kJointPosition, mjf::MotionType::kJointVelocity}) {
    mjf::MotionConfig c;
    c.type = t;
    check(refused<mjf::Motion>(a, hold, c), a.name + ": hold accepted with a Motion");
  }
  for (mjf::CartesianType t : {mjf::CartesianType::kPose, mjf::CartesianType::kVelocity}) {
    mjf::CartesianConfig c;
    c.type = t;
    check(refused<mjf::CartesianMotion>(a, hold, c),
          a.name + ": hold accepted with a CartesianMotion");
  }
  mjf::MotionConfig mt;
  mt.external_torque = true;
  check(refused<mjf::Motion>(a, stop, mt), a.name + ": a Motion with an external torque accepted");
  mjf::CartesianConfig ct;
  ct.external_torque = true;
  check(refused<mjf::CartesianMotion>(a, stop, ct),
        a.name + ": a CartesianMotion with an external torque accepted");
  check(!refused<mjf::JointImpedance>(a, hold, {}) && !refused<mjf::Controller>(a, hold, {}),
        a.name + ": hold refused where it is allowed");
}

// An application's stop at tick `at`, physics step `step` of the period (1-based).
class AtStep final : public mjf::Terminate {
 public:
  AtStep(std::int64_t at, int step, int code, bool every) : at_(at), step_(step), code_(code),
                                                             every_(every) {}
  std::unique_ptr<mjf::Terminate> clone() const override { return std::make_unique<AtStep>(*this); }
  bool every_step() const noexcept override { return every_; }
  int check(const mjf::StepView &v) noexcept override {
    return v.period == at_ && v.step == step_ ? code_ : 0;
  }

 private:
  std::int64_t at_;
  int step_, code_;
  bool every_;
};

bool pool_branches(const Arm &a, const mjf::Checkpoint &c) {
  mjf::Pool pool(*a.panda, 1, false);
  try {
    const int ticks = 1;
    pool.rollout(c, a.q0.data(), 7, &ticks, 1, {});
    return true;
  } catch (const std::invalid_argument &) {
    return false;
  }
}

void stops(const Arm &a) {
  // A torque command over the rate limit at decision 1's handoff: the control refuses it.
  {
    using TC = mjf::TorqueControl;
    K<TC> k;
    const mjf::Checkpoint home = k.home(a);
    mjf::MpcOptions o = base_options(false);
    o.max_decisions = 1;
    const double dt = a.m->opt.timestep;
    const Run r = run<TC>(a.name + " torque over its rate limit", a, o, k.config, home,
                          commands(k, dt, 0, 50, {}),
                          [&](mjf::Mpc<TC> &mpc, const mjf::PlanRequest &q, Run &) {
                            std::vector<double> p = commands(k, dt, q.handoff, 60, {});
                            for (int i = 0; i < 60; ++i) p[size_t(i) * 7 + 3] += 5.0;  // N m
                            mpc.submit(q.decision, p.data(), 60);
                          });
    common(r);
    check(r.status == mjf::MpcStatus::kFault && r.ticks.size() == 51 &&
              !mjf::branchable(r.final.status),
          r.name + ": ended " + mjf::to_string(r.status) + " after " +
              std::to_string(r.ticks.size()) + " ticks, final " + mjf::to_string(r.final.status));
    report(r);
  }
  // A Terminate in Controller's tick 60: inside it (step 4), and at its last step.
  using CT = mjf::Controller;
  K<CT> k;
  const mjf::Checkpoint home = k.home(a);
  const double dt = a.panda->config().tick;
  const int n = a.panda->config().substeps;
  for (const bool inside : {true, false}) {
    const AtStep term(60, inside ? 4 : n, 7, inside);
    mjf::MpcOptions o = base_options(true);
    o.terminate = &term;
    o.max_decisions = 1;
    o.max_ticks = 200;
    const Run r = run<CT>(a.name + (inside ? " Controller, a Terminate inside its tick"
                                           : " Controller, a Terminate at its tick's end"),
                          a, o, {}, home, commands(k, dt, 0, 50, {}),
                          [&](mjf::Mpc<CT> &mpc, const mjf::PlanRequest &q, Run &) {
                            const std::vector<double> p = commands(k, dt, q.handoff, 60, {q.handoff});
                            mpc.submit(q.decision, p.data(), 60);
                          });
    common(r);
    const mjf::RolloutStatus want = inside ? mjf::RolloutStatus::kJudgeStep : mjf::RolloutStatus::kJudge;
    const int step = inside ? 4 : n;
    check(r.status == mjf::MpcStatus::kTerminated && r.reason == 7 && r.ticks.size() == 61 &&
              r.final.status == want && r.final.stop_step == step &&
              r.final.steps == 60 * n + step,
          r.name + ": ended " + mjf::to_string(r.status) + ", final " +
              mjf::to_string(r.final.status) + " stop_step " + std::to_string(r.final.stop_step) +
              " steps " + std::to_string(r.final.steps));
    check(mjf::branchable(r.final.status) == !inside &&
              pool_branches(a, r.final_checkpoint) == !inside,
          r.name + ": the final checkpoint's branchability");
    report(r);
  }
}

}  // namespace

int main(int argc, char **argv) {
  const char *out = nullptr;
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--out") == 0 && i + 1 < argc) {
      out = argv[++i];
    } else {
      std::fprintf(stderr, "usage: mpc_controls [--out report.json]\n");
      return 2;
    }
  }
  if (out) {
    g_report = std::fopen(out, "w");
    if (!g_report) {
      std::perror(out);
      return 2;
    }
    std::fprintf(g_report, "{\n  \"runs\": {");
  }
  Arm arms[2];
  make_arm(arms[0], "panda", MJF_PANDA_XML, mjf::PandaConfig::panda());
  make_arm(arms[1], "fr3", MJF_FR3_XML, mjf::PandaConfig::fr3());
  for (const Arm &a : arms) {
    continuity<mjf::CartesianImpedance>(a);
    continuity<mjf::Controller>(a);
    continuity<mjf::TorqueControl>(a);
    continuity<mjf::JointImpedance>(a);
    continuity<mjf::Motion>(a);
    continuity<mjf::CartesianMotion>(a);
    scene(a);
    joint_hold(a);
    refusals(a);
    stops(a);
  }
  if (g_report) {
    std::fprintf(g_report, "\n  },\n  \"failures\": %d\n}\n", failures);
    std::fclose(g_report);
  }
  for (Arm &a : arms) {
    mj_deleteData(a.d);
    mj_deleteModel(a.m);
  }
  std::printf("mpc_controls: %d failure(s)\n", failures);
  return failures ? 1 : 0;
}
