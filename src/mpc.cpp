// Model-predictive control while the arm moves (mpc.hpp, docs/mpc.md, issue #52).
#include "mj_franka/mpc.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <string>

namespace mj_franka {

namespace {

using Clock = std::chrono::steady_clock;

std::int64_t since(Clock::time_point t0) {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - t0).count();
}

// A single-producer, single-consumer log of preallocated entries: push never allocates (it copies
// into an entry whose buffers already have their size) and never waits; a full log drops.
template <class T>
class Log {
 public:
  void init(int n, const T &shape) { buf_.assign(static_cast<size_t>(n), shape); }
  template <class F>
  bool push(F &&fill) {
    const std::int64_t w = written_.load(std::memory_order_relaxed);
    if (w - read_.load(std::memory_order_acquire) >= static_cast<std::int64_t>(buf_.size()))
      return false;
    fill(buf_[w % buf_.size()]);
    written_.store(w + 1, std::memory_order_release);
    return true;
  }
  std::vector<T> drain() {
    const std::int64_t r = read_.load(std::memory_order_relaxed);
    const std::int64_t w = written_.load(std::memory_order_acquire);
    std::vector<T> out;
    out.reserve(static_cast<size_t>(w - r));
    for (std::int64_t k = r; k < w; ++k) out.push_back(buf_[k % buf_.size()]);
    read_.store(w, std::memory_order_release);
    return out;
  }

 private:
  std::vector<T> buf_;
  std::atomic<std::int64_t> written_{0}, read_{0};
};

// The approach to the start (#38's): 1.5 s to the start, then 2 s holding it. Generation 0.
constexpr int kApproach = 3500;

double norm3(const double *a) { return std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]); }

}  // namespace

std::array<double, 3> SphereTask::start() const {
  return {center[0] - half * std::cos(heading), center[1] - half * std::sin(heading),
          center[2] - half * 0.0};
}
std::array<double, 3> SphereTask::goal() const {
  return {center[0] + half * std::cos(heading), center[1] + half * std::sin(heading),
          center[2] + half * 0.0};
}

mjModel *sphere_scene(const char *panda_xml, const SphereTask &task) {
  char error[1000] = "";
  mjSpec *spec = mj_parseXML(panda_xml, nullptr, error, sizeof error);
  if (!spec) throw std::runtime_error(std::string("cannot load the Panda: ") + error);
  mjsGeom *g = mjs_addGeom(mjs_findBody(spec, "world"), nullptr);
  mjs_setName(g->element, "sphere");
  g->type = mjGEOM_SPHERE;
  g->size[0] = task.radius, g->size[1] = 0, g->size[2] = 0;
  for (int i = 0; i < 3; ++i) g->pos[i] = task.center[i];
  const float rgba[4] = {0.85f, 0.35f, 0.25f, 1.0f};
  std::copy(rgba, rgba + 4, g->rgba);
  g->contype = 1, g->conaffinity = 2;  // the arm's collision geoms: contype 2, conaffinity 3
  g->priority = 1;
  g->solref[0] = 0.05, g->solref[1] = 1.0;
  g->friction[0] = 0.1, g->friction[1] = 0.005, g->friction[2] = 0.0001;
  mjModel *m = mj_compile(spec, nullptr);
  mj_deleteSpec(spec);
  if (!m) throw std::runtime_error("the sphere scene does not compile");
  return m;
}

const char *to_string(MpcStatus s) {
  switch (s) {
    case MpcStatus::kIdle: return "idle";
    case MpcStatus::kRunning: return "running";
    case MpcStatus::kReached: return "reached";
    case MpcStatus::kExhausted: return "exhausted";
    case MpcStatus::kReflex: return "reflex";
    case MpcStatus::kStopped: return "stopped";
  }
  return "?";
}

const char *to_string(MpcEventKind k) {
  switch (k) {
    case MpcEventKind::kSwitched: return "switched";
    case MpcEventKind::kLate: return "late";
    case MpcEventKind::kStale: return "stale";
    case MpcEventKind::kInvalid: return "invalid";
    case MpcEventKind::kNoWinner: return "no_winner";
  }
  return "?";
}

// A plan slot. The planner writes a free slot and marks it ready; the executor takes it, and
// frees it when it is discarded or replaced. state is the only shared field while ready.
struct SphereMpc::Plan {
  enum State : int { kFree = 0, kReady = 1, kPending = 2, kActive = 3 };
  std::atomic<int> state{kFree};
  std::int64_t generation = 0, handoff = 0, delivered = 0;
  int winner = -1, length = 0;
  bool validate = true, contact = false;
  std::array<double, 7> q{}, dq{};
  std::vector<double> targets;  // capacity x 16
};

// The executor's snapshot for one decision: the state at the start of tick k and the committed
// targets over [k, k + lead). One at a time: the next is taken once this decision is resolved.
struct SphereMpc::Snapshot {
  std::atomic<std::int64_t> seq{0};  // n + 1 once decision n's snapshot is written
  std::int64_t tick = 0, handoff = 0;
  Checkpoint state;
  std::vector<double> committed;  // lead x 16
  std::array<double, 3> reference{};
};

struct SphereMpc::Impl {
  static constexpr int kSlots = 5;
  mjData *d = nullptr, *pd = nullptr;  // the executor's and the planner's
  std::unique_ptr<CartesianImpedance> control, predictor;
  std::unique_ptr<ImpedancePool> pool;
  std::vector<char> arm;  // per body: part of the arm
  std::array<double, 16> T0{};  // the tool pose at home: every target's orientation
  int link7 = -1;
  Plan slots[kSlots];
  Snapshot snap;
  std::atomic<std::int64_t> planner_done{0};  // decisions completed (published or abandoned)
  std::atomic<bool> executor_done{false};
  Clock::time_point t0;
  Log<MpcTick> ticks;
  Log<MpcEvent> events;
  Log<MpcDecision> decisions;
  // The planner's buffers.
  Checkpoint branch;
  std::vector<double> candidates, trace;
  std::vector<int> periods;
  std::vector<Checkpoint> children;
  std::vector<ImpedanceResult> results;
  MpcDecision record;
  std::vector<double> previous;  // the previous winner's targets (a republished stale copy)
  int previous_length = 0;
  ~Impl() {
    if (d) mj_deleteData(d);
    if (pd) mj_deleteData(pd);
  }
};

SphereMpc::SphereMpc(const PandaModel &panda, MpcConfig config)
    : panda_(panda), c_(std::move(config)), s_(std::make_unique<Impl>()) {
  const MpcTiming &t = c_.timing;
  const int n = static_cast<int>(c_.task.offsets.size());
  if (n < 1 || c_.task.horizon < 1) throw std::invalid_argument("no candidates");
  if (t.lead < 1 || t.lead > kApproach || t.max_decisions < 1)
    throw std::invalid_argument("timing needs 1 <= lead <= 3500 and max_decisions >= 1");
  if (c_.clock == MpcClock::kDeterministic &&
      (c_.default_delay_ticks < 1 ||
       std::any_of(c_.delay.begin(), c_.delay.end(), [](int x) { return x < 1; })))
    throw std::invalid_argument("deterministic delays must be at least 1 tick");
  const mjModel *m = panda.model();
  Impl &s = *s_;
  s.d = mj_makeData(m);
  s.pd = mj_makeData(m);
  s.control = std::make_unique<CartesianImpedance>(panda, c_.impedance);
  s.predictor = std::make_unique<CartesianImpedance>(panda, c_.impedance);
  s.pool = std::make_unique<ImpedancePool>(panda, c_.impedance, c_.workers, c_.pin);
  const int first = m->jnt_bodyid[m->actuator_trnid[2 * panda.actuators[0]]];  // link1
  s.arm.assign(m->nbody, 0);
  for (int b = 1; b < m->nbody; ++b) {
    int a = b;
    while (a > 0 && a != first) a = m->body_parentid[a];
    s.arm[b] = a == first;
  }
  s.link7 = mj_name2id(m, mjOBJ_BODY, "link7");
  if (s.link7 < 0) throw std::invalid_argument("the model has no link7");
  const int capacity = std::max(c_.task.horizon, kApproach);
  for (Plan &p : s.slots) p.targets.assign(static_cast<size_t>(capacity) * 16, 0.0);
  mj_resetDataKeyframe(m, s.d, mj_name2id(m, mjOBJ_KEY, "home"));
  mj_forward(m, s.d);
  s.control->start(s.d);
  {
    std::array<double, 7> q;
    for (int j = 0; j < 7; ++j) q[j] = s.d->qpos[panda.qadr[j]];
    s.T0 = s.control->forward(q);
  }
  s.snap.state = s.control->capture(s.d);
  s.snap.committed.assign(static_cast<size_t>(t.lead) * 16, 0.0);
  s.branch = s.control->capture(s.d);
  s.candidates.assign(static_cast<size_t>(n) * c_.task.horizon * 16, 0.0);
  s.trace.assign(static_cast<size_t>(n) * c_.task.horizon * kImpedanceTraceWidth, 0.0);
  s.periods.assign(n, c_.task.horizon);
  s.children.assign(n, s.control->capture(s.d));
  s.results.assign(n, {});
  s.previous.assign(static_cast<size_t>(c_.task.horizon) * 16, 0.0);
  MpcDecision shape;
  shape.branched.assign(s.branch.world().size(), 0.0);
  shape.behavior.assign(n, 0), shape.rejected.assign(n, 0), shape.status.assign(n, 0);
  shape.periods.assign(n, 0), shape.score.assign(n, 0.0);
  shape.winner_trace.assign(static_cast<size_t>(c_.task.horizon) * kImpedanceTraceWidth, 0.0);
  s.record = shape;
  if (c_.record_traces) shape.traces.assign(s.trace.size(), 0.0);
  s.ticks.init(c_.tick_log, MpcTick{});
  s.events.init(c_.event_log, MpcEvent{});
  s.decisions.init(c_.decision_log, shape);
}

SphereMpc::~SphereMpc() {
  stop();
  if (executor_.joinable()) executor_.join();
  if (planner_.joinable()) planner_.join();
}

bool SphereMpc::arm_contact(const mjData *d) const {
  const mjModel *m = panda_.model();
  for (int c = 0; c < d->ncon; ++c)
    if (s_->arm[m->geom_bodyid[d->contact[c].geom[0]]] ||
        s_->arm[m->geom_bodyid[d->contact[c].geom[1]]])
      return true;
  return false;
}

std::vector<double> SphereMpc::candidates(const std::array<double, 3> &r0) const {
  const SphereTask &k = c_.task;
  const std::array<double, 3> goal = k.goal();
  const int n = static_cast<int>(k.offsets.size()), H = k.horizon;
  double chord[3], u[3], normal[3];
  for (int i = 0; i < 3; ++i) chord[i] = goal[i] - r0[i];
  const double cn = std::max(norm3(chord), 1e-12);
  for (int i = 0; i < 3; ++i) u[i] = chord[i] / cn;
  const double h = std::max(std::hypot(u[0], u[1]), 1e-12);
  normal[0] = -u[1] / h, normal[1] = u[0] / h, normal[2] = 0.0 / h;
  std::vector<double> out(static_cast<size_t>(n) * H * 16);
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
      std::copy(s_->T0.begin(), s_->T0.end(), T);
      for (int i = 0; i < 3; ++i) T[12 + i] = r0[i] + s * chord[i] + w * normal[i];
    }
  }
  return out;
}

void SphereMpc::start() {
  if (status() != MpcStatus::kIdle) throw std::logic_error("a run starts once");
  Impl &s = *s_;
  // The approach (#38's): the reference moves to the start (sin^2, 1.5 s) and holds 2 s.
  Plan &a = s.slots[0];
  const std::array<double, 3> p = c_.task.start();
  for (int k = 1; k <= kApproach; ++k) {
    const double v = std::sin(std::numbers::pi / 2 * std::min(k, 1500) / 1500);
    const double f = v * v;
    double *T = a.targets.data() + 16 * (k - 1);
    std::copy(s.T0.begin(), s.T0.end(), T);
    for (int i = 0; i < 3; ++i) T[12 + i] = s.T0[12 + i] + f * (p[i] - s.T0[12 + i]);
  }
  a.length = kApproach, a.generation = 0;
  a.state.store(Plan::kActive);
  status_.store(MpcStatus::kRunning, std::memory_order_release);
  s.t0 = Clock::now();
  planner_ = std::thread([this] { planner(); });
  executor_ = std::thread([this] { executor(); });
}

void SphereMpc::stop() { stop_.store(true, std::memory_order_release); }

bool SphereMpc::wait(double timeout_s) {
  const auto until = Clock::now() + std::chrono::duration_cast<Clock::duration>(
                                        std::chrono::duration<double>(timeout_s));
  while (!s_->executor_done.load(std::memory_order_acquire)) {
    if (timeout_s >= 0 && Clock::now() >= until) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  if (executor_.joinable()) executor_.join();
  if (planner_.joinable()) planner_.join();
  return true;
}

std::vector<MpcTick> SphereMpc::ticks() { return s_->ticks.drain(); }
std::vector<MpcEvent> SphereMpc::events() { return s_->events.drain(); }
std::vector<MpcDecision> SphereMpc::decisions() { return s_->decisions.drain(); }

void SphereMpc::executor() {
  Impl &s = *s_;
  const MpcTiming &t = c_.timing;
  const bool det = c_.clock == MpcClock::kDeterministic;
  if (c_.on_executor_start) c_.on_executor_start();
  Plan *active = &s.slots[0], *pending = nullptr;
  std::int64_t index = 0, max_seen = 0;
  // The decision the planner is working on (-1: none), its delivery tick (deterministic), and
  // how many decisions have been requested.
  int awaited = -1, requested = 0;
  std::int64_t delivery = -1;
  std::array<double, kImpedanceTraceWidth> row{};
  for (int j = 0; j < 7; ++j) row[1 + j] = s.d->qpos[panda_.qadr[j]];
  {
    std::array<double, 7> q;
    std::copy(row.begin() + 1, row.begin() + 8, q.begin());
    const std::array<double, 16> T = s.control->forward(q);
    std::copy(T.begin() + 12, T.begin() + 15, row.begin() + 8);
    row[11] = arm_contact(s.d) ? 1.0 : 0.0;
  }
  auto event = [&](MpcEventKind kind, const Plan &p, std::int64_t tick, double qe, double dqe) {
    if (!s.events.push([&](MpcEvent &e) {
          e = {kind, p.generation, tick, p.handoff, p.delivered, qe, dqe};
        }))
      event_dropped_.fetch_add(1);
  };
  // A plan is resolved (switched, late, invalid, or without a winner): the next snapshot may be
  // taken this tick.
  auto resolve = [&](const Plan &p) {
    if (p.generation == awaited + 1) awaited = -1;
  };
  const std::array<double, 3> goal = c_.task.goal();
  MpcStatus end = MpcStatus::kStopped;
  for (std::int64_t tick = 0;; ++tick) {
    if (stop_.load(std::memory_order_acquire)) break;
    if (!det) std::this_thread::sleep_until(s.t0 + std::chrono::milliseconds(tick));
    const std::int64_t wall = since(s.t0);
    std::uint32_t flags = 0;
    // The deterministic clock: the awaited decision arrives at its delivery tick, once it is done.
    if (det && awaited >= 0 && tick == delivery)
      for (std::int64_t v; (v = s.planner_done.load(std::memory_order_acquire)) < awaited + 1 &&
                           !stop_.load(std::memory_order_acquire);)
        s.planner_done.wait(v);
    // New plans.
    for (Plan &p : s.slots) {
      if (p.state.load(std::memory_order_acquire) != Plan::kReady) continue;
      if (det && p.delivered > tick) continue;
      if (!det) p.delivered = tick;
      if (p.generation <= max_seen) {  // not the awaited decision: nothing to resolve
        event(MpcEventKind::kStale, p, tick, 0, 0);
        p.state.store(Plan::kFree, std::memory_order_release);
        continue;
      }
      max_seen = p.generation;
      if (p.winner >= 0 && p.delivered <= p.handoff) {
        pending = &p;  // at most one: the next snapshot waits for it to resolve
        p.state.store(Plan::kPending, std::memory_order_release);
        continue;
      }
      event(p.winner < 0 ? MpcEventKind::kNoWinner : MpcEventKind::kLate, p, tick, 0, 0);
      resolve(p);
      p.state.store(Plan::kFree, std::memory_order_release);
    }
    // Its handoff: switch if the state is the one predicted.
    if (pending && pending->handoff == tick) {
      double qe = 0.0, dqe = 0.0;
      bool same = row[11] == (pending->contact ? 1.0 : 0.0);
      for (int j = 0; j < 7; ++j) {
        const double q = s.d->qpos[panda_.qadr[j]], dq = s.d->qvel[panda_.dadr[j]];
        qe = std::max(qe, std::abs(q - pending->q[j]));
        dqe = std::max(dqe, std::abs(dq - pending->dq[j]));
        same = same && q == pending->q[j] && dq == pending->dq[j];
      }
      resolve(*pending);
      if (pending->validate && !same) {
        event(MpcEventKind::kInvalid, *pending, tick, qe, dqe);
        pending->state.store(Plan::kFree, std::memory_order_release);
      } else {
        event(MpcEventKind::kSwitched, *pending, tick, qe, dqe);
        active->state.store(Plan::kFree, std::memory_order_release);
        active = pending;
        active->state.store(Plan::kActive, std::memory_order_release);
        index = 0;
        flags |= kMpcSwitch;
      }
      pending = nullptr;
    }
    // The goal, once a decision has been executed.
    if (active->generation > 0) {
      const double dd[3] = {row[8] - goal[0], row[9] - goal[1], row[10] - goal[2]};
      if (norm3(dd) <= c_.task.goal_tolerance) {
        end = MpcStatus::kReached;
        break;
      }
    }
    auto target = [&](std::int64_t i) {
      return active->targets.data() + 16 * std::min<std::int64_t>(i, active->length - 1);
    };
    // The next decision: as soon as none is outstanding, and the approach is lead ticks from its
    // end. Its handoff is lead ticks later; the committed targets until then are the active plan's.
    if (awaited < 0 && !pending && requested < t.max_decisions &&
        tick >= kApproach - t.lead) {
      Snapshot &sn = s.snap;
      s.control->capture_into(s.d, sn.state);
      for (int j = 0; j < t.lead; ++j)
        std::copy(target(index + j), target(index + j) + 16, sn.committed.begin() + 16 * j);
      std::copy(target(index + t.lead - 1) + 12, target(index + t.lead - 1) + 15,
                sn.reference.begin());
      sn.tick = tick, sn.handoff = tick + t.lead;
      awaited = requested++;
      delivery = tick + delay(awaited);
      sn.seq.store(awaited + 1, std::memory_order_release);
      flags |= kMpcSnapshot;
    }
    if (awaited < 0 && !pending && requested == t.max_decisions && index >= active->length) {
      end = MpcStatus::kExhausted;  // every decision made, and the last plan has run out
      break;
    }
    // One period.
    if (index >= active->length) flags |= kMpcExhausted;
    const double *T = target(index);
    if (tick == c_.perturb_from || tick == c_.perturb_to) {
      const bool on = tick == c_.perturb_from;
      for (int i = 0; i < 3; ++i) s.d->xfrc_applied[6 * s.link7 + i] = on ? c_.perturb_force[i] : 0;
    }
    const ImpedanceStep &st = s.control->step(s.d, T);
    row[0] = st.torque.time;
    std::copy(st.torque.q.begin(), st.torque.q.end(), row.begin() + 1);
    const std::array<double, 16> P = s.control->forward(st.torque.q);
    std::copy(P.begin() + 12, P.begin() + 15, row.begin() + 8);
    row[11] = arm_contact(s.d) ? 1.0 : 0.0;
    std::copy(st.torque.load.begin(), st.torque.load.end(), row.begin() + 12);
    const bool reflex = s.control->status() != MotionStatus::kRunning;
    if (reflex) flags |= kMpcReflex;
    if (!s.ticks.push([&](MpcTick &k) {
          k.tick = tick, k.wall_ns = wall, k.generation = active->generation;
          k.index = index, k.flags = flags;
          std::copy(T + 12, T + 15, k.target.begin());
          k.row = row;
        }))
      tick_dropped_.fetch_add(1);
    ++index;
    if (reflex) {
      end = MpcStatus::kReflex;
      break;
    }
  }
  status_.store(end, std::memory_order_release);
  s.executor_done.store(true, std::memory_order_release);
  stop_.store(true, std::memory_order_release);
}

int SphereMpc::delay(int n) const {
  return n < static_cast<int>(c_.delay.size()) ? c_.delay[n] : c_.default_delay_ticks;
}

void SphereMpc::planner() {
  Impl &s = *s_;
  const MpcTiming &t = c_.timing;
  const SphereTask &task = c_.task;
  const bool det = c_.clock == MpcClock::kDeterministic;
  const int n = static_cast<int>(task.offsets.size()), H = task.horizon;
  const std::array<double, 3> goal = task.goal();
  auto finish = [&](int d) {
    s.planner_done.store(d + 1, std::memory_order_release);
    s.planner_done.notify_all();
  };
  for (int d = 0; d < t.max_decisions; ++d) {
    Snapshot &sn = s.snap;
    while (sn.seq.load(std::memory_order_acquire) < d + 1) {
      if (stop_.load(std::memory_order_acquire)) return finish(t.max_decisions);
      std::this_thread::sleep_for(std::chrono::microseconds(200));  // and notice stop()
    }
    // The executor writes the next snapshot only once this decision is resolved, after it is
    // published: the snapshot is the planner's until then.
    const std::int64_t wall_snapshot = since(s.t0);
    const std::int64_t k = sn.tick, T = sn.handoff;
    // The state at T: the committed targets over [k, T) once, in private (stale: k's state).
    s.predictor->restore(s.pd, sn.state);
    if (!c_.stale)
      for (int j = 0; j < t.lead && s.predictor->status() == MotionStatus::kRunning; ++j)
        s.predictor->step(s.pd, sn.committed.data() + 16 * j);
    MpcDecision &r = s.record;
    r.generation = d + 1, r.snapshot = k, r.handoff = T;
    r.delivered = det ? k + delay(d) : 0;
    r.wall_snapshot_ns = wall_snapshot;
    r.reference = sn.reference;
    r.winner = -1;
    if (s.predictor->status() != MotionStatus::kRunning) {  // the committed targets end in a stop
      r.wall_predicted_ns = r.wall_rolled_ns = r.wall_ready_ns = since(s.t0);
    } else {
      s.predictor->capture_into(s.pd, s.branch);
      std::copy(s.branch.world().begin(), s.branch.world().end(), r.branched.begin());
      for (int j = 0; j < 7; ++j) {
        r.q[j] = s.pd->qpos[panda_.qadr[j]];
        r.dq[j] = s.pd->qvel[panda_.dadr[j]];
      }
      r.contact = arm_contact(s.pd);
      r.wall_predicted_ns = since(s.t0);
      const std::vector<double> targets = candidates(r.reference);
      std::copy(targets.begin(), targets.end(), s.candidates.begin());
      // 0.4's ImpedanceResult form: the MPC loop moves to RolloutResult with #102.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
      s.pool->rollout(s.branch, s.candidates.data(), static_cast<size_t>(H) * 16,
                      s.periods.data(), n, s.children, s.results.data(), nullptr, s.trace.data(),
                      static_cast<size_t>(H) * kImpedanceTraceWidth);
#pragma GCC diagnostic pop
      r.wall_rolled_ns = since(s.t0);
      // Judge each candidate on its realized states (#38's, tests/mpc_reference.py's judge).
      const std::array<double, 16> P = s.predictor->forward(r.q);
      const double start[3] = {P[12], P[13], P[14]};
      double reach[3] = {goal[0] - start[0], goal[1] - start[1], goal[2] - start[2]};
      const double rn = norm3(reach);
      for (double &x : reach) x /= rn;
      const double dg[3] = {start[0] - goal[0], start[1] - goal[1], start[2] - goal[2]};
      const double start_distance = norm3(dg);
      double best = 0.0;
      for (int c = 0; c < n; ++c) {
        const double *rows = s.trace.data() + static_cast<size_t>(c) * H * kImpedanceTraceWidth;
        const int periods = s.results[c].periods;
        auto ee = [&](int i) { return rows + static_cast<size_t>(i) * kImpedanceTraceWidth + 8; };
        int first = -1, last = -1, e0 = -1, e1 = -1;
        for (int i = 0; i < periods; ++i) {
          if (rows[static_cast<size_t>(i) * kImpedanceTraceWidth + 11] != 1.0) continue;
          if (last >= 0 && i - last <= task.contact_gap)
            last = i;
          else
            first = last = i;
          if (e0 < 0 || last - first > e1 - e0) e0 = first, e1 = last;
        }
        int behavior;
        if (s.results[c].status != MotionStatus::kRunning) {
          behavior = 0;
        } else if (e0 < 0) {
          behavior = 3;
        } else {
          const double *a = ee(e0), *b = ee(e1);
          const double progress =
              (b[0] - a[0]) * reach[0] + (b[1] - a[1]) * reach[1] + (b[2] - a[2]) * reach[2];
          behavior = e1 - e0 + 1 >= task.slide_periods && progress >= task.slide_progress ? 1 : 2;
        }
        double force = 0.0, path = 0.0;
        for (int i = 0; i < periods; ++i) {
          force += norm3(rows + static_cast<size_t>(i) * kImpedanceTraceWidth + 12 + 7);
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
        const double score = 0.0 + end / 0.1 + task.w_contact * force + task.w_motion * path;
        const int rejected = behavior == 0                                           ? 1
                             : end > task.goal_tolerance && start_distance - end < task.stall ? 2
                                                                                             : 0;
        r.behavior[c] = behavior, r.rejected[c] = rejected, r.score[c] = score;
        r.status[c] = static_cast<int>(s.results[c].status), r.periods[c] = periods;
        if (rejected == 0 && (r.winner < 0 || score < best)) r.winner = c, best = score;
      }
      if (r.winner >= 0)
        std::copy(s.trace.begin() + static_cast<size_t>(r.winner) * H * kImpedanceTraceWidth,
                  s.trace.begin() + static_cast<size_t>(r.winner + 1) * H * kImpedanceTraceWidth,
                  r.winner_trace.begin());
    }
    if (!det && d < static_cast<int>(c_.delay.size()) && c_.delay[d] > 0)
      std::this_thread::sleep_for(std::chrono::milliseconds(c_.delay[d]));
    // Publish into a free slot: the winner's whole horizon.
    auto publish = [&](std::int64_t generation, int winner, const double *targets) {
      for (Plan &p : s.slots) {
        if (p.state.load(std::memory_order_acquire) != Plan::kFree) continue;
        p.generation = generation, p.handoff = T, p.delivered = r.delivered;
        p.winner = winner, p.length = H;
        p.validate = !c_.stale, p.contact = r.contact, p.q = r.q, p.dq = r.dq;
        if (targets) std::copy(targets, targets + 16 * static_cast<size_t>(H), p.targets.begin());
        p.state.store(Plan::kReady, std::memory_order_release);
        return true;
      }
      return false;
    };
    const double *winner_targets =
        r.winner >= 0 ? s.candidates.data() + static_cast<size_t>(r.winner) * H * 16 : nullptr;
    r.wall_ready_ns = since(s.t0);
    // Record first: once published, the executor may resolve it and request the next snapshot.
    if (!s.decisions.push([&](MpcDecision &out) {
          out.generation = r.generation, out.snapshot = r.snapshot, out.handoff = r.handoff;
          out.delivered = r.delivered, out.wall_snapshot_ns = r.wall_snapshot_ns;
          out.wall_predicted_ns = r.wall_predicted_ns, out.wall_rolled_ns = r.wall_rolled_ns;
          out.wall_ready_ns = r.wall_ready_ns, out.winner = r.winner, out.reference = r.reference;
          std::copy(r.branched.begin(), r.branched.end(), out.branched.begin());
          out.q = r.q, out.dq = r.dq, out.contact = r.contact;
          std::copy(r.behavior.begin(), r.behavior.end(), out.behavior.begin());
          std::copy(r.rejected.begin(), r.rejected.end(), out.rejected.begin());
          std::copy(r.status.begin(), r.status.end(), out.status.begin());
          std::copy(r.periods.begin(), r.periods.end(), out.periods.begin());
          std::copy(r.score.begin(), r.score.end(), out.score.begin());
          std::copy(r.winner_trace.begin(), r.winner_trace.end(), out.winner_trace.begin());
          if (c_.record_traces) std::copy(s.trace.begin(), s.trace.end(), out.traces.begin());
        }))
      decision_dropped_.fetch_add(1);
    // A republished copy of the previous plan (an injected fault) goes first, so the executor
    // sees it no later than this decision's.
    if (std::find(c_.republish_stale_after.begin(), c_.republish_stale_after.end(), d) !=
            c_.republish_stale_after.end() &&
        s.previous_length > 0)
      publish(r.generation - 1, 0, s.previous.data());
    if (winner_targets) {
      std::copy(winner_targets, winner_targets + 16 * static_cast<size_t>(H), s.previous.begin());
      s.previous_length = H;
    }
    publish(r.generation, r.winner, winner_targets);
    finish(d);
  }
}

}  // namespace mj_franka
