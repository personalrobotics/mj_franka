// Model-predictive control while the arm moves (mpc.hpp, docs/mpc.md, issue #52).
#include "mj_franka/mpc.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <string>

#include <map>
#include <mutex>
#include <span>
#include <thread>

#include "mj_franka/select.hpp"
#include "mpc_access.hpp"
#include "mpc_log.hpp"

namespace mj_franka {

namespace {

using Clock = std::chrono::steady_clock;

std::int64_t since(Clock::time_point t0) {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - t0).count();
}

// The approach to the start (#38's): 1.5 s to the start, then 2 s holding it. Decision 0.
constexpr int kApproach = 3500;

double norm3(const double *a) { return std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]); }

// The goal, once a decision has been executed: the tool within goal_tolerance of it, after a
// physics step (NearStop, the control's own forward kinematics) of a plan other than the approach.
class GoalReached final : public Terminate {
 public:
  GoalReached(const PandaModel &panda, const ImpedanceConfig &c, const SphereTask &task)
      : near_(panda, c.F_T_NE, c.NE_T_EE, task.goal(), task.goal_tolerance) {}
  std::unique_ptr<Terminate> clone() const override {
    return std::make_unique<GoalReached>(*this);
  }
  int check(const StepView &v) noexcept override { return v.id > 0 ? near_.check(v) : 0; }
  std::uint64_t model_id() const noexcept override { return near_.model_id(); }

 private:
  NearStop near_;
};

// A candidate's status in 0.4's ImpedanceResult form, which MpcDecision::status records: the
// control's MotionStatus where its rollout ended (running: every period).
int motion_status(RolloutStatus s) {
  switch (s) {
    case RolloutStatus::kComplete: return static_cast<int>(MotionStatus::kRunning);
    case RolloutStatus::kFinished: return static_cast<int>(MotionStatus::kFinished);
    case RolloutStatus::kReflex: return static_cast<int>(MotionStatus::kReflex);
    case RolloutStatus::kStopForce: return static_cast<int>(MotionStatus::kStopped);
    default: return static_cast<int>(MotionStatus::kFault);
  }
}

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
    case MpcStatus::kTerminated: return "terminated";
    case MpcStatus::kFault: return "fault";
    case MpcStatus::kError: return "error";
    case MpcStatus::kTimeout: return "timeout";
    case MpcStatus::kUnobserved: return "unobserved";
    case MpcStatus::kMismatch: return "mismatch";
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
    case MpcEventKind::kError: return "error";
    case MpcEventKind::kCancelled: return "cancelled";
    case MpcEventKind::kDeferred: return "deferred";
  }
  return "?";
}

// SphereMpc is Mpc<CartesianImpedance> (src/mpc_loop.cpp) with #38's sphere as its planner, on
// SphereMpc's own planning thread (docs/async_mpc.md, "SphereMpc as a downstream application").
// The executor, the snapshot, the prediction, the slots and the handoff rules are Mpc's; the
// candidates, their scoring, the goal check and the decision records are the sphere's.
struct SphereMpc::Impl {
  std::unique_ptr<GoalReached> goal;  // the run's Terminate (Mpc clones it at start)
  std::unique_ptr<Mpc<CartesianImpedance>> mpc;
  std::unique_ptr<ImpedancePool> pool;
  std::array<double, 16> T0{};  // the tool pose at home: every target's orientation
  Checkpoint home;
  std::vector<double> approach;  // kApproach x 16
  detail::Log<MpcDecision> decisions;
  // Each plan's target positions (3 per command), by decision, for the tick log's targets.
  std::mutex mutex;
  std::map<std::int64_t, std::vector<double>> targets;
  // The planner's buffers.
  std::vector<double> candidates, trace;
  std::vector<int> periods;
  std::vector<RolloutResult> results;
  MpcDecision record;  // reused: a decision whose committed targets end in a stop keeps the
                       // previous one's branched state, as SphereMpc always has
};

SphereMpc::SphereMpc(const PandaModel &panda, MpcConfig config)
    : panda_(panda), c_(std::move(config)), s_(std::make_unique<Impl>()) {
  const MpcTiming &t = c_.timing;
  const int n = static_cast<int>(c_.task.offsets.size());
  if (n < 1 || c_.task.horizon < 1) throw std::invalid_argument("no candidates");
  if (t.lead < 1 || t.lead > kApproach || t.max_decisions < 1)
    throw std::invalid_argument("timing needs 1 <= lead <= 3500 and max_decisions >= 1");
  const bool det = c_.clock == MpcClock::kDeterministic;
  if (det && (c_.default_delay_ticks < 1 ||
              std::any_of(c_.delay.begin(), c_.delay.end(), [](int x) { return x < 1; })))
    throw std::invalid_argument("deterministic delays must be at least 1 tick");
  const mjModel *m = panda.model();
  const int link7 = mj_name2id(m, mjOBJ_BODY, "link7");
  if (link7 < 0) throw std::invalid_argument("the model has no link7");
  Impl &s = *s_;
  MpcOptions o;
  o.lead = t.lead, o.horizon = c_.task.horizon, o.fallback = MpcFallback::kHold;
  o.prediction = c_.stale ? MpcPrediction::kNone : MpcPrediction::kExact;
  o.max_decisions = t.max_decisions;
  o.clock = c_.clock;
  if (det) o.delay = c_.delay, o.default_delay = c_.default_delay_ticks;
  // No time limit on the deterministic wait: SphereMpc's planner always answers.
  o.deterministic_timeout_s = 1e9;
  o.tick_log = c_.tick_log, o.event_log = c_.event_log, o.decision_log = 1;  // its own records
  for (int d : c_.republish_stale_after) o.faults.republish_after.push_back(d + 1);
  o.faults.body = link7, o.faults.force = c_.perturb_force;
  o.faults.from = c_.perturb_from, o.faults.to = c_.perturb_to;
  o.on_executor_start = c_.on_executor_start;
  s.goal = std::make_unique<GoalReached>(panda, c_.impedance, c_.task);
  o.terminate = s.goal.get();
  s.mpc = std::make_unique<Mpc<CartesianImpedance>>(panda, std::move(o), c_.impedance);
  detail::MpcAccess::plan_after_end(*s.mpc);
  s.pool = std::make_unique<ImpedancePool>(panda, c_.impedance, c_.workers, c_.pin);

  mjData *d = mj_makeData(m);
  mj_resetDataKeyframe(m, d, mj_name2id(m, mjOBJ_KEY, "home"));
  mj_forward(m, d);
  CartesianImpedance control(panda, c_.impedance);
  control.start(d);
  std::array<double, 7> q;
  for (int j = 0; j < 7; ++j) q[j] = d->qpos[panda.qadr[j]];
  s.T0 = control.forward(q);
  s.home = control.capture(d);
  mj_deleteData(d);
  // The approach (#38's): the reference moves to the start (sin^2, 1.5 s) and holds 2 s.
  s.approach.assign(static_cast<size_t>(kApproach) * 16, 0.0);
  const std::array<double, 3> p = c_.task.start();
  for (int k = 1; k <= kApproach; ++k) {
    const double v = std::sin(std::numbers::pi / 2 * std::min(k, 1500) / 1500);
    const double f = v * v;
    double *T = s.approach.data() + 16 * (k - 1);
    std::copy(s.T0.begin(), s.T0.end(), T);
    for (int i = 0; i < 3; ++i) T[12 + i] = s.T0[12 + i] + f * (p[i] - s.T0[12 + i]);
  }
  s.candidates.assign(static_cast<size_t>(n) * c_.task.horizon * 16, 0.0);
  s.trace.assign(static_cast<size_t>(n) * c_.task.horizon * kImpedanceTraceWidth, 0.0);
  s.periods.assign(n, c_.task.horizon);
  s.results.assign(n, {});
  MpcDecision shape;
  shape.branched.assign(s.home.world().size(), 0.0);
  shape.behavior.assign(n, 0), shape.rejected.assign(n, 0), shape.status.assign(n, 0);
  shape.periods.assign(n, 0), shape.score.assign(n, 0.0);
  shape.winner_trace.assign(static_cast<size_t>(c_.task.horizon) * kImpedanceTraceWidth, 0.0);
  s.record = shape;
  if (c_.record_traces) shape.traces.assign(s.trace.size(), 0.0);
  s.decisions.init(c_.decision_log, shape);
}

SphereMpc::~SphereMpc() {
  if (s_->mpc) s_->mpc->stop();
  if (planner_.joinable()) planner_.join();  // its calls return kEnded: then the Mpc goes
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
  {
    std::vector<double> positions(static_cast<size_t>(kApproach) * 3);
    for (int k = 0; k < kApproach; ++k)
      std::copy(s.approach.begin() + 16 * k + 12, s.approach.begin() + 16 * k + 15,
                positions.begin() + 3 * k);
    const std::lock_guard<std::mutex> lock(s.mutex);
    s.targets[0] = std::move(positions);
  }
  s.mpc->start(s.home, s.approach.data(), kApproach);
  planner_ = std::thread([this] { planner(); });
}

void SphereMpc::stop() { s_->mpc->stop(); }

bool SphereMpc::wait(double timeout_s) {
  if (status() == MpcStatus::kIdle) return true;
  if (!s_->mpc->wait(timeout_s)) return false;
  if (planner_.joinable()) planner_.join();
  return true;
}

// The goal's Terminate ends the run kTerminated: SphereMpc's kReached.
MpcStatus SphereMpc::status() const {
  const MpcStatus s = s_->mpc->status();
  return s == MpcStatus::kTerminated ? MpcStatus::kReached : s;
}

std::vector<MpcTick> SphereMpc::ticks() {
  Impl &s = *s_;
  std::vector<double> rows;
  const std::vector<MpcTickRecord> records = s.mpc->ticks(&rows);
  std::vector<MpcTick> out(records.size());
  const std::lock_guard<std::mutex> lock(s.mutex);
  for (size_t i = 0; i < records.size(); ++i) {
    const MpcTickRecord &r = records[i];
    MpcTick &k = out[i];
    k.tick = r.tick, k.wall_ns = r.wall_ns, k.generation = r.decision, k.index = r.index;
    k.flags = r.flags;
    const std::vector<double> &p = s.targets.at(r.decision);
    const std::int64_t j = std::min<std::int64_t>(r.index, static_cast<std::int64_t>(p.size() / 3) - 1);
    std::copy(p.begin() + 3 * j, p.begin() + 3 * j + 3, k.target.begin());
    std::copy(rows.begin() + kImpedanceTraceWidth * i, rows.begin() + kImpedanceTraceWidth * (i + 1),
              k.row.begin());
  }
  return out;
}

std::vector<MpcEvent> SphereMpc::events() {
  std::vector<MpcEvent> out = s_->mpc->events();
  // A plan pending when the run ends: Mpc's cancelled, which SphereMpc never logged.
  std::erase_if(out, [](const MpcEvent &e) { return e.kind == MpcEventKind::kCancelled; });
  return out;
}

std::vector<MpcDecision> SphereMpc::decisions() { return s_->decisions.drain(); }

std::int64_t SphereMpc::dropped_ticks() const { return detail::MpcAccess::dropped_ticks(*s_->mpc); }
std::int64_t SphereMpc::dropped_events() const {
  return detail::MpcAccess::dropped_events(*s_->mpc);
}

int SphereMpc::delay(int n) const {
  return n < static_cast<int>(c_.delay.size()) ? c_.delay[n] : c_.default_delay_ticks;
}

// #38's planner, as an application of Mpc: for each request, branch every candidate at the
// predicted state, judge each on its realized states (tests/mpc_reference.py's judge), and submit
// the winner's whole horizon, or decline.
void SphereMpc::planner() {
  Impl &s = *s_;
  Mpc<CartesianImpedance> &mpc = *s.mpc;
  const MpcTiming &t = c_.timing;
  const SphereTask &task = c_.task;
  const bool det = c_.clock == MpcClock::kDeterministic;
  const int n = static_cast<int>(task.offsets.size()), H = task.horizon;
  const std::array<double, 3> goal = task.goal();
  PlanRequest request;
  for (;;) {
    const RequestStatus got = mpc.next_request(request, 0.1);
    if (got == RequestStatus::kEnded) return;
    if (got == RequestStatus::kTimeout) continue;
    const int d = static_cast<int>(request.decision - 1);
    MpcDecision &r = s.record;
    r.generation = request.decision, r.snapshot = request.tick, r.handoff = request.handoff;
    r.delivered = det ? request.tick + delay(d) : 0;
    r.wall_snapshot_ns = detail::MpcAccess::snapshot_wall_ns(mpc);
    const double *last = request.committed.data() + 16 * static_cast<size_t>(t.lead - 1);
    std::copy(last + 12, last + 15, r.reference.begin());
    r.winner = -1;
    if (!request.running) {  // the committed targets end in a stop
      r.wall_predicted_ns = r.wall_rolled_ns = r.wall_ready_ns = detail::MpcAccess::now_ns(mpc);
    } else {
      std::copy(request.predicted.world().begin(), request.predicted.world().end(),
                r.branched.begin());
      r.q = request.start.q, r.dq = request.start.dq, r.contact = request.start.arm_contact;
      r.wall_predicted_ns = detail::MpcAccess::now_ns(mpc);
      const std::vector<double> targets = candidates(r.reference);
      std::copy(targets.begin(), targets.end(), s.candidates.begin());
      s.pool->rollout(request.predicted, s.candidates.data(), static_cast<size_t>(H) * 16,
                      s.periods.data(), n, {}, s.results.data(), nullptr, s.trace.data(),
                      static_cast<size_t>(H) * kImpedanceTraceWidth);
      r.wall_rolled_ns = detail::MpcAccess::now_ns(mpc);
      const double *start = request.start.O_T_EE.data() + 12;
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
        int first = -1, last_contact = -1, e0 = -1, e1 = -1;
        for (int i = 0; i < periods; ++i) {
          if (rows[static_cast<size_t>(i) * kImpedanceTraceWidth + 11] != 1.0) continue;
          if (last_contact >= 0 && i - last_contact <= task.contact_gap)
            last_contact = i;
          else
            first = last_contact = i;
          if (e0 < 0 || last_contact - first > e1 - e0) e0 = first, e1 = last_contact;
        }
        int behavior;
        if (s.results[c].status != RolloutStatus::kComplete) {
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
        r.status[c] = motion_status(s.results[c].status), r.periods[c] = periods;
        if (rejected == 0 && (r.winner < 0 || score < best)) r.winner = c, best = score;
      }
      if (r.winner >= 0)
        std::copy(s.trace.begin() + static_cast<size_t>(r.winner) * H * kImpedanceTraceWidth,
                  s.trace.begin() + static_cast<size_t>(r.winner + 1) * H * kImpedanceTraceWidth,
                  r.winner_trace.begin());
    }
    if (!det && d < static_cast<int>(c_.delay.size()) && c_.delay[d] > 0)
      std::this_thread::sleep_for(std::chrono::milliseconds(c_.delay[d]));
    const double *winner =
        r.winner >= 0 ? s.candidates.data() + static_cast<size_t>(r.winner) * H * 16 : nullptr;
    r.wall_ready_ns = detail::MpcAccess::now_ns(mpc);
    // Record first: once answered, the executor may resolve it and issue the next request.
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
    if (!winner) {
      mpc.decline(request.decision);
      continue;
    }
    {
      std::vector<double> positions(static_cast<size_t>(H) * 3);
      for (int k = 0; k < H; ++k)
        std::copy(winner + 16 * k + 12, winner + 16 * k + 15, positions.begin() + 3 * k);
      const std::lock_guard<std::mutex> lock(s.mutex);
      s.targets[request.decision] = std::move(positions);
    }
    mpc.submit(request.decision, winner, H);
  }
}

}  // namespace mj_franka
