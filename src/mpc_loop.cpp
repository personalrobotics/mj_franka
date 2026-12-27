// Task-independent asynchronous MPC (mpc.hpp, docs/async_mpc.md, #102): SphereMpc's executor,
// snapshot, prediction, plan slots and handoff rules, with the application's planner outside.
//
// The executor thread owns the executor's mjData and control. The planner's calls (next_request,
// submit, decline, fail) run on the application's thread and share with the executor only the
// snapshot (one, guarded by its sequence number: the executor writes it only while no decision is
// outstanding), the plan slots (each guarded by its atomic state), the planner's answered count
// and the stop and end flags. The executor's per-tick path neither allocates nor takes a lock, and
// waits on the planner only on the deterministic clock, at a declared delivery tick, with a bound.
#include <mujoco/mujoco.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <string>
#include <thread>

#include "checkpoint_access.hpp"
#include "mj_franka/mpc.hpp"
#include "mpc_access.hpp"
#include "mpc_log.hpp"
#include "mpc_plant.hpp"
#include "trace_rows.hpp"

namespace mj_franka {

namespace {

using Clock = std::chrono::steady_clock;

std::int64_t since(Clock::time_point t0) {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - t0).count();
}

bool finite(const double *x, size_t n) {
  for (size_t i = 0; i < n; ++i)
    if (!std::isfinite(x[i])) return false;
  return true;
}

// One body's handoff test (mpc.hpp, HandoffCheck): x measured against y predicted, 13 values
// each. A tolerance of 0 compares the values bitwise; a NaN never passes. The errors are raised to
// this body's.
bool body_agrees(const HandoffCheck &check, const double *x, const double *y, double &position,
                 double &orientation, std::array<double, 2> &velocity) {
  auto equal = [](const double *a, const double *b, int n) {
    for (int i = 0; i < n; ++i)
      if (!(a[i] == b[i])) return false;  // NaN: never equal
    return true;
  };
  auto dist = [](const double *a, const double *b) {
    const double u = a[0] - b[0], v = a[1] - b[1], w = a[2] - b[2];
    return std::sqrt(u * u + v * v + w * w);
  };
  auto within = [&](double err, double tol, const double *a, const double *b, int n) {
    return tol == 0 ? equal(a, b, n) : err <= tol;  // a NaN error fails err <= tol
  };
  const double e = dist(x, y);
  const double dot = std::abs(x[3] * y[3] + x[4] * y[4] + x[5] * y[5] + x[6] * y[6]);
  const double a = 2.0 * std::acos(std::min(1.0, dot));
  position = std::max(position, e);
  orientation = std::max(orientation, std::isnan(dot) ? dot : a);
  bool same = within(e, check.position, x, y, 3) &&
              within(std::isnan(dot) ? dot : a, check.orientation, x + 3, y + 3, 4);
  if (check.velocity) {
    const double v = dist(x + 7, y + 7), w = dist(x + 10, y + 10);
    velocity[0] = std::max(velocity[0], v);
    velocity[1] = std::max(velocity[1], w);
    same = same && within(v, (*check.velocity)[0], x + 7, y + 7, 3) &&
           within(w, (*check.velocity)[1], x + 10, y + 10, 3);
  }
  return same;
}

// Spin briefly, then sleep: the waits below notice their condition within about 0.1 ms.
void pause(int &spins) {
  if (++spins < 64)
    std::this_thread::yield();
  else
    std::this_thread::sleep_for(std::chrono::microseconds(50));
}

}  // namespace

const char *to_string(SubmitStatus s) {
  switch (s) {
    case SubmitStatus::kQueued: return "queued";
    case SubmitStatus::kObsolete: return "obsolete";
    case SubmitStatus::kEnded: return "ended";
    case SubmitStatus::kBusy: return "busy";
  }
  return "?";
}

const char *to_string(RequestStatus s) {
  switch (s) {
    case RequestStatus::kReady: return "ready";
    case RequestStatus::kTimeout: return "timeout";
    case RequestStatus::kEnded: return "ended";
  }
  return "?";
}

// Everything the executor and the planner share, and the executor's own state, owned by the Mpc
// (mpc.hpp, ~Mpc: "Lifetime"). The executor thread holds a raw pointer to it, and is always joined
// before it is freed. A planner call counts itself in calls while it runs; the destructor waits
// for that count to reach 0 after the join.
// docs/observations.md, "From an observation to a checkpoint".
Checkpoint estimate(const PandaModel &panda, const ObservationRecord &record,
                    std::span<const JointEstimate> joints, std::span<const double> extra) {
  auto bad = [](const std::string &what) {
    throw std::invalid_argument("estimate: " + what);
  };
  const mjModel *m = panda.model();
  if (!record.arm) bad("a camera entry has no arm values");
  if (record.host.empty() || record.host.model_id() != panda.model_id())
    bad("the record's host blocks are not of this model");
  if (!finite(record.q.data(), 7) || !finite(record.dq.data(), 7) ||
      !finite(record.finger_q.data(), 2) || !finite(record.finger_dq.data(), 2) ||
      !std::isfinite(record.time))
    bad("a record value is not finite");
  if (!extra.empty() && extra.size() != size_t(record.host.extra_size()))
    bad("extra has " + std::to_string(extra.size()) + " values, the record's " +
        std::to_string(record.host.extra_size()));
  if (!finite(extra.data(), extra.size())) bad("an extra value is not finite");
  std::vector<char> robot(size_t(m->njnt), 0);
  for (int j = 0; j < 7; ++j) robot[size_t(m->actuator_trnid[2 * panda.actuators[j]])] = 1;
  for (int f = 0; f < 2; ++f)
    if (panda.fingers[f] >= 0) robot[size_t(m->actuator_trnid[2 * panda.fingers[f]])] = 1;
  for (const JointEstimate &e : joints) {
    if (e.joint < 0 || e.joint >= m->njnt) bad("joint " + std::to_string(e.joint) + " is not one of the model's");
    if (robot[size_t(e.joint)]) bad("the arm's and the hand's joints come from the record");
    const int t = m->jnt_type[e.joint];
    const size_t nq = t == mjJNT_FREE ? 7 : t == mjJNT_BALL ? 4 : 1;
    const size_t nv = t == mjJNT_FREE ? 6 : t == mjJNT_BALL ? 3 : 1;
    if (e.qpos.size() != nq || e.qvel.size() != nv)
      bad("joint " + std::to_string(e.joint) + " takes " + std::to_string(nq) + " qpos and " +
          std::to_string(nv) + " qvel values");
    if (!finite(e.qpos.data(), nq) || !finite(e.qvel.data(), nv)) bad("a joint value is not finite");
  }
  mjData *s = mj_makeData(m);
  if (!s) throw std::runtime_error("estimate: mj_makeData failed");
  mj_resetData(m, s);  // qpos0, zero velocity, warm start, applied forces and ctrl
  s->time = record.time;
  for (int j = 0; j < 7; ++j) {
    s->qpos[panda.qadr[j]] = record.q[j];
    s->qvel[panda.dadr[j]] = record.dq[j];
  }
  for (int f = 0; f < 2; ++f)
    if (panda.fingers[f] >= 0) {
      const int jnt = m->actuator_trnid[2 * panda.fingers[f]];
      s->qpos[m->jnt_qposadr[jnt]] = record.finger_q[f];
      s->qvel[m->jnt_dofadr[jnt]] = record.finger_dq[f];
    }
  for (const JointEstimate &e : joints) {
    std::copy(e.qpos.begin(), e.qpos.end(), s->qpos + m->jnt_qposadr[e.joint]);
    std::copy(e.qvel.begin(), e.qvel.end(), s->qvel + m->jnt_dofadr[e.joint]);
  }
  Checkpoint out = record.host;
  mj_getState(m, s, detail::CheckpointAccess::world(out).data(), mjSTATE_INTEGRATION);
  mj_deleteData(s);
  if (!extra.empty()) std::copy(extra.begin(), extra.end(), out.extra().begin());
  return out;
}

template <class Control>
struct Mpc<Control>::Core {
  using Plant = detail::MpcPlant<Control>;
  static constexpr int kSlots = 5;

  // A plan slot. The planner writes a free slot and marks it ready; the executor takes it, and
  // frees it when it is discarded or replaced. state is the only shared field while ready.
  struct Plan {
    enum State : int { kFree = 0, kReady = 1, kPending = 2, kActive = 3 };
    std::atomic<int> state{kFree};
    std::int64_t decision = 0, handoff = 0, delivered = 0;
    MpcAnswer answer = MpcAnswer::kSubmitted;
    bool stop_run = false, validate = true, contact = false;
    int length = 0;
    std::array<double, 7> q{}, dq{};
    std::vector<double> commands;  // capacity x W
    std::vector<double> bodies;    // the check's bodies predicted at T: nb x kBodyValues
    // Observation mode: the predicted trajectory over ticks [from, from + traj_n), S values per
    // tick (q, dq, the joint-contact flag, the check's bodies).
    std::int64_t from = 0;
    int traj_n = 0;
    std::vector<double> traj;
  };

  // The executor's snapshot for one decision: x(k) and the committed commands over [k, k + lead).
  struct Snapshot {
    std::atomic<std::int64_t> seq{0};  // n once decision n's snapshot is written
    std::int64_t tick = 0, handoff = 0, wall = 0;
    double time = 0;
    std::array<double, 13> load{};  // the last period's load before k
    Checkpoint state;
    std::vector<double> committed;  // lead x W
    // Observation mode: the newest valid record at k (bodies: the newest frame per camera body)
    // and the commands applied over [m, k).
    ObservationRecord record;
    std::vector<double> history;  // capacity R x W
    int history_n = 0;
  };

  struct TickEntry {
    MpcTickRecord record;
    std::vector<double> row;  // layout.row
  };

  Core(const PandaModel &p, MpcOptions opts, const Config &config, bool check_rate)
      : panda(p), o(std::move(opts)), control(p, config, check_rate),
        predictor(p, config, check_rate), W(control.width()) {}
  ~Core() {
    if (d) mj_deleteData(d);
    if (pd) mj_deleteData(pd);
    if (kin) mj_deleteData(kin);
    if (pkin) mj_deleteData(pkin);
  }

  const PandaModel &panda;
  MpcOptions o;  // its trace's bodies point to trace_bodies
  Plant control, predictor;  // the executor's and the planner's
  const int W;               // doubles per command
  std::vector<int> trace_bodies;  // the tick log's bodies (o.trace.bodies)
  TraceLayout layout;             // the tick log's rows
  int nb = 0;                     // the handoff check's bodies
  mjData *d = nullptr, *pd = nullptr;
  // The executor's kinematics scratch (StepView::body, the trace's and the check's bodies), and
  // the predictor's (the check's bodies at the predicted T).
  mjData *kin = nullptr, *pkin = nullptr;
  std::unique_ptr<Terminate> term;  // the executor's copy of options.terminate (start())
  std::vector<char> arm;  // per body: part of the arm (the contact flag)
  std::int64_t period_ns = 0;
  Plan slots[kSlots];
  Snapshot snap;
  std::int64_t first_request = 0;  // k_1
  std::atomic<std::int64_t> answered{0};  // the newest decision the planner has answered
  std::atomic<bool> stop{false}, done{false}, started{false};
  std::atomic<MpcStatus> status{MpcStatus::kIdle};
  std::atomic<int> calls{0};  // planner calls in progress (the destructor waits for them)
  std::atomic<std::int64_t> dropped{0}, dropped_ticks{0}, dropped_events{0};
  bool plan_after_end = false;  // library-internal (SphereMpc's records): see MpcAccess
  Clock::time_point t0;
  detail::Log<TickEntry> ticks;
  detail::Log<MpcEvent> events;
  detail::Log<MpcRecord> decisions;
  // The planner's side (one thread at a time).
  std::int64_t handed = 0;  // the newest decision next_request returned
  MpcRecord record;         // its record, completed by its answer
  std::vector<double> previous;  // the last submitted plan (the republish fault)
  int previous_length = 0;
  std::int64_t planted_full = 0;  // the newest decision the full-slots fault has refused
  std::vector<double> record_bodies;  // the handed request's predicted bodies (the check's)
  char error[256] = {};
  // Observation mode (docs/observations.md). S doubles per predicted tick; R ticks of applied
  // commands kept (max_age + 1).
  bool observing = false;
  double period_sec = 0.0;
  int S = 0, R = 0, nc = 0, traj_cap = 0;
  std::array<double, 13> thresholds{};
  std::vector<int> check_camera;  // per check body: its index among the camera's bodies
  // The executor's: the applied commands by tick (t % R) and their ids; the records and frames
  // not yet arrived (id 0: a free entry); the newest valid record and frame per camera body.
  std::vector<double> applied;
  std::vector<std::array<std::int64_t, 2>> applied_id;
  std::vector<ObservationRecord> arm_wait;
  std::vector<BodyEstimate> body_wait;
  std::vector<double> frame;  // a camera frame's values, nc x kBodyValues
  ObservationRecord latest;
  bool have_latest = false;
  std::vector<BodyEstimate> latest_bodies;
  size_t next_arm = 0, next_body = 0;  // recorded: the next to deliver
  std::vector<size_t> recorded_arms;    // recorded's arm records, by arrival
  std::vector<std::pair<size_t, size_t>> recorded_frames;  // (record, frame), by arrival
  detail::Log<ObservationRecord> observations;
  detail::Log<MpcOracle> oracle;
  // The planner's: the handed request's trajectory and whether it was predicted; estimate()'s
  // scratch for next_request.
  std::vector<double> traj;
  int traj_n = 0;
  std::int64_t traj_from = 0;
  bool predicted_handed = true;
  bool contact_over(const std::array<double, 13> &load) const {
    for (int i = 0; i < 7; ++i)
      if (std::abs(load[i]) > thresholds[i]) return true;
    return false;
  }
  void measure(std::int64_t t, const std::array<double, 13> &load,
               const std::array<std::int64_t, 2> &command);
  void deliver(std::int64_t t);
  void accept(const ObservationRecord &r);
  void frame_arrives(const BodyEstimate &b);
  RequestStatus prediction(PlanRequest &out, const Checkpoint &estimate);
  // The end: written by the executor before done.
  Checkpoint end_state;
  RolloutResult result;
  RolloutStatus robot = RolloutStatus::kComplete;
  int reason = 0;  // kTerminated: the Terminate's code

  bool arm_contact(const mjData *x) const {
    const mjModel *m = panda.model();
    for (int c = 0; c < x->ncon; ++c)
      if (arm[m->geom_bodyid[x->contact[c].geom[0]]] || arm[m->geom_bodyid[x->contact[c].geom[1]]])
        return true;
    return false;
  }
  int delay(std::int64_t n) const {
    return n - 1 < static_cast<std::int64_t>(o.delay.size()) ? o.delay[n - 1] : o.default_delay;
  }
  void executor();
  bool compare_bodies(const Plan &p, double &position, double &orientation,
                      std::array<double, 2> &velocity);
  std::vector<double> rows, measured;  // the executor's row, and the check's bodies measured at T
  Plan *free_slot(const Plan *other);
  void publish(Plan &p, std::int64_t decision, MpcAnswer answer, bool stop_run,
               const double *commands, int length);
  SubmitStatus answer(std::int64_t decision, MpcAnswer answer, const double *commands, int n,
                      const char *message, bool stop_run);
};

// docs/async_mpc.md, "When a submitted plan becomes active": the per-tick order.
template <class Control>
void Mpc<Control>::Core::executor() {
  const bool det = o.clock == MpcClock::kDeterministic;
  const bool stop_fallback = *o.fallback == MpcFallback::kStop;
  if (o.on_executor_start) o.on_executor_start();
  Plan *active = &slots[0], *pending = nullptr;
  std::int64_t index = 0, max_seen = 0;
  // The outstanding decision (-1: none), its delivery tick (deterministic), how many have been
  // requested, the last request's tick, and the earliest tick for the next.
  std::int64_t awaited = -1, delivery = -1, requested = 0, last_k = 0, next_k = first_request;
  std::vector<double> &row = rows;
  std::array<double, 13> load{};  // the last period's load (none before the first)
  struct BodyErrors {
    double position = 0, orientation = 0;
    std::array<double, 2> velocity{};
  };
  // Observation mode: what an event says beyond #102's fields.
  struct Observed {
    MpcReason reason = MpcReason::kNone;
    MpcEvidence evidence = MpcEvidence::kExact;
    int unchecked = 0;
  };
  std::array<std::int64_t, 2> executing{0, 0};  // the command applied at this tick: decision, index
  std::array<std::int64_t, 2> last_applied{0, -1};  // the command applied at the previous tick
  int drift = 0;           // drift refusals in a row (observation mode)
  bool deferring = false;  // a request is due with no valid record (logged once)
  MpcStatus stop_as = MpcStatus::kExhausted;  // how a control's stop ends the run, once at rest
  auto event = [&](MpcEventKind kind, const Plan &p, std::int64_t tick, double qe, double dqe,
                   const BodyErrors &b, const Observed &x = {}) {
    if (!events.push([&](MpcEvent &e) {
          e = {kind, p.decision, tick, p.handoff, p.delivered, qe, dqe,
               b.position, b.orientation, b.velocity};
          if (observing) {
            e.reason = x.reason;
            e.evidence = x.evidence;
            e.record = have_latest ? latest.id : -1;
            e.measured = have_latest ? latest.tick : -1;
            e.command_decision = executing[0], e.command_index = executing[1];
            e.bodies_unchecked = x.unchecked;
          }
        })) {
      dropped.fetch_add(1);
      dropped_events.fetch_add(1);
    }
  };
  // A decision is resolved (switched, refused, declined or failed): the next request may be
  // issued from this tick, and no earlier than period after the last.
  auto resolve = [&](const Plan &p, std::int64_t tick) {
    if (p.decision != awaited) return;
    awaited = -1;
    next_k = std::max(tick, last_k + o.period);
  };
  auto free_slot = [](Plan &p) { p.state.store(Plan::kFree, std::memory_order_release); };
  const std::chrono::nanoseconds timeout(
      static_cast<std::int64_t>(std::min(o.deterministic_timeout_s, 1e9) * 1e9));
  MpcStatus end = MpcStatus::kStopped;
  std::int64_t tick = 0, periods = 0, steps = 0;
  int stop_step = 0, judged = 0;  // judged: the Terminate's code
  bool within = false;    // the Terminate stopped inside Controller's tick (judge_step)
  bool stopping = false;  // the stop fallback has stopped the control
  for (;; ++tick) {
    // 1. Stop: before the real-time clock's wait for the tick, and again once it wakes, so that
    // a stop() during the wait applies no further command.
    if (stop.load(std::memory_order_acquire)) break;
    if (tick == o.faults.stop_in_wait) stop.store(true, std::memory_order_release);
    if (!det) std::this_thread::sleep_until(t0 + std::chrono::nanoseconds(tick * period_ns));
    if (stop.load(std::memory_order_acquire)) break;
    const std::int64_t wall = since(t0);
    std::uint32_t flags = 0;
    // 2. The deterministic clock: the outstanding decision arrives at its delivery tick, once
    // the planner has answered it; stop() is noticed while waiting.
    if (det && awaited >= 0 && tick == delivery) {
      const auto until = Clock::now() + timeout;
      bool late = false;
      for (int spins = 0; answered.load(std::memory_order_acquire) < awaited &&
                          !stop.load(std::memory_order_acquire);
           pause(spins))
        if (spins >= 64 && Clock::now() >= until) {
          late = true;
          break;
        }
      if (stop.load(std::memory_order_acquire)) break;
      if (late) {
        end = MpcStatus::kTimeout;
        break;
      }
    }
    // 2b. Observation mode: the sensor measures the start of this tick, and the records and camera
    // frames due by now arrive.
    if (observing) {
      measure(tick, load, last_applied);
      deliver(tick);
    }
    executing = {active->decision, index};
    // 3. New plans.
    bool failed = false;
    for (Plan &p : slots) {
      if (p.state.load(std::memory_order_acquire) != Plan::kReady) continue;
      if (det && p.delivered > tick) continue;
      if (!det) p.delivered = tick;
      if (p.decision <= max_seen) {  // not the outstanding decision: nothing to resolve
        event(MpcEventKind::kStale, p, tick, 0, 0, {});
        free_slot(p);
        continue;
      }
      max_seen = p.decision;
      if (p.answer == MpcAnswer::kSubmitted && p.delivered <= p.handoff) {
        pending = &p;  // at most one: the next request waits for it to resolve
        p.state.store(Plan::kPending, std::memory_order_release);
        continue;
      }
      event(p.answer == MpcAnswer::kFailed     ? MpcEventKind::kError
            : p.answer == MpcAnswer::kDeclined ? MpcEventKind::kNoWinner
                                               : MpcEventKind::kLate,
            p, tick, 0, 0, {});
      resolve(p, tick);
      failed = failed || (p.answer == MpcAnswer::kFailed && p.stop_run);
      free_slot(p);
    }
    if (failed) {
      end = MpcStatus::kError;
      break;
    }
    // 4. The handoff: switch if the state measured at T is the one predicted. Observation mode
    // (docs/observations.md): a fresh record, against the prediction at its own tick.
    if (pending && pending->handoff == tick && observing) {
      Observed x;
      x.evidence = !have_latest || tick - latest.tick > o.policy.max_age ? MpcEvidence::kNone
                   : latest.tick <= pending->from                         ? MpcEvidence::kRepeated
                                                                          : MpcEvidence::kFresh;
      double qe = 0.0, dqe = 0.0;
      BodyErrors be;
      bool same = x.evidence == MpcEvidence::kFresh;
      if (same && latest.tick - pending->from >= pending->traj_n) same = false;  // stopped early
      if (same) {
        const double *y = pending->traj.data() + size_t(latest.tick - pending->from) * S;
        for (int j = 0; j < 7; ++j) {
          const double eq = std::abs(latest.q[j] - y[j]), edq = std::abs(latest.dq[j] - y[7 + j]);
          qe = std::max(qe, eq);
          dqe = std::max(dqe, edq);
          same = same && eq <= o.check.q && edq <= o.check.dq;
        }
        bool touching = false;
        for (int j = 0; j < 7; ++j) touching = touching || latest.contact[j];
        if (o.check.contact) same = same && touching == (y[14] != 0.0);
        for (int i = 0; i < nb; ++i) {
          const BodyEstimate &e = latest_bodies[size_t(check_camera[i])];
          if (e.valid && e.tick > pending->from && e.tick <= tick &&
              tick - e.tick <= o.policy.body_max_age && e.tick - pending->from < pending->traj_n)
            same = body_agrees(o.check, e.values.data(),
                               pending->traj.data() + size_t(e.tick - pending->from) * S + 15 +
                                   size_t(i) * kBodyValues,
                               be.position, be.orientation, be.velocity) &&
                   same;
          else
            ++x.unchecked;  // no prediction at its own tick: not compared
        }
      }
      resolve(*pending, tick);
      if (!oracle.push([&](MpcOracle &r) {
            r.decision = pending->decision, r.tick = tick;
            control.capture_into(d, r.state);
          }))
        dropped.fetch_add(1);
      bool mismatch = false;
      if (same) {
        drift = 0;
        event(MpcEventKind::kSwitched, *pending, tick, qe, dqe, be, x);
        free_slot(*active);
        active = pending;
        active->state.store(Plan::kActive, std::memory_order_release);
        index = 0;
        flags |= kMpcSwitch;
        executing = {active->decision, index};
      } else {
        x.reason = x.evidence == MpcEvidence::kFresh ? MpcReason::kDrift : MpcReason::kStale;
        if (x.reason == MpcReason::kDrift && ++drift >= o.policy.max_invalid)
          x.reason = MpcReason::kMismatch, mismatch = true;
        event(MpcEventKind::kInvalid, *pending, tick, qe, dqe, be, x);
        free_slot(*pending);
      }
      pending = nullptr;
      if (mismatch && !stopping) {  // through the control's own stop, whatever the fallback
        control.halt();
        stopping = true;
        stop_as = MpcStatus::kMismatch;
        if (!control.decelerates()) {
          end = MpcStatus::kMismatch;
          break;
        }
      }
    }
    if (pending && pending->handoff == tick) {
      double qe = 0.0, dqe = 0.0;
      bool same = !o.check.contact || arm_contact(d) == pending->contact;
      for (int j = 0; j < 7; ++j) {
        const double q = d->qpos[panda.qadr[j]], dq = d->qvel[panda.dadr[j]];
        const double eq = std::abs(q - pending->q[j]), edq = std::abs(dq - pending->dq[j]);
        qe = std::max(qe, eq);
        dqe = std::max(dqe, edq);
        same = same && eq <= o.check.q && edq <= o.check.dq;
      }
      BodyErrors be;
      if (nb > 0) same = compare_bodies(*pending, be.position, be.orientation, be.velocity) && same;
      resolve(*pending, tick);
      if (pending->validate && !same) {
        event(MpcEventKind::kInvalid, *pending, tick, qe, dqe, be);
        free_slot(*pending);
      } else {
        event(MpcEventKind::kSwitched, *pending, tick, qe, dqe, be);
        free_slot(*active);
        active = pending;
        active->state.store(Plan::kActive, std::memory_order_release);
        index = 0;
        flags |= kMpcSwitch;
      }
      pending = nullptr;
    }
    // 5. The tick budget.
    if (o.max_ticks > 0 && tick >= o.max_ticks) {
      end = MpcStatus::kExhausted;
      break;
    }
    auto command = [&](std::int64_t i) {
      return active->commands.data() + W * std::min<std::int64_t>(i, active->length - 1);
    };
    // 6. The next request: none outstanding, and its earliest tick reached. Under the stop
    // fallback, none whose committed window would run past the active plan.
    bool due = awaited < 0 && !pending && (o.max_decisions == 0 || requested < o.max_decisions) &&
               tick >= next_k && (!stop_fallback || active->length - index >= o.lead) &&
               !(observing && stopping);
    if (due && observing) {  // only from a valid record within max_age; else deferred, logged once
      if (!have_latest || tick - latest.tick > o.policy.max_age) {
        if (!deferring) {
          Plan none;
          none.decision = requested + 1, none.handoff = tick + o.lead;
          Observed x;
          x.reason = MpcReason::kStale, x.evidence = MpcEvidence::kNone;
          event(MpcEventKind::kDeferred, none, tick, 0, 0, {}, x);
        }
        deferring = true;
        due = false;
      } else {
        deferring = false;
        snap.record = latest;
        snap.record.bodies.assign(latest_bodies.begin(), latest_bodies.end());
        snap.history_n = static_cast<int>(tick - latest.tick);
        for (int j = 0; j < snap.history_n; ++j) {
          const double *a = applied.data() + size_t((latest.tick + j) % R) * W;
          std::copy(a, a + W, snap.history.begin() + size_t(W) * j);
        }
      }
    }
    if (due) {
      control.capture_into(d, snap.state);
      for (int j = 0; j < o.lead; ++j)
        std::copy(command(index + j), command(index + j) + W, snap.committed.begin() + W * j);
      snap.load = load;
      snap.tick = tick, snap.handoff = tick + o.lead, snap.time = d->time, snap.wall = wall;
      awaited = ++requested;
      last_k = tick;
      delivery = tick + delay(awaited);
      if (observing && !oracle.push([&](MpcOracle &r) {
            r.decision = awaited, r.tick = tick;
            r.state = snap.state;
          }))
        dropped.fetch_add(1);
      snap.seq.store(awaited, std::memory_order_release);
      flags |= kMpcSnapshot;
    }
    if (awaited < 0 && !pending && o.max_decisions > 0 && requested == o.max_decisions &&
        index >= active->length) {
      end = MpcStatus::kExhausted;  // every decision made, and the last plan has run out
      break;
    }
    // 7. The command, or the fallback's. Under stop, the control's own stop: a halt ends the run
    // here; a motion's stop() decelerates to rest over the next periods, its commands ignored.
    if (index >= active->length) {
      // Observation mode: run out with no valid record, the control stops whatever the fallback.
      const bool blind =
          observing && (!have_latest || tick - latest.tick > o.policy.max_age) && !stopping;
      if (blind) {
        control.halt();
        stopping = true;
        stop_as = MpcStatus::kUnobserved;
        if (!control.decelerates()) {
          end = MpcStatus::kUnobserved;
          break;
        }
      }
      if (stop_fallback && !stopping) {
        control.halt();  // a short reason: no allocation
        stopping = true;
        if (!control.decelerates()) {
          end = MpcStatus::kExhausted;
          break;
        }
      }
      flags |= kMpcExhausted;
    }
    const double *c = command(index);
    if (observing) {  // the applied commands, for the next requests' history
      std::copy(c, c + W, applied.begin() + size_t(tick % R) * W);
      applied_id[size_t(tick % R)] = {active->decision, index};
      last_applied = {active->decision, index};
    }
    if (tick == o.faults.from || tick == o.faults.to) {
      const bool on = tick == o.faults.from;
      for (int i = 0; i < 3; ++i) d->xfrc_applied[6 * o.faults.body + i] = on ? o.faults.force[i] : 0;
    }
    // 8. One period, the robot's checks, then the application's Terminate after each physics
    // step (as the control's kernel runs it). A period whose command was rejected ran no step,
    // and is not checked.
    const detail::PlantPeriod pp =
        control.step(d, c, term.get(), kin, active->decision, static_cast<int>(tick));
    ++periods;
    steps += pp.steps;
    if (layout.row > 0)
      control.row(layout, d, kin, arm, trace_bodies, c, pp.stepped, row.data());
    load = control.load(pp.stepped);
    const bool running = control.running();
    if (!running) flags |= kMpcReflex;
    // 9. The log.
    if (!ticks.push([&](TickEntry &k) {
          k.record = {tick, wall, active->decision, index, flags};
          std::copy(row.begin(), row.end(), k.row.begin());
        })) {
      dropped.fetch_add(1);
      dropped_ticks.fetch_add(1);
    }
    ++index;
    if (!running) {  // the robot's stop wins over the application's
      const RolloutStatus rs = control.status();
      end = stopping && rs == RolloutStatus::kStopForce ? stop_as  // at rest
            : rs == RolloutStatus::kReflex             ? MpcStatus::kReflex
                                                       : MpcStatus::kFault;
      stop_step = pp.steps;
      break;
    }
    if (pp.code != 0) {
      end = MpcStatus::kTerminated;
      judged = pp.code;
      within = pp.within;
      stop_step = pp.steps;
      break;
    }
  }
  // On any end: a pending plan is cancelled, and the outstanding request with it.
  if (pending) {
    event(MpcEventKind::kCancelled, *pending, tick, 0, 0, {});
    free_slot(*pending);
  }
  control.capture_into(d, end_state);
  robot = control.status();
  reason = judged;
  result.status = !judged ? robot : within ? RolloutStatus::kJudgeStep : RolloutStatus::kJudge;
  if (judged && within) control.finish(end_state, RolloutStatus::kJudgeStep);  // not a parent
  result.reason = judged;
  result.periods = static_cast<int>(periods);
  result.steps = steps;
  result.stop_step = stop_step;
  status.store(end, std::memory_order_release);
  done.store(true, std::memory_order_release);
  stop.store(true, std::memory_order_release);
}

// The handoff check's bodies (mpc.hpp, HandoffCheck): x(T)'s 13 values per body, computed on the
// executor's scratch as the predictor computed x_hat(T)'s, against the plan's. A tolerance of 0
// compares the values bitwise; a NaN never passes. The errors are the largest over the bodies.
template <class Control>
bool Mpc<Control>::Core::compare_bodies(const Plan &p, double &position, double &orientation,
                                        std::array<double, 2> &velocity) {
  detail::body_block(panda.model(), d, kin, o.check.bodies, measured.data());
  bool same = true;
  for (int i = 0; i < nb; ++i)
    same = body_agrees(o.check, measured.data() + size_t(i) * kBodyValues,
                       p.bodies.data() + size_t(i) * kBodyValues, position, orientation,
                       velocity) &&
           same;
  return same;
}

// The sensor (mpc.hpp, ObservationModel; docs/observations.md, "The sensor"): the record of the
// start of tick t, and the camera's frame when t is one of its ticks, each held until its arrival.
// Recorded records are delivered by deliver() instead.
template <class Control>
void Mpc<Control>::Core::measure(std::int64_t t, const std::array<double, 13> &load,
                                 const std::array<std::int64_t, 2> &command) {
  const ObservationModel &om = o.observe;
  if (!om.recorded.empty()) return;
  const size_t i = static_cast<size_t>(t);
  const std::int64_t off = i < om.clock.size() ? om.clock[i] : 0;
  if (!(i < om.drop.size() && om.drop[i])) {
    ObservationRecord *r = nullptr;
    for (ObservationRecord &w : arm_wait)
      if (w.id == 0) {
        r = &w;
        break;
      }
    if (!r) {
      dropped.fetch_add(1);  // more records in flight than the delays allow: never for valid delays
    } else {
      r->id = t + 1;
      r->tick = t + off;
      r->arrival = t + (i < om.delays.size() ? om.delays[i] : om.delay);
      r->time = d->time + static_cast<double>(off) * period_sec;
      const double *noise = 14 * (i + 1) <= om.noise.size() ? om.noise.data() + 14 * i : nullptr;
      for (int j = 0; j < 7; ++j) {
        r->q[j] = d->qpos[panda.qadr[j]] + (noise ? noise[j] : 0.0);
        r->dq[j] = d->qvel[panda.dadr[j]] + (noise ? noise[7 + j] : 0.0);
      }
      const mjModel *m = panda.model();
      for (int f = 0; f < 2; ++f) {
        const int a = panda.fingers[f];
        const int jnt = a >= 0 ? m->actuator_trnid[2 * a] : -1;
        r->finger_q[f] = jnt >= 0 ? d->qpos[m->jnt_qposadr[jnt]] : 0.0;
        r->finger_dq[f] = jnt >= 0 ? d->qvel[m->jnt_dofadr[jnt]] : 0.0;
      }
      r->load = load;
      for (int j = 0; j < 13; ++j) r->contact[j] = std::abs(load[j]) > thresholds[j];
      r->stopped = !control.running();
      r->command_decision = command[0], r->command_index = command[1];
      control.capture_into(d, r->host);
      std::span<double> w = detail::CheckpointAccess::world(r->host);
      std::fill(w.begin(), w.end(), 0.0);  // the world is the estimate's to fill
      r->arm = true;
    }
  }
  if (nc > 0 && t % om.body_period == 0) {
    const size_t f = static_cast<size_t>(t / om.body_period);
    if (f < om.body_drop.size() && om.body_drop[f]) return;
    detail::body_block(panda.model(), d, kin, om.bodies, frame.data());
    const size_t V = size_t(nc) * kBodyValues;
    const double *noise = V * (f + 1) <= om.body_noise.size() ? om.body_noise.data() + V * f : nullptr;
    for (int b = 0; b < nc; ++b) {
      BodyEstimate *e = nullptr;
      for (BodyEstimate &w : body_wait)
        if (w.body < 0) {
          e = &w;
          break;
        }
      if (!e) {
        dropped.fetch_add(1);
        continue;
      }
      e->body = om.bodies[size_t(b)];
      e->tick = t, e->arrival = t + om.body_delay, e->valid = true;
      for (int v = 0; v < kBodyValues; ++v)
        e->values[size_t(v)] = frame[size_t(b) * kBodyValues + v] +
                               (noise ? noise[size_t(b) * kBodyValues + v] : 0.0);
    }
  }
}

// A record arrives: its verdict, then the log. Consistent (its source tick no later than its
// arrival, and |arrival - tick - latency| <= clock_tolerance) and newer than the newest valid
// record: it becomes the newest valid record.
template <class Control>
void Mpc<Control>::Core::accept(const ObservationRecord &r) {
  const ObservationPolicy &pol = o.policy;
  ObservationVerdict v = ObservationVerdict::kAccepted;
  if (r.tick < 0 || r.tick > r.arrival ||
      std::abs(r.arrival - r.tick - pol.latency) > pol.clock_tolerance)
    v = ObservationVerdict::kClock;
  else if (have_latest && r.tick <= latest.tick)
    v = ObservationVerdict::kSuperseded;
  if (v == ObservationVerdict::kAccepted) {
    latest = r;
    latest.bodies.clear();
    latest.verdict = v;
    have_latest = true;
  }
  if (!observations.push([&](ObservationRecord &x) {
        x = r;
        x.bodies.clear();
        x.verdict = v;
      }))
    dropped.fetch_add(1);
}

// A camera frame arrives: the newest per body is kept, and every frame is logged.
template <class Control>
void Mpc<Control>::Core::frame_arrives(const BodyEstimate &b) {
  for (int i = 0; i < nc; ++i)
    if (o.observe.bodies[size_t(i)] == b.body) {
      BodyEstimate &l = latest_bodies[size_t(i)];
      if (!l.valid || b.tick > l.tick) l = b;
    }
  if (!observations.push([&](ObservationRecord &x) {
        x.id = 0, x.tick = b.tick, x.arrival = b.arrival, x.arm = false;
        x.verdict = ObservationVerdict::kAccepted;
        x.bodies.assign(1, b);
      }))
    dropped.fetch_add(1);
}

// Everything due by tick t arrives, records in order of arrival, then of tick.
template <class Control>
void Mpc<Control>::Core::deliver(std::int64_t t) {
  const ObservationModel &om = o.observe;
  if (!om.recorded.empty()) {
    for (; next_arm < recorded_arms.size() && om.recorded[recorded_arms[next_arm]].arrival <= t;
         ++next_arm)
      accept(om.recorded[recorded_arms[next_arm]]);
    for (; next_body < recorded_frames.size(); ++next_body) {
      const auto [r, f] = recorded_frames[next_body];
      const BodyEstimate &b = om.recorded[r].bodies[f];
      if (b.arrival > t) break;
      frame_arrives(b);
    }
    return;
  }
  for (;;) {
    ObservationRecord *next = nullptr;
    for (ObservationRecord &w : arm_wait)
      if (w.id != 0 && w.arrival <= t &&
          (!next || w.arrival < next->arrival || (w.arrival == next->arrival && w.id < next->id)))
        next = &w;
    if (!next) break;
    accept(*next);
    next->id = 0;
  }
  for (;;) {
    BodyEstimate *next = nullptr;
    for (BodyEstimate &w : body_wait)
      if (w.body >= 0 && w.arrival <= t &&
          (!next || w.arrival < next->arrival || (w.arrival == next->arrival && w.tick < next->tick)))
        next = &w;
    if (!next) break;
    frame_arrives(*next);
    next->body = -1;
  }
}

// A free slot other than other, or nullptr. Only the planner's thread takes a free slot (the
// executor reads only ready, pending and active ones), so a slot found free stays free.
template <class Control>
typename Mpc<Control>::Core::Plan *Mpc<Control>::Core::free_slot(const Plan *other) {
  for (Plan &p : slots)
    if (&p != other && p.state.load(std::memory_order_acquire) == Plan::kFree) return &p;
  return nullptr;
}

template <class Control>
void Mpc<Control>::Core::publish(Plan &p, std::int64_t decision, MpcAnswer kind, bool stop_run,
                                 const double *commands, int length) {
  p.decision = decision, p.handoff = record.handoff, p.delivered = record.delivered;
  p.answer = kind, p.stop_run = stop_run, p.length = length;
  p.validate = o.prediction == MpcPrediction::kExact;
  p.contact = record.contact, p.q = record.q, p.dq = record.dq;
  if (commands) std::copy(commands, commands + static_cast<size_t>(W) * length, p.commands.begin());
  std::copy(record_bodies.begin(), record_bodies.end(), p.bodies.begin());
  if (observing) {
    p.validate = true;
    p.from = traj_from, p.traj_n = traj_n;
    std::copy(traj.begin(), traj.begin() + size_t(traj_n) * S, p.traj.begin());
  }
  p.state.store(Plan::kReady, std::memory_order_release);
}

// An answer is a transaction: either every slot it needs is free, and it is published with its
// record, or it returns kBusy having changed nothing, and the decision stays outstanding, so that
// the same answer can be retried.
template <class Control>
SubmitStatus Mpc<Control>::Core::answer(std::int64_t decision, MpcAnswer kind,
                                        const double *commands, int n, const char *message,
                                        bool stop_run) {
  if (done.load(std::memory_order_acquire)) return SubmitStatus::kEnded;
  if (decision != handed || decision <= answered.load(std::memory_order_relaxed))
    return SubmitStatus::kObsolete;
  if (observing && kind == MpcAnswer::kSubmitted && !predicted_handed)
    throw std::logic_error("Mpc: in observation mode, predict() comes before submit()");
  // A republished copy of the previous plan (an injected fault) goes first, so the executor sees
  // it no later than this decision's; it needs a slot of its own.
  const auto &r = o.faults.republish_after;
  const bool republish =
      std::find(r.begin(), r.end(), decision) != r.end() && previous_length > 0;
  const auto &full = o.faults.full_slots;
  const bool planted = decision > planted_full &&
                       std::find(full.begin(), full.end(), decision) != full.end();
  if (planted) planted_full = decision;  // the first answer to it finds every slot taken
  Plan *first = planted ? nullptr : free_slot(nullptr);
  Plan *second = first && republish ? free_slot(first) : nullptr;
  Plan *copy = republish ? first : nullptr, *slot = republish ? second : first;
  if (!slot) return SubmitStatus::kBusy;
  const int length = commands ? (o.execute > 0 ? std::min(n, o.execute) : n) : 0;
  record.answer = kind, record.length = length, record.wall_answer_ns = since(t0);
  if (!decisions.push([&](MpcRecord &x) { x = record; })) dropped.fetch_add(1);
  if (kind == MpcAnswer::kFailed) {
    std::strncpy(error, message ? message : "", sizeof error - 1);
    error[sizeof error - 1] = '\0';
  }
  if (copy) publish(*copy, decision - 1, MpcAnswer::kSubmitted, false, previous.data(), previous_length);
  if (commands) {
    std::copy(commands, commands + static_cast<size_t>(W) * length, previous.begin());
    previous_length = length;
  }
  publish(*slot, decision, kind, stop_run, commands, length);
  answered.store(decision, std::memory_order_release);
  return SubmitStatus::kQueued;
}

namespace {
// Counts a planner call in progress, for the destructor.
struct Call {
  std::atomic<int> &n;
  explicit Call(std::atomic<int> &c) : n(c) { n.fetch_add(1, std::memory_order_acq_rel); }
  ~Call() { n.fetch_sub(1, std::memory_order_acq_rel); }
};
}  // namespace

template <class Control>
Mpc<Control>::Mpc(const PandaModel &panda, MpcOptions o, Config config)
    : Mpc(panda, std::move(o), std::move(config), true, 0) {}

template <class Control>
Mpc<Control>::Mpc(const PandaModel &panda, MpcOptions o, Config config, bool check_rate)
  requires std::is_same_v<Control, TorqueControl>
    : Mpc(panda, std::move(o), std::move(config), check_rate, 0) {}

template <class Control>
Mpc<Control>::Mpc(const PandaModel &panda, MpcOptions o, Config config, bool check_rate, int) {
  auto bad = [](const char *what) { throw std::invalid_argument(std::string("Mpc: ") + what); };
  if (o.lead < 1) bad("lead must be at least 1 period");
  if (o.horizon < 1) bad("horizon must be at least 1 period");
  if (o.period < 0 || o.execute < 0) bad("period and execute cannot be negative");
  if (!o.fallback) bad("a fallback is required: hold or stop (docs/async_mpc.md)");
  if (*o.fallback == MpcFallback::kHold)
    if (const char *why = Core::Plant::hold_refusal(config)) bad(why);
  if (o.max_decisions < 0 || o.max_ticks < 0) bad("max_decisions and max_ticks cannot be negative");
  if (o.tick_log < 1 || o.event_log < 1 || o.decision_log < 1) bad("every log needs an entry");
  if (!(o.check.q >= 0) || !(o.check.dq >= 0) || !(o.check.position >= 0) ||
      !(o.check.orientation >= 0) ||
      (o.check.velocity && (!((*o.check.velocity)[0] >= 0) || !((*o.check.velocity)[1] >= 0))))
    bad("handoff tolerances must be at least 0");
  if (o.clock == MpcClock::kDeterministic &&
      (o.default_delay < 1 || std::any_of(o.delay.begin(), o.delay.end(), [](int x) { return x < 1; })))
    bad("deterministic delays must be at least 1 period");
  if (!(o.deterministic_timeout_s > 0)) bad("deterministic_timeout_s must be positive");
  const mjModel *m = panda.model();
  if (o.prediction == MpcPrediction::kObserved) {
    const ObservationModel &om = o.observe;
    const ObservationPolicy &pol = o.policy;
    if (pol.max_age < 0 || pol.body_max_age < 0 || pol.latency < 0 || pol.clock_tolerance < 0 ||
        pol.max_invalid < 1)
      bad("the observation policy's ages, latency and tolerance cannot be negative, and "
          "max_invalid is at least 1");
    if (!pol.contact.empty() && pol.contact.size() != 13)
      bad("the observation policy's contact thresholds are 13 values");
    if (om.delay < 0 || std::any_of(om.delays.begin(), om.delays.end(), [](int x) { return x < 0; }))
      bad("observation delays cannot be negative");
    if (om.body_period < 1 || om.body_delay < 0) bad("the camera's period is at least 1, its delay >= 0");
    if (om.noise.size() % 14 != 0) bad("observation noise is 14 values (q, dq) per tick");
    if (om.body_noise.size() % (std::max<size_t>(om.bodies.size(), 1) * kBodyValues) != 0)
      bad("camera noise is bodies x 13 values per frame");
    detail::check_bodies(m, om.bodies);
    for (int b : o.check.bodies)
      if (std::find(om.bodies.begin(), om.bodies.end(), b) == om.bodies.end())
        bad("in observation mode, a handoff check's body must be one the camera sees");
    if (!(o.check.q > 0) || !(o.check.dq > 0))
      bad("in observation mode, the handoff check needs q and dq tolerances above 0 "
          "(docs/observations.md)");
    for (const ObservationRecord &r : om.recorded)
      if (!r.arm && r.bodies.size() != 1) bad("a recorded camera entry holds one frame");
  } else if (!o.observe.recorded.empty() || !o.observe.bodies.empty()) {
    bad("an observation model needs prediction kObserved");
  }
  detail::check_bodies(m, o.check.bodies);
  detail::check_bodies(m, o.trace.bodies);
  const MpcFaults &f = o.faults;
  if ((f.from >= 0 || f.to >= 0) && (f.body < 1 || f.body >= m->nbody))
    bad("a fault's force needs a body of the model");
  std::vector<int> trace_bodies(o.trace.bodies.begin(), o.trace.bodies.end());
  core_ = std::make_shared<Core>(panda, std::move(o), config, check_rate);
  Core &c = *core_;
  c.trace_bodies = std::move(trace_bodies);
  c.o.trace.bodies = c.trace_bodies;
  c.o.trace.terminal_bodies = nullptr, c.o.trace.rows = 0;
  c.layout = c.control.layout(c.o.trace.columns, static_cast<int>(c.trace_bodies.size()));
  c.nb = static_cast<int>(c.o.check.bodies.size());
  c.d = mj_makeData(m);
  c.pd = mj_makeData(m);
  c.kin = mj_makeData(m);
  c.pkin = mj_makeData(m);
  if (!c.d || !c.pd || !c.kin || !c.pkin) throw std::runtime_error("Mpc: mj_makeData failed");
  c.period_ns = static_cast<std::int64_t>(std::llround(m->opt.timestep * c.control.substeps() * 1e9));
  const int first = m->jnt_bodyid[m->actuator_trnid[2 * panda.actuators[0]]];  // link1
  c.arm.assign(m->nbody, 0);
  for (int b = 1; b < m->nbody; ++b) {
    int a = b;
    while (a > 0 && a != first) a = m->body_parentid[a];
    c.arm[b] = a == first;
  }
  const size_t W = static_cast<size_t>(c.W), body_values = size_t(c.nb) * kBodyValues;
  for (auto &p : c.slots) {
    p.commands.assign(static_cast<size_t>(c.o.horizon) * W, 0.0);
    p.bodies.assign(body_values, 0.0);
  }
  c.record_bodies.assign(body_values, 0.0);
  c.measured.assign(body_values, 0.0);
  c.rows.assign(static_cast<size_t>(c.layout.row), 0.0);
  c.snap.committed.assign(static_cast<size_t>(c.o.lead) * W, 0.0);
  c.previous.assign(static_cast<size_t>(c.o.horizon) * W, 0.0);
  typename Core::TickEntry shape;
  shape.row.assign(static_cast<size_t>(c.layout.row), 0.0);
  c.ticks.init(c.o.tick_log, shape);
  c.events.init(c.o.event_log, MpcEvent{});
  c.decisions.init(c.o.decision_log, MpcRecord{});
  c.period_sec = m->opt.timestep * c.control.substeps();
  if (c.o.prediction == MpcPrediction::kObserved) {
    const ObservationModel &om = c.o.observe;
    c.observing = true;
    c.nc = static_cast<int>(om.bodies.size());
    c.S = 15 + c.nb * kBodyValues;
    c.R = c.o.policy.max_age + 1;
    c.traj_cap = c.o.lead + c.o.policy.max_age + 1;
    const std::vector<double> &t = c.o.policy.contact;
    for (int i = 0; i < 13; ++i)
      c.thresholds[size_t(i)] = t.empty() ? panda.config().reflex_thresholds[size_t(i)] : t[size_t(i)];
    for (int b : c.o.check.bodies)
      c.check_camera.push_back(static_cast<int>(
          std::find(om.bodies.begin(), om.bodies.end(), b) - om.bodies.begin()));
    c.applied.assign(size_t(c.R) * W, 0.0);
    c.applied_id.assign(size_t(c.R), {0, -1});
    c.snap.history.assign(size_t(c.R) * W, 0.0);
    c.traj.assign(size_t(c.traj_cap) * c.S, 0.0);
    for (auto &p : c.slots) p.traj.assign(size_t(c.traj_cap) * c.S, 0.0);
    c.frame.assign(size_t(c.nc) * kBodyValues, 0.0);
    // A record's shape: the host blocks of this control's checkpoint.
    ObservationRecord shape_r;
    shape_r.host = c.control.capture(c.d);
    int max_delay = om.delay;
    for (int x : om.delays) max_delay = std::max(max_delay, x);
    c.arm_wait.assign(size_t(max_delay) + 2, shape_r);
    for (auto &w : c.arm_wait) w.id = 0;
    c.body_wait.assign(size_t(c.nc) * (size_t(om.body_delay / om.body_period) + 2), BodyEstimate{});
    c.latest = shape_r;
    c.latest_bodies.assign(size_t(c.nc), BodyEstimate{});
    for (int i = 0; i < c.nc; ++i) c.latest_bodies[size_t(i)].body = om.bodies[size_t(i)];
    c.snap.record = shape_r;
    c.snap.record.bodies.assign(size_t(c.nc), BodyEstimate{});
    c.observations.init(c.o.observation_log, shape_r);
    c.observations.prepare([](ObservationRecord &x) { x.bodies.reserve(1); });
    MpcOracle shape_o;
    shape_o.state = c.control.capture(c.d);
    c.oracle.init(c.o.decision_log * 2, shape_o);
    for (size_t i = 0; i < om.recorded.size(); ++i) {
      if (om.recorded[i].arm) c.recorded_arms.push_back(i);
      else c.recorded_frames.push_back({i, 0});
    }
    std::stable_sort(c.recorded_arms.begin(), c.recorded_arms.end(), [&](size_t a, size_t b) {
      return om.recorded[a].arrival < om.recorded[b].arrival;
    });
    std::stable_sort(c.recorded_frames.begin(), c.recorded_frames.end(), [&](auto a, auto b) {
      return om.recorded[a.first].bodies[0].arrival < om.recorded[b.first].bodies[0].arrival;
    });
  }
}

template <class Control>
Mpc<Control>::~Mpc() {
  if (!core_) return;
  core_->stop.store(true, std::memory_order_release);
  if (executor_.joinable()) executor_.join();
  // A planner call in progress sees the end (the executor sets done before it returns) and
  // leaves: next_request within about 0.1 ms, the others at once. Its last access is its count's
  // decrement, which this acquire pairs with; the core is freed after this loop.
  for (int spins = 0; core_->calls.load(std::memory_order_acquire) > 0;) pause(spins);
}

template <class Control>
const MpcOptions &Mpc<Control>::options() const {
  return core_->o;
}

template <class Control>
double Mpc<Control>::period_s() const {
  return core_->panda.model()->opt.timestep * core_->control.substeps();
}

template <class Control>
int Mpc<Control>::command_width() const {
  return core_->W;
}

template <class Control>
int Mpc<Control>::row_width() const {
  return core_->layout.row;
}

template <class Control>
void Mpc<Control>::start(const Checkpoint &parent, const double *initial, int n) {
  Core &c = *core_;
  if (c.started.load()) throw std::logic_error("Mpc: a run starts once");
  if (n < 1 || !initial) throw std::invalid_argument("Mpc: start needs at least one command");
  if (!finite(initial, static_cast<size_t>(n) * c.W))
    throw std::invalid_argument("Mpc: an initial command is not finite");
  c.control.check_plan(initial, n, *c.o.fallback == MpcFallback::kHold);
  // The application's Terminate: refused for another model, then cloned here, on the calling
  // thread, before anything of the run changes.
  std::unique_ptr<Terminate> term;
  if (const Terminate *t = c.o.terminate) {
    if (t->model_id() != 0 && t->model_id() != c.panda.model_id())
      throw std::invalid_argument(
          "Mpc: the terminate callback was built for another model (its model_id does not match "
          "the Panda's)");
    term = t->clone();
    if (!term) throw std::invalid_argument("Mpc: the terminate callback's clone() returned null");
  }
  c.control.restore(c.d, parent);
  if (!c.control.running())
    throw std::invalid_argument("Mpc: the parent's control is not running");
  c.snap.state = c.control.capture(c.d);
  c.end_state = c.control.capture(c.d);
  typename Core::Plan &a = c.slots[0];
  if (a.commands.size() < static_cast<size_t>(n) * c.W)
    a.commands.resize(static_cast<size_t>(n) * c.W);
  std::copy(initial, initial + static_cast<size_t>(n) * c.W, a.commands.begin());
  a.length = n, a.decision = 0;
  a.state.store(Core::Plan::kActive);
  c.first_request = std::max(0, n - c.o.lead);
  if (term) {
    term->begin(0);
    c.term = std::move(term);
  }
  c.t0 = Clock::now();
  c.status.store(MpcStatus::kRunning, std::memory_order_release);
  c.started.store(true, std::memory_order_release);
  executor_ = std::thread([p = core_.get()] { p->executor(); });
}

template <class Control>
RequestStatus Mpc<Control>::next_request(PlanRequest &out, double timeout_s) {
  Core &c = *core_;
  if (c.observing) {  // next_observation, the estimate from the record alone, and predict
    const RequestStatus got = next_observation(out, timeout_s);
    if (got != RequestStatus::kReady) return got;
    return predict(out, estimate(c.panda, out.record));
  }
  const Call call(c.calls);
  if (!c.started.load(std::memory_order_acquire))
    throw std::logic_error("Mpc: next_request before start");
  const auto until = Clock::now() + std::chrono::duration_cast<Clock::duration>(
                                        std::chrono::duration<double>(std::max(timeout_s, 0.0)));
  for (int spins = 0;; pause(spins)) {
    const bool issued = c.snap.seq.load(std::memory_order_acquire) > c.handed;
    if (c.done.load(std::memory_order_acquire) && !(issued && c.plan_after_end))
      return RequestStatus::kEnded;
    if (issued) break;
    if (spins == 0 && c.o.faults.on_request_wait) c.o.faults.on_request_wait();
    if (timeout_s >= 0 && Clock::now() >= until) return RequestStatus::kTimeout;
  }
  // The snapshot is the planner's until this decision is answered and resolved.
  const typename Core::Snapshot &sn = c.snap;
  const std::int64_t n = sn.seq.load(std::memory_order_acquire);
  c.handed = n;
  out.decision = n, out.tick = sn.tick, out.handoff = sn.handoff;
  // The time at T: MuJoCo adds timestep to data.time once per physics step, substeps per period,
  // so this sum is the executor's data.time at T bitwise.
  out.observed_time = out.handoff_time = sn.time;
  for (int j = 0; j < c.o.lead * c.control.substeps(); ++j)
    out.handoff_time += c.panda.model()->opt.timestep;
  out.observed = sn.state;
  out.committed.assign(sn.committed.begin(), sn.committed.end());
  // The state at T: the committed commands over [k, T) once, in private, exactly as the
  // executor will (kNone: x(k) itself). The run may end meanwhile: each period first checks, so
  // that a shutdown during a long prediction returns kEnded within one period's step.
  c.predictor.restore(c.pd, sn.state);
  bool stepped = false;
  if (c.o.prediction == MpcPrediction::kExact)
    for (int j = 0; j < c.o.lead && c.predictor.running(); ++j) {
      if (!c.plan_after_end && c.done.load(std::memory_order_acquire)) return RequestStatus::kEnded;
      c.predictor.step(c.pd, sn.committed.data() + size_t(c.W) * j, nullptr, nullptr, 0, j);
      stepped = true;
      if (c.o.faults.on_prediction_step) c.o.faults.on_prediction_step(n, j);
    }
  // Nor is a request returned once the run has ended: its submission could only be kEnded.
  if (!c.plan_after_end && c.done.load(std::memory_order_acquire)) return RequestStatus::kEnded;
  out.running = c.predictor.running();
  c.predictor.capture_into(c.pd, out.predicted);
  RolloutOutcome &s = out.start;
  s = RolloutOutcome{};
  s.time = c.pd->time;
  for (int j = 0; j < 7; ++j) {
    s.q[j] = c.pd->qpos[c.panda.qadr[j]];
    s.dq[j] = c.pd->qvel[c.panda.dadr[j]];
  }
  s.O_T_EE = c.predictor.pose(s.q);
  s.load = stepped ? c.predictor.load(true) : sn.load;
  if (c.nb > 0) detail::body_block(c.panda.model(), c.pd, c.pkin, c.o.check.bodies, c.record_bodies.data());
  s.arm_contact = c.arm_contact(c.pd);
  MpcRecord &r = c.record;
  r = MpcRecord{};
  r.decision = n, r.tick = sn.tick, r.handoff = sn.handoff;
  r.delivered = c.o.clock == MpcClock::kDeterministic ? sn.tick + c.delay(n) : 0;
  r.wall_snapshot_ns = sn.wall, r.wall_request_ns = since(c.t0);
  r.q = s.q, r.dq = s.dq, r.contact = s.arm_contact, r.running = out.running;
  return RequestStatus::kReady;
}

template <class Control>
RequestStatus Mpc<Control>::next_observation(PlanRequest &out, double timeout_s) {
  Core &c = *core_;
  const Call call(c.calls);
  if (!c.observing) throw std::logic_error("Mpc: next_observation is observation mode's");
  if (!c.started.load(std::memory_order_acquire))
    throw std::logic_error("Mpc: next_observation before start");
  const auto until = Clock::now() + std::chrono::duration_cast<Clock::duration>(
                                        std::chrono::duration<double>(std::max(timeout_s, 0.0)));
  for (int spins = 0;; pause(spins)) {
    const bool issued = c.snap.seq.load(std::memory_order_acquire) > c.handed;
    if (c.done.load(std::memory_order_acquire)) return RequestStatus::kEnded;
    if (issued) break;
    if (spins == 0 && c.o.faults.on_request_wait) c.o.faults.on_request_wait();
    if (timeout_s >= 0 && Clock::now() >= until) return RequestStatus::kTimeout;
  }
  const typename Core::Snapshot &sn = c.snap;
  const std::int64_t n = sn.seq.load(std::memory_order_acquire);
  c.handed = n;
  c.predicted_handed = false;
  out.decision = n, out.tick = sn.tick, out.handoff = sn.handoff;
  out.observed_time = out.handoff_time = sn.time;
  for (int j = 0; j < c.o.lead * c.control.substeps(); ++j)
    out.handoff_time += c.panda.model()->opt.timestep;
  out.observed = Checkpoint{};  // hidden: the planner sees records only
  out.record = sn.record;
  out.history.assign(sn.history.begin(), sn.history.begin() + size_t(sn.history_n) * c.W);
  out.committed.assign(sn.committed.begin(), sn.committed.end());
  out.estimate = Checkpoint{};
  out.predicted = Checkpoint{};
  out.start = RolloutOutcome{};
  out.running = true;
  if (c.done.load(std::memory_order_acquire)) return RequestStatus::kEnded;
  return RequestStatus::kReady;
}

// Observation mode's prediction (docs/observations.md, "Advancing the estimate to the handoff"):
// the estimate at the record's tick m, through the applied history and the committed commands,
// recording the trajectory the handoff compares against at each tick of [m, T].
template <class Control>
RequestStatus Mpc<Control>::predict(PlanRequest &out, const Checkpoint &estimate) {
  Core &c = *core_;
  const Call call(c.calls);
  if (!c.observing) throw std::logic_error("Mpc: predict is observation mode's");
  if (out.decision != c.handed || c.predicted_handed)
    throw std::logic_error("Mpc: predict the request next_observation handed out last, once");
  c.predictor.restore(c.pd, estimate);  // refuses a checkpoint of another control or model
  const mjModel *m = c.panda.model();
  const int h = static_cast<int>(out.history.size() / size_t(c.W));
  auto put = [&](int j, const std::array<double, 13> &load) {
    double *y = c.traj.data() + size_t(j) * c.S;
    for (int i = 0; i < 7; ++i) {
      y[i] = c.pd->qpos[c.panda.qadr[i]];
      y[7 + i] = c.pd->qvel[c.panda.dadr[i]];
    }
    y[14] = c.contact_over(load) ? 1.0 : 0.0;
    if (c.nb > 0) detail::body_block(m, c.pd, c.pkin, c.o.check.bodies, y + 15);
  };
  put(0, out.record.load);
  int j = 0;
  bool stepped = false;
  for (; j < h + c.o.lead && c.predictor.running(); ++j) {
    if (c.done.load(std::memory_order_acquire)) return RequestStatus::kEnded;
    const double *cmd = j < h ? out.history.data() + size_t(c.W) * j
                              : out.committed.data() + size_t(c.W) * (j - h);
    c.predictor.step(c.pd, cmd, nullptr, nullptr, 0, j);
    stepped = true;
    put(j + 1, c.predictor.load(true));
  }
  if (c.done.load(std::memory_order_acquire)) return RequestStatus::kEnded;
  c.traj_n = j + 1;
  c.traj_from = out.record.tick;
  c.predicted_handed = true;
  out.estimate = estimate;
  out.running = c.predictor.running() && !out.record.stopped;
  c.predictor.capture_into(c.pd, out.predicted);
  RolloutOutcome &s = out.start;
  s = RolloutOutcome{};
  s.time = c.pd->time;
  for (int i = 0; i < 7; ++i) {
    s.q[i] = c.pd->qpos[c.panda.qadr[i]];
    s.dq[i] = c.pd->qvel[c.panda.dadr[i]];
  }
  s.O_T_EE = c.predictor.pose(s.q);
  s.load = stepped ? c.predictor.load(true) : out.record.load;
  s.arm_contact = c.arm_contact(c.pd);
  MpcRecord &r = c.record;
  r = MpcRecord{};
  r.decision = out.decision, r.tick = out.tick, r.handoff = out.handoff;
  r.delivered = c.o.clock == MpcClock::kDeterministic ? out.tick + c.delay(out.decision) : 0;
  r.wall_snapshot_ns = c.snap.wall, r.wall_request_ns = since(c.t0);
  r.q = s.q, r.dq = s.dq, r.contact = c.traj[size_t(c.traj_n - 1) * c.S + 14] != 0.0;
  r.running = out.running;
  return RequestStatus::kReady;
}

template <class Control>
SubmitStatus Mpc<Control>::submit(std::int64_t decision, const double *commands, int n) {
  Core &c = *core_;
  const Call call(c.calls);
  if (n < 1 || n > c.o.horizon || !commands)
    throw std::invalid_argument("Mpc: a plan needs 1 to horizon commands");
  if (!finite(commands, static_cast<size_t>(n) * c.W))
    throw std::invalid_argument("Mpc: a plan's command is not finite");
  c.control.check_plan(commands, c.o.execute > 0 ? std::min(n, c.o.execute) : n,
                       *c.o.fallback == MpcFallback::kHold);
  return c.answer(decision, MpcAnswer::kSubmitted, commands, n, nullptr, false);
}

template <class Control>
SubmitStatus Mpc<Control>::decline(std::int64_t decision) {
  Core &c = *core_;
  const Call call(c.calls);
  return c.answer(decision, MpcAnswer::kDeclined, nullptr, 0, nullptr, false);
}

template <class Control>
SubmitStatus Mpc<Control>::fail(std::int64_t decision, const char *message, bool stop) {
  Core &c = *core_;
  const Call call(c.calls);
  return c.answer(decision, MpcAnswer::kFailed, nullptr, 0, message, stop);
}

template <class Control>
void Mpc<Control>::stop() {
  core_->stop.store(true, std::memory_order_release);
}

template <class Control>
bool Mpc<Control>::wait(double timeout_s) {
  Core &c = *core_;
  if (!c.started.load()) throw std::logic_error("Mpc: wait before start");
  const auto until = Clock::now() + std::chrono::duration_cast<Clock::duration>(
                                        std::chrono::duration<double>(std::max(timeout_s, 0.0)));
  for (int spins = 0; !c.done.load(std::memory_order_acquire); pause(spins))
    if (timeout_s >= 0 && Clock::now() >= until) return false;
  if (executor_.joinable()) executor_.join();
  return true;
}

template <class Control>
MpcStatus Mpc<Control>::status() const {
  return core_->status.load(std::memory_order_acquire);
}

template <class Control>
int Mpc<Control>::reason() const {
  if (!core_->done.load(std::memory_order_acquire)) return 0;
  return core_->reason;
}

template <class Control>
RolloutStatus Mpc<Control>::robot_status() const {
  if (!core_->done.load(std::memory_order_acquire)) return RolloutStatus::kComplete;
  return core_->robot;
}

template <class Control>
std::vector<MpcTickRecord> Mpc<Control>::ticks(std::vector<double> *rows) {
  if (rows && core_->observing && core_->layout.row > 0 && !core_->done.load(std::memory_order_acquire))
    throw std::logic_error(
        "Mpc: in observation mode the tick log's rows (the executor's state) are withheld until "
        "the run has ended");
  const auto entries = core_->ticks.drain();
  std::vector<MpcTickRecord> out(entries.size());
  const size_t R = static_cast<size_t>(core_->layout.row);
  if (rows) rows->resize(entries.size() * R);
  for (size_t i = 0; i < entries.size(); ++i) {
    out[i] = entries[i].record;
    if (rows) std::copy(entries[i].row.begin(), entries[i].row.end(), rows->begin() + R * i);
  }
  return out;
}

template <class Control>
std::vector<ObservationRecord> Mpc<Control>::observations() {
  return core_->observations.drain();
}

template <class Control>
std::vector<MpcOracle> Mpc<Control>::oracle() {
  if (!core_->observing) throw std::logic_error("Mpc: oracle() is observation mode's");
  if (!core_->done.load(std::memory_order_acquire))
    throw std::logic_error("Mpc: the oracle is withheld until the run has ended");
  return core_->oracle.drain();
}

template <class Control>
std::vector<MpcEvent> Mpc<Control>::events() {
  return core_->events.drain();
}

template <class Control>
std::vector<MpcRecord> Mpc<Control>::decisions() {
  return core_->decisions.drain();
}

template <class Control>
std::int64_t Mpc<Control>::dropped() const {
  return core_->dropped.load();
}

template <class Control>
const char *Mpc<Control>::error() const {
  return core_->error;
}

template <class Control>
Checkpoint Mpc<Control>::final_checkpoint() const {
  if (!core_->done.load(std::memory_order_acquire))
    throw std::logic_error("Mpc: the run has not ended");
  return core_->end_state;
}

template <class Control>
RolloutResult Mpc<Control>::final_result() const {
  if (!core_->done.load(std::memory_order_acquire))
    throw std::logic_error("Mpc: the run has not ended");
  return core_->result;
}

template class Mpc<CartesianImpedance>;
template class Mpc<Controller>;
template class Mpc<Motion>;
template class Mpc<CartesianMotion>;
template class Mpc<TorqueControl>;
template class Mpc<JointImpedance>;

void detail::MpcAccess::plan_after_end(Mpc<CartesianImpedance> &mpc) {
  if (mpc.core_->started.load()) throw std::logic_error("Mpc: plan_after_end is set before start");
  mpc.core_->plan_after_end = true;
}
std::int64_t detail::MpcAccess::now_ns(const Mpc<CartesianImpedance> &mpc) {
  return since(mpc.core_->t0);
}
std::int64_t detail::MpcAccess::snapshot_wall_ns(const Mpc<CartesianImpedance> &mpc) {
  return mpc.core_->snap.wall;
}
std::int64_t detail::MpcAccess::dropped_ticks(const Mpc<CartesianImpedance> &mpc) {
  return mpc.core_->dropped_ticks.load();
}
std::int64_t detail::MpcAccess::dropped_events(const Mpc<CartesianImpedance> &mpc) {
  return mpc.core_->dropped_events.load();
}
template <class Control>
const TraceLayout &detail::MpcAccess::layout(const Mpc<Control> &mpc) {
  return mpc.core_->layout;
}
template <class Control>
int detail::MpcAccess::executor_restores(const Mpc<Control> &mpc) {
  return mpc.core_->control.restores;
}
#define MJF_MPC_ACCESS(Control)                                                              \
  template const TraceLayout &detail::MpcAccess::layout(const Mpc<Control> &);              \
  template int detail::MpcAccess::executor_restores(const Mpc<Control> &);
MJF_MPC_ACCESS(CartesianImpedance)
MJF_MPC_ACCESS(Controller)
MJF_MPC_ACCESS(Motion)
MJF_MPC_ACCESS(CartesianMotion)
MJF_MPC_ACCESS(TorqueControl)
MJF_MPC_ACCESS(JointImpedance)
#undef MJF_MPC_ACCESS

}  // namespace mj_franka
