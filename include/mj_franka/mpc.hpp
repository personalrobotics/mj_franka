// Model-predictive control while the arm moves (docs/mpc.md, issue #52). Simulation only.
//
// SphereMpc runs #38's sphere reach (examples/mpc_sphere.py) with two native threads that never
// wait for each other:
//   - the executor steps its own simulated arm (CartesianImpedance on its own mjData) every 1 ms
//     tick, applying the committed target;
//   - the planner, for each scheduled handoff tick T, takes the executor's snapshot at
//     k = T - lead, advances the committed targets over [k, T) once in private to predict the
//     state at T, branches every candidate there (ImpedancePool), scores them, and delivers the
//     winner's target prefix to start at T.
// The executor switches to a plan only at its handoff tick, only if it was delivered by the
// cutoff, only if it is newer than every plan it has seen, and only if the state it measures at T
// matches the plan's prediction. Otherwise it keeps the committed targets (holding the last one
// when they run out). A reflex ends the run; nothing restarts it.
//
// The executor's per-tick path does not allocate, take a lock or wait on the planner, except in
// the deterministic clock, where planner completion is a declared delay in ticks and the executor
// waits at that tick for the result (so the run does not depend on the host's speed).
#pragma once

#include <mujoco/mujoco.h>

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "mj_franka/checkpoint.hpp"
#include "mj_franka/impedance.hpp"

namespace mj_franka {

// #38's scene, candidate family and scoring rule (docs/mpc.md), as configuration.
struct SphereTask {
  std::array<double, 3> center{0.55, 0.0, 0.40};  // the sphere (m)
  double radius = 0.09;
  // The reach: from center - half * u to center + half * u, u at heading (rad, from +x).
  double half = 0.25;
  double heading = 1.5707963267948966;
  double speed = 0.10;  // the reference's speed along a candidate (m/s)
  std::vector<double> offsets{0.0,  0.03, -0.03, 0.06, -0.06, 0.09, -0.09, 0.12,
                              -0.12, 0.16, -0.16, 0.20, -0.20, 0.25, -0.25};  // sideways (m)
  int horizon = 3500;           // periods per candidate
  double goal_tolerance = 0.01;  // m
  int contact_gap = 50, slide_periods = 300;
  double slide_progress = 0.03, stall = 0.02;
  double w_contact = 0.05, w_motion = 1.0;

  std::array<double, 3> start() const;
  std::array<double, 3> goal() const;
};

// The scene: the Panda model at panda_xml with the task's soft sphere (docs/mpc.md). The caller
// owns the model (mj_deleteModel). Throws std::runtime_error if the model does not load.
mjModel *sphere_scene(const char *panda_xml, const SphereTask &task);

enum class MpcClock : int {
  kRealTime = 0,       // the executor ticks every 1 ms of wall time; plans arrive when ready
  kDeterministic = 1,  // decision n is delivered at tick k_n + delay_ticks[n]
};

struct MpcTiming {
  int switch_every = 500;  // ticks between scheduled handoffs
  int lead = 100;          // the snapshot for handoff T is taken at k = T - lead
  int cutoff = 10;         // a plan must arrive by tick T - cutoff (inclusive)
  int prefix_ticks = 1000;  // targets delivered per plan (>= switch_every)
  int max_decisions = 40;
};

struct MpcConfig {
  // One setting for the executor and every candidate; #38's gains (300 N/m, 10 N m/rad).
  ImpedanceConfig impedance = [] {
    ImpedanceConfig c;
    c.gains = compliance_gains({300, 300, 300}, {10, 10, 10});
    return c;
  }();
  SphereTask task{};
  MpcTiming timing{};
  MpcClock clock = MpcClock::kDeterministic;
  int workers = 15;
  bool pin = true;  // the pool's workers (Pool's pin)
  // Per decision: in the deterministic clock, the planner's delay in ticks after its snapshot
  // (missing entries: default_delay_ticks); in real time, an extra sleep in ms before delivery.
  std::vector<int> delay;
  int default_delay_ticks = 40;
  // The stale-observation baseline: branch at the snapshot's state (k) as if it were T's. Plans
  // are then not validated against a prediction.
  bool stale = false;
  // Validation at T: |q - q_pred| <= validate_q (rad), |dq - dq_pred| <= validate_dq (rad/s),
  // and the same arm-contact flag.
  double validate_q = 1e-6, validate_dq = 1e-4;
  // Injected faults, for tests: decisions whose plan is followed by a republished copy of the
  // previous plan (an older generation); and a force (N, in the base frame) on link7 of the
  // executor's arm alone over ticks [perturb_from, perturb_to).
  std::vector<int> republish_stale_after;
  std::array<double, 3> perturb_force{0, 0, 0};
  std::int64_t perturb_from = -1, perturb_to = -1;
  // Bounded logs; a full log drops and counts.
  int tick_log = 1 << 17, event_log = 1024, decision_log = 64;
  // Called once on the executor thread before its first tick (e.g. to set its affinity).
  std::function<void()> on_executor_start;
};

// Executor flags, per tick.
enum MpcTickFlag : std::uint32_t {
  kMpcSwitch = 1u << 0,     // a new plan started this tick
  kMpcExhausted = 1u << 1,  // the committed targets had run out: the last one is held
  kMpcSnapshot = 1u << 2,   // the planner's snapshot was taken at the start of this tick
  kMpcReflex = 1u << 3,     // the control ended this tick
};

// One executor tick: the state at its start, the target applied, and the period's trace row
// (ImpedancePool's: time, q, tool position, arm contact, load) after it.
struct MpcTick {
  std::int64_t tick = 0;
  std::int64_t wall_ns = 0;  // since start(), when the tick began
  std::int64_t generation = 0;  // the committed plan (0: the approach to the start)
  std::int64_t index = 0;       // into its prefix
  std::uint32_t flags = 0;
  std::array<double, 3> target{};  // the target's position (its orientation is the task's)
  std::array<double, kImpedanceTraceWidth> row{};
};

enum class MpcEventKind : int {
  kSwitched = 0,    // the plan started at its handoff tick
  kLate = 1,        // it arrived after the cutoff: discarded
  kStale = 2,       // its generation was not newer than one already seen: discarded
  kInvalid = 3,     // the state at T did not match its prediction: discarded
  kNoWinner = 4,    // every candidate was rejected
  kSuperseded = 5,  // a newer plan arrived before its handoff
};

struct MpcEvent {
  MpcEventKind kind = MpcEventKind::kSwitched;
  std::int64_t generation = 0, tick = 0;  // the tick the executor acted on it
  std::int64_t handoff = 0, delivered = 0;
  double q_error = 0.0, dq_error = 0.0;  // measured at T against the prediction (switched, invalid)
};

// One planner decision.
struct MpcDecision {
  std::int64_t generation = 0;
  std::int64_t snapshot = 0, handoff = 0, delivered = 0;  // ticks (delivered: virtual or seen)
  std::int64_t wall_snapshot_ns = 0, wall_predicted_ns = 0, wall_rolled_ns = 0,
               wall_ready_ns = 0;
  int winner = -1;
  std::array<double, 3> reference{};  // the committed target at T - 1
  // The state the candidates branched from: predicted at T (or k's, stale).
  std::vector<double> branched;  // the world state (mjSTATE_INTEGRATION)
  std::array<double, 7> q{}, dq{};
  bool contact = false;
  // Per candidate: behavior (0 stop, 1 slide, 2 touch, 3 clear), score, rejected (0 no, 1 stop,
  // 2 stall), status and periods.
  std::vector<int> behavior, rejected, status, periods;
  std::vector<double> score;
  std::vector<double> winner_trace;  // prefix_ticks x kImpedanceTraceWidth
};

enum class MpcStatus : int {
  kIdle = 0,
  kRunning = 1,
  kReached = 2,    // the tool was within goal_tolerance at a handoff tick
  kExhausted = 3,  // max_decisions handoffs passed
  kReflex = 4,
  kStopped = 5,  // stop()
};
const char *to_string(MpcStatus s);
const char *to_string(MpcEventKind k);

class SphereMpc {
 public:
  // The PandaModel's mjModel (sphere_scene's) must outlive the object. Builds the pool.
  SphereMpc(const PandaModel &panda, MpcConfig config);
  ~SphereMpc();
  SphereMpc(const SphereMpc &) = delete;
  SphereMpc &operator=(const SphereMpc &) = delete;

  const MpcConfig &config() const { return c_; }
  // Start both threads from the home keyframe (the approach to the start, as #38's, is the
  // first committed plan). Once.
  void start();
  void stop();
  // Wait for the run to end (timeout_s < 0: forever). True if it ended.
  bool wait(double timeout_s = -1.0);
  MpcStatus status() const { return status_.load(std::memory_order_acquire); }

  // Copy out what has been logged since the last call, oldest first.
  std::vector<MpcTick> ticks();
  std::vector<MpcEvent> events();
  std::vector<MpcDecision> decisions();
  std::int64_t dropped_ticks() const { return tick_dropped_.load(); }
  std::int64_t dropped_events() const { return event_dropped_.load(); }
  std::int64_t dropped_decisions() const { return decision_dropped_.load(); }

  // The handoff and snapshot tick of decision n.
  std::int64_t handoff_tick(int n) const;
  std::int64_t snapshot_tick(int n) const { return handoff_tick(n) - c_.timing.lead; }
  // The candidate targets for reference r0 (n x horizon x 16, column-major poses), as
  // examples/mpc_sphere.py's candidates().
  std::vector<double> candidates(const std::array<double, 3> &r0) const;

 private:
  struct Plan;
  struct Snapshot;
  struct Impl;
  void executor();
  void planner();
  bool arm_contact(const mjData *d) const;

  const PandaModel &panda_;
  MpcConfig c_;
  std::unique_ptr<Impl> s_;
  std::atomic<MpcStatus> status_{MpcStatus::kIdle};
  std::atomic<bool> stop_{false};
  std::atomic<std::int64_t> tick_dropped_{0}, event_dropped_{0}, decision_dropped_{0};
  std::thread executor_, planner_;
};

}  // namespace mj_franka
