// Model-predictive control while the arm moves (docs/mpc.md, issue #52). Simulation only.
//
// SphereMpc runs #38's sphere reach (examples/mpc_sphere.py) on Mpc<CartesianImpedance> (below),
// with #38's planner as its application, so two native threads:
//   - the executor steps its own simulated arm (CartesianImpedance on its own mjData) every 1 ms
//     tick, applying the committed target;
//   - the planner replans continuously: for each decision it takes the executor's snapshot at
//     tick k, advances the committed targets over [k, T = k + lead) once in private to predict
//     the state at T, branches every candidate there (ImpedancePool), scores them, and delivers
//     the winner's whole horizon of targets to start at T.
// The executor takes the next snapshot as soon as the previous decision is resolved. It switches
// to a plan only at its handoff tick T, only if it arrived by T, only if it is newer than every
// plan it has seen, and only if the state it measures at T equals the plan's prediction (joints,
// velocities and the arm-contact flag). Otherwise it keeps the committed targets (holding the
// last one when they run out). A reflex ends the run; nothing restarts it.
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
#include <optional>
#include <span>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

#include "mj_franka/cartesian_motion.hpp"
#include "mj_franka/checkpoint.hpp"
#include "mj_franka/controller.hpp"
#include "mj_franka/impedance.hpp"
#include "mj_franka/joint_impedance.hpp"
#include "mj_franka/motion.hpp"
#include "mj_franka/terminate.hpp"
#include "mj_franka/torque.hpp"
#include "mj_franka/trace.hpp"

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
  // The planner's time: a decision's snapshot is taken at tick k and its plan starts at
  // T = k + lead, if it arrives by T. The bound on planning time, not a tuning knob.
  int lead = 100;
  int max_decisions = 100;  // the run's budget (the sphere reach takes about 55)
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
  // Injected faults, for tests: decisions whose plan is followed by a republished copy of the
  // previous plan (an older generation); and a force (N, in the base frame) on link7 of the
  // executor's arm alone over ticks [perturb_from, perturb_to).
  std::vector<int> republish_stale_after;
  std::array<double, 3> perturb_force{0, 0, 0};
  std::int64_t perturb_from = -1, perturb_to = -1;
  // Bounded logs; a full log drops and counts.
  int tick_log = 1 << 17, event_log = 1024, decision_log = 64;
  bool record_traces = false;  // keep every candidate's trace per decision (about 10 MB each)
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
  std::int64_t index = 0;       // into its targets
  std::uint32_t flags = 0;
  std::array<double, 3> target{};  // the target's position (its orientation is the task's)
  std::array<double, kImpedanceTraceWidth> row{};
};

enum class MpcEventKind : int {
  kSwitched = 0,    // the plan started at its handoff tick
  kLate = 1,        // it arrived after its handoff tick: discarded
  kStale = 2,       // its generation was not newer than one already seen: discarded
  kInvalid = 3,     // the state at T did not equal its prediction: discarded
  kNoWinner = 4,    // every candidate was rejected (Mpc: the planner declined)
  kError = 5,       // Mpc: the planner failed this decision (fail())
  kCancelled = 6,   // Mpc: the run ended with this plan pending: discarded
  kDeferred = 7,    // Mpc, observation mode: a request was due, with no valid record within max_age
};

// Observation mode (docs/observations.md, #103): why a plan was refused or a request deferred.
enum class MpcReason : int {
  kNone = 0,
  kDrift = 1,     // the fresh record differs from the prediction at its own tick
  kStale = 2,     // no fresh record within max_age (at a handoff), or none valid (a request)
  kMismatch = 3,  // a drift refusal that made max_invalid in a row: the run ends kMismatch
};
// Observation mode: the evidence a handoff had (docs/observations.md, "Fresh and repeated
// evidence"). kExact outside observation mode.
enum class MpcEvidence : int {
  kExact = 0,
  kFresh = 1,     // a record measured after the estimate's, within max_age
  kRepeated = 2,  // only the estimate's own record: it can only confirm itself
  kNone = 3,      // no valid record within max_age
};

struct MpcEvent {
  MpcEventKind kind = MpcEventKind::kSwitched;
  std::int64_t generation = 0, tick = 0;  // the tick the executor acted on it
  std::int64_t handoff = 0, delivered = 0;
  double q_error = 0.0, dq_error = 0.0;  // measured at T against the prediction (switched, invalid)
  // Mpc, with HandoffCheck::bodies: the largest position (m) and orientation (rad) errors over
  // the bodies, and with velocity compared, the largest linear (m/s) and angular (rad/s) ones.
  double position_error = 0.0, orientation_error = 0.0;
  std::array<double, 2> velocity_error{};
  // Observation mode (docs/observations.md): the reason, the evidence, the record compared (its
  // id and measured tick; -1: none), the command executing at the event's tick, and the check's
  // bodies with no estimate inside the predicted trajectory (not compared).
  MpcReason reason = MpcReason::kNone;
  MpcEvidence evidence = MpcEvidence::kExact;
  std::int64_t record = -1, measured = -1;
  std::int64_t command_decision = 0, command_index = 0;
  int bodies_unchecked = 0;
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
  std::vector<double> winner_trace;  // horizon x kImpedanceTraceWidth
  std::vector<double> traces;  // record_traces: every candidate's, n x horizon x width
};

enum class MpcStatus : int {
  kIdle = 0,
  kRunning = 1,
  kReached = 2,    // SphereMpc: the tool within goal_tolerance after a step of an executed plan
  kExhausted = 3,  // max_decisions handoffs passed
  kReflex = 4,
  kStopped = 5,  // stop()
  kTerminated = 6,  // Mpc: the application's Terminate on the executor (MpcOptions::terminate)
  kFault = 7,       // Mpc: the control refused a command, or a monitored limit
  kError = 8,       // Mpc: the planner failed a decision with stop (fail())
  kTimeout = 9,     // Mpc: the deterministic clock's wait for the planner ran out
  kUnobserved = 10, // Mpc, observation mode: the executable prefix ran out with no valid record
  kMismatch = 11,   // Mpc, observation mode: max_invalid drift refusals in a row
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
  MpcStatus status() const;

  // Copy out what has been logged since the last call, oldest first.
  std::vector<MpcTick> ticks();
  std::vector<MpcEvent> events();
  std::vector<MpcDecision> decisions();
  std::int64_t dropped_ticks() const;
  std::int64_t dropped_events() const;
  std::int64_t dropped_decisions() const { return decision_dropped_.load(); }

  // The candidate targets for reference r0 (n x horizon x 16, column-major poses), as
  // tests/mpc_reference.py's candidates().
  std::vector<double> candidates(const std::array<double, 3> &r0) const;

 private:
  struct Impl;  // Mpc<CartesianImpedance> and the sphere's planner (src/mpc.cpp)
  void planner();
  int delay(int n) const;

  const PandaModel &panda_;
  MpcConfig c_;
  std::unique_ptr<Impl> s_;
  std::atomic<std::int64_t> decision_dropped_{0};
  std::thread planner_;
};

// ---------------------------------------------------------------------------------------------
// Task-independent asynchronous MPC (docs/async_mpc.md, #102): the executor, the snapshot, the
// prediction, the plan slots and the handoff rules of SphereMpc, without its task. The application
// plans on its own thread through next_request, submit, decline and fail.

// What the executor does once the active plan's executable commands run out (required).
enum class MpcFallback : int {
  kHold = 0,  // repeat the last command, flagging each such tick kMpcExhausted
  kStop = 1,  // end the run exhausted through the control's stop (a halt for CartesianImpedance)
};
enum class MpcPrediction : int {
  kExact = 0,  // the request's predicted state: the observation advanced through c[k, T)
  kNone = 1,   // the stale baseline: the observation itself; no handoff check applies
  // Observation mode (docs/observations.md, #103): the request is built from records only. Its
  // checkpoint is the application's estimate at the record's tick m, advanced through the commands
  // applied over [m, k) and the committed ones over [k, T). The handoff compares a fresh record
  // with the prediction at that record's own tick.
  kObserved = 2,
};

// One camera frame of one body (docs/observations.md, "The observation record"): its 13 body
// values (position, quaternion w x y z, linear and angular velocity; world frame, after
// integration, as HandoffCheck's bodies), measured at the start of tick `tick`.
struct BodyEstimate {
  int body = -1;               // body id
  std::int64_t tick = -1;      // measured tick (the source's clock), in periods since start()
  std::int64_t arrival = 0;    // the first tick at which the executor uses it
  std::array<double, kBodyValues> values{};
  bool valid = false;
};

enum class ObservationVerdict : int {
  kAccepted = 0,    // consistent, and newer than every record before it: the newest valid record
  kSuperseded = 1,  // consistent, but not newer than the newest valid record
  kClock = 2,       // its source tick is after its arrival, or off the declared latency
};

// One record of the arm (docs/observations.md, "The observation record"): what was measured at
// the start of tick `tick`, before that tick's command. Records are the only state observation
// mode gives the planner.
struct ObservationRecord {
  std::int64_t id = 0;       // increasing per source
  std::int64_t tick = 0;     // m: the measured tick, from the source's clock
  std::int64_t arrival = 0;  // the first tick at which the executor uses it
  double time = 0.0;         // s: the source's simulated time at m
  std::array<double, 7> q{}, dq{};                 // rad, rad/s
  std::array<double, 2> finger_q{}, finger_dq{};   // the hand's joints (zero without a hand)
  std::array<double, 13> load{};  // the reflex's load over the period before m (docs/fci.md negates it)
  std::array<bool, 13> contact{}; // |load| above ObservationPolicy::contact
  bool stopped = false;           // the control had stopped (a reflex or fault) before m
  // The command applied during tick m - 1, by (decision, index); index -1: none yet.
  std::int64_t command_decision = 0, command_index = -1;
  // The host-side blocks at m: the controller, control, law and extra blocks the host computed
  // itself, with its identity. Its world block is zero: estimate() fills it.
  Checkpoint host;
  // In a request: the newest valid camera frame per body of ObservationModel::bodies (invalid:
  // none yet). In observations(): empty for an arm record; one frame for a camera entry (arm false).
  std::vector<BodyEstimate> bodies;
  bool arm = true;  // false: a camera entry of observations(), which carries no arm values
  ObservationVerdict verdict = ObservationVerdict::kAccepted;
};

// The simulated sensor (docs/observations.md, "The sensor"), run on the executor thread at the
// start of each tick. Per-tick arrays are indexed by the measured tick; ticks past their end take
// the default. It draws no random numbers: noise is the caller's.
struct ObservationModel {
  int delay = 0;                    // periods from a record's tick to its arrival
  std::vector<int> delays;          // per tick, overriding delay
  std::vector<double> noise;        // per tick: 14 values added to q, then dq
  std::vector<std::uint8_t> drop;          // per tick: nonzero, the record never arrives
  std::vector<std::int64_t> clock;  // per tick: periods added to the record's source tick and time
  std::vector<int> bodies;          // the camera's bodies
  int body_period = 33, body_delay = 50;  // periods; frame f is measured at tick f x body_period
  std::vector<double> body_noise;   // per frame: bodies.size() x 13 values added
  std::vector<std::uint8_t> body_drop;     // per frame: nonzero, the frame never arrives
  // Non-empty: deliver these (observations() of an earlier run) at their arrivals instead of
  // measuring; every record and frame unchanged.
  std::vector<ObservationRecord> recorded;
};

// Declared tolerances and invalidation (docs/observations.md, "Predeclared tolerances").
struct ObservationPolicy {
  int max_age = 10;        // periods: the oldest record a request or a handoff uses
  int body_max_age = 100;  // periods: the oldest camera frame a handoff compares
  int latency = 0;         // periods: a record's declared arrival - tick
  int clock_tolerance = 1; // periods: |arrival - tick - latency| allowed
  int max_invalid = 3;     // drift refusals in a row that end the run kMismatch
  std::vector<double> contact;  // 13 load thresholds; empty: PandaConfig::reflex_thresholds
};

// A scene joint the application estimates: its qpos and qvel (sizes as its type: 7 and 6 free, 4
// and 3 ball, 1 and 1 slide or hinge).
struct JointEstimate {
  int joint = -1;
  std::vector<double> qpos, qvel;
};

// The estimate x~(m) (docs/observations.md, "From an observation to a checkpoint"): a checkpoint of
// the record's control, from the record and the application's inputs alone. Its world: the model's
// defaults (qpos0, zero velocity, zero warm start, zero applied forces, ctrl zero), then the arm's
// and the hand's joints from the record, each given joint, and the record's time. Its other blocks
// are the record's host blocks, with extra replaced when given (same size). Throws
// std::invalid_argument for a record of another model, a joint of the arm or the hand, a bad size
// or a non-finite value, before anything is built.
Checkpoint estimate(const PandaModel &panda, const ObservationRecord &record,
                    std::span<const JointEstimate> joints = {},
                    std::span<const double> extra = {});

// One exact checkpoint of the executor, for evaluation (docs/observations.md, "The oracle"): x(k)
// when decision n's request was issued, and x(T) at its handoff.
struct MpcOracle {
  std::int64_t decision = 0, tick = 0;
  Checkpoint state;
};

// The handoff check at T: the measured state against the plan's prediction (docs/async_mpc.md,
// "The handoff check"). For q and dq a tolerance is the largest absolute difference per joint.
// For each body in bodies, its body frame's position, orientation and, when velocity is given, its
// linear and angular velocity (the bodies trace group's 13 values, after integration): the
// distance between origins, the rotation angle 2 acos(|<q_hat, q>|), and the norms of the
// velocity differences. A tolerance of 0 is bitwise equality of the compared values, and a NaN
// never passes.
struct HandoffCheck {
  double q = 0.0, dq = 0.0;  // rad, rad/s
  bool contact = true;       // the arm-contact flags must agree
  std::vector<int> bodies;   // body ids (TraceSpec::bodies'); none: no body compared
  double position = 0.0, orientation = 0.0;       // m, rad
  std::optional<std::array<double, 2>> velocity;  // m/s, rad/s; none: not compared
};

// Injected faults, for tests: decisions whose submission is preceded by a republished copy of
// the previous submitted plan (an older id: stale); decisions whose first answer finds every
// plan slot taken (kBusy, which changes nothing: the answer can be retried); a tick at whose
// start a stop arrives after the executor's first stop check, while the real-time clock waits; and
// a force (N, world frame) on one body of the executor's world alone over ticks [from, to).
struct MpcFaults {
  std::vector<std::int64_t> republish_after;
  std::vector<std::int64_t> full_slots;
  std::int64_t stop_in_wait = -1;
  // Called by next_request on the planner's thread once the call is counted in progress and has
  // found no request, before it waits: a positive signal that a call is inside the library.
  std::function<void()> on_request_wait;
  // Called by next_request on the planner's thread after each period of decision n's prediction
  // (j = 0 .. lead - 1): a positive signal that a prediction is in progress.
  std::function<void(std::int64_t n, int j)> on_prediction_step;
  int body = -1;
  std::array<double, 3> force{0, 0, 0};
  std::int64_t from = -1, to = -1;
};

struct MpcOptions {
  int lead = 0;     // periods from a request's observation k to its handoff T; >= 1
  int period = 0;   // the least periods between observations; 0: as soon as resolved
  int horizon = 0;  // periods: the most commands a plan holds; >= 1
  int execute = 0;  // periods of a plan that may execute; 0: all of them
  std::optional<MpcFallback> fallback;  // required: the constructor throws without one
  MpcPrediction prediction = MpcPrediction::kExact;
  HandoffCheck check{};
  // The tick log's rows: the groups and bodies of a rollout's trace (docs/outcomes.md, "Selective
  // traces"), for this control's kernel; the default is its kernel's trace=True row. The bodies
  // are copied at construction. terminal_bodies and rows are not used.
  TraceSpec trace{};
  // The application's stop condition for the run (docs/async_mpc.md, "How a run ends"), or none.
  // The caller's: cloned once at start(), on the calling thread, which then needs it no longer.
  // The executor's copy gets begin(0) then, and check() after each physics step, after the
  // robot's own checks, with StepView::id the active plan's decision (candidate 0, period the
  // tick). A nonzero code ends the run kTerminated with that reason, unless the robot stopped at
  // the same step: the robot's status wins.
  const Terminate *terminate = nullptr;
  int max_decisions = 0;       // 0: no limit
  std::int64_t max_ticks = 0;  // 0: no limit; else the run ends exhausted after this many ticks
  MpcClock clock = MpcClock::kRealTime;
  // Deterministic clock: decision n's plan is delivered at tick k_n + delay[n - 1] (missing
  // entries: default_delay), and the executor waits for it there, at most
  // deterministic_timeout_s of wall time (then the run ends kTimeout).
  std::vector<int> delay;
  int default_delay = 1;
  double deterministic_timeout_s = 60.0;
  int tick_log = 1 << 17, event_log = 1024, decision_log = 1024;  // bounded: a full log drops
  MpcFaults faults{};
  std::function<void()> on_executor_start;  // on the executor thread, before its first tick
  // Observation mode (prediction kObserved): the sensor, the policy, and the observations() log.
  ObservationModel observe{};
  ObservationPolicy policy{};
  int observation_log = 1 << 12;
};

// One decision's request: the observation x(k) at the start of tick k, the commands committed
// over [k, T), and the state predicted at T, from which candidates branch. The caller's: valid
// after the decision resolves and after the Mpc is gone. Filled in place.
//
// Two simulated times (docs/async_mpc.md, "Clock and timestamps"): observed_time is when the
// observation was taken; handoff_time is when tick T will begin, predicted when the request is
// issued: observed_time advanced through lead periods, one timestep per physics step, as the
// executor's data.time advances. With the exact prediction running to T, it equals predicted's
// time and start.time bitwise. Both carry the parent's time: a run need not start at time 0.
struct PlanRequest {
  std::int64_t decision = 0;  // n
  std::int64_t tick = 0;      // k: the observation's tick, in periods since start()
  std::int64_t handoff = 0;   // T = k + lead
  double observed_time = 0.0;  // s: x(k)'s data.time, at the start of tick k
  double handoff_time = 0.0;   // s: predicted data.time at the start of tick T
  Checkpoint observed, predicted;   // x(k), and the state predicted at T
  std::vector<double> committed;    // lead x command_width()
  RolloutOutcome start;             // the arm at the predicted T: time, q, dq, O_T_EE, load, arm_contact
  bool running = true;              // false: the committed commands end in a robot stop
  // Observation mode (docs/observations.md): observed is empty. The record the estimate is built
  // from (its bodies: the newest valid camera frame per body at k), the commands applied over
  // [m, k) ((k - m) x command_width()), and the estimate x~(m) that predicted starts from.
  ObservationRecord record;
  std::vector<double> history;
  Checkpoint estimate;
};

enum class SubmitStatus : int {
  kQueued = 0,    // copied into a slot; the executor decides at its next poll
  kObsolete = 1,  // not the outstanding decision (already answered, or never requested)
  kEnded = 2,     // the run has ended: discarded
  kBusy = 3,      // no free slot (a correct planner never sees it); nothing changed: retry
};
enum class RequestStatus : int {
  kReady = 0,    // out holds the next request
  kTimeout = 1,  // none within the timeout; the run goes on
  kEnded = 2,    // the run has ended; no request will come
};
const char *to_string(SubmitStatus s);
const char *to_string(RequestStatus s);

// One executor tick; its row (the control's trace row after the period) via ticks(&rows).
struct MpcTickRecord {
  std::int64_t tick = 0;
  std::int64_t wall_ns = 0;   // since start(), when the tick began
  std::int64_t decision = 0;  // the active plan's (0: the initial commands)
  std::int64_t index = 0;     // into its commands
  std::uint32_t flags = 0;    // MpcTickFlag
};

enum class MpcAnswer : int { kSubmitted = 0, kDeclined = 1, kFailed = 2 };

// One decision as the planner answered it.
struct MpcRecord {
  std::int64_t decision = 0, tick = 0, handoff = 0;
  std::int64_t delivered = 0;  // deterministic: the declared delivery tick; real time: 0
  std::int64_t wall_snapshot_ns = 0, wall_request_ns = 0, wall_answer_ns = 0;
  MpcAnswer answer = MpcAnswer::kSubmitted;
  int length = 0;  // the plan's executable commands
  std::array<double, 7> q{}, dq{};  // predicted at T
  bool contact = false, running = true;
};

// The configuration of a control that has none.
struct MpcNoConfig {};

// Per control: its configuration, as its kernel takes it. A command is the kernel's per-period
// input, in its C++ layout (command_width() doubles): Controller's, Motion's and TorqueControl's 7
// joint values; JointImpedance's q_d then dq_d (14); CartesianImpedance's column-major pose (16);
// CartesianMotion's pose (16) or twist (6), by its configuration. A Motion or CartesianMotion with
// an external torque is refused.
template <class Control>
struct MpcControl;
template <>
struct MpcControl<CartesianImpedance> {
  using Config = ImpedanceConfig;
};
template <>
struct MpcControl<Controller> {
  using Config = MpcNoConfig;
};
template <>
struct MpcControl<Motion> {
  using Config = MotionConfig;
};
template <>
struct MpcControl<CartesianMotion> {
  using Config = CartesianConfig;
};
template <>
struct MpcControl<TorqueControl> {
  using Config = TorqueConfig;
};
template <>
struct MpcControl<JointImpedance> {
  using Config = MpcNoConfig;
};

namespace detail {
struct MpcAccess;  // the library's own uses (src/mpc_access.hpp)
}  // namespace detail

template <class Control>
class Mpc {
 public:
  using Config = typename MpcControl<Control>::Config;
  // The PandaModel and its mjModel must outlive the object, and so every shared handle to it.
  // Throws std::invalid_argument for invalid options, including a missing fallback.
  // The hold fallback is refused for TorqueControl, Motion and CartesianMotion (docs/async_mpc.md,
  // "When the executable prefix runs out").
  Mpc(const PandaModel &panda, MpcOptions options, Config config = {});
  // TorqueControl: with its torque rate check as TorqueControl's check_rate (on by default).
  Mpc(const PandaModel &panda, MpcOptions options, Config config, bool check_rate)
    requires std::is_same_v<Control, TorqueControl>;
  // Stops the executor and joins it, without the planner (docs/async_mpc.md, "Shutdown").
  //
  // Lifetime. The Mpc owns the executor thread and the state it shares with the planner's calls;
  // the executor is always joined before that state is freed, and a PlanRequest is the caller's
  // copy, valid after the Mpc is gone. A planner thread that may outlive the application's use of
  // the Mpc holds it by std::shared_ptr: then the last holder destroys it, never during a call.
  // Otherwise the planner thread is joined first. The one call that may overlap destruction is
  // one already in progress when destruction begins (known to be, for example, by a signal from
  // inside it): it returns kEnded (next_request within about 0.1 ms; the others contain no
  // application code and return at once), and the destructor waits for it to leave. A call that
  // starts during or after destruction is undefined, as for any C++ object.
  ~Mpc();
  Mpc(const Mpc &) = delete;
  Mpc &operator=(const Mpc &) = delete;

  const MpcOptions &options() const;
  int command_width() const;  // doubles per command
  int row_width() const;      // doubles per tick log row (the trace layout's)
  double period_s() const;    // the control's period: 1 ms, or Controller's tick

  // Start the executor from parent (a running checkpoint of this control) with the initial
  // commands (n x command_width()), decision 0. Once. Throws std::invalid_argument for n < 1, a
  // non-finite command, an incompatible parent, or a terminate built for another model (or whose
  // clone() returns null); clone()'s own exception reaches the caller, and the run is not started.
  void start(const Checkpoint &parent, const double *initial, int n);

  // The planner's side, from one thread at a time. kEnded also when the run ends while the
  // request's prediction is computed (out is then unspecified).
  RequestStatus next_request(PlanRequest &out, double timeout_s);
  // Observation mode only (docs/observations.md, "The C++ planner's view"): next_observation
  // fills out's decision, ticks, times, record, history and committed, but not its estimate or
  // prediction; predict then advances the application's estimate (a checkpoint of this control
  // at the record's tick, usually from estimate()) through history and committed, fills estimate,
  // predicted and start, and returns kReady (kEnded if the run ended meanwhile). next_request is
  // the two with estimate(record) between. Both throw std::logic_error outside observation mode,
  // and predict for a decision next_observation did not hand out last; predict throws
  // std::invalid_argument for an estimate this control cannot restore.
  RequestStatus next_observation(PlanRequest &out, double timeout_s);
  RequestStatus predict(PlanRequest &out, const Checkpoint &estimate);
  // Copies commands (n x command_width(), 1 <= n <= horizon, finite, and under the hold fallback
  // a JointImpedance plan's last executable dq_d zero: else std::invalid_argument before any slot
  // changes); never waits.
  SubmitStatus submit(std::int64_t decision, const double *commands, int n);
  SubmitStatus decline(std::int64_t decision);
  // A planner error: the decision resolves as kError; with stop, the run then ends kError.
  SubmitStatus fail(std::int64_t decision, const char *message, bool stop = true);

  void stop();
  // Wait for the executor to end, and join it (timeout_s < 0: no bound). True once it has.
  bool wait(double timeout_s = -1.0);
  MpcStatus status() const;
  int reason() const;  // kTerminated: the Terminate's code; otherwise 0
  RolloutStatus robot_status() const;  // the control's status at the end, as a rollout's

  // Copy out what has been logged since the last call, oldest first; rows: row_width() each.
  std::vector<MpcTickRecord> ticks(std::vector<double> *rows = nullptr);
  std::vector<MpcEvent> events();
  std::vector<MpcRecord> decisions();
  std::int64_t dropped() const;  // entries dropped from full logs
  // Observation mode: every record and camera frame as it arrived, with its verdict. The tick
  // log's rows (ticks(&rows)) and oracle() are withheld until the run has ended (std::logic_error
  // before): they hold the executor's own state.
  std::vector<ObservationRecord> observations();
  std::vector<MpcOracle> oracle();

  const char *error() const;  // the last fail()'s message, or empty
  // Once the run has ended: the executor's state where it stopped, and its result as a
  // rollout's (status and branchability as #101's, periods attempted, physics steps). A
  // Terminate's end is kJudge with its code as reason, at the period boundary: branchable.
  Checkpoint final_checkpoint() const;
  RolloutResult final_result() const;

 private:
  friend struct detail::MpcAccess;
  Mpc(const PandaModel &panda, MpcOptions options, Config config, bool check_rate, int);
  struct Core;  // shared by the executor and the planner's calls (src/mpc_loop.cpp)
  std::shared_ptr<Core> core_;
  std::thread executor_;
};

extern template class Mpc<CartesianImpedance>;
extern template class Mpc<Controller>;
extern template class Mpc<Motion>;
extern template class Mpc<CartesianMotion>;
extern template class Mpc<TorqueControl>;
extern template class Mpc<JointImpedance>;

}  // namespace mj_franka
