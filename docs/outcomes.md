# Rollout outcomes, scoring and selection (0.5, #101)

Status: **design, for review on #101**. Nothing here is implemented. It builds on the rollout and
checkpoint contract of #99 and the command modes of #100 ([rollout.md](rollout.md)), which apply
unchanged: the checkpoint and its identity, validation before any worker is touched, identity
rollouts, `RolloutResult`, the branching rule, ordering and determinism, and the calling-thread
rule. Names marked *proposed* do not exist yet; every other name is in the code today.

## Why

A planner should evaluate and select futures as easily as it generates them, in Python, at the
native kernels' speed, without changing mj_franka. The common loop is:

```python
pool = mj_franka.make_pool(controller, workers=16)
parent = controller.capture(data)
batch = pool.rollout(parent, targets)
scores = objective(batch)            # the application's, in NumPy
best = batch.select(scores)          # proposed
if best is not None:
    child = batch.children[best]
```

The objective and the candidates stay the application's. The library's part is to make the
outcome of every candidate cheap to read, to accumulate per-period quantities natively where a
Python callback per period would undo the batch, and to make selection deterministic.

Three applications set the requirements:

| Application | Needs | Typical batch |
|---|---|---|
| **Tree search** (IGHA*) | terminal states to place a node, why a candidate was rejected, child checkpoints to expand, several ranked children | tens of candidates, short horizons, no trace |
| **MPC** | accumulated costs, contact forces, tracking errors, constraint margins and violations, sometimes per physics step; a trace for the winner | 15–32 candidates, 1–4 s horizons |
| **Learned policies** | scores of very many proposed trajectories, as arrays | thousands of candidates, short horizons, no children kept |

## What exists today

Per kernel, on `batch-kernels-100-make-pool` (PR #165):

| | `Pool` | `ImpedancePool` | `TorquePool` | `JointImpedancePool` | `MotionPool` | `CartesianMotionPool` |
|---|---|---|---|---|---|---|
| Result | `RolloutResult` | the same | the same | the same | the same | the same |
| `reason` | the C++ judge's code; Python takes no judge | 0 | 0 | 0 | 0 | 0 |
| Per-period rejection by the caller | C++ `Judge`, per tick, after the tick's last step | none | none | none | none | none |
| Trace | none (`trace_columns()` empty) | 25 columns | the same 25 | the same 25 | the same 25 | the same 25 |
| `valid` (Python) | none | with the trace | with the trace | with the trace | with the trace | with the trace |
| Terminal state without a trace | only by restoring the child | the same | the same | the same | the same | the same |
| Children (Python) | a new `std::vector<Checkpoint>` per call, copied into a list | the kernel's reused storage, copied into a list | the same as ImpedancePool | the same | the same | the same |
| Stateful law | — | — | — | — | refused unless `state_size() == 0` (D4) | the same |

The 25 columns are `t`, `q0`–`q6`, `x`, `y`, `z` (the end effector's position), `contact` (any
contact on an arm body) and `load0`–`load12` (the reflex's load). `SphereMpc` is the one native
consumer: it keeps a full trace of every candidate and reduces it in C++ after the batch
(`src/mpc.cpp`), which is the pattern this design makes general.

**Gaps, against each requirement:**

| Requirement | Today | Gap |
|---|---|---|
| One result interface across all kernels | `RolloutResult` and `RolloutBatch` everywhere | no terminal record, no accumulated terms, no trace on `Pool`, optional outputs added one positional pointer at a time |
| Stable candidate identifiers | the candidate's index | nothing survives a permutation; ties cannot be broken independently of order |
| Explicit termination reasons | `status`; `reason` only for the judge | which reflex channel, which limit and joint, which libfranka check faulted, which constraint |
| Valid trajectory masks | `valid`, with the trace only | no mask without a trace (the periods are there; the mask is not needed then) |
| Terminal-only evaluation | restore each child, or take a full trace | the child's q, dq, end effector pose and load as arrays |
| Native accumulated scoring | none | per-period sums, peaks and counts on the workers |
| Vectorized NumPy scoring | the trace | arrays of terms and terminal values, without a trace |
| Detailed traces with units, frames, timestamps | 25 columns, partly documented | per-mode columns (desired state, published command, flags), `Pool`'s trace, the sampling convention |
| Deterministic selection | the application's code | ties, NaN, partial and rejected candidates, all-rejected batches |
| Stateful native laws | refused (D4) | a checkpoint block for the law's state |
| No overhead when disabled | holds for the trace | must hold for everything added |

**Gaps, against each application:**
- **Tree search** has the children and statuses, but reads a terminal state by restoring each
  child, and knows only `reflex`, `limit` or `fault`, not which joint or check.
- **MPC** must take a full trace to compute any accumulated cost, which for 32 candidates of 3.5 s
  is 22 MB per batch. It cannot stop a candidate on its own constraint in a 1 ms kernel. It cannot
  see a contact that starts and ends inside one of `Pool`'s 10 ms ticks, and `Pool` reports no
  limit use when its limit stop is off: the requirements posted on #101 by a contact-rich pushing
  MPC that runs `Pool` with `limits = false`.
- **Learned policies** pay for a child per candidate in Python, and for a trace to score anything.

## The result interface

### One output set for every kernel

Each kernel's inputs stay its own: targets, commands, `q_d` and `dq_d`, elbows, gains, law
targets, `finish`. Its outputs become one set, the same for all six kernels:

```cpp
// proposed: include/mj_franka/outcome.hpp
struct RolloutOutputs {                    // every pointer optional; n values each unless noted
  RolloutResult *results = nullptr;        // as today
  RolloutOutcome *outcomes = nullptr;      // the terminal record, below
  const Scoring *scoring = nullptr;        // native terms, below
  double *terms = nullptr;                 // n x scoring->width(), row i at terms + i * terms_stride
  size_t terms_stride = 0;
  TraceColumns trace_columns = {};         // which columns (below); empty: the kernel's default
  double *trace = nullptr;                 // rows of trace_width(trace_columns), as today
  size_t trace_stride = 0;
};
```

Each kernel gains one overload, its existing inputs followed by `const RolloutOutputs &`:

```cpp
// proposed, one per kernel; for example
void Pool::rollout(const Checkpoint &parent, const double *targets, size_t targets_stride,
                   const int *periods, int n, std::span<Checkpoint> children,
                   const RolloutOutputs &out, bool forward = true);
void MotionPool::rollout(const Checkpoint &parent, const double *commands, size_t commands_stride,
                         const int *periods, int n, std::span<Checkpoint> children,
                         const RolloutOutputs &out, const double *law_targets = nullptr,
                         size_t law_stride = 0, const bool *finish = nullptr);
```

Every existing overload stays, with its signature and its results, and forwards to the new one.
`Pool`'s templated `Judge` overloads stay as they are. There is no base class: the six kernels
share the struct, not a type.

In Python every kernel's `rollout` gains the same keywords and returns the same `RolloutBatch`:

```python
batch = pool.rollout(parent, targets, periods=None, *,          # the kernel's own inputs as today
                     ids=None,            # proposed: n int64, default arange(n)
                     terminal=True,       # proposed: the terminal record as arrays
                     scoring=None,        # proposed: a Scoring, built once
                     trace=False)         # as today; True or a list of column groups (proposed)
```

### Candidate identifiers

- **`ids`** (Python, proposed): n distinct int64 values, default `arange(n)`. They are carried to
  `batch.ids` and used to break ties in selection. Nothing native reads them, and they do not
  change any child or result.
- **Why they are needed:** #101 requires that scoring and selection be invariant to candidate
  order. Index order breaks a tie differently after a permutation; an id carried with the
  candidate does not.
- Duplicate ids are refused with `ValueError` before the batch, since a tie between two equal ids
  could not be broken.
- C++ callers keep their own mapping; `select` and `rank` take an optional ids array (below).

### Termination reasons

`RolloutStatus` keeps its seven values and gains one (E4):

| Status | Meaning | Branchable | `reason` | Outcome's `cause`, `cause_index`, `cause_value` (proposed) |
|---|---|---|---|---|
| `complete` | ran its whole horizon | yes | 0 | none, −1, 0 |
| `finished` | its finishing period, at rest | no (D6) | 0 | none, −1, 0 |
| `reflex` | the collision reflex | no | 0 | `reflex`; the load channel 0–12 that first exceeded its threshold; that load's fraction of its threshold |
| `limit` | a monitored Panda limit (`Pool`) | no | 0 | the `LimitUse` group (reference velocity, acceleration, jerk, torque, torque rate, measured velocity); the joint; its use |
| `judge` | the caller's C++ judge (`Pool`) | yes | the judge's code | `judge`, −1, 0 |
| `stop_force` | `ImpedancePool`'s declared stop, or a motion's `stop()` | no | 0 | `stop_force`, −1, the force norm (N) |
| `fault` | a command the robot rejects | no | 0 | the check (rate, nonfinite torque, a libfranka motion check); −1 or the joint; the checked value |
| **`constraint`** (proposed, 7) | a native term or objective's declared stop | **yes** | the `terms` column that stopped it | `constraint`, the column, the running value |

`reason` keeps its meaning for every existing status, so no 0.5 result changes. A fault's
message, libfranka's name for the check as the standalone control reports it in `reason()`, is
copied into the outcome's fixed `message` buffer (128 bytes; every reason is shorter, amendment
18 of #100), so recording it allocates nothing.

### The terminal record

```cpp
// proposed
struct RolloutOutcome {
  double time = 0;                   // s: the child's simulated time
  std::array<double, 7> q{}, dq{};   // rad, rad/s: measured joints at the child
  std::array<double, 16> O_T_EE{};   // the end effector in the base frame O, column-major, m
  std::array<double, 13> load{};     // the reflex's load at the last physics step (as the trace)
  bool arm_contact = false;          // any contact on an arm body at the child
  int cause = 0, cause_index = -1;   // why it stopped, beyond status (table above)
  double cause_value = 0;
  double reflex_use_peak = 0;        // largest |load| / threshold over the executed periods
  char message[128] = {};            // a fault's check, as the control's reason(); else empty
};
```

- **Written** by the candidate's worker after its last period, from the state it captures the
  child from, so `q`, `dq` and `time` equal the child's world state bitwise, and `O_T_EE` is the
  kernel's end effector (`F_T_NE · NE_T_EE`, the Franka Hand's by default, as the trace's
  `x, y, z`).
- **A zero-period candidate** gets the parent's values (its child is the parent) and `cause`
  none.
- **A rejected command** (a fault before its physics step): the state it was rejected at, and
  zero load, as the trace row of that period (amendment 9 of #100).
- **In Python** (`terminal=True`, proposed default) it becomes `batch.terminal`, a plain object
  of arrays: `time` (n), `q`, `dq` (n × 7), `ee` (n × 4 × 4, row-major, as Python's poses are),
  `load` (n × 13), `contact` (n, bool), `cause`, `cause_index` (n, int32), `cause_value`,
  `reflex_use_peak` (n) and `message` (a list of n str). These are filled on the calling thread
  from the n records: per candidate, not per period, as the calling-thread rule allows.

### What stays in `RolloutBatch`, and what is new

| Attribute | Status |
|---|---|
| `children`, `status`, `reason`, `periods`, `steps`, `stop_step`, `trace`, `valid` | unchanged |
| `ids` | proposed |
| `terminal` | proposed; None with `terminal=False` |
| `terms`, `term_names` | proposed; None without `scoring` |
| `trace_columns` | proposed: this batch's columns (the kernel's property stays the default's) |
| `select`, `rank`, `eligible` | proposed methods |

The 0.4 dict forms (`batch["stop"]` and the rest) keep working, deprecated, as #99 specifies.

## Native accumulated scoring

### The rule

A candidate's quantities are accumulated on its worker, inside the period loop, with no Python
and no virtual call unless the caller supplies a native objective. The library computes
**terms**: per-candidate reductions of per-period quantities. It does not weight or combine them.
Combining a few terms per candidate is per-candidate work, which the application does in NumPy
(`batch.terms @ w`) or in C++ (E5). Per-candidate weights are therefore an array the application
already has.

### Built-in terms

Each term is one quantity per period with one fixed reduction. Sums are over executed periods,
not multiplied by the period: a mean is `term / periods`, and a time integral is
`term * period_s`. The reductions run in period order, so a term equals the same reduction of the
trace's valid rows, bitwise, in NumPy.

| Term (proposed) | Per period | Reduction | Unit | Kernels |
|---|---|---|---|---|
| `contact_periods` | `contact`: any contact on an arm body after the period | count | periods | all |
| `contact_force` | ‖force‖ of the reflex's wrench (`load7`–`load9`) | sum | N | all |
| `contact_force_peak` | the same | max | N | all |
| `path_length` | ‖p_k − p_(k−1)‖ of the end effector's position, from period 0's | sum | m | all |
| `effort` | Σ_j τ_j² of the torque the arm received (without gravity) | sum | N² m² | all |
| `tracking_joint` | ‖q_d − q‖²: `Pool`'s target, `JointImpedance`'s and `Motion`'s q_d, `CartesianMotion`'s IK q_d | sum | rad² | all but `TorquePool`, `ImpedancePool` |
| `tracking_position` | ‖p_d − p‖ of the end effector: `ImpedancePool`'s target, `CartesianMotion`'s `O_T_EE_c` | sum | m | `ImpedancePool`, `CartesianMotionPool` |
| `tracking_rotation` | the angle of R_dᵀ R | sum | rad | the same |
| `reflex_use_peak` | the step row's `reflex_use` | max | 1 | all |
| `limit_use_peak` | the limit monitor's `limit_use`, computed whether or not `PandaConfig::limits` stops | max | 1 | `Pool` |
| `joint_margin` | min_j of the distance to the model's joint range (`jnt_range`) | min | rad | all |
| `velocity_margin` | min_j (`max_velocity[j]` − abs(dq_j)) | min | rad/s | all |
| `pair_contact` (geom sets A, B) | any contact between a geom of A and one of B | count | physics steps | all |
| `geom_force_peak` (geom set A) | the largest normal force of a single contact on A (`mj_contactForce`) | max | N | all |

- **Where each value comes from** is what the trace's row for that period holds, or the step
  row it is written from (`TorqueStep`, `JointImpedanceStep`, `MotionPeriod`, `CartesianPeriod`,
  `ImpedanceStep`, `Pool`'s `TickResult`). A term is computed from the same values, never from a
  second simulation.
- **`pair_contact` and `geom_force_peak` are checked after every physics step** (E7). For the
  1 ms kernels a period is one step. For `Pool` this is each of a tick's 10 steps, which a
  per-tick check cannot see: a contact that begins and ends inside a tick counts.
- **`limit_use_peak` with limits off.** The monitor's history advances with every tick whether or
  not `limits` is set (`Controller::limit_use`); only the terms are skipped. The term computes
  them from the same history, with the same arithmetic, so with `limits` on it equals the
  monitor's own value bitwise, and with `limits` off it reports what the monitor would have.
  It never stops the candidate unless given a stop (below).
- **A term the kernel cannot compute** (for example `tracking_position` on `TorquePool`) is
  refused at the batch's validation, naming the term and the kernel.
- **Zero periods.** A zero-period candidate's terms are each reduction's identity: sums and counts
  0, peaks 0 (every peaked quantity is non-negative), margins +inf.
- **A period that rejected its command** contributes what its trace row holds: its state, zero
  load and no step, so `pair_contact` and `geom_force_peak` see nothing new.

### Configuration: `Scoring`

```cpp
// proposed
enum class Term : int { kContactPeriods, kContactForce, kContactForcePeak, kPathLength, kEffort,
                        kTrackingJoint, kTrackingPosition, kTrackingRotation, kReflexUsePeak,
                        kLimitUsePeak, kJointMargin, kVelocityMargin, kPairContact,
                        kGeomForcePeak };
struct TermSpec {
  Term term;
  std::vector<int> geoms, others;       // geom ids: A (and B for kPairContact)
  double stop_above = std::numeric_limits<double>::infinity();
  double stop_below = -std::numeric_limits<double>::infinity();  // for the margins
};
class Scoring {
 public:
  // Resolves and checks the specs against panda's model once; throws std::invalid_argument
  // naming the term for an empty or out-of-range geom set. objective may be null.
  Scoring(const PandaModel &panda, std::span<const TermSpec> terms,
          const Objective *objective = nullptr);
  int width() const;                                   // built-in terms, then objective's columns
  std::span<const char *const> names() const;          // stable column names
};
```

```python
# proposed
scoring = mj_franka.Scoring(panda, [
    "contact_force", "path_length", "tracking_position",
    ("geom_force_peak", {"geoms": tool_geoms, "stop_above": 30.0}),
    ("pair_contact", {"geoms": arm_geoms, "others": object_geoms, "stop_above": 0}),
])
batch = pool.rollout(parent, targets, scoring=scoring)
batch.terms           # n x scoring.width, float64
batch.term_names      # scoring.names
```

A `Scoring` is configuration, like a kernel's: built once, read-only during a batch, shared by
every worker, and never in a checkpoint.

### Stops on a term

A term with `stop_above` (or `stop_below`) ends its candidate after the first period at whose end
the term's running value is above it (below it).
- The candidate's status is `constraint`, its `reason` the term's column, and its outcome's
  `cause_value` the running value.
- **The stop takes effect at the end of the period**, because a child exists only at a period
  boundary. For `Pool` the per-step terms are checked after every physics step, and the tick in
  which one crosses is still completed, so the child is at the tick boundary; `stop_step` is then
  the tick's step count, as for a judge's stop. A planner that must not complete that tick reads
  the term, not the child.
- **The stopping period counts** in `periods` and in every term, as a judge's does.
- `constraint` is branchable: the control still runs, and the application decides, as for
  `judge`.
- **Without stops, terms change nothing.** A batch with any terms and no stop has the children,
  results and trace rows of the same batch without terms, bitwise (an acceptance test).
- **Order within a period**, after the period's physics: the existing stops in their existing
  order (the control's reflex, fault or `stop_force`; for `Pool`, the reflex, then the judge,
  then the limit), then term stops in column order, then the objective's. The first that applies
  is the status, so no existing status changes.

### The C++ extension point: `Objective`

A downstream C++ user implements a cost or constraint that the fixed terms do not cover, without
modifying mj_franka:

```cpp
// proposed: include/mj_franka/outcome.hpp
struct PeriodView {                       // valid only during the call; everything read-only
  int candidate, period;                  // index in the batch; 0-based period
  double time;                            // s, after the period
  bool stepped;                           // whether its physics step ran
  const mjModel *model;
  const mjData *data;                     // the worker's state after the period
  const std::array<double, 7> &q, &dq, &tau;   // rad, rad/s, N m (the torque the arm received)
  const std::array<double, 16> &O_T_EE;   // base frame O, column-major
  const std::array<double, 13> &load;     // the reflex's load at the step
  bool arm_contact;
  std::span<const double> command;        // the candidate's command for this period, as given
};

class Objective {
 public:
  virtual ~Objective() = default;
  virtual int width() const = 0;                         // its columns, at least 1
  virtual const char *name(int column) const = 0;        // stable names
  // Before the first period: acc is the candidate's row of its columns. Default: zeros.
  virtual void begin(const Checkpoint &parent, double *acc) const noexcept;
  // After every executed period. true stops the candidate (status constraint, reason its
  // first column).
  virtual bool period(const PeriodView &v, double *acc) const noexcept = 0;
  // After the last period, with the candidate's result. Default: nothing.
  virtual void end(const RolloutResult &r, double *acc) const noexcept;
};
```

- **Thread safety by construction.** Every method is `const` and `noexcept`. All of a candidate's
  state is its row of `acc`, which only its worker writes. One instance serves every worker, so
  the objective needs no copy per worker, unlike a law. An objective with mutable members is
  undefined behavior, documented as such.
- **What it may not do** is the `TorqueLaw::torque` rule: no allocation, lock, throw, Python or
  blocking. It cannot change the physics: it sees const state and can only stop the candidate.
- **Its history across batches** is the application's. `begin` sees the parent (its `extra`
  included), so a cost that continues across generations starts from what the application stored.
- **Cost:** one virtual call per period per candidate, only when an objective is given.
- **Python reaches a native objective** through a versioned capsule (E9). A downstream extension
  module returns `PyCapsule("mj_franka.Objective/v1", Objective *)`, and
  `mj_franka.Scoring(panda, terms, objective=capsule)` checks the name, the library version and
  the standard library ABI (`abi.hpp`) before using it. An objective written in Python is refused,
  as a law written in Python is (amendment 27).

## Vectorized NumPy scoring

What a Python objective receives, with no per-period Python:

| Array | Shape, dtype | When | Copy |
|---|---|---|---|
| `status`, `reason`, `periods`, `stop_step` | n, int32 | always | per candidate, as today |
| `steps` | n, int64 | always | as today |
| `ids` | n, int64 | always | the caller's array, or a new `arange` |
| `terminal.q`, `.dq` | n × 7, float64 | `terminal=True` | per candidate |
| `terminal.ee` | n × 4 × 4, float64, row-major | `terminal=True` | per candidate |
| `terminal.time`, `.cause_value`, `.reflex_use_peak` | n, float64 | `terminal=True` | per candidate |
| `terminal.load` | n × 13, float64 | `terminal=True` | per candidate |
| `terminal.contact` | n, bool | `terminal=True` | per candidate |
| `terminal.cause`, `.cause_index` | n, int32 | `terminal=True` | per candidate |
| `terms` | n × width, float64, C-contiguous | `scoring` given | **none**: allocated uninitialized, written by the workers |
| `trace` | n × T × width, float64 | `trace` | **none**: as today |
| `valid` | n × T, bool | `trace` | per period, on the calling thread, as today |

- Each array is a fresh NumPy array owned by the batch, so a batch stays valid after the next.
- An objective is then ordinary NumPy: `batch.terms @ w`, `np.linalg.norm(batch.terminal.ee[:, :3,
  3] - goal, axis=1)`, a policy's value function over `batch.terminal.q`.
- Arrays can go to an array library that reads NumPy's buffer without copying; the library adds
  no such dependency.

## Selection

```python
# proposed
batch.eligible(accept=None)                          # n bool
batch.rank(scores, *, maximize=False, accept=None)   # eligible indices, best first
batch.select(scores, *, maximize=False, accept=None) # rank(...)[0], or None
```

| Case | Rule |
|---|---|
| Direction | lowest score first (`maximize=False`); `maximize=True` reverses the order of scores only |
| Eligible by default | status `complete` or `finished`: a candidate that ran its whole horizon, or finished at rest in its last period |
| `accept` | a set of `RolloutStatus` values, or an n-bool mask that replaces the default |
| Partial trajectories | a candidate that stopped early has another status, so it is not eligible by default; a caller that accepts it (`accept={..., REFLEX}`) gets it with its partial terms |
| Non-finite scores | NaN, +inf and −inf are never selected, in either direction |
| Ties | equal scores (−0.0 equals 0.0) go to the lowest id; with default ids, the lowest index |
| None eligible, or n = 0 | `select` returns None; `rank` an empty int64 array |
| `scores` | n values, any real dtype, converted to float64; another length is `ValueError` |

- **A `finished` child is not a parent for the same command** (D6). `select` may return it;
  branching from it needs the restart that rollout.md's "Switching modes" describes.
- **One implementation.** `select` and `rank` are native, and the Python methods call them, so
  C++ and Python select alike:

  ```cpp
  // proposed
  struct SelectOptions { bool maximize = false; const bool *accept = nullptr;  // n, or default
                         const std::int64_t *ids = nullptr; };               // n, or the index
  std::optional<int> select(std::span<const double> scores,
                            std::span<const RolloutResult> results, SelectOptions o = {});
  // Writes the eligible indices, best first, into order (at least n); returns their count.
  int rank(std::span<const double> scores, std::span<const RolloutResult> results,
           std::span<int> order, SelectOptions o = {});
  ```

  `rank` sorts into the caller's buffer with no allocation.

## Traces

### Columns

A trace has one row per candidate and period. Its columns are groups, in a fixed order; a batch
asks for the default groups (`trace=True`) or a list of groups (proposed). Rows past a
candidate's end are NaN and `valid` is false, as today.

| Group | Columns | Unit, frame | Kernels | Default |
|---|---|---|---|---|
| `t` | `t` | s, simulated time after the period | all | yes |
| `q` | `q0`–`q6` | rad, measured after the period | all | yes |
| `ee` | `x`, `y`, `z` | m, the end effector's origin in the base frame O | all | yes |
| `contact` | `contact` | 1 if any contact involves an arm body after the period, else 0 | all | yes |
| `load` | `load0`–`load12` | the reflex's load at the period's (last) physics step: `tau_ext` (7, N m, the constraint force on the arm's joints, joint-limit and friction rows removed), then the wrench at the reflex site about `reflex_offset` (force 3, N; moment 3, N m; world axes) | all | yes |
| `dq` | `dq0`–`dq6` | rad/s, measured after the period | all | |
| `tau` | `tau0`–`tau6` | N m, the joint torque the arm received, without gravity | all | |
| `ee_rotation` | `r00`–`r22` | the end effector's rotation in O, row-major | all | |
| `command` | the kernel's per-period input, as given | the input's units (rollout.md's mode table); a pose as 16 row-major values | all | |
| `desired` | `Pool`: the target held (7, rad); `JointImpedancePool`: q_d, dq_d (14); `MotionPool`: q_d, dq_d, ddq_d (21); `CartesianMotionPool`: `O_T_EE_c` (16, row-major), `O_dP_EE_c` (6) | rad, rad/s, rad/s², m, m/s, rad/s; O | all but `TorquePool`, `ImpedancePool` (its target is the command) | |
| `published` | `TorquePool`, `ImpedancePool`: `tau_J_d` (7, N m); `MotionPool`: the published command (7); `CartesianMotionPool`: the published pose or twist (16) | as the command | the four that publish | |
| `flags` | `flags` | the step row's flag bits, as an exact integer in a double | `TorquePool`, `MotionPool`, `CartesianMotionPool` | |
| `limits` | `limit_use`, then `LimitUse`'s 42 terms | fractions of each limit | `Pool` | |
| `reflex_use` | `reflex_use` | largest abs(load) / threshold at the step | all | |

- **The default is unchanged:** `t`, `q`, `ee`, `contact`, `load`, the 25 columns of D7, bitwise
  as today on the five 1 ms kernels.
- **`Pool`'s trace** (new) has the same default groups. Its row is the tick: `t` after the tick's
  last physics step, `load` at that step (`TickResult::load`), `contact` after the tick.
- **Timestamps.** Row k describes period k. The command, desired state and published command are
  those in force during the period, the interval (t_(k−1), t_k] (for row 0, from the parent's
  time). State, contact, load and reflex values are sampled at t_k, after the period's last
  physics step. A period that rejected its command has no step: its t is the time it was rejected
  at, its state the state then, its load zero (amendment 9 of #100).
- **Frames**, with the repository's names: O is the robot base; F the flange; NE the nominal end
  effector; EE = F · `F_T_NE` · `NE_T_EE`, the kernel's configured end effector (the Franka Hand's
  for `Pool`, `TorquePool` and `JointImpedancePool`). The load's wrench is in world axes, as
  `Controller::external` computes it.
- **Signs.** `tau_ext` and the wrench are the load the environment applies to the arm, as
  `Controller::external` defines it; `tau` and `tau_J_d` are the torques the robot applies.
- `kernel.trace_columns` stays the default's names; `batch.trace_columns` gives this batch's.
  In C++, `TraceColumns` is a bit set of the groups, and `trace_columns(TraceColumns)` and
  `trace_width(TraceColumns)` are static on each kernel.

### Allocation

A trace is allocated only when asked for: uninitialized, by the binding, before the GIL is
released, and every row is written by the candidate's worker (the calling-thread rule). Without a
trace no trace storage exists anywhere, and no worker writes a row.

A trace above glibc's 32 MiB mmap threshold is a fresh mapping on every call. On siddh, that cost
traced Python calls a per-call step of about 0.1 ms at 51 MB (#169, unconfirmed). Column groups
make that size a choice. Whether the binding should reuse trace storage between calls is #169's
question, not this design's.

## Stateful native laws

D4 refuses a law that declares state, because no checkpoint holds it. This lifts that refusal.

### The law's block

The checkpoint gains a fifth block, between the control's and the caller's:

```
[ world | controller: 36 | control: control_size | law: law_size | extra: extra_size ]
identity: model_id, config_id, layout, control_config_id, law_id
```

- **`law_size`** is the law's `state_size()`: 0 for every checkpoint that does not come from a
  motion with an external torque, and for both native laws. With `law_size` 0 the buffer and
  every offset are exactly today's, so no existing checkpoint changes.
- **`law_id`** is the law's own identity of what its state means (below), 0 when `law_size` is 0.
  `check` and `compatible` compare it and `law_size` before anything is mutated, naming both ids,
  as they do for `control_config_id`.
- **The motion owns the block.** `Motion` and `CartesianMotion` with an external torque write it
  in `capture` and `capture_into` and read it in `restore`, through the law. The kernels do
  nothing new: they restore and capture through the motion, as they do today.
- `Checkpoint::law()` (C++) and `Checkpoint.law` (Python, a copy) expose it, read-only.

### The law's contract

```cpp
// proposed additions to TorqueLaw (torque_law.hpp)
virtual int state_size() const;                            // as today: -1 undeclared by default
// Outside the loop's arithmetic, but called on the worker: no allocation, lock or throw.
virtual void save_state(double *out) const noexcept;       // state_size() doubles
virtual void restore_state(const double *in) noexcept;     // state_size() doubles
// What the state means: a hash of the law's type and of every configuration that changes how
// it continues from the state. 0 by default, allowed only with state_size() == 0.
virtual std::uint64_t state_id() const;
```

- **A kernel accepts a law with `state_size() >= 0`** and the same `state_id()` and target width
  as law 0. A law that is undeclared (−1), or declares state and `state_id()` 0, is refused at
  construction, naming its position, as D4's message does.
- **Each worker's law state comes only from the parent.** Restore sets it from the parent's
  block before the candidate's first period, so a worker's law copy keeps nothing from the
  previous candidate, and copies made by Python's binding need no state of their own.
- **Starting a law**: `Motion::start()` calls nothing new. A law whose state needs a starting
  value sets it in `check_start` or on its first period (`TorqueObservation::period_steps` is 0
  there), which `start()` already reaches.
- `TorqueSession` never checkpoints, so it is unchanged. A standalone `Motion` or
  `CartesianMotion` with a stateful law captures and restores the law's state, as a kernel's
  worker does.

### A law that declares 0 but keeps state

The declaration is trusted, not verified, as in D4. What changes is that a stateful law now has
an honest route, so a hidden state is a bug in the law. It is caught by the A, B, A test that
rollout.md already runs, and that this design documents as the test every stateful law's author
runs. The downstream consumer (below) ships it as an example. The library adds no checking API
(E13).

## Ownership, lifetime and allocation

| Buffer | Owner | Lifetime | Allocation |
|---|---|---|---|
| children | the caller (C++), the kernel's storage copied into the batch's list (Python) | the caller's | reshaped on first use, then reused |
| results, outcomes, terms, trace (C++) | the caller | the caller's | none by the kernel |
| results, `terminal`, `terms`, `trace`, `valid` (Python) | the batch | the batch's | once per batch, on the calling thread, before the GIL is released; `terms` and `trace` uninitialized |
| `Scoring`, `Objective` | the caller | must outlive every batch that uses them | at construction only |
| A worker's term accumulators | the worker | the kernel's | at kernel construction or the first batch with that `Scoring`'s width, then reused |
| Laws | the caller (C++), the kernel's copies (Python) | as today | as today |

- **No allocation after first use**, in a worker or on the calling thread of a C++ batch, with any
  combination of outcomes, terms, an objective and a trace. `tests/alloc.cpp` gains each.
- **The calling thread** does per-candidate work only: copying outcomes into arrays, ids, and the
  term validation (per term, not per period). Every per-period value, term and row is the
  worker's. `valid` stays the one per-period array the calling thread writes, and only with a
  trace.
- **The GIL is released for the whole batch**, as today. Nothing in a batch needs it: terms,
  objectives and laws are native.
- **Concurrency**: one batch at a time per kernel, from one caller, as today. A `Scoring` may be
  shared by several kernels, since it is read-only.

## Performance gates

The gates protect the architecture against meaningful regressions. They are not a
characterization of every effect. Three rules follow from #100's qualification, whose 1 ns
calling-thread gate sat below what its instrument could resolve (amendment 6 of #100, #169):

- **Each limit sits well clear of the instrument's noise.** A gate's limit is at least twice the
  95% interval's half-width that the declared pairs give on that unit, from #105's A/A data. A
  limit the instrument cannot resolve is not declared.
- **Each gate names the regression it catches.** An effect smaller than any credible defect is
  reported or left out, not gated.
- **One run per gate.** A failure is investigated for its cause and recorded. It is not re-run
  with more pairs, and its limit is not moved, without a discussion with the reviewer.

The method is #105's ([bench/RELEASE_0_5.md](../bench/RELEASE_0_5.md)):
- paired processes, AB and BA, 40 pairs;
- the percentile bootstrap of the median paired ratio (10,000 resamples, seed 0);
- siddh, quiet, `taskset -c 0-15`, with output digests.

The gates are declared here, before any implementation.

- **Baseline (A):** #100's final build, pinned by SHA before the first run.
- **Instrument:** #105's `rollout_bench` and `py_rollout_bench` for `Pool` and `ImpedancePool`,
  unchanged. A new `bench/outcome_bench.cpp` and `bench/py_outcome_bench.py` cover all six
  kernels.
  - They are written against #100's API, so they build against A and every candidate.
  - The scenes, paths and digests are #105's. For the four #100 kernels, they use the same 32
    candidates of 1000 periods, in the mode's own command.
- **Units:** each kernel, free and contact, Panda and FR3, 1 and 16 workers.

| Gate | Regression it catches | What | Limit |
|---|---|---|---|
| **P1, everything off** | The new outputs slow or change code that does not use them | Each PR's build against A, with terminal, terms and trace off | #105's G1–G3 as they stand: outputs equal; upper bound ≤ 1.05 (G1) and ≤ 1.05 (G2); ctest `alloc` passes; memory per worker ≤ 1.10 (G3) |
| **P2, outputs on** | A term, the terminal record or an objective that costs a multiple of its intended work | Terminal record, every built-in term the kernel supports and an empty `Objective`, all on, against all off, same build | upper bound ≤ 1.10 on every 1 ms unit; ≤ 1.25 with the geom-set terms in contact; ctest `alloc` passes with them on |
| **P3, the calling thread** | Per-period work on the calling thread, like #153's 36 ns per candidate-period | #153's horizon sweep (`bench/pygap`) at n = 32, 16 workers, T = 100 and 10,000, with terminal and terms on and trace off, Python and native | calling-thread time at T = 10,000 at most 2× that at T = 100. That allows about 0.4 ns per candidate-period, and the 36 ns defect exceeds it by about 40× |

**Reported once, not gated.** These run in #105's final qualification. They inform defaults, and
none of them blocks a merge:
- terms against the same reductions done in NumPy on a full trace;
- Python against native scoring, and `select` and `rank` on n = 4096;
- `Pool` with n = 4096 candidates of 20 ticks, with the share taken by the children list (open
  question 3).

P1 runs on every PR that touches a kernel's loop. P2 and P3 run on the PR that adds what they
measure, and all three run in #105's final qualification.

## Alternatives considered

| Alternative | Why not |
|---|---|
| **A Python callback per period** | It takes the GIL on every period of every worker. On 0.3.0, 17 candidates × 33 ticks took 6.9 ms on `Pool` with 16 workers and 136 ms with Python checks after every physics step (#101's posted measurements). The native threads with the GIL released are the whole gain. |
| **Always a full trace, NumPy only** | 22 MB per 32 × 3.5 s batch, a write per period, and memory that grows with the horizon, for costs that are per-candidate scalars. It cannot stop a candidate on a constraint, nor see a contact inside a tick. It stays as the optional detailed path and as the oracle the terms are tested against. |
| **A generic objective framework** (a term graph or expression language, objective classes per application, a registry) | Large, and it moves the application's rule into the library. A fixed set of native terms with fixed reductions, plus one small interface for what they do not cover, serves the three applications. |
| **Native weighted scores** (per-term weights, per-candidate weights, one scalar out) | Weighting is per-candidate work; NumPy does it in microseconds with weights the application already holds. A native weighted score would add a second place for the objective and per-candidate weight plumbing to six kernels. |
| **A template objective inlined into the loop** (as `Pool`'s `Judge`) | The 1 ms kernels' loops are compiled in the library, not in headers. Inlining would move six loops into headers and recompile them per objective. One virtual call per period costs nanoseconds against microseconds of physics (P2). |
| **Numba or another JIT for Python objectives** | A new dependency, and a compiled callback would need the same ABI checks as a native objective. The capsule (E9) admits a JIT-compiled objective later without the library depending on one. |
| **Scores or terms in the checkpoint** | A checkpoint is the state that continues the simulation, bitwise. Evaluation is not state: storing it would change the layout and identity, break the equality of a child with a standalone control's capture, and fix one application's cost into every child. A cost accumulated over generations is the application's: the parent's plus the batch's terms, or the caller's `extra`. |
| **Reusing `judge` with reserved codes for term stops** | `reason` is the caller's code space, any nonzero int. A reserved range could collide with an existing judge. A new status says what stopped the candidate without reinterpreting `reason`. |
| **Lazy children** | Saves a copy per candidate in Python, but the batch would have to own the kernel's child storage, which the next batch overwrites. Deferred to the reported large-batch measurement (open question 3). |
| **A `RolloutBatch` per kernel, or outcome types per mode** | Six result types where one serves; the per-mode differences are columns, not types. |

## Examples

These are **proposed API**: none of them runs yet. Each becomes a checked example in its PR.

### Python: the common loop, then each application

```python
import mujoco
import numpy as np
import mj_franka as mf

spec = mujoco.MjSpec.from_file(str(mf.models.path("panda")))
spec.worldbody.add_geom(name="ball", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.05],
                        pos=[0.55, 0.0, 0.45])
model = spec.compile()
panda = mf.Panda(model, mf.models.config("panda"))
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
mujoco.mj_forward(model, data)

controller = mf.CartesianImpedance(panda, mf.ImpedanceConfig())
controller.start(data)
pool = mf.make_pool(controller, workers=16)       # ImpedancePool
parent = controller.capture(data)

N, T = 32, 1000
rng = np.random.default_rng(0)
ee0 = ee_home(model, data)        # 4 x 4, as examples/branch_again.py computes it
targets = np.repeat(ee0[None, None], N, 0).repeat(T, 1)     # N x T x 4 x 4
targets[:, :, 0, 3] += np.linspace(0, 0.3, T)[None]          # reach along +x
targets[:, :, 1, 3] += rng.uniform(-0.3, 0.3, (N, 1))        # with a lateral offset each

ball = model.geom("ball").id
scoring = mf.Scoring(panda, [                                # proposed; built once
    "contact_force", "path_length", "tracking_position",
    ("geom_force_peak", {"geoms": [ball], "stop_above": 40.0}),
])
col = {name: i for i, name in enumerate(scoring.names)}
goal = ee0[:3, 3] + [0.3, 0.0, 0.0]

def objective(batch, w_contact=0.05):
    """The application's rule, in NumPy: goal distance per 0.1 m, mean force, path length."""
    end = np.linalg.norm(batch.terminal.ee[:, :3, 3] - goal, axis=1)
    mean_force = batch.terms[:, col["contact_force"]] / np.maximum(batch.periods, 1)
    return end / 0.1 + w_contact * mean_force + batch.terms[:, col["path_length"]]

batch = pool.rollout(parent, targets, scoring=scoring)
scores = objective(batch)
best = batch.select(scores)                                  # lowest; ties to the lowest id
if best is None:
    print("every candidate rejected:", np.unique(batch.status))   # replan, never branch
else:
    child = batch.children[best]
    targets2 = np.repeat(targets[best, -1][None, None], N, 0).repeat(T, 1)  # hold, then the next step
    again = pool.rollout(child, targets2, scoring=scoring)       # branch again
```

**Tree search (IGHA\*-style):** terminal states place nodes, causes explain rejections, and the
ranked eligible children are expanded.

```python
batch = pool.rollout(node.checkpoint, motions, periods)      # terminal=True by default
cell = np.floor(batch.terminal.ee[:, :3, 3] / 0.01).astype(np.int64)   # the search's own grid
for i in np.flatnonzero(~batch.eligible()):                  # why each was rejected
    log.reject(node, batch.ids[i], mf.RolloutStatus(batch.status[i]).name,
               batch.terminal.cause[i], batch.terminal.cause_index[i], batch.terminal.message[i])
g = node.g + batch.terms[:, col["path_length"]]              # cost to come
h = np.linalg.norm(batch.terminal.ee[:, :3, 3] - goal, axis=1)
for i in batch.rank(g + h)[:k]:                              # the k best, deterministic
    if not seen(cell[i]):
        open_list.push(Node(batch.children[i], g[i], parent=node, motion=batch.ids[i]))
```

**MPC:** accumulated tracking and contact costs and a constraint, natively; one trace only for
the winner, by replaying it.

```python
mpc = mf.Scoring(panda, [
    "tracking_position", "tracking_rotation", "effort", "contact_force_peak",
    ("pair_contact", {"geoms": arm_geoms, "others": object_geoms, "stop_above": 0}),
    "joint_margin", "velocity_margin",
])
c = {name: i for i, name in enumerate(mpc.names)}
w = np.zeros(mpc.width)
w[[c["tracking_position"], c["tracking_rotation"], c["effort"]]] = [1.0, 0.1, 1e-6]
batch = pool.rollout(snapshot, candidates, scoring=mpc)
cost = batch.terms @ w + np.where(batch.terms[:, c["joint_margin"]] < 0.05, np.inf, 0.0)
best = batch.select(cost)                                    # inf is never selected
if best is not None:
    shown = pool.rollout(snapshot, candidates[best:best + 1], trace=["t", "ee", "load", "tau"])
```

**Learned policies:** thousands of proposals scored as arrays, no trace, children unused.

```python
pool = mf.make_pool(controller, workers=16)                  # Pool, joint targets per tick
proposals = policy.sample(obs, n=4096)                       # 4096 x 20 x 7
batch = pool.rollout(parent, proposals, scoring=mf.Scoring(panda, ["effort", "limit_use_peak"]))
value = critic(batch.terminal.q, batch.terminal.dq)          # n values
ok = batch.eligible() & (batch.terms[:, 1] <= 1.0)           # within the Panda limits
best = batch.select(-value, accept=ok)
```

### C++: the same loop, with a user-defined native term

A downstream project's objective, outside mj_franka: the longest contact episode (with gaps under
50 ms joined), the slide test of [mpc.md](mpc.md).

```cpp
#include <mj_franka/impedance.hpp>
#include <mj_franka/outcome.hpp>   // proposed

namespace mjf = mj_franka;

// Columns: longest episode (periods), its start, its end, the current run's start and last
// contact period. All state is in acc; the object is immutable and shared by the workers.
class LongestContact final : public mjf::Objective {
 public:
  explicit LongestContact(int gap) : gap_(gap) {}
  int width() const override { return 5; }
  const char *name(int c) const override {
    static constexpr const char *k[] = {"episode", "episode_start", "episode_end", "run_start",
                                        "last_contact"};
    return k[c];
  }
  void begin(const mjf::Checkpoint &, double *acc) const noexcept override {
    acc[0] = 0, acc[1] = acc[2] = acc[3] = acc[4] = -1;
  }
  bool period(const mjf::PeriodView &v, double *acc) const noexcept override {
    if (!v.arm_contact) return false;
    const int k = v.period;
    if (acc[4] >= 0 && k - acc[4] <= gap_) acc[4] = k;
    else acc[3] = acc[4] = k;
    if (acc[4] - acc[3] + 1 > acc[0]) acc[0] = acc[4] - acc[3] + 1, acc[1] = acc[3], acc[2] = acc[4];
    return false;                          // never stops the candidate
  }

 private:
  int gap_;
};

int plan(const mjf::PandaModel &panda, mjf::ImpedancePool &pool, const mjf::Checkpoint &parent,
         const std::vector<double> &targets, int n, int T, const std::array<double, 3> &goal) {
  static const LongestContact slide(50);
  const mjf::TermSpec specs[] = {{mjf::Term::kContactForce}, {mjf::Term::kPathLength}};
  static const mjf::Scoring scoring(panda, specs, &slide);      // built once
  static std::vector<mjf::Checkpoint> children(n);
  static std::vector<mjf::RolloutResult> results(n);
  static std::vector<mjf::RolloutOutcome> outcomes(n);
  static std::vector<double> terms(size_t(n) * scoring.width()), scores(n);
  const std::vector<int> periods(n, T);

  mjf::RolloutOutputs out;
  out.results = results.data(), out.outcomes = outcomes.data();
  out.scoring = &scoring, out.terms = terms.data(), out.terms_stride = scoring.width();
  pool.rollout(parent, targets.data(), size_t(T) * 16, periods.data(), n, children, out);

  for (int i = 0; i < n; ++i) {            // the application's objective, per candidate
    const double *t = terms.data() + size_t(i) * scoring.width();
    const double *p = outcomes[i].O_T_EE.data() + 12;
    const double end = std::hypot(p[0] - goal[0], p[1] - goal[1], p[2] - goal[2]);
    scores[i] = end / 0.1 + 0.05 * t[0] / std::max(results[i].periods, 1) + t[1];
    if (t[2] >= 300) scores[i] -= 1.0;     // prefer a slide of at least 300 ms
  }
  const std::optional<int> best = mjf::select(scores, results);  // ties to the lowest index
  if (!best) return -1;                    // all rejected: replan, never branch
  pool.rollout(children[*best], targets.data(), size_t(T) * 16, periods.data(), n, children, out);
  return *best;
}
```

## Implementation, as small PRs

Each PR is independently testable and qualifiable, with its tests, its docs and its P1 run. The
tests follow rollout.md's: behavior-level, bitwise oracles against standalone controls, planted
defects in the test build (`MJF_TEST_PLANTS`), and reports written twice and compared with `cmp`
in CI.

| PR | Adds | Acceptance |
|---|---|---|
| **1. The output set and the terminal record** | `RolloutOutputs`, the new overload on all six kernels; `RolloutOutcome` with causes and messages; Python `terminal`, `ids`, `batch.trace_columns`; `Controller.capture(data, extra=None)` in Python | Each candidate's outcome equals the child's world state (q, dq, time) and the standalone control's last step row, bitwise, for every kernel, both arms, every scenario of #100's table (free, contact, a stop, a fault, the reflex, `finish`); each cause names the joint or check that a planted scenario triggers (a reflex on one joint's threshold, a limit on one joint, each libfranka fault #100 reaches); zero-period and rejected-command outcomes; P1 and P2; alloc |
| **2. Selection** | native `select`, `rank`; `batch.select`, `rank`, `eligible` | Hand-built cases with known answers: ties, −0.0 and 0.0, NaN, ±inf in both directions, partial and rejected candidates with and without `accept`, all-rejected, n = 0, duplicate ids refused; a permuted batch with its ids selects the same candidate; Python and C++ agree on a 10,000-case report written twice |
| **3. Built-in terms** | `Term`, `TermSpec`, `Scoring`, per-period terms in all six loops, `constraint` status, stops | Every term derivable from the trace equals NumPy's reduction of the valid rows bitwise; terms without stops leave children, results and trace bitwise unchanged; a stop equals a standalone run cut at that period, with status `constraint`; 1 vs 16 workers and permuted candidates give the same terms; `limit_use_peak` equals the monitor's with `limits` on and is reported with it off; the sphere reference: on `SphereMpc`'s recorded candidates the score from terms and outcomes equals `tests/mpc_reference.py`'s bitwise, and the force weights 0.05 and 0.5 select the slide and the detour that [mpc.md](mpc.md) documents; P1, P2, P3 |
| **4. Per-step contact terms** | `pair_contact`, `geom_force_peak`, `Pool`'s check at each physics step | Against `Controller`'s embedding path (`begin_tick`, `mj_step1`, `after_step1`, `mj_step2`, `after_step2`) with the same check after each step, bitwise; a planted contact that starts and ends inside one tick is counted; a planted defect that checks once per tick fails; P2 with geom sets |
| **5. Traces** | column groups, the per-mode columns, `Pool`'s trace | The default 25 columns are bitwise today's; every new column equals the standalone control's step row field, for every kernel and both arms; `Pool`'s rows equal a `Controller` run's `last_tick()` and state per tick; enabling any trace leaves children and results bitwise unchanged; alloc with every group |
| **6. Native objectives** | `Objective`, `PeriodView`; the capsule for Python; the downstream example | The downstream C++ consumer, built from the installed package, runs `LongestContact` and a stopping objective; its columns equal the same rule over the trace in NumPy; a stopping objective equals a cut standalone run; Python loads the consumer's capsule from an installed module, and a capsule with another version name is refused; P2 with an objective |
| **7. Stateful laws** | the law block, `law_size`, `law_id`, `TorqueLaw::save_state`, `restore_state`, `state_id`; D4 lifted for `state_size() >= 0` | A second law with state (an integral term) in the downstream consumer: batch vs standalone, uninterrupted vs restored, A, B, A, 1 vs many workers and a second generation, all bitwise; a planted restore that skips the law block fails A, B, A; a planted law that hides state behind 0 fails A, B, A, as documented; another `state_id` is refused by `check`; every checkpoint without a law is byte-identical to today's; P1 on the law kernels |
| **8. Examples and qualification** | `examples/select_again.py` and `examples/downstream/select_again.cpp` from the wheel; [api.md](api.md) and [matrix.md](matrix.md) rows | The examples run in CI, write reports twice and `cmp` them, and exercise the all-rejected batch; the P gates' results recorded in [bench/RELEASE_0_5.md](../bench/RELEASE_0_5.md) for #105 |

PRs 2 and 7 do not depend on the others; 3 needs 1; 4, 5 and 6 need 3.

## Decisions for review

Defaults the reviewer can accept or change:
- **E1, one output struct.** `RolloutOutputs`, one new overload per kernel; every existing overload
  kept and forwarding. No base class, template or registry.
- **E2, the terminal record.** `RolloutOutcome`, opt-in in C++ (null), on by default in Python
  (`terminal=True`), since it costs per candidate, not per period (P2).
- **E3, ids.** Python `ids`, int64, distinct, default `arange(n)`; ties go to the lowest id.
  Native code never reads them; C++ `select` takes them optionally.
- **E4, a new status `constraint` (7)**, branchable, with `reason` the stopping column. `reason`'s
  meaning for the other statuses is unchanged.
- **E5, the library computes terms, the application combines them.** No native weights and no
  native scalar score.
- **E6, stops on terms** (`stop_above`, `stop_below`), effective at the end of the period.
- **E7, per-step contact terms**, including at each of `Pool`'s physics steps, in their own PR.
- **E8, `Objective`:** const, noexcept, all state in its columns, one shared instance.
- **E9, Python reaches native extensions through a versioned capsule.** Python-defined objectives
  are refused.
- **E10, selection:** `select`, `rank`, `eligible`; native, called from Python; eligible by default
  `complete` and `finished`; non-finite scores never selected; ties to the lowest id; None when
  none is eligible.
- **E11, traces by column groups**; the default unchanged (D7's 25); `Pool` gains the same
  default.
- **E12, the law block** between control and extra, with `law_size` and `law_id`; D4 lifted for
  `state_size() >= 0`; undeclared laws and Python-defined laws still refused.
- **E13, hidden law state is trusted, not verified.** The A, B, A test is documented and shipped
  in the downstream example; no library audit API.
- **E14, `Controller.capture(data, extra=None)` in Python**, the one control without a
  `capture` method today, so that the common loop reads the same for every control. It is
  `Checkpoint.capture(panda, data, controller, extra)`.
- **E15, terms and outcomes are never in a checkpoint.**
- **E16, three performance gates.** P1–P3, each tied to a regression it catches and set well clear of
  the instrument's noise. The rest is reported once, and each gate gets one run ("Performance
  gates").

## Open questions

1. **`select`'s default eligibility.** `complete` and `finished` (E10), or `branchable` statuses
   (`complete`, `judge`, `constraint`)? The first follows rollout.md's planner example; the
   second guarantees that `children[best]` can always be branched from.
2. **`geom_force_peak`'s force.** The contact's normal force (proposed), or the norm of its full
   force including friction? A planner that compares against a cap in float32 does so in its own
   objective either way.
3. **The children list for large batches.** The reported large-batch run measures what copying
   4096 checkpoints into a list costs. If it is material, should a batch take `children=False`, or own the kernel's child
   storage lazily?
4. **The capsule's compatibility.** Same mj_franka version only (proposed), or the same minor
   version, given that `Objective`'s vtable is part of the ABI?
5. **`Pool`'s Python judge.** Python's `Pool.rollout` takes no judge today. With terms and
   `constraint`, is a Python-reachable judge still needed, or do terms and objectives replace it?

## Not in #101

- the MPC loop and its asynchronous executor (#102 to #104);
- teleoperation;
- integration of built-in or external inverse kinematics (ssik);
- the MuJoCo 4.2 migration;
- any physical robot or hardware trial;
- a learning framework or array library dependency.
