# Evaluate multiple futures: termination, outcomes and selection (0.5, #101)

Status: **design, for review on #101**. Nothing here is implemented. It builds on the rollout and
checkpoint contract of #99 and the command modes of #100 ([rollout.md](rollout.md)). These apply
unchanged:
- the checkpoint and its identity;
- validation before any worker is touched;
- identity rollouts and `RolloutResult`;
- the branching rule;
- ordering and determinism;
- the calling-thread rule.

Names marked *proposed* do not exist yet. Every other name is in the code today.

This revision replaces the earlier proposal of native scoring terms, objectives and their gates.

mj_franka simulates futures and reports what happened. The application decides when it has seen
enough and which future it prefers.

## Three responsibilities

| Responsibility | Defined by | Runs | How |
|---|---|---|---|
| **Robot termination** | mj_franka | during simulation, always, as the control mode configures it | the existing reflexes, limits, command checks, faults and finish rule, in C++ |
| **Application termination** | your application | during simulation, optional | a compiled C++ callback that may stop one candidate with your reason code |
| **Scoring** | your application | after simulation | ordinary vectorized NumPy, or C++, over the arrays a batch returns |

The simulator reports why each candidate ended. Whether that is a success or a failure is the
application's decision. The library has no scoring class, term catalog, expression language or
compiled scoring.

## The Python workflow

```python
controller = mjf.CartesianImpedance(panda, config)
controller.start(data)
pool = mjf.make_pool(controller, workers=16)
parent = controller.capture(data)

batch = pool.rollout(
    parent,
    targets,
    trace=["ee", "load"],          # proposed: only the groups you need
    bodies=["tee0", "tee1"],       # proposed: scene bodies to observe
    terminate=stop_on_contact,     # proposed: a compiled callback, optional
)

scores = objective(batch)          # your NumPy function
best = batch.select(scores)        # proposed
if best is not None:
    child = batch.children[best]
```

Every optional argument can be left out. The simplest rollout is still:

```python
batch = pool.rollout(parent, targets)
```

That call returns what it returns today, plus the terminal record (below). It costs the same
apart from that record, which is per candidate, not per period.

### Proposed signature

The same keywords on all six kernels, after each kernel's own inputs:

```python
batch = pool.rollout(parent, targets, periods=None, *,   # each kernel's inputs, as today
                     ids=None,         # n distinct int64; default arange(n)
                     terminal=True,    # the terminal record, as arrays
                     trace=False,      # False, True (the 25 default columns) or a list of groups
                     bodies=None,      # names or ids of scene bodies to observe
                     terminate=None,   # a compiled Terminate (below)
                     children=True)    # False: no child checkpoints are returned
```

- **Keyword-only and optional:** every new argument, with a default that keeps today's batch.
- **Validated before any worker is touched,** as #99 requires:
  - unknown group or body names, a body name that is ambiguous, and duplicate ids are each a
    `ValueError` naming the value;
  - a `terminate` object built for another model is a `ValueError`.
- **Unchanged:** the kernels' own inputs (targets, commands, `q_d` and `dq_d`, elbows, gains, law
  targets, `finish`) and each kernel's existing keywords.

## Robot termination: always active

The control mode's existing checks run in C++ in every rollout, with or without a callback. They
are the ones the standalone control applies, and the matrix states which are enforced and which
are monitored ([matrix.md](matrix.md)). This design adds no new check and no hardware guarantee.

| Status | Who ended it | Branchable | `reason` |
|---|---|---|---|
| `complete` | ran its whole horizon | yes | 0 |
| `finished` | its finishing period, at rest | no (D6) | 0 |
| `reflex` | the robot: the collision reflex | no | 0 |
| `limit` | the robot: a monitored limit (`Pool`) | no | 0 |
| `stop_force` | the robot: `ImpedancePool`'s declared stop, or a motion's `stop()` | no | 0 |
| `fault` | the robot: a command it rejects | no | 0 |
| `judge` | **the application**, at a period boundary | yes | your reason code, ≥ 1 |
| **`judge_step`** (proposed, 7) | **the application**, after a physics step inside `Pool`'s tick | no | your reason code, ≥ 1 |

- **Precedence.** After each physics step the robot's checks run first, in their existing order.
  If one stops the candidate, its status wins.
  - A callback that would have stopped at the same step is recorded in the outcome's
    `app_reason` (below), so the application can still see it.
  - The callback cannot cancel or postpone a robot stop.
- **`judge` keeps its name and code,** so no 0.4 or 0.5 result changes. The documentation calls
  it an application stop.
- **`judge_step` is new.** It covers a stop inside `Pool`'s 10 ms tick, between physics steps,
  where the controller's tick is incomplete. The child is the state after that physics step: you
  can inspect it, but it is not a parent for exact continuation. `branchable` is false for it,
  and `stop_step` names the step.
  - The 1 ms kernels run one physics step per period, so their application stops are always
    `judge`.
  - Nothing advances past a stop: the reported state is the state the callback saw.

## Application termination: a compiled callback

### Reusing the judge

`Pool` already takes a templated C++ judge, called after each tick. That path stays, unchanged.
This design generalizes it to all six kernels through one small interface:

```cpp
// proposed: include/mj_franka/terminate.hpp
struct StepView {                   // valid only during the call; everything read-only
  const mjModel *model;
  const mjData *data;               // the candidate's own worker state, after the step
  std::int64_t id;                  // the candidate's stable id
  int candidate;                    // its index in this batch
  int period;                       // 0-based period in progress
  int step, steps_per_period;       // 1-based physics step within the period, and their number
  double time;                      // s, data->time
};

class Terminate {
 public:
  virtual ~Terminate() = default;
  // One copy per worker, made by the kernel before the batch's first candidate.
  virtual std::unique_ptr<Terminate> clone() const = 0;
  // Before each candidate's first step: reset per-candidate state here.
  virtual void begin(std::int64_t id) noexcept {}
  // After a physics step. 0: continue. A positive value stops the candidate with that reason.
  virtual int check(const StepView &v) noexcept = 0;
  // false: check only after a period's last step.
  virtual bool every_step() const noexcept { return true; }
  // The model this callback was built for (ids resolved against it); 0 for any.
  virtual std::uint64_t model_id() const noexcept { return 0; }
};
```

In C++, every kernel's output overload takes an optional `const Terminate *`. In `Pool` it is
adapted into the same branch path as a judge, so the two share one implementation.

### Ownership, lifetime and concurrency

| Question | Rule |
|---|---|
| Who owns the callback | the caller. It must outlive each `rollout` call that uses it. The kernel keeps no reference after the call returns. |
| Copies | `clone()` once per worker per batch, before any candidate runs, on the calling thread. A worker uses only its own copy. |
| Per-candidate state | in the copy, reset by `begin(id)`. Nothing carries from one candidate to the next. |
| Threads | `check` runs on the candidate's worker, concurrently with other workers' copies. It may read the view and write only its own copy. |
| In the loop | no allocation, lock, throw, I/O or Python. `check` is `noexcept`. |
| Checkpoints | the callback's state is never in a checkpoint. A rollout from a child starts the callback again with `begin`. A child of a `judge` stop at a period boundary can be continued exactly. A `judge_step` child cannot. |
| When it runs | after each physics step (`every_step`), or after a period's last step only, always after the robot's checks for that step |
| Determinism | a callback that reads only its view and its own state gives the same stops for any worker count and candidate order |

- **No callback, or one that never stops,** gives children, results and traces bitwise equal to
  the same batch without it. This is an acceptance test.
- **Allocation.** `clone()` runs per batch, on the calling thread. `tests/alloc.cpp` checks that
  nothing allocates inside the loop.

### From Python

Python cannot run a callback inside a worker. It selects and configures a compiled one:
- **Built in** (proposed, E6): `mjf.stop_on_contact(model, a, b)` and
  `mjf.stop_in_region(model, body, lower, upper)`. These return `Terminate` objects implemented
  with the public interface above. They are the reference examples for writing your own.
- **Your own:** a downstream C++ extension returns its `Terminate` through a versioned capsule,
  `"mj_franka.terminate.v1"`. `pool.rollout(..., terminate=obj)` accepts the capsule or any
  object whose `__mj_franka_terminate__()` returns one. The capsule names the mj_franka version
  it was built against, and another version is refused (open question 2).

Ordinary scoring needs no compiler.

## Outcomes: what a batch reports

### The terminal record

The record is per candidate, and available without a trace:

```cpp
// proposed: include/mj_franka/outcome.hpp
struct RolloutOutcome {
  double time = 0;                   // s: the child's simulated time
  std::array<double, 7> q{}, dq{};   // rad, rad/s: measured joints at the child
  std::array<double, 16> O_T_EE{};   // the kernel's end effector in the base frame O, column-major
  std::array<double, 13> load{};     // the reflex's load at the last physics step (as the trace)
  bool arm_contact = false;          // any contact on an arm body at the child
  int cause = 0, cause_index = -1;   // which reflex channel, limit, joint or check, beyond status
  double cause_value = 0;
  int app_reason = 0;                // the callback's code if it also fired at the stopping step
  char message[128] = {};            // a fault's check, as the control's reason(); else empty
};
```

Requested bodies go into a separate n × k block, so the struct stays fixed-size:
- the world-frame position (m) and quaternion (w, x, y, z);
- the linear and angular velocity, world frame (m/s, rad/s).

**Written** by the candidate's worker from the state it captures the child from:
- `q`, `dq` and `time` equal the child's world state bitwise;
- a zero-period candidate gets the parent's values;
- a command rejected before its physics step gets the state it was rejected at, with zero load.

**In Python,** `batch.terminal` (proposed) is a plain object of arrays:

| Field | Shape |
|---|---|
| `time` | n |
| `q`, `dq` | n × 7 |
| `ee` | n × 4 × 4, row-major |
| `load` | n × 13 |
| `contact` | n, bool |
| `cause`, `cause_index`, `app_reason` | n, int32 |
| `cause_value` | n |
| `message` | a list of n str |
| `bodies.pos` | n × k × 3 |
| `bodies.quat` | n × k × 4 |
| `bodies.vel` | n × k × 6 |

It is filled per candidate on the calling thread, as the calling-thread rule allows.

**The starting point.** `batch.start` (proposed) has the same fields for the parent, one record.
It is computed once per batch on the calling thread with `mj_kinematics` on a scratch `mjData`.
Scoring uses it for the parent-to-first-sample segment and for object displacement.

### Selective traces

A trace has one row per candidate and period, by column group. `trace=True` gives today's 25
default columns, bitwise. A list gives only those groups, in a fixed order.

| Group | Columns | Unit, frame |
|---|---|---|
| `t` | `t` | s, simulated time after the period |
| `q`, `dq` | 7 each | rad, rad/s, measured after the period |
| `ee` | `x`, `y`, `z` | m, the end effector's origin in the base frame O |
| `ee_rotation` | `r00`–`r22` | the end effector's rotation in O, row-major |
| `contact` | `contact` | 1 if any contact involves an arm body after the period |
| `load` | 13 | at the period's last physics step: `tau_ext` (7, N m), then the reflex site's force (3, N) and moment (3, N m), world axes |
| `tau` | 7 | N m, the joint torque the arm received, without gravity |
| `command` | the kernel's per-period input | its units ([rollout.md](rollout.md)'s mode table) |
| `desired` | the kernel's desired state, where it has one | rad, rad/s, rad/s², or O for poses |
| `bodies` | 13 per requested body: position (3), quaternion (4), velocity (6) | world frame |

**Rows past a candidate's end:**
- the row is NaN and `valid` is false, as today;
- `batch.valid` is n × T, and a candidate's valid rows are its first `periods`;
- a fault before the period's first physics step has a valid row with the state at rejection;
- a `judge_step` stop's last row is the state after the stopping step, not at the tick's end.

**Timestamps:**
- row k describes period k, sampled after its last physics step, at `t`;
- row 0 is after the first period, so the parent's state is `batch.start`, not a row;
- samples are per period: elapsed time is `t` (or `periods × period_s`), not the row count.

**Signs:** `tau_ext` and the wrench are what the environment applies to the arm, as
`Controller::external` defines them.

**Access:** `batch.series("ee")` (proposed) returns the n × T × k view of one group. The C++
`TraceColumns` is a bit set of the groups. `Pool`'s trace is new, with the same groups, one row
per tick.

**Allocation:** only when asked for. The array is uninitialized, allocated by the binding before
the GIL is released, and every row is written by the candidate's worker. Without a trace, no trace
storage exists.

### Candidate identifiers

`ids` (proposed) are n distinct int64 values, default `arange(n)`:
- carried to `batch.ids`;
- read by selection to break ties, and by the callback through `StepView::id`;
- they change no child or result, and a permuted batch with permuted ids gives permuted results.

### Children

- **`children=True`** (the default) returns a child checkpoint per candidate, as today.
- **`children=False`** returns `batch.children = None`, with no copies. It is meant for large
  policy batches that only score.
- The results, terminal record and trace are unchanged either way.

## Scoring: ordinary code after the batch

A score is a NumPy expression over the batch's arrays. The library adds nothing to compute it.
`examples/scoring.py` (proposed) is a short file of functions written against the public API
only, meant to be copied and edited:

```python
def ee_goal_distance(batch, goal):          # m: terminal end effector to a 3-vector goal
def body_goal_distance(batch, body, goal):  # m: a requested body's terminal position to its goal
def body_displacement(batch, body):         # m: from batch.start to the terminal pose
def ee_path_length(batch):                  # m: parent to first sample, then sample to sample,
                                            #    valid rows only
def peak_contact_force(batch):              # N: max over valid rows of the reflex site's force norm
def tracking_error(batch, reference):       # m: RMS over valid rows of ee minus the reference
def weighted(*terms, weights):              # sum of weight times term, per candidate
```

- **Masking.** Each trajectory function reduces only over `batch.valid`. It never uses the NaN
  padding as a value: `np.where(batch.valid[..., None], x, 0)`, not `np.nansum`.
- **Partial candidates.** A stopped candidate's sum covers fewer periods. Each function documents
  whether its result is comparable across lengths: path length is not, peak force is.
- **Units and normalization.** Each function returns SI units. `weighted` takes the weights
  explicitly. The examples show normalizing by a scale, such as a goal distance in meters over a
  workspace size.
- **The sphere's historical cost.** `SphereMpc` keeps its own pinned convention
  ([mpc.md](mpc.md)), which is documented separately and not changed.

## Selection

```python
# proposed
batch.eligible(accept=None)                          # n bool
batch.rank(scores, *, maximize=False, accept=None)   # eligible indices, best first
batch.select(scores, *, maximize=False, accept=None) # rank(...)[0], or None
mjf.branchable(batch.status)                         # as today: n bool, legal continuation
```

| Case | Rule |
|---|---|
| Direction | lowest score first; `maximize=True` reverses the scores' order only |
| Eligible by default | `complete` or `finished` |
| `accept` | a set of statuses, or an n-bool mask, that replaces the default; for example `{COMPLETE, JUDGE}` to accept a successful task stop |
| Non-finite scores | never selected |
| Ties | equal scores, with −0.0 equal to 0.0, go to the lowest id |
| None eligible, or n = 0 | `select` returns None; `rank` returns an empty int64 array |
| `scores` | n real values; another length is a `ValueError` |

- **Eligibility is not continuation.** `select` may return a `finished` or `judge_step`
  candidate if you accept it. Branching from it is a separate question, which `branchable`
  answers.
- **One implementation.** `select` and `rank` are native (`std::span` in, a caller's buffer out,
  no allocation), and Python calls them.

## Stateful native laws

D4 refuses a law that declares state, because no checkpoint holds it. This design lifts that
refusal. It is unchanged from the earlier revision of this design:

- **The block.** The checkpoint gains a law block between the control's and the caller's:
  `[ world | controller | control | law: law_size | extra ]`. Its identity gains `law_id`.
- **Unchanged checkpoints.** With `law_size` 0, every buffer and offset is exactly today's.
- **The contract.** `TorqueLaw` gains `save_state`, `restore_state` (`noexcept`, no allocation)
  and `state_id()`:
  - a kernel accepts `state_size() >= 0` with the same `state_id()` as law 0;
  - a law that is undeclared, or declares state with `state_id()` 0, is refused.
- **Ownership.** The motion owns the block: it writes it in `capture` and reads it in `restore`.
  Each worker's law state comes only from the parent.
- **Hidden state.** A law that declares 0 but keeps state is caught by the A, B, A test, which the
  downstream example ships for law authors.
- **Scores** stay outside checkpoints.

## Ownership and allocation

| Buffer | Owner | Allocation |
|---|---|---|
| children | the caller (C++); the batch's list (Python), or none with `children=False` | reshaped on first use, then reused |
| results, outcomes, bodies, trace (C++) | the caller | none by the kernel |
| `terminal`, `start`, `trace`, `valid` (Python) | the batch | once per batch, before the GIL is released |
| a `Terminate` | the caller | its worker copies once per batch, on the calling thread |

- **No allocation after first use** in a worker, with any combination of outputs and a callback.
- **The GIL is released for the whole batch.**
- **One batch at a time per kernel,** as today.

## Performance

#105's protections stay as they are for unchanged work: G1–G3 and ctest `alloc`, on every PR that
touches a kernel's loop, against #100's final build. **No new gates.**

The following are measured and reported once, on siddh with #105's method, in the final
qualification:

| Workload | What is reported |
|---|---|
| Terminal record only (the new default), against today's batch | time per batch; bytes per batch |
| Selective traces: `ee` alone, `ee` + `load`, the 25 defaults, `bodies` with 2 bodies | time, memory per batch |
| Application termination: a never-stop callback per step and per period; a contact stop | time; physics steps actually executed against the horizon |
| Vectorized scoring: `examples/scoring.py` on n = 32 × 3500 periods and n = 4096 × 20 | NumPy time against the rollout's |
| `children=False` on n = 4096 | time and memory saved |

## Documentation and examples

Documentation is a deliverable of this issue, written and checked with the feature PRs.

### README: a central section, "Evaluate multiple futures"

The section goes after "Compare three motions", which introduces checkpoints and branching. It
replaces the text of "How it works › 3. Evaluate and select", which keeps the sphere figure and a
link.

- **Motivation:** three applications that share the same three responsibilities:
  - a motion planner expanding a search node;
  - an MPC controller comparing candidate trajectories;
  - a learned policy proposing several actions.
- **A three-row table:**

  | | Who decides | When |
  |---|---|---|
  | Robot termination | mj_franka | during simulation |
  | Application termination | your application | during simulation |
  | Scoring | your application | after simulation |

- **The figure** below.
- **One executable example,** self-contained and about 25 lines, with no helper functions:
  1. choose a controller;
  2. capture a checkpoint;
  3. roll out 100 reaches in parallel;
  4. score them in NumPy, by terminal distance to a goal plus a weighted peak contact force from
     a selective `load` trace;
  5. select one;
  6. continue from its child.

  It is checked in CI with the README's other examples (`tests/doc_check.py`). Its draft:

  ```python
  import mujoco
  import numpy as np
  import mj_franka as mjf

  model = mjf.models.load("panda")
  panda = mjf.Panda(model, mjf.models.config("panda"))
  data = mujoco.MjData(model)
  mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
  mujoco.mj_forward(model, data)

  controller = mjf.CartesianImpedance(panda)          # 1. choose a controller
  controller.start(data)
  pool = mjf.make_pool(controller, workers=8)
  parent = controller.capture(data)                    # 2. capture a checkpoint

  # 3. 100 straight reaches of 0.5 s, toward goals on a 10 x 10 grid
  start = controller.pose(data)
  goals = start[:3, 3] + np.stack(np.meshgrid(np.linspace(-0.1, 0.1, 10),
                                              np.linspace(-0.1, 0.1, 10), [0.0]), -1).reshape(-1, 3)
  s = np.linspace(0, 1, 500)[None, :, None]
  targets = np.tile(start, (100, 500, 1, 1))
  targets[..., :3, 3] = start[:3, 3] + s * (goals[:, None] - start[:3, 3])
  batch = pool.rollout(parent, targets, trace=["load"])

  # 4. score: distance to a goal 5 cm ahead, plus 0.01 per newton of peak contact force
  goal = start[:3, 3] + [0.05, 0.0, 0.0]
  distance = np.linalg.norm(batch.terminal.ee[:, :3, 3] - goal, axis=1)
  force = np.linalg.norm(batch.series("load")[..., 7:10], axis=-1)
  peak = np.where(batch.valid, force, 0).max(axis=1)
  scores = distance + 0.01 * peak

  best = batch.select(scores)                          # 5. select
  if best is not None:                                 # 6. continue from its child
      batch = pool.rollout(batch.children[best], targets)
  ```

  `controller.pose` (E14) and `batch.series` (E9) are proposed; their final names are settled in PR 1. The example stays one
  block, with nothing hidden.
- **Hardware.** One sentence: all of this is simulation. The hardware adapters have been tested
  offline only.
- **A link** to the guide.

### The figure: `docs/figures/evaluate-futures.svg`

A draft is in this PR, for review before it is final. It is centered and 1200 × 440, in the
existing figures' style: Palatino, a `#fafaf7` ground, rounded boxes, small-caps headings.

<p align="center">
  <img width="100%" src="figures/evaluate-futures.svg" alt="One checkpoint branches into five futures. The robot's reflex stops one, and the application's own condition stops another. The three that complete receive the application's scores, 0.42, 0.17 and 0.55. The future scored 0.17 is selected, and its final checkpoint becomes the parent of the next rollouts.">
</p>

- **Headings:** CHECKPOINT, FUTURES, SCORES, NEXT ROLLOUTS.
- **One parent branches into five futures:**
  - one ends at a red **Reflex** mark, a robot termination;
  - one ends at an amber **Your stop** mark, an application termination;
  - three complete and get purple scores.
- **The 0.17 future is selected,** in teal. Its child becomes the parent of three new futures.
- **A three-item legend** names the responsibilities by color: robot termination by mj_franka,
  application termination by you, and scoring by you, afterwards.

### The guide: `docs/futures.md`

The guide is linked from the README section. It is organized by the questions a researcher asks:

1. How do I simulate several motions from exactly the same state?
2. How do I switch controllers?
3. What does mj_franka stop for automatically?
4. Can I define my own termination conditions?
5. How do I inspect the final state of an object?
6. How do I request only the trajectory quantities I need?
7. How do I write my own scoring function?
8. How do I select a motion and branch again?
9. How do I do this efficiently for thousands of candidates?

It has one table distinguishing four things:

| | Contains | Cost | Continue from it? |
|---|---|---|---|
| Terminal observation | the final state, per candidate | per candidate | no; it is a reading |
| Complete trajectory | every period of a candidate that ran its horizon | per period, per column | no |
| Partial trajectory | the valid rows of a stopped candidate | the same, masked | no |
| Checkpoint | everything needed to resume | about a `mjData` copy | yes, if branchable |

**Performance guidance:**
- when NumPy over the returned arrays is enough, which is every post-rollout score;
- when C++ is needed: only to stop a candidate during simulation;
- what each option costs, from the reported measurements above.

The guide links to [rollout.md](rollout.md) and this document for the full contract, and does not
repeat them.

### Examples

All of these run from the installed wheel, in CI, with no source-tree imports:

| File | Shows |
|---|---|
| `examples/scoring.py` | the scoring functions above, each a few lines, plus a new function written from scratch in its docstring's walkthrough |
| `examples/plan_expand.py` | motion planning: branch from a node, reject by status and by a terminal object pose, rank, expand the best three children |
| `examples/mpc_weights.py` | MPC on the sphere scene: score once by tracking error, path length and peak force, then re-select with other weights without rerunning physics. The selected arc changes, as in the README's sphere figure. |
| `examples/policy_batch.py` | learned policies: 4096 proposals, `children=False`, an illustrative NumPy value function, no ML framework |
| `examples/downstream/terminate.cpp` | a C++ `Terminate` that stops on a forbidden contact, even inside a tick. It is built against the installed wheel with CMake, exposed to Python through the capsule, and used from Python. Its CMake build and Python use are both in CI. |

## Implementation, as small PRs

Each PR carries its own tests, documentation and examples. P1 is #105's G1–G3 run for unchanged
work.

| PR | Contents | Acceptance |
|---|---|---|
| **1. Outcomes and ids** | `RolloutOutcome`, `batch.terminal`, `batch.start`, `ids`, `children=False`, on all six kernels | outcome equals the child's state bitwise for every kernel, both arms and #100's scenarios (free, contact, stop, fault, reflex, zero horizon, rejected command); permuted ids permute results; `children=False` changes nothing else; alloc; P1 |
| **2. Selection** | `select`, `rank`, `eligible`, native and Python | the table's cases each tested (ties, NaN, ±inf, −0.0, all rejected, n = 0, accept sets and masks); C++ and Python agree |
| **3. Selective traces and bodies** | trace groups, `bodies`, `batch.series`, `Pool`'s trace | `trace=True` is bitwise today's; each group equals the standalone control's values; body poses equal `mj_kinematics` on the child; traces on or off leave physics bitwise unchanged; alloc; P1 |
| **4. Application termination** | `Terminate`, `StepView`, `judge_step`, the built-ins, the capsule | a transient forbidden contact inside one tick stops `Pool` with `judge_step` at that step; precedence with a reflex at the same step; distinct success and failure codes; worker isolation, stable ids under permutation, an unaffected sibling; a never-stop callback leaves everything bitwise unchanged; no allocation in the loop; P1 |
| **5. Stateful laws** | the law block and `TorqueLaw`'s state | as in the earlier revision: batch vs standalone, restored vs uninterrupted, A, B, A, workers, a second generation, bitwise; refusals; checkpoints without a law byte-identical; P1 |
| **6. Documentation and examples** | the README section, the figure, `docs/futures.md`, the five examples | every snippet and example runs from the installed wheel in CI; the sphere's recorded candidates reproduce the pinned reference's rejection reasons and winners; the measurements reported |

PRs 2 and 5 are independent. PR 4 needs 1. PR 6 completes the documentation that PRs 1–4 start.
Each feature PR adds its section of the guide and its example.

## Decisions for review

- **E1, one set of keywords on all six kernels,** all optional, with today's batch as the
  default.
- **E2, the terminal record on by default in Python,** since it costs per candidate.
- **E3, ids:** default `arange(n)`; ties go to the lowest id.
- **E4, `judge` stays the application's status; `judge_step` (7) is new,** for stops inside
  `Pool`'s tick. It is not branchable.
- **E5, robot precedence.** The robot's checks run first at each step, and a callback that also
  fired is recorded in `app_reason`.
- **E6, two built-in compiled callbacks,** `stop_on_contact` and `stop_in_region`, so Python users
  can stop on contact without compiling. Alternative: ship them only as downstream examples.
- **E7, the callback interface:** `clone`, `begin`, `check` and `every_step`. It is cloned per
  worker per batch, and its state is never checkpointed.
- **E8, scoring is the application's,** with no library API; `examples/scoring.py` is the
  starting point.
- **E9, selective traces by group,** with `bodies` and `batch.series`. `trace=True` is unchanged.
- **E10, selection semantics** as in the table.
- **E11, `children=False`.**
- **E12, stateful laws** as in the earlier revision.
- **E13, no new performance gates.** #105's protections stay; the new costs are reported.
- **E14, `pose(data)` on every control** (proposed): the end effector's pose in O, 4 × 4.
  Today examples compute it from `link7`. The README's example needs it to stay self-contained.

## Open questions

1. **`select`'s default eligibility.** `complete` and `finished` (proposed, as #101 states), or
   branchable statuses only?
2. **The capsule's compatibility.** The same mj_franka version only (proposed), or the same minor
   version?
3. **Body velocities.** In the terminal record by default (proposed), or only on request, to keep
   it small?
4. **`batch.series` or a mapping.** A method returning a view (proposed), or `batch.trace` as a
   mapping by group? A mapping would change `trace`'s type.

## Not in #101

- the MPC loop and its asynchronous executor (#102 to #104), which consume this interface;
- teleoperation;
- integration of built-in or external inverse kinematics (ssik);
- the MuJoCo 4.2 migration; MuJoCo stays at 3.14.0;
- any physical robot or hardware trial;
- a scoring class, term registry, native objectives, scoring capsules, expressions or JIT;
- a learning framework or new runtime dependency.
