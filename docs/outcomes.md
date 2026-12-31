# Evaluate multiple futures: termination, outcomes and selection (0.5, #101)

Status: **approved design** (2026-12-25), with the amendments listed under "Decisions". It is
to be implemented in the six PRs below. PR 1 (outcomes, ids and `children=False`), PR 2
(selection), PR 3 (selective traces and bodies), PR 4 (application termination) and PR 5
(stateful laws) are implemented, with the amendments under "Amendments from implementation (PR 1)"
to "(PR 5)", and the terminal record's cause fields with those under "(cause fields)". PR 6
(documentation and examples) is implemented with those under "(PR 6)". It
builds on the rollout and
checkpoint contract of #99 and the command modes of #100 ([rollout.md](rollout.md)). These apply
unchanged:
- the checkpoint and its identity;
- validation before any worker is touched;
- identity rollouts and `RolloutResult`;
- the branching rule;
- ordering and determinism;
- the calling-thread rule.

Names marked *proposed* were this design's proposals; the six PRs implemented them, as their
amendments state.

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
  // Post-integration poses (see below): computed on the worker's scratch data on first use in a
  // step, then cached for that step. The world frame; position in m, quaternion w, x, y, z.
  BodyPose body(int body_id) const noexcept;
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

### What a step's view contains

After `mj_step`, the state in `mjData` is mixed. `qpos`, `qvel` and `time` are already integrated.
Derived quantities such as `xpos`, `xquat`, `site_xpos` and the contact list still describe the
start of the step: the positions MuJoCo integrated from.

A callback that read `xpos` directly would see each body one step late.
- **Poses:** `StepView::body()` returns the pose after integration. On first use in a step, it
  runs `mj_kinematics` on a scratch `mjData` that the worker owns, with the integrated `qpos`
  and mocap, and caches the result for that step.
- **The simulation is unchanged.** The candidate's own `mjData` is never recomputed or written by
  the view.
- **The cost is opt-in.** A callback that calls `body()` pays one `mj_kinematics` per step it
  calls it in. A callback that does not pays nothing.
- **Contacts:** `data->contact` and `data->ncon` are the contacts detected at the step's start,
  the ones whose forces this step applied. A contact callback reads those, and the
  documentation says so.
- **The same rule everywhere:** the terminal record's body poses and the `bodies` and `ee` trace
  groups also use post-integration kinematics.
- **Acceptance test:** a region callback on a body crossing a plane stops at the first step whose
  post-integration pose is past the plane, on a planted case where the stale `xpos` would stop one
  step later.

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
  `mjf.stop_in_region(model, body, lower, upper)`. The region callback reads
  `StepView::body()`, so it sees the post-integration pose. These return `Terminate` objects implemented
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

**Timestamps and elapsed time:**
- row k describes period k, sampled after its last physics step, at `t`;
- row 0 is after the first period, so the parent's state is `batch.start`, not a row;
- **elapsed simulated time** is `steps × timestep`, which equals `terminal.time − start.time`.
  It is not `periods × period_s`:
  - `periods` counts the periods attempted, including a last one that ran only part of its steps
    (a reflex, `limit` or `judge_step` inside `Pool`'s tick) or none (a fault before the period's
    first physics step);
  - a partial tick adds only the steps it ran: `stop_step` of them;
  - a zero-step fault adds no time. Its row has the `t` of the rejection, equal to the previous
    row's `t` (or the parent's time for period 0);
- the number of valid rows is `periods`, and is not a measure of time.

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
- **copied** at the call, after validation, into `batch.ids`, a read-only int64 array the batch
  owns. Later changes to the caller's array change nothing in the batch or in its selection;
- carried to the callback's copy of each candidate, in `StepView::id`;
- read by selection to break ties, from the batch's copy;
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
batch.branchable()                                   # n bool: may continue exactly from the child
mjf.branchable(batch.status)                         # as today; batch.branchable() calls it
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
  candidate if you accept it. Branching from it is a separate question, which
  `batch.branchable()` answers: true for `complete` and `judge`, false otherwise. To select only
  among continuable candidates, pass `accept=batch.branchable()`.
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
- **One executable example,** self-contained and about 30 lines. It uses the sphere scene, so
  contact cost decides the choice: a fixed sphere stands between the hand and a goal.
  1. choose a controller;
  2. capture a checkpoint;
  3. roll out 25 reaches in parallel, each an arc that bulges up or down by its own offset;
  4. score them in NumPy, by the distance left to the goal plus a weight times the peak contact
     force, from a selective `load` trace;
  5. select one;
  6. continue from its child, with new reaches that start where the chosen future ended.

  With a contact weight of 0.002 m/N a slide along the sphere wins. With 0.2 m/N a clear path
  around it wins. The weights are fixed in PR 6 from the scene's measured forces, and the
  example prints the winner so CI checks it. The example is one block, with nothing hidden, and
  it is checked in CI with the README's other examples (`tests/doc_check.py`). Its draft:

  ```python
  import mujoco
  import numpy as np
  import mj_franka as mjf

  task = mjf.SphereTask()                    # a fixed sphere between the hand and a goal
  model = mjf.sphere_scene(task)
  panda = mjf.Panda(model, mjf.models.config("panda"))
  data = mujoco.MjData(model)
  mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
  mujoco.mj_forward(model, data)

  controller = mjf.CartesianImpedance(panda)          # 1. choose a controller
  controller.start(data)
  pool = mjf.make_pool(controller, workers=8)
  parent = controller.capture(data)                    # 2. capture a checkpoint

  goal = np.array(task.goal())
  offsets = np.linspace(-0.3, 0.3, 25)                 # each arc's bulge up or down, m

  def reaches(pose):                                   # 25 arcs from pose to the goal, 1.5 s
      s = np.linspace(0, 1, 1500)[None, :, None]
      bulge = np.sin(np.pi * s) * offsets[:, None, None] * [0.0, 0.0, 1.0]
      targets = np.tile(pose, (len(offsets), 1500, 1, 1))
      targets[..., :3, 3] = pose[:3, 3] + s * (goal - pose[:3, 3]) + bulge
      return targets

  batch = pool.rollout(parent, reaches(controller.pose(data)), trace=["load"])   # 3. roll out

  # 4. cost: distance left to the goal (m) plus 0.002 m per newton of peak contact force
  force = np.linalg.norm(batch.series("load")[..., 7:10], axis=-1)
  peak = np.where(batch.valid, force, 0).max(axis=1)
  cost = np.linalg.norm(batch.terminal.ee[:, :3, 3] - goal, axis=1) + 0.002 * peak

  best = batch.select(cost, accept=batch.branchable())   # 5. select a continuable future
  if best is not None:                                 # 6. branch again from where it ended
      print("offset", offsets[best], "peak force", peak[best])
      child = batch.children[best]
      batch = pool.rollout(child, reaches(batch.terminal.ee[best]))
  ```

  The second generation's targets start at the selected child's end-effector pose, so each new
  reach begins where its parent ended.
  - `controller.pose` (E14) and `batch.series` (E9) are proposed, and their final names are
    settled in PR 1.
- **Hardware.** One sentence: all of this is simulation. The hardware adapters have been tested
  offline only.
- **A link** to the guide.

### The figure: `docs/figures/evaluate-futures.svg`

It was reviewed as a draft, and the amendments' labels and colors are applied. It is centered and 1200 × 440, in the
existing figures' style: Palatino, a `#fafaf7` ground, rounded boxes, small-caps headings.

<p align="center">
  <img width="100%" src="figures/evaluate-futures.svg" alt="One checkpoint branches into five futures. The robot's reflex stops one, and the application's own condition stops another. The three that complete receive the application's costs, 0.42, 0.17 and 0.55. The future with cost 0.17 is selected, and its final checkpoint becomes the parent of the next rollouts.">
</p>

- **Headings:** CHECKPOINT, FUTURES, COSTS, NEXT ROLLOUTS.
- **One parent branches into five futures:**
  - one ends at a red **Reflex** mark, a robot termination;
  - one ends at an amber **Task stop** mark, an application termination;
  - three complete and get purple costs.
- **The future with cost 0.17 is selected.** Its whole branch is teal, from the parent through
  its child, which becomes the parent of three new futures.
- **A three-item legend** names the responsibilities by color: robot termination by mj_franka,
  application termination by you, and costs by you, afterwards.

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

## Decisions

E1–E14 and the proposed defaults for the four open questions are accepted. The review amended the
design as follows:
- **`batch.branchable()`,** alongside `batch.eligible()` ("Selection").
- **Elapsed time** is `steps × timestep`, for partial ticks and zero-step faults ("Selective
  traces").
- **Ids are copied** at the call, so later changes to the caller's array change nothing
  ("Candidate identifiers").
- **Callbacks see post-integration poses,** with the simulation unchanged ("What a step's view
  contains").
- **The README example** uses the sphere scene, so contact cost decides the choice, and its
  second generation starts from the selected child.
- **The figure:** "Task stop" and "Costs" as labels, and the selected branch teal from the
  parent onward.

The accepted decisions:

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

## Amendments from implementation (PR 1)

PR 1 implements "The terminal record", "Candidate identifiers", "Children" and E14, and differs
from the text above in these points:
1. **The record's fields.** `RolloutOutcome` has `time`, `q`, `dq`, `O_T_EE`, `load`,
   `arm_contact` and `message`. `cause`, `cause_index`, `cause_value` and `app_reason` are left out
   until something fills them: `app_reason` comes with application termination (PR 4); `cause`
   has no PR yet. The body block is PR 3's, with the trace groups.
2. **C++ takes the record as an optional trailing argument.** Every kernel's `RolloutResult` form
   ends with `RolloutOutcome *outcomes = nullptr` (n records, written by the workers), and an
   empty `children` span asks for no children. The 0.4 forms are unchanged.
3. **Ids are Python's** until PR 4's `StepView` carries them into a callback. The binding checks
   them (int64-convertible integers, one per candidate, distinct) before any worker is touched,
   and copies them into `batch.ids`, read-only. C++ needs no ids: item i is candidate i.
4. **The starting point** is `parent_outcome(parent)` on every kernel, which `batch.start` calls.
   It restores the parent on a scratch `mjData` the kernel makes on first use, with the
   checkpoint's own composition (`mj_resetData`, `mj_setState`, `mj_forward`), not
   `mj_kinematics`, so its contacts are the parent's. Its load is zero and its message empty.
   `batch.start` is one record without the candidate axis: `time` a float, `q` (7,), `ee` (4, 4).
5. **`terminal=False`** (implemented with `ids` and `children`, E1) leaves `batch.terminal` and
   `batch.start` `None`, and computes neither.
6. **A zero-period candidate's record** is computed on its worker by restoring the parent there.
   It equals `batch.start`.
7. **Python's names** are `ee` and `contact` for C++'s `O_T_EE` and `arm_contact`; the Python
   class of `batch.start` is `RolloutOutcome`.
8. **`message`** is a fault's reason only, as each control's `reason()`; `Pool` never faults, so
   its messages are empty.
9. **The end effector** is the configured one (`F_T_NE`, `NE_T_EE`) for `MotionPool`,
   `CartesianMotionPool` and `ImpedancePool`, as for their trace. `Pool`, `TorquePool` and
   `JointImpedancePool`, whose configurations have no end effector, use the Franka Hand's, as do
   `Controller.pose`, `TorqueControl.pose` and `JointImpedance.pose`.
10. **E14** is Python's `pose(data)` on the six controls, the configured end effector's pose in O
    (4 × 4, row-major), from the robot model's kinematics of `data`'s joints. C++ already has
    `PandaModel`'s kinematics; no control gains a method.
11. **Contacts after a physics step** are the contacts that step applied, as the trace's `contact`
    column: the record does not run `mj_forward` again on the child.

## Amendments from implementation (PR 2)

PR 2 implements "Selection", and differs from the text above in these points:
1. **The native functions** are in `include/mj_franka/select.hpp`:
   - `eligible(results, out, accept)` writes n bools. `accept` is a `StatusSet`, a bit per status
     (`status_bit(s)`), default `kEligibleByDefault`: complete or finished.
   - `rank(scores, ids, eligible, out, maximize)` writes the ranked indices to the caller's `out`
     (at least n) and returns how many.
   - `select(scores, ids, eligible, maximize)` returns the best index, or −1 for none.
   - An empty `ids` span uses the index as the id; an empty `eligible` span makes every
     candidate eligible. Spans of other sizes are `std::invalid_argument`. None of them
     allocates (ctest `alloc`).
2. **A third tie key.** Equal scores and equal ids go to the lower index. A batch's ids are
   distinct, so this changes nothing from Python; it makes C++ callers' duplicate ids
   deterministic.
3. **Python's methods** are written in `mj_franka/__init__.py`: they check their arguments and call
   the native functions through private bindings. `rank` returns int64 indices into the batch,
   not ids; `select` returns a Python int.
4. **`accept`'s two forms.** A `set` or `frozenset`, or any other collection of statuses
   (`RolloutStatus` or their integer values), is a set; an array or list of booleans is a mask. A
   value that is no status is a `ValueError`, a boolean inside a set a `TypeError`, and a mask of
   another length a `ValueError`. `eligible(mask)` returns a copy of the mask.
5. **`scores`** are real numbers (boolean, integer or floating dtype), converted to float64;
   another dtype is a `TypeError`, as other inputs' wrong kinds are. Another shape than (n,) is a
   `ValueError`. `maximize` is a bool, else a `TypeError`, as the bindings' bool arguments.
6. **Agreement of C++ and Python** is checked by running the same cases through both:
   `examples/downstream/select_cases` reads cases on stdin and prints the native results, which
   `tests/test_selection.py` compares with Python's.
7. **The guide's section** ("How do I select a motion and branch again?") waits for PR 6, which
   writes `docs/futures.md`; `docs/api.md` has the reference.

## Amendments from implementation (PR 3)

PR 3 implements "Selective traces", the body block of "The terminal record" and E9, and differs
from the text above in these points:
1. **Which kernel has which group.** Every kernel has `t`, `q`, `dq`, `ee`, `ee_rotation`,
   `contact`, `load` and `command`. `Pool` has no `tau` or `desired`. `TorquePool`,
   `JointImpedancePool` and `ImpedancePool` have no `desired`. Asking for a group the kernel has
   not is a `ValueError` naming the kernel and the group.
2. **`command`** is the period's input as the caller laid it out: 7 joint targets (`Pool`, one row
   per tick), torques, `q_d` then `dq_d` (`JointImpedancePool`, 14), joint positions or
   velocities, a pose (16, row-major from Python) or a twist (6), and `ImpedancePool`'s target
   (16, row-major from Python).
3. **`desired`** is `MotionPool`'s `q_d`, `dq_d` and `ddq_d` (21) and `CartesianMotionPool`'s
   `O_T_EE_c` (16, row-major from Python), `O_dP_EE_c` (6) and `O_ddP_EE_c` (6), 28 in all. The
   elbow is not in it.
4. **`tau`** is the step's own torque: `TorqueStep::applied`, `JointImpedanceStep::tau`,
   `MotionPeriod::tau`, `CartesianPeriod::tau`, and `ImpedancePool`'s `TorqueStep::applied`.
   **`dq`** is `mjData`'s `qvel` after the period. **`ee_rotation`** is the rotation of the same
   pose as `ee`, row-major.
5. **The default `ee` was already post-integration.** The 25 default columns' end effector is the
   robot model's kinematics (`PandaModel`, not `mj_kinematics`) of the joints measured after the
   period's physics step, so it describes the integrated state. It is unchanged, bitwise, and
   `ee_rotation` uses the same pose. Only the bodies use `mj_kinematics`.
6. **Bodies.** Each requested body has 13 values, all of its body frame (`xpos`, `xquat`, not
   the inertial frame at the center of mass), in world axes: the frame's origin, its
   orientation (w, x, y, z), the linear velocity of the origin, then the angular velocity. The
   velocity is `mj_objectVelocity`'s for `mjOBJ_XBODY` with `flg_local` 0. They are computed by `mj_kinematics`, `mj_comPos` and `mj_comVel` on each
   worker's own scratch `mjData`, from the candidate's `qpos`, `qvel` and mocap; the candidate's
   own `mjData` is never recomputed. The velocity is always included (open question 3). Ids
   follow the requested order. MuJoCo's body names are
   unique, so a name cannot be ambiguous; an unnamed body's columns are named `body<id>`.
7. **The body blocks need `terminal=True`.** `batch.terminal.bodies` and `batch.start.bodies` are
   `RolloutBodies` objects (`ids`, `pos`, `quat`, `vel`), or None without `bodies=`. A
   zero-period candidate's bodies are the parent's. `batch.start.bodies` is computed on the
   kernel's scratch with the parent's composition (PR 1's amendment 4), whose `mj_forward` gives
   the same kinematics. With `terminal=False`, `bodies=` is still checked and feeds only the
   `bodies` trace group.
8. **`batch.series(group)`** returns the n × T × width view of the group in `batch.trace`, with
   the `bodies` group's 13 columns per body not reshaped. `batch.groups` (each group's offset
   and width) and `batch.trace_columns` (the column names) are new, and None without a trace.
9. **`Pool`'s trace** has one row per tick, after the tick and its closing `mj_forward`, so its
   `contact` column is that `mj_forward`'s contact list. A tick the reflex stops has its row at
   the stopping step. `Pool.trace_columns` is now the 25 default names (empty
   before). With a trace, `Pool` runs one tick at a time; its physics is bitwise the same.
10. **Elapsed time** is as "Timestamps and elapsed time" states. It is tested on `Pool`'s reflex
    inside a tick and on the 1 ms kernels' zero-step faults.
11. **C++.** `include/mj_franka/trace.hpp` has `TraceGroup`, the `TraceColumns` bit set
    (`trace_bit`, `kDefaultTrace`), `TraceSpec` (columns, bodies, the terminal body block, and
    `rows`: above 0, rows past a candidate's end are NaN) and `TraceLayout`. Every kernel's
    `RolloutResult` form takes a trailing `const TraceSpec *spec`. `Pool`'s takes
    `trace, trace_stride, spec` after `outcomes`. `trace_layout(columns, bodies)` gives the row's
    offsets and width, and `parent_outcome(parent, bodies, block)` also writes the parent's
    bodies. Each worker's kinematics scratch is made on the calling thread by the first batch with
    bodies.
12. **`trace=`** stays positional on the kernels that already took it. On `Pool`, where it is new,
    it is keyword-only.

## Amendments from implementation (PR 4)

PR 4 implements "Application termination", `judge_step`, `app_reason` and E6, and differs from
the text above in these points:
1. **Precedence in `Pool`.** At each physics step the reflex comes first. After the tick (complete,
   or ended early by the reflex or the callback) the monitored limit is evaluated over the steps
   the tick ran, as `Controller::run` evaluates it, and it also wins over the callback. Only then
   does the callback's code stop the candidate. The templated judge forms keep their own order
   (reflex, judge, limit), unchanged, and take no `Terminate`.
2. **When the callback runs in `Pool`.** It runs right after each physics step's robot check, and
   before the tick's closing `mj_forward`, also at the tick's last step. So it sees the same
   post-step state at every step. A `judge_step` tick still runs its closing `mj_forward`, as a
   tick the reflex ends early does. That changes no integration state, so the child is exactly
   the state after the stopping step. The trace's last row and the terminal record are taken after
   it, and the monitor's history advances.
3. **`app_reason`** is the callback's code whenever it fired at the candidate's last physics step:
   equal to `reason` for `judge` and `judge_step`, and the overridden code under a robot stop. It
   is in `RolloutOutcome` (C++) and `batch.terminal.app_reason` (n int32), not in
   `RolloutResult`. `batch.start.app_reason` is 0. `cause`, `cause_index` and `cause_value` are
   still left out (PR 1's amendment 1); they follow in a separate PR.
4. **`StepView`** is a class with a constructor, which the kernels call. Its public read-only
   members are those of the design, plus `time`. `body()` calls the `bodies` trace group's own
   functions, so it reports the same point (the body frame, `xpos` and `xquat`) as those rows. It
   returns the pose only and NaN for an id that is no body. It shares each worker's kinematics
   scratch with the `bodies` trace group, which recomputes from the candidate's state.
5. **Which steps are checked.** The callback is not called for a period that ran no physics step
   (a command rejected before it, `fault`). `begin(id)` is called before the first period of each
   candidate that has one; zero-period candidates run nothing.
6. **Copies.** The worker copies are destroyed when the batch ends, also on an exception, so the
   kernel holds nothing of the callback between calls. All copies are made before any worker
   holds one, so a `clone()` that throws, or returns null (`std::invalid_argument`), leaves every
   worker without a copy and the exception reaches the caller; the next batch is a fresh kernel's
   (tests/test_batch_kernels.py, the downstream module's `clones=`). Each worker's kinematics scratch is made on the calling thread by the
   first batch with a callback. `tests/alloc.cpp` counts no allocation in batches with a callback.
   It wraps the callback so that its `clone()` is not counted, since clone is the per-batch
   allocation the design allows.
7. **C++ signatures.** Every kernel's `RolloutResult` form ends with
   `const Terminate *terminate = nullptr, std::span<const std::int64_t> ids = {}` after `spec`.
   On `Pool` that is the form without a judge. `ids` gives each candidate's `StepView::id`: empty
   means the index, and another size than n is `std::invalid_argument`. C++ does not check that
   ids are distinct; Python does, as in PR 1.
8. **The capsule** points to a `TerminateHandle {version, terminate}` (`terminate.hpp`, which also
   defines `kTerminateCapsule`). `version` must equal this build's `MJF_VERSION` string exactly;
   another version, a missing one or a null callback is a `ValueError`. A capsule of another name,
   an object without `__mj_franka_terminate__`, or one that returns no capsule is a `TypeError`.
   The callback must outlive the call; the binding holds the capsule for the call's duration.
9. **The built-ins** are `mj_franka::ContactStop` and `RegionStop` in C++. In Python,
   `stop_on_contact` and `stop_in_region` return a `mj_franka.Terminate`. Its
   `__mj_franka_terminate__()` capsule keeps the object alive. Both take keyword-only `reason=1`
   (at least 1) and `every_step=True`. A side of `stop_on_contact` is a name, a body id or a list of
   them. A name means a body (all its geoms) if the model has a body of that name, else a geom.
   `stop_in_region`'s box is closed and its bounds may be infinite.
10. **The downstream example** (`examples/downstream/terminate.cpp`) is a plain CPython extension
    module, `terminate_example`, with no binding library. The downstream `CMakeLists.txt` builds it
    when Python's development headers are found; CI's uv-managed Python has them. Its
    `ForbiddenContact` has three codes:
    - 1, success: a body's post-integration position is in a goal box;
    - 2, rejection: a forbidden contact;
    - 3: the candidate ran past a per-id step budget.
    Code 3 shows `begin(id)` and per-candidate state, and the tests use it to show that ids reach
    the callback. `tests/test_batch_kernels.py` now requires `--terminate-module <dir>`.
11. **Python's 0.4 dict form** of `Pool`'s batch maps `judge_step` to `Stop.TASK`, as `judge`.
    0.6 removes that form.
12. **Tests** (section `terminate` of `tests/test_batch_kernels.py`, both arms):
    - the transient contact is a free ball passing a gate geom with `margin = gap`, a contact that
      is detected but applies no force, for 4 physics steps inside one tick;
    - the region test runs on `MotionPool`, where the stale `xpos` crosses one period later.

## Amendments from implementation (cause fields)

A separate PR after PR 4 adds the terminal record's `cause`, `cause_index` and `cause_value`,
which PR 1's amendment 1 and PR 4's amendment 3 left out. It differs from the text above in these
points:
1. **The values** are `RolloutCause`'s, in C++ (`outcome.hpp`) and Python
   (`mj_franka.RolloutCause`), not a free integer. [api.md](api.md) lists each value with its
   index and value; the table there is the normative one.
2. **One value per limit group.** A limit's group is part of `cause`
   (`LIMIT_REFERENCE_VELOCITY` to `LIMIT_MEASURED_VELOCITY`), so `cause_index` is the joint alone.
   The term reported is the tick's largest: the limit use itself, so `cause_value` is the use that
   stopped it.
3. **One value per fault check,** in the same way: `cause_index` is the joint, or the axis for a
   Cartesian check, where the check knows one. The checks that share libfranka's meaning share a
   value: a joint generator's and the Cartesian inverse kinematics' joint checks are the same
   `FAULT_JOINT_*`; `message` still tells them apart, and is unchanged.
4. **The reflex's channel** is the first, in `load`'s order, whose |load| / threshold exceeds 1 at
   the stopping step: the reflex's own test on the same load. More than one may exceed at that
   step; the first in order is reported, and `cause_value` is signed.
5. **Where it is filled.** On the worker, from what the stop code left: the reflex's and
   `stop_force`'s from the record's own load (the stopping step's, with the same expressions as
   the checks); a limit's from the controller's `last_limits()` of the stopping tick; a fault's
   from the check that failed. The generator checks (`generator_checks.hpp`) and
   `TorqueControl::rate_error` take an optional `StopCause *` that they fill; each standalone
   control keeps its fault's as `fault_cause()`. No new detection, and no allocation.
6. **An application stop** is `APPLICATION` with index -1 and value 0, the code staying in
   `reason`; a robot stop that overrode a callback reports the robot's cause, the code staying in
   `app_reason`. A fault rejects its period's command before the period steps, so it never
   coincides with a callback's stop.
7. **A motion's `stop()`** ends with `stop_force` and has no force: `STOP_FORCE`, -1, 0. The
   kernels never call it.
8. **Tests** (section `cause` of `tests/test_batch_kernels.py`, both arms): planted scenarios with
   a known answer:
   - a reflex that only one channel can trip (every other threshold 1e9), on `Pool` (channels 9,
     1 and 3) and `JointImpedancePool` (channel 1);
   - a limit on one joint (joint 5's jerk limit 100 rad/s³, a 1 mrad step): use 10;
   - `ImpedancePool`'s `stop_force`;
   - each raw kernel's planted jump: its check, joint 2 or the translation, and about its size;
   - finishing while moving;
   - the fault causes the raw candidates do not plant: a joint walked past its position limit,
     a joint's and a twist's jerk, an elbow jump, a pose that is no transformation, an elbow sign
     0.5 and a flipped one (raw `MotionPool` and `CartesianMotionPool`), and a deliberately faulty
     torque law whose torque is NaN (`FAULT_NON_FINITE`, `MotionPool`, both arms; the downstream
     consumer `examples/downstream/faulty_law.cpp`, since the shipped laws refuse a non-finite
     gain, #177);
   - what only a standalone control reaches, through its `fault_cause`: `FAULT_NON_FINITE` on a
     joint (every batch refuses a non-finite input) and `FAULT_STOP_NOT_AT_REST` (no kernel calls
     `stop()`); and `restore()` clearing `fault_cause`, which no checkpoint holds;
   - `FAULT_INVERSE_KINEMATICS` has no scenario: a target leaving the workspace trips a joint
     check first;
   - the downstream callback's application stops, and the robot's stop and the callback's on the
     same step (section `terminate`): the robot's cause fields, the code in `app_reason`, for
     the reflex on `Pool` and `JointImpedancePool` and `Pool`'s planted jerk limit.

   Every record checked against its standalone control also has its cause agree with its status.

## Amendments from implementation (PR 5)

PR 5 implements "Stateful native laws" and E12 as the earlier revision of this design gave them:
the law block between control and extra, with `law_size` and `law_id`; D4 lifted for
`state_size() >= 0`; undeclared laws and laws defined in Python still refused. It differs from
that text, or makes it precise, in these points:
1. **The checkpoint's interface.** `Checkpoint::law()` (read-only), `law_size()` and `law_id()`;
   Python's `Checkpoint.law` (a copy) and `Checkpoint.law_id`, and `TorqueLaw.state_id`.
   `check(panda, layout, control_config_id, law_size, law_id)` and `compatible(...)` with the same
   arguments compare the law block after everything else; the three-argument forms now also
   require no law block. A mismatch names both blocks (their sizes and ids).
2. **`law_id` is 0 whenever `law_size` is 0.** A law that declares no state has no block, whatever
   its `state_id()`, so its checkpoints are exactly today's.
3. **Read once.** A motion reads its law's `state_size()` and `state_id()` at construction, as it
   reads `target_width()`, and its checkpoints keep that shape and identity.
4. **The standalone motions.** A `Motion` or `CartesianMotion` whose law declares state with
   `state_id()` 0 is refused at construction (`std::invalid_argument`); the earlier revision named
   only the kernels' refusal. An undeclared law (−1) still gives checkpoints without a law block,
   its state the caller's, as before. `TorqueSession` is unchanged.
5. **A kernel's laws** must also have law 0's `state_size()`, not only its `state_id()`. The
   refusals name the law's position and docs/outcomes.md, no longer "until #101".
   `tests/batch_kernels.cpp`'s D4 entry for a law declaring state is now "law 3 declares state 12
   with state_id 0", since a law with state and a `state_id` is accepted; its other entries and its
   children's digests are unchanged.
6. **Order.** `capture` writes the block with `save_state` straight into the checkpoint's buffer.
   `restore` checks the identity, the law block's included, and every block's size before it
   changes anything, then restores the blocks, the law's with `restore_state`. Neither allocates
   once the checkpoint has its shape (`tests/alloc.cpp`, both law kernels, with and without a
   trace).
7. **Python** cannot construct a law with state that a kernel takes: a law defined in Python is
   refused (rollout.md, amendment 27), and the native laws declare none. The stateful paths are
   therefore checked in C++: `tests/law_state.cpp` (ctest, both arms, both law kernels) and
   [examples/downstream/stateful_law.cpp](../examples/downstream/stateful_law.cpp), which CI builds
   against the installed package and runs. Python checks that the native laws' checkpoints have no
   law block (`tests/test_batch_kernels.py`).
8. **The planted defects.** A worker's restore that leaves its law with the state the previous
   candidate left (`kSkipLawState`, as a skipped `restore_state`) fails A, B, A and the split; a
   law that declares 0 but keeps its state fails A, B, A.
9. **Versioning** needs no new layout value: a law block is identified by its `law_id`, so a
   checkpoint without the law's state, of another law or of another version of it is refused, and
   one with a law block is refused by a motion whose law has none.
10. **With application termination** (PR 4) a law kernel's judge stop ends a candidate like any
    other: its child holds the law's state at the stop, bitwise the standalone motion's after
    the same periods, and a batch from it continues as the uninterrupted candidate does; its
    terminal record's cause is `application` (`tests/law_state.cpp`, judge stop).

## Amendments from implementation (PR 6)

PR 6 writes "Documentation and examples", and differs from the text above in these points:
1. **The README's scene.** The draft's reach from the home pose ran over the default sphere, which
   lies under the hand there. The example moves the sphere between the hand and the goal
   (`task.center, task.half = [0.55, 0.2, 0.45], 0.15`), and each arc moves the tool at a nominal
   average speed of 10 cm/s for 3.5 s instead of reaching the goal in 1.5 s: with equal durations every clear arc arrived,
   so distance never traded against contact. Now a wide arc is still on its way at the horizon's
   end. With the draft's weights, measured from the scene: 0.002 m/N selects a slide (+2.5 cm,
   13 N peak), 0.2 m/N a clear arc (+10 cm). The example also prints the second selection.
2. **The guide's Python blocks** are complete programs, each checked by `tests/doc_check.py` in CI
   with the README's. The shell commands that build the C++ callback are the ones CI's
   "Evaluate multiple futures" step runs.
3. **`examples/downstream/terminate.py`** is the Python use of `terminate.cpp`, built against the
   wheel's CMake package alone. It also shows precedence: a step budget that ends at the reflex's
   own step keeps the reflex's status and cause, with the code in `app_reason`.
4. **The sphere's pinned reference.** `examples/mpc_weights.py` rebuilds the first decision of
   [mpc.md](mpc.md)'s demo from the batch API: its checkpoint, targets and traces equal
   `SphereMpc`'s recorded ones bitwise. `tests/check_mpc_weights.py` applies #38's
   `tests/mpc_reference.py` to those candidates: the same behaviors, rejections (6 stops) and
   winners (+9 cm with `w_contact` 0.05, −20 cm with 5) as the example.
5. **`examples/scoring.py`** adds `contact_fraction`, the function its docstring writes from
   scratch.
6. **The measurements** are those of PR 4's integrated head on siddh (`bench/trace_cost.py`),
   reported in [futures.md](futures.md#9-how-do-i-do-this-efficiently-for-thousands-of-candidates)
   as sizes. The vectorized-scoring and n = 4096 rows of "Performance" were not measured.
7. **The README shows only the rollout API.** Its program builds the kernel, rolls out from a
   parent, reads the outcomes, selects and branches again; the scene and the 25 arcs come from
   `mj_franka.examples.sphere_reaches`
   ([python/mj_franka/examples/sphere_reaches.py](../python/mj_franka/examples/sphere_reaches.py)),
   which `examples/scoring.py` imports too. It ships in the wheel and the sdist
   (`tests/inspect_dist.py` requires it) as illustrative code outside the compatibility
   guarantees ([semver_policy.md](semver_policy.md)), so the README's program runs as written from
   an installed package in any directory, as `tests/doc_check.py` runs it.
8. **No selection is indexed before it is checked.** `select` returns None and `rank` an empty
   array when no candidate qualifies; every example and documented program handles that case
   before it indexes a result, and api.md's `children=False` snippet selects with `batch.select`
   instead of an unchecked `argmin`. The draft above printed `offsets[best]` before its check; it
   now prints inside it.

## Open questions (resolved: the proposed defaults)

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
