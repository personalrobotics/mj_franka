# Replanning from timestamped observations (0.5, #103)

Status: **design, approved on #180 (2026-12-25)** with its 17 recommended defaults, the five
proposed extensions to #102 (the resolved open questions below, recorded in
[async_mpc.md](async_mpc.md#extensions-approved-for-103)), and two amendments: the timing of
evidence at the handoff, and two PRs ("Amendments from review"). **Implemented in 0.5**: PR A,
the observation path, and PR B, its qualification. This page is observation mode's contract;
where the text differs from what was built, the two amendment sections at its end govern,
"Amendments from implementation (PR A)" and "Amendments from qualification (PR B)". Names marked
*proposed* that neither PR added do not exist. `Mpc`, `PlanRequest`, `HandoffCheck`,
`MpcPrediction` and their fields are #102's, on `main`.

**Lean by intent.** The application estimates state; mj_franka predicts forward from that estimate,
reusing the `Mpc` executor, its checkpoints and the rollout machinery. Nothing is added beyond what
the rules below need.

This design builds on:
- #102's executor, request, prediction and handoff check ([async_mpc.md](async_mpc.md)), whose
  approved semantics it does not change. Where #103 seems to need a change, it is listed under
  "Open questions";
- #99's checkpoint and its blocks ([rollout.md](rollout.md#who-owns-which-state));
- #101's outcomes and body values ([outcomes.md](outcomes.md));
- the hardware boundary's trace and the FCI state ([hardware.md](hardware.md#the-trace),
  [fci.md](fci.md#the-state)), for what a robot measures.

It adds no estimator framework, filter library, perception, hardware path or new dependency. It
adds one record, one function that builds a checkpoint from it, a simulated sensor on the executor,
declared invalidation rules, and an observation mode in which the planner sees only records.

Everything here is offline: a simulated robot observed through a declared sensor. It does not
authorize, run or schedule physical trials (#7, #18), and it makes no claim of exact continuation
on hardware.

## The problem

#102 plans from **exact checkpoints**. At tick k the executor captures its whole world: joints,
objects, the constraint solver's warm start, and the controller's state. The prediction to the
handoff is then an exact continuation.

A robot gives an **observation** instead:
- it has **no solver state**, no object state, and only the robot's own estimate of external force;
- it was **measured earlier** than it is used: a frame measured at tick m arrives at tick a ≥ m,
  while the arm already executes the commands after m;
- its parts have **different clocks and rates**: the robot's 1 kHz state, a gripper's slower
  state, a camera's object poses tens of milliseconds late;
- it can be **missing, noisy or mistimed**.

So a decision now involves one more state than #102's five:

| | Symbol | What it is | Who produces it |
|---|---|---|---|
| **Observation** | y(m) | what was measured at the start of tick m, with its clocks and validity | the sensor (simulated here; a robot in #7) |
| **Estimate** | x̃(m) | a checkpoint at m built from y(m), with the unobserved state supplied by the application | the library's `estimate` and the application |
| **Applied history** | c[m, k) | the commands executed between the measurement and the request | the executor's log |
| **Committed commands** | c[k, T) | as #102 | the active plan |
| **Predicted state** | x̂(T) | x̃(m) advanced through c[m, k) and then c[k, T) | #102's predictor, unchanged |
| **Truth** | x(t) | the executor's exact state, the oracle | the executor; never the planner's |

```
tick          m ................. k ...................... T
              |   applied c[m,k)  |     committed c[k,T)   |
y(m)          measured            arrives at a(m) <= k
x~(m)         estimate(y(m), the application's unobserved state)
x^(T)         x~(m) stepped through c[m,k), then c[k,T): the request's checkpoint
handoff       the newest valid y(m_T), m_T <= T, compared with x^(m_T)
```

**Why delay matters.** An observation used as if it were current is #102's stale baseline twice
over: it is old when the request is issued, and older at T. #52's sphere reach moves 0.1 mm per
tick, so a 20 ms delay alone places the arm 2 mm from where the plan starts. Advancing the estimate
through the applied history c[m, k) removes that part of the error, because those commands are
known exactly: the host issued them.

## Terms

| Term | Meaning |
|---|---|
| **Observation mode** | an `Mpc` run with `prediction="observed"` (*proposed*): requests are built from records only |
| **Record** | one `ObservationRecord` (*proposed*): a timestamped measurement and its validity |
| **Measured tick** m | the tick whose start the record describes, from the source clock |
| **Arrival tick** a | the first tick at which the executor may use the record |
| **Age** | t − m at tick t |
| **Unobserved state** | every part of a checkpoint that no record field measures (below) |
| **Oracle** | the executor's exact checkpoints, kept for evaluation and readable only after the run |
| **Truth model** | the executor's model; in observation mode it may differ from the planner's in parameters |
| **Sensor** | the simulated `ObservationModel` (*proposed*) that turns truth into records |

## The observation record

One record per robot period, measured at the start of tick m (#102's observation instant). Each
group has its own validity; an invalid group is never used, and no value is coerced.

| Group | Fields | Units, frame | In simulation (the sensor) | On a robot (libfranka `RobotState`, for #7/#18) |
|---|---|---|---|---|
| **Identity** | `id` (int64, increasing per source), `tick` m, `arrival` a | | the measured tick; a counter | a host counter; m from the robot clock (below) |
| **Clocks** | `source_time` (s, the source's clock), `host_time` (ns, the host's `steady_clock` at receipt) | | m × period plus any injected clock offset; the executor's wall time | `RobotState::time` (ms resolution); the callback's receipt time |
| **Arm** | `q`, `dq` | rad, rad/s | `qpos`, `qvel` of the arm joints, plus declared noise | `q`, `dq` |
| **Torques** | `tau_J`, `tau_ext`, `wrench_ext` | N m; N, N m, base frame, about K | as fci.md's state: the applied torque plus gravity; the reflex's load, negated | `tau_J`, `tau_ext_hat_filtered`, `O_F_ext_hat_K` |
| **Contact** | `joint_contact` (7), `cartesian_contact` (6), `joint_collision`, `cartesian_collision` | flags | the reflex's thresholds on the load, as fci.md's state | the same `RobotState` fields |
| **Robot** | `robot_mode`, `stopped` (a reflex or fault ended motion) | | the control's status | `robot_mode`, `current_errors` |
| **Command** | `command`: the (decision, index) applied during tick m; `success_rate` | | the executor's log | the host's own log; `control_command_success_rate` |
| **Control** | the host-side control block at m: the 1 ms control's state that the host computes (filter, limiter, last torque, motion generator) | per #99's layout | the executor control's block | the session's own state; libfranka's internal filter and limiter are not in it ([hardware.md](hardware.md#offline-qualification)) |
| **Gripper** | `width`, its own `source_time`, `valid` | m | the finger joints | `franka::GripperState` at its own rate |
| **Bodies** | per declared body: `position`, `quaternion`, optional `velocity`, `frame` (`"world"` or `"base"`), `source_time`, `tick`, `valid` | m, (w, x, y, z), m/s and rad/s | #101's body values of the truth, at a declared rate and delay, plus noise | the application's perception, not mj_franka's |

- **Frames.** Joint values are in joint space. `wrench_ext` is in the base frame O, about K, as
  fci.md defines. A body's pose names its frame. The base's pose in the world, W_T_O, is
  configuration (a calibration), not state: it is given once, and the record never carries it.
- **Body groups are separate records in time.** A camera's estimate has its own measured tick and
  age. The arm record at m carries the newest body estimate that has arrived by m's arrival, with
  that estimate's own tick.
- **The command id** is (decision, index): decision n's command i applies during tick T_n + i
  (#102's timestamp rule). Id 0 is the initial commands. Every log below refers to commands this
  way.

## From an observation to a checkpoint

A checkpoint has five blocks (#99). The record measures some of them; the rest is unobserved and
is supplied by the application or set to a declared value. Nothing is copied from the executor.

| Checkpoint part | In observation mode, it comes from |
|---|---|
| world: arm `qpos`, `qvel` | the record's `q`, `dq` |
| world: finger joints | the record's gripper width, split evenly; the application may override |
| world: object joints and mocap bodies | **the application**, by joint or body name: from the record's body estimates, its own filter, or its prior |
| world: actuator activations | none: the packaged Panda and FR3 actuators have `dyntype="none"`. `estimate` takes no activations: a model with them starts from zero, the model's default |
| world: constraint solver warm start | **zero**: no robot measures it (cold start) |
| world: `qfrc_applied`, `xfrc_applied` | zero: an unmodeled force is exactly what the estimate cannot know |
| world: `ctrl` | the actuator input the control issued at m, recomputed from the controller and control blocks |
| world: time | the measured tick's simulated time: the run's start time plus m periods |
| controller block (`Controller`'s tick law) | the host-side state in the record: targets, last torque, previous targets. Its reflex state comes from the record's collision flags |
| control block | the record's control block, which the host computed itself |
| law block | the record's control block carries it, when the control has a stateful law |
| extra | **the application** |

```python
estimate = mf.estimate(controller, record,              # proposed
                       joints={"slide": (x, v)},        # object joints by name: qpos, qvel
                       mocap=None, extra=None)          # mocap poses by body name; the caller's extra
```

- **`estimate` is a pure function of its arguments.** It reads the record, the names given and the
  control's configuration, and nothing else: no template checkpoint, no executor and no `MjData`.
  Its result is a checkpoint with the control's layout and identity, which every kernel of that
  control accepts as a parent. It is refused, before anything is built, if a group it needs is
  invalid, a name does not resolve, or a value is not finite.
- **Unsupplied object state** is the model's default (`qpos0`, zero velocity); the result does
  not mark it. An application with movable objects that it does not estimate is planning against
  the model's initial pose, and the record of that is in every request.
- **Where application code runs.** In Python, the application's estimator is ordinary Python on the
  planner's thread: `estimator(record) -> Checkpoint` (usually through `mf.estimate`), or `None` to
  decline the decision. In C++, it is the application's code between two calls (below). The
  executor never calls it.

### Advancing the estimate to the handoff

The executor knows exactly which commands it applied after m: they are in its own log, with their
ids. The predictor therefore steps x̃(m) through c[m, k), the applied history, and then through
c[k, T), the committed commands. That is #102's predictor, unchanged, given a longer command
sequence and a different starting checkpoint.

- **The request carries both sequences:** `history` is c[m, k), `committed` is c[k, T) as in #102.
- **The prediction runs T − m periods,** not `lead`. Its cost grows with the age. `max_age` (below)
  bounds it, and the predictor's buffers are sized for `lead + max_age` periods at construction.
- **The predicted trajectory is kept.** The predictor records q, dq, the contact flags and the
  checked bodies' values at every tick of [m, T], into a preallocated buffer. The handoff check
  reads it (below).
- **A robot stop in the record** (`stopped`, or a collision flag that the control's reflex treats as
  a stop) gives `running = False`, as #102's prediction does for a stop inside [k, T).

## Observation mode

```python
mpc = mf.Mpc(controller, planner=plan, lead=0.05, horizon=1.0, fallback="hold",
             prediction="observed",                      # proposed: requests from records only
             observe=sensor,                             # proposed: an ObservationModel
             policy=policy,                              # proposed: an ObservationPolicy
             estimator=estimate_plate,                   # proposed: record -> Checkpoint, or None
             check=check)                                # required in observation mode
```

### What the planner may read

| The planner may read | The planner may not read during the run |
|---|---|
| the request: its record, `history`, `committed`, `checkpoint` (x̂(T), built from the estimate), `estimate` (x̃(m)), `start` | the executor's `MjData`, its snapshots x(k), x(T), and any `Checkpoint` it captures |
| its own rollouts from `request.checkpoint`, on its own model | the truth model, when it differs from the planner's |
| the events' errors, which are computed against records | forces injected into the truth, and the sensor's noise-free values |
| the scheduling fields of `ticks()` and `decisions()` | traced rows of `ticks()` (the executor's world), and bodies not declared to the sensor |
| | `oracle()` |

### How it is enforced

1. **By construction.** In observation mode:
   - `request.observed` is `None` in Python and an empty checkpoint in C++ (#102 already states
     that it becomes absent);
   - `next_request` and `predict` build the checkpoint only from the record, the application's
     estimate and the commands;
   - the tick log's traced rows and `oracle()` are withheld until the run has ended, and raise
     `RuntimeError` before;
   - the sensor is the only code that reads the truth, on the executor thread, and it writes only
     records.
2. **Non-interference, tested.** A request must be a function of the records, the commands and the
   application, and of nothing else. The test runs twice:
   - **run A** measures a scene through the sensor, and saves every record and its arrival tick;
   - **run B** delivers A's records unchanged (`ObservationModel.recorded`), while its truth
     differs in hidden state only: an unobserved box moved, the warm start perturbed, a force
     injected that the records do not show.

   Every request, plan, submission, event and decision of B must equal A's, bitwise. A planner that
   could read hidden state would see B's different truth. In exact mode the same pair of runs
   differs at the first request.
3. **A canary.** A hidden body at a sentinel pose (a value no physics produces) is scanned for in
   every byte the planner can reach during the run: requests, records, events and decisions. It
   must not appear. The same scan in exact mode, where `observed` holds the full world, finds it.

The enforcement covers the public API. Python code can always reach memory by other means; the
claim is that no documented call returns hidden state while the run is live.

### The oracle

`oracle()` (*proposed*), after the run, returns per decision the exact checkpoints at m, k and T,
with the truth's traced rows. The executor keeps a preallocated ring of its last `max_age + 1`
exact world states (copied each tick, without allocating), so that x(m) is available when the
request is published. The oracle is how every error below is measured.

## Clocks and timestamps

#102's tick remains the clock. The rules map each source onto it:

- **The measured tick** m is the source time minus an offset fixed at `start`, in whole periods.
  For a robot, the offset comes from the first record. For the sensor, it is 0, plus any injected
  offset.
- **Consistency.** A record is used only if its measured tick is no later than its arrival, later
  than the previous record's, and within `clock_tolerance` of the tick implied by its host receipt
  time and the declared delay. Otherwise it is discarded as `clock`, counted and logged.
- **No automatic resync.** A persistent clock step makes every later record fail the consistency
  test, so the run becomes unobserved and the stale rules apply. Re-establishing a clock is a
  decision for a real integration (#7), not one to make silently.
- **Missing frames** are records that never arrive. They show only as age: the newest valid record
  gets older. On a robot they appear as a callback `period` longer than one period, and as a
  `success_rate` below 1.
- **Body estimates** have their own measured ticks, clocks and `body_max_age`.
- **`observed_time` and `handoff_time` keep #102's meanings:** the times at which ticks k and T
  begin, which the executor knows. The record's own time is `request.record.tick` and
  `source_time`.

## Predeclared tolerances and invalidation

All tolerances are declared before a run, in the `HandoffCheck` and an `ObservationPolicy`
(*proposed*). The study writes them, with a hash, into its report before any outcome is computed.
Changing one after outcomes are seen makes a new study.

| Policy field | Meaning | Default |
|---|---|---|
| `max_age` | the oldest arm record a request or handoff may use | 10 ms |
| `body_max_age` | the oldest camera frame a handoff compares | 100 ms |
| `clock_tolerance` | allowed disagreement between the source tick and the receipt-implied tick | 1 period |
| `max_invalid` | consecutive drift refusals after which the run ends `mismatch` | 3 |

**The handoff check in observation mode.** #102 compares the state measured at T with x̂(T). With
a delay, nothing measured at T exists at T. The executor therefore compares the newest valid record
y(m_T), with m_T ≤ T and age T − m_T ≤ `max_age`, against the predicted trajectory at m_T, under the
same `HandoffCheck` fields and tolerances. With zero delay, m_T = T and this is #102's rule exactly.
(Open question 1, approved.)

**Every comparison is between a measurement and the prediction at that measurement's own tick.**
Two states at different timestamps are never compared. The predicted trajectory covers [m, T],
where m is the measured tick of the record the estimate was built from.

**Fresh and repeated evidence.** A record measured after m is **fresh** evidence: it was not used to
build the estimate, so agreeing with the prediction tells something. The record at m itself is
**repeated** evidence: the prediction starts from it, so it can only confirm itself.
- The handoff check uses fresh evidence only: the newest valid record with m < m_T ≤ T and age
  T − m_T ≤ `max_age`.
- **With no fresh evidence, the plan is refused,** as `stale`, and the committed commands continue.
  This is the default, and there is no option to accept repeated evidence.
- Every handoff event records the kind of evidence it had: `fresh`, `repeated` (only the estimate's
  own record was available) or `none` (no valid record within `max_age`), with the record's id and
  measured tick.

- **The check has no default in observation mode.** Exact equality would refuse every plan under
  noise, so `check=` is required, with nonzero q and dq tolerances. Its values are derived before
  the run: the numerical replay bound (below) plus a declared multiple of the sensor's noise.
- **`contact` compares the thresholded flag** (any `joint_contact`) on both sides: the record's, and
  the same rule applied to the predicted load. It is not MuJoCo's geometric contact, which no robot
  reports. (Open question 2.)
- **Bodies** compare the newest valid body estimate, measured at a tick b, against the predicted
  values at b, only when b is inside the predicted trajectory and after the estimate's own body
  input: m < b ≤ T, and T − b ≤ `body_max_age`.
- **A body estimate outside the predicted trajectory** (b ≤ m: it predates the prediction, or is the
  estimate's own input) has no predicted state at its own tick, and is **not compared**. The handoff
  is then decided on the arm and on the bodies that have fresh estimates. The event says so: it
  counts the bodies not compared (`bodies_unchecked`), and a body never counts as agreeing. This is
  the lean default: refusing instead would refuse nearly every plan under a camera slower than the
  lead, and the body's age at the estimate is already bounded by `body_max_age`. An application
  that needs a body checked at every handoff declares a camera period and delay inside the lead.

### What continues and what stops

| Rejection | Where | What continues | What stops |
|---|---|---|---|
| **drift**: the record at m_T differs from the prediction beyond the check | handoff | the committed commands, then the active plan; the next request at that tick, from the newest valid record | the refused plan, which never becomes active |
| **stale at handoff**: no fresh record (measured after the estimate's) within `max_age` at T | handoff | as drift | the refused plan |
| **stale at request**: no valid record within `max_age` when a request is due | request | the active plan; the request is deferred to the first tick with a valid record | nothing yet |
| **unobserved exhaustion**: the active plan's executable prefix runs out while no valid record exists | executor | nothing | the run ends `unobserved` through the control's own stop, whatever `fallback` says: holding a command blind is not a declared fallback |
| **clock**: an inconsistent timestamp | record | everything; the record is discarded | that record |
| **missing body estimate**: an invalid camera frame | estimator | the Python estimator returns `None` and the decision is declined (`no_winner`) | that decision |
| **model mismatch**: `max_invalid` consecutive drift refusals | handoff | nothing | the run ends `mismatch` through the control's stop |
| **robot stop** in a record | executor | nothing | the run ends with the robot's status (#102's precedence 1) |

**Logged with ids.** Every rejection is an event with:
- its `reason`: `drift`, `stale` or `mismatch` (beside #102's `kind`; a clock fault is a record's
  `CLOCK` verdict in `observations()`);
- the record `id` and measured tick it used;
- the decision id of the refused or deferred plan;
- the command id executing at that tick, and the range of committed command ids;
- the errors, as #102's events, against the record.

`observations()` logs every record and camera entry as it arrived, since the last call: its id,
measured tick, arrival tick and time, and its verdict (`ACCEPTED`, `SUPERSEDED`, `CLOCK`). A
dropped record never arrives and is not logged.

## The sensor: simulated observations

`ObservationModel` (*proposed*) runs on the executor thread, after each tick's physics. It measures
the truth, applies the declared corruptions, and holds the record in a preallocated ring until its
arrival tick. It allocates nothing and draws no random numbers.

| Option | Meaning | Default |
|---|---|---|
| `delay` | arm records' delay, in seconds (whole periods); one value, or one per tick | 0 |
| `noise` | arrays added to `q`, `dq`, `tau_ext` and `wrench_ext`, one row per tick | none |
| `drop` | one bool per tick: that record never arrives | none |
| `clock` | one int64 per tick: periods added to that record's source time (a glitch, or a persistent step) | none |
| `bodies` | names of the bodies a camera sees | none |
| `body_period`, `body_delay` | the camera's period and latency, seconds | 33 ms, 50 ms |
| `body_noise`, `body_drop` | as above, per camera frame | none |
| `recorded(records)` | deliver saved records at their arrival ticks, ignoring the truth | |

- **Noise and schedules are arrays the application makes,** for example with NumPy's seeded
  generator. The library adds no random number generator, and a run is reproducible from its arrays.
- **Unmodeled contact** is a force on the truth alone: #102's perturbation option, generalized to a
  body, a wrench and a tick range. The planner's model never sees it.
- **Model mismatch.** `truth=` (*proposed*, observation mode only) gives the executor its own
  `Panda`, built from a model that differs from the planner's in parameters only: the same bodies,
  joints and actuators, by name and order (a plate's stiffness, a payload's mass). Its `model_id`
  differs, and is recorded.

## The replay study

The acceptance criteria call for a comparison on identical tasks. It runs on the deterministic
clock, from the installed wheel, through the Python API, with the executor and the sensor native.

**Tasks.** #102's examples 1 and 2, unchanged except for the observation options: the sphere reach
(the arm alone, contact with a fixed sphere) and the sprung plate (an object with state, observed
by a camera). Both on the **Panda** and the **FR3** (`models.config("panda")`, `"fr3"`).

**Arms of the comparison,** every one on the same task, commands, seeds and planner:

| Arm | Source | Delay | Noise | What it isolates |
|---|---|---|---|---|
| **A. Exact** | #102's exact checkpoint | none | none | the reference; prediction exact, bitwise |
| **B. Observed, ideal** | records, with the true object state supplied | 0 | none | the conversion: cold warm start, rebuilt blocks |
| **C. Observed, zero delay** | records, the application's estimator | 0 | declared | estimation from noisy records |
| **D. Observed, delayed** | as C | 1, 5 and 20 ms | declared | delay, with the applied history |
| **E. Delayed, history ignored** | as D, predicting from m through `lead` periods only | as D | declared | what advancing through c[m, k) buys, as #102's stale baseline does |

**Corruptions,** each on top of D at 5 ms: missing frames (runs of 1, 10 and 50 ticks), timestamp
jumps (a one-record glitch, and a persistent step), unmodeled contact (a 20 N push on the plate,
and a strike during tick T − 1, as example 2), and model mismatch (the plate's stiffness 25 %
high, a 0.5 kg payload the planner does not know).

The noise levels, rates and forces above are illustrative. The study PR fixes them, and the check
tolerances, from the arm-B run and declared noise models before any outcome is recorded, as
#104 requires for its measures.

### Numerical replay checks, separate from estimation error

The prediction error at T against the truth splits into two parts, measured separately:
- **numerical replay error,** e_num = x̂_B(T) − x(T): arm B against the truth. It is what the
  conversion costs with perfect information, chiefly the cold warm start;
- **estimation error,** e_est = x̂_C,D(T) − x̂_B(T): what noise, delay and object estimates add.

The first is a **check**, and gates. The second is a **measure**, and is reported only.

| Numerical check | What must hold |
|---|---|
| Arm A | x̂(T) equals the truth at T bitwise, as #102 |
| The estimate's blocks | for arm B, x̃(m)'s joints, velocities, `ctrl`, controller and control blocks and extra equal the oracle's x(m) bitwise; the warm start and applied forces are zero; nothing else differs |
| Conversion bound | arm B's e_num is below a declared bound on every decision (q, dq, body pose and velocity), with the bound and the largest value reported; the value is measured, not assumed |
| Applied history | for arm B, the history and committed commands equal the executor's log for the same ticks, by command id |
| Determinism | each report written twice on one host, byte for byte |

### The reported measures

Per task, arm and profile, never pooled:

| Measure | From |
|---|---|
| Prediction error at T: q, dq, body position and velocity: median, p95, max; e_num and e_est apart | the oracle against each request |
| Invalidations by reason: drift, stale, clock, estimate, mismatch | the events |
| Missed deadlines: late, declined, deferred requests and their total deferral | the decisions |
| Contact decisions: predicted against true contact onset at each handoff; plans switched whose predicted contact flag at T was wrong | the predicted trajectory, the oracle |
| Reflex decisions: reflex stops in the truth, and whether the request had predicted them (`running`) | the oracle, the requests |
| Task outcomes: the task's own predeclared measures (the sphere: goal reached, the tick, mean force; the plate: RMS force error, the region reached) | the application |

### The stale-state failure case

One reproducible case, on the plate, both profiles, on the deterministic clock:

1. Arm records stop arriving for 30 ms (`drop`), and the plate is pushed during that gap (truth only).
2. **With the policy** (`max_age` 10 ms): the request due in the gap is deferred (`stale`, with the
   newest record's id and age, and the executing command id). A plan already pending is refused at
   its T as `stale`. The committed commands continue.
3. The first valid record after the gap arrives. A request is issued from it, its estimate includes
   the pushed plate, and a plan switches within two decisions.
4. **Without the policy** (`max_age=None`, the failure arm), the same request is issued from the old
   record, and its handoff compares an old record with an old prediction, passes, and switches a
   plan scored on the unpushed plate. The report shows the force error that follows.

The report lists the decision and record ids of each step, and is byte-identical between runs. It
is a CI check (PR 3) and the documentation's worked example.

### The Python API, with the controller thread native

The study's planner, estimator and scoring are Python. The executor, the sensor and the predictor
are native and never take the GIL. The GIL check of #102 extends to observation mode: while a
Python thread holds the GIL for 1 s, records keep arriving at their ticks and the executor keeps
ticking; the stalled decision is late or deferred, as declared.

```python
import numpy as np
import mj_franka as mf

# the plate scene, controller, pool, plan and initial commands are #102's example 2,
# with the plate's slide joint named "slide"
N = 10000                                               # ticks: max_ticks
rng = np.random.default_rng(103)
drop = np.zeros(N, bool)
drop[2000:2030] = True                                  # the stale-state case: 30 ms without frames
F = N // 33 + 2                                         # camera frames, one per 33 ms
body_noise = np.zeros((F, 1, 13))
body_noise[:, 0, :3] = 5e-4 * rng.standard_normal((F, 3))   # position noise only
sensor = mf.ObservationModel(                           # proposed
    delay=0.005,
    noise={"q": 2e-4 * rng.standard_normal((N, 7)), "dq": 5e-3 * rng.standard_normal((N, 7))},
    drop=drop,
    bodies=["plate"], body_period=0.033, body_delay=0.05,
    body_noise=body_noise)                              # F frames x 1 body x 13 values
policy = mf.ObservationPolicy(max_age=0.01, body_max_age=0.1)   # proposed
check = mf.HandoffCheck(q=0.002, dq=0.05, bodies=["plate"], position=0.003, orientation=0.02)

previous = {}

def estimate_plate(record):                             # the unobserved state, from records only
    plate = record.bodies[0]                            # the newest frame of bodies[0], "plate"
    if not plate.valid:
        return None                                     # declined: no estimate
    x = plate.position[0] - 0.55                        # the slide's displacement, m
    last = previous.get("plate")
    v = 0.0 if last is None or last[0] == plate.tick else (x - last[1]) / ((plate.tick - last[0]) * 0.001)
    previous["plate"] = (plate.tick, x)
    return mf.estimate(controller, record, joints={"slide": (x, v)})

mpc = mf.Mpc(controller, planner=plan, lead=0.05, period=0.05, horizon=1.0, fallback="hold",
             prediction="observed", observe=sensor, policy=policy, estimator=estimate_plate,
             check=check, clock=mf.MpcClock.DETERMINISTIC, delay=0.04, max_ticks=N)
mpc.start(controller.capture(data), initial)
mpc.wait()
ev = mpc.events()
for i in np.flatnonzero(ev["reason"]):                  # every rejection, with its ids
    print(ev["decision"][i], ev["reason"][i], ev["record"][i], ev["measured"][i], ev["command"][i])
oracle = mpc.oracle()                                   # only now: the truth, for the report
```

## The C++ planner's view

The estimator is application code, so in C++ the request is formed in two calls on the planner's
thread, with the application's estimate between them:

```cpp
mjf::ObservationRequest obs;                              // proposed: the record, history, ticks
mjf::PlanRequest request;
for (;;) {
  const auto got = mpc.next_observation(obs, 0.1);        // proposed; kReady, kTimeout, kEnded
  if (got == mjf::RequestStatus::kEnded) break;
  if (got == mjf::RequestStatus::kTimeout) continue;
  mjf::Checkpoint x = application_estimate(obs.record);   // usually mjf::estimate(...)
  mpc.predict(obs, x, request);                           // proposed: #102's predictor, from m
  // ... plan from request.predicted, then submit or decline, exactly as #102
}
```

- In observation mode, `next_request` is `next_observation`, `estimate` with no application
  inputs, and `predict` in one call. It serves an arm-only scene, which has no unobserved state but
  the warm start.
- Python's `planner=` thread with `estimator=` calls the three in order, with the estimator in
  Python and the GIL released in the native calls. No native code calls Python.
- In exact mode `next_observation` and `predict` are refused: #102's `next_request` is the API.

## What a real integration must provide

This is what #7 (Panda) and #18 (FR3) inherit. None of it is exercised on a robot here.

| It must provide | Why | From, on a robot |
|---|---|---|
| Every record field above, each period, with validity | the estimate and the handoff check | `RobotState` (libfranka 0.9.2 for the Panda, 0.21.3 for the FR3), the session |
| The command applied each period, by id, and whether the robot used it | the applied history c[m, k) | the session's trace (`target`, `q_ref`, `tau`); `control_command_success_rate`; the robot's `q_d`, `dq_d`, `tau_J_d` echoes |
| The host-side control state each period | the control block of the estimate | the session's own controller |
| A clock map: robot time to the host, and each camera's clock to the host | measured ticks and ages | `RobotState::time` against `steady_clock`; the perception system |
| Object estimates with frames, timestamps and latency | the application's unobserved state | the lab's perception; not mj_franka |
| The base's pose in the world and the configured frames (F_T_EE, EE_T_K), payload, gains | matched configuration | calibration; `set_load`, `set_ee`, `set_k`; `config_id` |
| Declared tolerances and invalidation rules for that robot | the handoff check | #7's and #18's protocols, before trials |

**Not claimed.** An exact continuation on hardware; that the simulated sensor's noise, delay or
missing frames resemble a robot's; that the tolerances chosen here suit a robot; anything about
the Coriolis difference ([hardware.md](hardware.md#the-command-per-1-ms-control-period)) or
libfranka's own filter and limiter. Those are measured in #7 and #18, and the record format is
what their traces are converted into.

**Recorded observations, open loop.** Recorded records are checked open loop, with no executor:
the application's estimate at each m, then `pool.rollout` with the recorded commands
c[m, m + lead), against the record at m + lead. That is the comparison #18 asks for ("exercise the
callback on recorded observations"), and it needs no new native code. In 0.5 the records are the
ones `Mpc.observations()` recorded, with the commands from the tick log
([examples/observation_study.py](../examples/observation_study.py)). Turning an external or
hardware trace into records is not in 0.5: it needs records the application can write, follow-up
work for #7 and #18 ("Amendments from qualification (PR B)").

## Proposed API

### Python

```python
class ObservationModel:                    # proposed: the simulated sensor, native, on the executor
    def __init__(self, *, delay=0, noise=None, drop=None, clock=None,
                 bodies=None, body_period=0.033, body_delay=0.05,
                 body_noise=None, body_drop=None): ...
    @staticmethod
    def recorded(records): ...             # deliver saved records at their arrival ticks

class ObservationPolicy:                   # proposed
    def __init__(self, *, max_age=0.01, body_max_age=0.1, clock_tolerance=None,
                 max_invalid=3): ...       # clock_tolerance None: one period

def estimate(controller, record, *, joints=None, mocap=None, extra=None): ...   # proposed

# Mpc gains keywords (proposed); its other arguments and methods are #102's:
#   prediction="observed", observe=ObservationModel, policy=ObservationPolicy,
#   estimator=callable(record) -> Checkpoint or None, truth=Panda
# and methods observations() and oracle() (after the run).
```

- **`ObservationRecord`** (*proposed*): the fields above, NumPy arrays for vectors, and `bodies` as
  a list of `BodyEstimate`, in `ObservationModel.bodies`' order, each with `body` (its id),
  `position`, `quaternion`, `velocity`, `values`, `tick`, `arrival` and `valid`.
- **`PlanRequest` gains** `record` (the record used), `history` (c[m, k)) and `estimate` (x̃(m)),
  `None` outside observation mode. `observed` is `None` in observation mode. Its other fields keep
  #102's meanings. (Open question 3.)
- **Events gain** `reason`, `evidence`, `record`, `measured`, `command` and `bodies_unchecked`.
  **`MpcStatus` gains** `unobserved` and `mismatch`. Existing values keep their numbers. (Open
  question 4.)

### C++

```cpp
// proposed: include/mj_franka/observation.hpp
namespace mj_franka {

struct ObservationRecord {
  std::int64_t id = 0, tick = 0, arrival = 0;       // m, a
  double source_time = 0.0;                          // s, the source's clock
  std::int64_t host_time = 0;                        // ns, steady_clock at receipt
  std::array<double, 7> q{}, dq{}, tau_J{}, tau_ext{};
  std::array<double, 6> wrench_ext{};
  std::array<bool, 7> joint_contact{};
  std::array<bool, 6> cartesian_contact{};
  bool joint_collision = false, cartesian_collision = false, stopped = false;
  int robot_mode = 0;
  std::int64_t command_decision = 0, command_index = 0;
  double success_rate = 1.0;
  std::vector<double> control;                       // the host's control block at m
  double gripper_width = 0.0, gripper_time = 0.0;
  bool arm_valid = false, torques_valid = false, gripper_valid = false;
  std::vector<BodyEstimate> bodies;                  // name index, pose, velocity, frame, tick, valid
};

struct ObservationPolicy {     // periods; the defaults are a 1 ms control's 10 ms and 100 ms
  int max_age = 10, body_max_age = 100, clock_tolerance = 1, max_invalid = 3;
};

// enum class MpcPrediction gains kObserved = 2.
// MpcOptions gains: ObservationModel observe; ObservationPolicy policy; const PandaModel *truth.
// Mpc gains: next_observation, predict, observations(), oracle().
Checkpoint estimate(const PandaModel &panda, const ObservationRecord &record,
                    const EstimateInputs &inputs);   // joints, mocap and extra by name

}  // namespace mj_franka
```

### Reused and new

| Reused unchanged | New |
|---|---|
| `Mpc`'s schedule, slots, acceptance order, fallbacks, shutdown and logs; the predictor; `HandoffCheck`'s fields; `Checkpoint`, `make_pool`, every kernel, `RolloutBatch`, `select`, `Terminate`; #101's body values | `ObservationRecord`, `ObservationModel`, `ObservationPolicy`, `estimate`, `MpcPrediction::kObserved`, `next_observation`, `predict`, `ObservationRequest`, `observations()`, `oracle()`, the request's `record`, `history`, `estimate`, the events' reason and ids, two `MpcStatus` values |

## Qualification

Deterministic, on every CI runner, from the installed wheel, on both profiles:

| Check | What must hold |
|---|---|
| Exact mode unchanged | with no observation options, every #102 check passes unchanged, byte for byte |
| `estimate` | a pure function: the same record and inputs give the same checkpoint bitwise; refusals for an invalid group, an unknown name and a non-finite value, before anything is built; every kernel of the control accepts the result |
| Non-interference | runs A and B above: every request, plan, event and decision equal bitwise; in exact mode the pair differs |
| Canary | the sentinel never appears in what the planner can reach; it appears in exact mode |
| Withheld during the run | `oracle()` and traced tick rows raise before the end, and return after |
| Schedule rules | with injected schedules: a record arriving exactly at a request is used; a stale request is deferred and issued at the first valid record; a stale handoff is refused; a clock glitch discards one record; a persistent step leads to `unobserved` at exhaustion; `max_invalid` drift refusals end `mismatch`; a robot stop in a record ends the run with its status |
| Ids in every rejection | each event carries the reason, record id, age, decision and command ids, and they match the logs |
| Zero delay, ideal records | the numerical replay checks above |
| The stale-state case | its report, as listed, byte-identical twice |
| Executor | zero allocations on the executor thread with the sensor on; the C++ schedule test under ASan and TSan |
| GIL | as above |

The replay study's measures are reported, not gated, and timing keeps #102's gates. No new
performance gate.

## Implementation, as two PRs

Both build on #102 as merged (`Mpc` on all six controls, Python's `mf.Mpc`, `HandoffCheck`
bodies). Each carries its own tests, and is merged once they and CI pass.

| PR | Contents | Acceptance |
|---|---|---|
| **A. The observation path, C++ and Python** | `ObservationRecord`, `estimate`, the sensor (delay, noise, drop, clock, camera bodies, recorded records, unmodeled forces), `ObservationPolicy`, `MpcPrediction::kObserved`, `next_observation` and `predict`, the predicted trajectory, the handoff on fresh evidence at the record's own tick, the body timing rule, events with reasons, evidence and ids, `observations()`, `oracle()`, `unobserved` and `mismatch`; Python's `prediction="observed"`, `observe=`, `policy=`, `estimator=` and the records | in deterministic CI on both profiles: exact mode unchanged; `estimate`'s row; non-interference, canary and withheld rows; every schedule rule, including fresh and repeated evidence and a body outside the trajectory; ids in every rejection; the Python planner with a Python estimator and the native executor; key checks shown to fail on planted defects |
| **B. Qualification and documentation** | the replay study (both tasks, both profiles, arms A–E, every corruption), its predeclared configuration and tolerances, the numerical replay checks apart from the estimation measures, the stale-state failure and recovery case as a CI check, the GIL row, open-loop replay of recorded observations, this page as the contract, a guide question, the integration hand-off to #7 and #18 | the numerical checks gate; the measures reported per task, arm and profile; the stale-state case caught and recovered; each report written twice, byte for byte |

Every acceptance criterion of #103 is in one of the two: replay with controlled delay, noise,
missing frames, timestamp jumps and unmodeled contact on both profiles, and the hidden-state proof
(A, then B's study); predeclared tolerances and invalidation rules, logged with record and command
ids (A); the comparison of exact, zero-delay and delayed observations with its measures, and
numerical replay apart from estimation error (B); the stale-state case and the Python API with the
native executor (A's mechanism, B's case); the integration hand-off with no hardware claim (B).

## Amendments from review (2026-12-25)

1. **Evidence at its own tick.** Every handoff comparison is between a measurement and the
   prediction at that measurement's tick. A body estimate older than the predicted trajectory is not
   compared, and the event counts it ("The handoff check in observation mode").
2. **Fresh, not repeated, evidence.** The handoff uses only records measured after the estimate's
   own record. Without one, the plan is refused as `stale`, and the event records the evidence kind.
3. **Two PRs,** A (the working path) and B (qualification and documentation), above, with every
   acceptance criterion of #103 kept.

## Amendments from implementation (PR A)

PR A implements observation mode in `Mpc` (`include/mj_franka/mpc.hpp`, `src/mpc_loop.cpp`) and
Python (`mf.Mpc(prediction="observed", ...)`, `mf.ObservationModel`, `mf.ObservationPolicy`,
`mf.estimate`). It differs from the design above as follows; the text above is otherwise the
contract.

1. **The record's fields.** `ObservationRecord` holds `q`, `dq`, the hand's two joints
   (`finger_q`, `finger_dq`), the reflex's 13-value `load` over the period before m in the reflex's
   own convention ([fci.md](fci.md#the-state) negates it for `tau_ext_hat_filtered` and
   `O_F_ext_hat_K`), its 13 thresholded `contact` flags, `stopped` (a reflex or fault before m),
   the `command` (decision, index) applied during tick m − 1 (the last command the robot had
   received), its source `tick` and `time`, and `arrival`. There is no `tau_J`, `robot_mode`,
   `success_rate`, gripper width or host receipt time: in simulation the arrival tick is the
   host's clock. The integration table below still lists what a robot must provide.
2. **The host blocks** are the controller, control, law and extra blocks of the host's own
   control at m (`record.host`, its world block zero). In simulation they include the reflex's
   state as the host-side controller computed it; on a robot that part is the robot's, reported by
   its collision flags (#7).
3. **Camera frames** are separate entries of `observations()` (`arm` False, one frame in
   `bodies`), each with its own tick and arrival. A request's `record.bodies` is the newest valid
   frame per camera body at k. Combining it with the arm record at m is the application's estimate.
4. **The clock rule** compares each record with a declared latency:
   |arrival − tick − `latency`| ≤ `clock_tolerance`, with the source tick no later than the
   arrival. `latency` defaults to the sensor's delay when that is one value, and is declared for a
   recorded stream.
5. **Contact thresholds** are `ObservationPolicy.contact` (13 values; default the profile's reflex
   thresholds), used for the record's flags and for the prediction's, so both sides apply one rule.
6. **`estimate`** takes scene joints by name (`joints={name: (qpos, qvel)}`) and `extra`; mocap
   bodies keep the model's defaults, and `ctrl` is zero (the control writes it before each step).
7. **One request type.** `next_observation` fills a `PlanRequest` without its estimate and
   prediction, and `predict` completes it; there is no `ObservationRequest`.
8. **No `truth=`.** Unmodeled contact and model mismatch are an unmodeled force on the executor's
   world alone (`MpcFaults`' force; Python's `_faults`), for example a persistent push standing in
   for a payload the planner does not know. The executor and the planner keep one model.
9. **A missing estimate is a decline.** An estimator that returns `None` declines the decision
   (`no_winner`); there is no `estimate` reason. An estimator that raises fails the decision, as a
   planner's error does.
10. **Deferral is an event.** A request due with no valid record within `max_age` is logged once,
    as `MpcEventKind::kDeferred` with reason `stale`, and issued at the first tick with one.
11. **What is withheld.** Before the run has ended, `oracle()` and the tick log's rows raise
    (`std::logic_error`, Python `RuntimeError`); Python's `ticks()` always carries rows, so it raises
    too. The oracle holds x(k) at each request and x(T) at each handoff, up to twice
    `decision_log` entries.
12. **Noise** is on `q`, `dq` and the camera's values, not on the load.
13. **The trace converter** is not a library function: it belongs with the open-loop replay of
    PR B (which then left it out of 0.5; see PR B's amendment 1).

The checks are `tests/test_observations.py` (CI, twice, byte-identical): `estimate`'s purity,
refusals and equality with the oracle; ideal and delayed runs (fresh evidence, the applied
history, numerical replay within 1e-9 rad and 1e-6 rad/s); non-interference against a recorded
stream over a different truth, and the canary; what is withheld; a stale handoff and deferral, then
recovery; repeated evidence; camera frames outside and inside the predicted trajectory; a clock
glitch and a persistent step ending `unobserved`; three drift refusals ending `mismatch`; the ids
of every refusal; and a `requests()` loop. Planted defects in the library (repeated evidence
accepted, `observed` leaked, the history ignored, a stale record used for a request) each fail at
least one check.

## Amendments from qualification (PR B)

PR B adds the replay study ([examples/observation_study.py](../examples/observation_study.py)),
the stale-state case ([examples/observation_stale.py](../examples/observation_stale.py)), the GIL
row (`tests/test_observations.py`), the C++ schedule program
([examples/downstream/mpc_observe.cpp](../examples/downstream/mpc_observe.cpp)) and the guide's
[question 11](futures.md#11-how-do-i-plan-from-measurements-instead-of-the-simulators-state). It
changes no library code. CI runs each of them twice on both profiles and compares the reports byte
for byte. Where the text above differs, these govern:

1. **No trace converter in 0.5.** A record's measured values cannot be written from Python (only
   `id`, `tick`, `arrival` and `time` are), and a record has no constructor from values, so
   turning a session or hardware trace into records needs a library change. Open-loop replay
   therefore uses the records `Mpc.observations()` recorded, with the tick log's commands. Writable records are follow-up work for #7 and #18.
2. **The declared configuration** was fixed before the measures were read:
   - noise per joint and tick: σ 1e-4 rad on q and 1e-3 rad/s on dq;
   - the camera: σ 0.5 mm and 5 mm/s, every 33 ms, 0 ms late for C and 50 ms late for D; for B,
     every tick, not late;
   - `max_age`: the delay plus 10 ms;
   - the check: q 2e-3 rad, dq 5e-2 rad/s, and for the plate 3 mm and 0.02 rad;
   - one seed per profile, task and delay.
3. **The conversion bound is fixed from arm B**, as "The replay study" requires, and from B5, an
   added ideal arm whose records and frames are 5 ms late, so that the prediction through the
   applied history is gated too. The bound: q 2e-7 rad, dq 2e-6 rad/s, and the plate's slide
   1e-9 m and 1e-6 m/s. The cold warm start costs up to 5.8e-8 rad and 5.8e-7 rad/s on the
   sphere (B5 on the FR3: a 100 ms lead, in contact), and 7e-16 rad and 4e-14 rad/s on the
   plate. PR A's tests keep 1e-9 and 1e-6 on the plate.
4. **The plate's body measure is its slide joint** (m, m/s), the plate's only degree of freedom.
5. **The estimation error is not separated per decision.** Arms C, D and E report the total error.
   Its numerical part, bounded by arm B, stays below 1e-7 rad; the totals are about 1e-4 rad.
6. **The corruptions are placed by D5's handoffs H**, after the sphere's 3.5 s approach:
   - missing records: runs ending at H − 5 at every fifth handoff;
   - timestamp faults: the glitch at H₂ − 5, and the step from H₄ − 5;
   - unmodeled contact: 20 N over [H₂, H₂ + 500) on the plate (on the hand for the sphere), and a
     30 N strike on the hand during H₃ − 1;
   - model mismatch: a 0.5 kg payload, 4.9 N down on the hand from H₀.
   The plate's stiffness 25 % high is not run: the executor and the planner keep one model (PR A's
   amendment 8), and a force that depends on position is not an `MpcFaults` force.
7. **Contact at T is compared in the observed arms only.** Exact mode's predicted flag is the exact
   check's own contact flag, not the load-threshold rule. The truth is the tick log's load at
   T − 1, against the policy's thresholds.
8. **The stale-state case's failure arm** has `max_age` 1 s and no check of the plate's frame. The
   fresh-evidence rule cannot be turned off, so in both arms the handoff inside the gap is refused
   (stale, none).
   - In the lax arm, decision 6's handoff compares the record measured at 325 (25 ms old, fresh
     against its estimate's 300) and switches.
   - Decision 7 is then issued at 350 from the pre-push record and switches at 400.
   - The push is 20 N: 40 N trips the FR3's reflex in the truth.
   - The force errors that follow differ little (RMS over [400, 500): Panda 1.171 N with the policy
     against 1.216 N without, FR3 2.186 against 2.194 N). The case shows the mechanism, not a large
     cost.
9. **The GIL row** runs on the real-time clock, in `tests/test_observations.py`, and reports pass
   or fail only.
10. **The C++ program** checks the schedule rules from the public headers on the packaged Panda,
    with a scripted planner: fresh evidence at the record's own tick with the history, repeated
    and absent evidence, deferral, a camera frame outside the trajectory, `unobserved`, `mismatch`,
    the ids, and zero allocations on the executor thread.

### Results (reported, not gated)

Each cell gives the largest q error at T (rad), the decisions switched / declined, and the
outcome: for the sphere, the goal or the run's end status; for the plate, the force error RMS, with
"short" when the tool did not slide its 15 cm within 4 s. The E rows are predictions only.

| Arm | Sphere, Panda | Sphere, FR3 | Plate, Panda | Plate, FR3 |
|---|---|---|---|---|
| A | exact; 53 / 0; goal | exact; 61 / 0; goal | exact; 79 / 0; 0.20 N | exact; 79 / 0; 0.40 N |
| B | 2.3e-08; 53 / 0; goal | 2.2e-08; 61 / 0; goal | 4.4e-16; 79 / 0; 0.20 N | 6.7e-16; 79 / 0; 0.40 N |
| B5 | 3.1e-08; 53 / 0; goal | 5.8e-08; 61 / 0; goal | 4.4e-16; 79 / 0; 0.20 N | 6.7e-16; 79 / 0; 0.40 N |
| C | 3.9e-04; 53 / 0; goal | 5.2e-04; 65 / 0; goal | 2.5e-04; 10 / 69; 0.44 N, short | 2.6e-04; 11 / 68; 0.46 N, short |
| D1 | 6.4e-04; 53 / 0; goal | 8.2e-04; 72 / 0; goal | 3.2e-04; 12 / 67; 0.32 N, short | 3.5e-04; 14 / 65; 0.49 N |
| D5 | 4.2e-04; 53 / 0; goal | 6.3e-04; 61 / 0; goal | 1.8e-04; 5 / 74; 0.53 N, short | 3.0e-04; 17 / 62; 0.41 N |
| D20 | 6.3e-04; 53 / 0; goal | 1.5e-03; 62 / 0; goal | 2.7e-04; 11 / 68; 0.43 N | 2.9e-04; 6 / 73; 0.72 N, short |
| E1 | 5.7e-04 | 6.8e-04 | 3.9e-04 | 3.5e-04 |
| E5 | 2.1e-03 | 2.3e-03 | 1.2e-03 | 8.9e-04 |
| E20 | 7.4e-03 | 7.5e-03 | 8.9e-03 | 3.1e-03 |
| D5, missing 1 | 4.2e-04; 53 / 0; goal | 6.2e-04; 60 / 0; goal | 1.8e-04; 8 / 71; 0.46 N, short | 3.0e-04; 17 / 62; 0.41 N |
| D5, missing 10 | 4.7e-04; 53 / 0; goal | 6.2e-04; 60 / 0; goal | 2.3e-04; 5 / 74; 0.51 N, short | 3.0e-04; 15 / 64; 0.41 N |
| D5, missing 50 | 1.2e-04; 0 / 0; unobserved | 1.6e-04; 0 / 0; unobserved | 1.8e-04; 1 / 19; unobserved | 2.8e-04; 17 / 61; 0.41 N |
| D5, glitch | 4.2e-04; 53 / 0; goal | 6.3e-04; 61 / 0; goal | 1.8e-04; 5 / 74; 0.53 N, short | 3.0e-04; 17 / 62; 0.41 N |
| D5, step | 3.6e-04; 5 / 0; unobserved | 2.6e-04; 5 / 0; unobserved | 1.8e-04; 1 / 24; unobserved | 2.6e-04; 7 / 17; unobserved |
| D5, push | 1.4e-02; 3 / 0; mismatch | 2.0e-02; 3 / 0; mismatch | 2.4e-04; 7 / 72; 0.83 N, short | 2.2e-04; 14 / 65; 0.93 N, short |
| D5, strike | 4.5e-04; 53 / 0; goal | 7.3e-04; 66 / 0; goal | 1.8e-04; 5 / 74; 0.53 N, short | 3.3e-04; 17 / 62; 0.42 N |
| D5, payload | 4.6e-03; 1 / 0; mismatch | 6.4e-03; 1 / 0; mismatch | 4.2e-04; 5 / 74; 3.82 N, short | 3.3e-04; 15 / 64; 4.06 N |

What they show:
- **Arms B and B5 make the decisions of arm A,** with the same events and outcomes on both tasks
  and profiles.
- **On the sphere, the declared noise costs little.** Every decision switches and every run
  reaches the goal.
- **On the plate it is decisive.** 62 to 74 of the 79 decisions are declined, because the
  prediction from a noisy estimate ends in a reflex. In the plate's stiff contact, a 1e-4 rad
  error in q is a large contact force. A robot integration must filter the arm's state before it
  estimates in contact, or plan with thresholds that allow for it (#7, #18).
- **Ignoring the applied history** (E) multiplies the error at T by 2 to 25 at 5 and 20 ms.
- **Missing records and a clock step lead to refusals, deferrals and `unobserved`**: the plan runs
  out with no valid record. An unmodeled push or payload on the sphere's hand ends the run in
  `mismatch` after three drifts. On the plate, whose camera frames are 50 ms late and so are not
  compared, the same faults raise the force error instead.

## Decisions

Approved on #180 with their recommended defaults.

1. **The seam.** Observation mode is a third `prediction` source, `"observed"`, of the same `Mpc`,
   not a second executor. *Default: yes; #102 reserved it.*
2. **The planner's calls.** `next_observation` and `predict`, with the application's estimate
   between, and `next_request` as their composition with the default estimate; Python's
   `estimator=` on the planner thread. *Default: yes; no native code calls Python.*
3. **`estimate` builds from the record and the application only:** cold warm start, zero applied
   forces, model defaults for anything unsupplied, which the result lists. No template checkpoint.
   *Default: yes.*
4. **Advance through the applied history.** The prediction runs from m through c[m, k) and c[k, T),
   bounded by `max_age`. *Default: yes; arm E measures it.*
5. **The handoff in observation mode** compares the newest valid record, within `max_age`, against
   the predicted trajectory at its own tick. *Default: yes (open question 1).*
6. **`check=` required** in observation mode, with nonzero tolerances derived before the run.
   *Default: required.*
7. **Contact at handoff** is the thresholded `joint_contact` flag on both sides. *Default: yes
   (open question 2).*
8. **Clocks.** Offset fixed at `start`, inconsistent records discarded, no automatic resync.
   *Default: yes.*
9. **Policy defaults.** `max_age` 10 ms, `body_max_age` 100 ms, `clock_tolerance` one period,
   `max_invalid` 3. *Default: these, revisited by the study before outcomes.*
10. **Blind exhaustion ends the run** `unobserved` through the control's stop, even under `"hold"`.
    *Default: yes. The alternative, honoring `"hold"`, holds a command with no feedback.*
11. **Model mismatch** is `max_invalid` consecutive drift refusals, ending `mismatch`. *Default:
    yes; no online model identification.*
12. **No random number generator in the library.** Noise and schedules are the application's
    arrays. *Default: yes.*
13. **The oracle and traced rows only after the run.** *Default: yes.*
14. **Enforcement by non-interference and a canary,** over the public API. *Default: both.*
15. **`truth=`,** a parameter-only different model for the executor, in observation mode only.
    *Default: add it in PR 4.*
16. **Recorded observations open loop,** through `estimate`, `pool.rollout` and the trace converter,
    with no native replay path. *Default: yes.* (PR B left the trace converter out of 0.5: its
    amendment 1.)
17. **Gates.** The numerical checks and the deterministic rules gate; the study's measures are
    reported; no new performance gate. *Default: yes.*

## Open questions (resolved: the proposed extensions, approved)

These touch #102's approved records or rules, and are recorded in
[async_mpc.md](async_mpc.md#extensions-approved-for-103).

1. **The handoff check with a delay.** #102 compares the state measured at T. Observation mode
   compares the newest valid record at T, measured at m_T ≤ T, against the prediction at m_T.
   With zero delay the two are the same. Is this an acceptable extension of `HandoffCheck`'s
   meaning, or should observation mode wait for the record of T, and switch late?
   *Proposed: the extension; a late switch executes commands scored from another tick.*
2. **`HandoffCheck.contact`.** #102's flag is MuJoCo's geometric arm contact. A robot has
   thresholded contact flags. *Proposed: in observation mode the field compares the thresholded
   flag on both sides; in exact mode it keeps #102's meaning. The alternative is a separate field.*
3. **New `PlanRequest` fields.** `record`, `history` and `estimate` are additions, and `observed`
   becomes absent, as #102 states. In C++, `observed` stays an empty `Checkpoint` rather than
   becoming `std::optional`, so #102's struct does not change type. *Proposed: yes.*
4. **New statuses.** `unobserved` and `mismatch` beside #102's, or both reported as `error` with a
   reason? *Proposed: separate statuses, since neither is a planner error.*
5. **The prediction's cost.** It grows from `lead` to `lead + age` periods, inside `next_request` or
   `predict`, and so inside the planning budget. *Proposed: accept, and report it with #102's
   prediction latency.*

## Not in #103

- physical trials, robot motion, or any hardware frontend producing records (#7, #18);
- teleoperation;
- an estimator or filter library, perception, or online model identification;
- interrupting a batch, several outstanding requests, or per-plan gains (as #102);
- the MuJoCo migration: MuJoCo stays at 3.14.0;
- new dependencies.
