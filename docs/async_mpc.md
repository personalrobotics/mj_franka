# Planning while the arm moves: task-independent asynchronous MPC (0.5, #102)

Status: **the normative contract for `mj_franka.Mpc`** (0.5, #102). The design was approved on
#175 (2026-12-24) with five amendments, which are folded into the text below and listed under
"Decisions". PRs 1 to 6 implement it, and each records where its implementation amended the text
("Amended from PR n's implementation"); where an amendment and the earlier text differ, the
amendment holds. Timing on a dedicated host (PR 7) is still to come.

This design builds on:
- the rollout and checkpoint contract of #99 and the command modes of #100 ([rollout.md](rollout.md));
- #101's outcomes, application termination, selective traces and selection ([outcomes.md](outcomes.md));
- #52's moving-arm experiment, `SphereMpc` ([mpc.md](mpc.md#planning-while-the-arm-moves)), which is
  the reference behavior.

It adds no rollout API, scoring framework, controller hierarchy or task-specific planner. It adds
one native executor, `Mpc`, and the request and plan records that pass between it and a planner.

The guiding principle: a researcher writes a new MPC algorithm in Python, or C++, without
writing real-time scheduling, thread synchronization, trajectory handoff or controller-state
management. Execution and rollouts stay native.

## The problem

The robot keeps moving while the planner simulates candidate futures and decides what to execute
next. A decision therefore involves five different states and command sequences:

| | Symbol | What it is | Who produces it |
|---|---|---|---|
| **Observed state** | x(k) | the state at tick k, when the decision begins | the executor, by checkpoint |
| **Committed commands** | c[k, T) | the commands that will execute while the planner works, whatever it decides | the active plan, already accepted |
| **Predicted state** | x̂(T) | the state at the handoff tick T, from x(k) advanced through c[k, T) | the library's predictor |
| **Candidates** | u⁽ⁱ⁾[T, T + H) | the futures the planner evaluates, all branched at x̂(T) | the application, rolled out by the pool |
| **Actual state at handoff** | x(T) | the state when the selected plan becomes eligible to execute | the executor, measured at T |

<p align="center">
  <img width="100%" src="figures/async-mpc-timing.svg" alt="Above, a timeline: the executor observes the arm at tick k; until the handoff tick T the arm keeps executing the previous plan's committed commands. The predictor advances the observed state to T, and the planner rolls out and scores candidates from that predicted state and submits one before T. At T the arm switches to the new plan, and the next decision observes it at T. Below, the same decision in space: candidates branched at the predicted state start where the arm will be; candidates branched at the state observed at k start where the arm no longer is.">
</p>

**Why planning from the current state is wrong.** A plan scored from x(k) describes what would
happen if its first command were applied at k. It is applied at T, from x(T). In #52's sphere reach
the arm moves at 0.10 m/s, so in a 100 ms lead it travels about 1 cm, and it may touch the sphere
in between. The stale-observation baseline, which branches at x(k) as if it were x(T), has a state
error at T of up to 0.043 rad and 0.16 rad/s ([mpc.md](mpc.md#planning-while-the-arm-moves)). Its
scores describe futures that cannot happen.

**What the executor checks.** A plan starts only at its T, and only if x(T) is the state it was
scored from. With exact simulated checkpoints and matched models the prediction is exact: x(T)
equals x̂(T) bitwise, and the executed ticks equal the selected rollout's trace bitwise. #52
demonstrated this for the sphere. The contribution of #102 is to make the same machinery
reusable with any scene, supported controller, candidate generator, objective and stop condition.

## Where it came from

Before this design, `SphereMpc` (`include/mj_franka/mpc.hpp`, `src/mpc.cpp`) had the whole
mechanism, written for one task; PR 2 rebuilt it on `Mpc`. Each part maps to this design:

| Mechanism | In `SphereMpc` before | In this design |
|---|---|---|
| The executor thread: its own `mjData` and `CartesianImpedance`, one committed target per 1 ms tick, no allocation, lock or wait | `executor()` | generic, for every control `make_pool` supports |
| Snapshot at k with the committed targets over [k, T) | one preallocated `Snapshot`, written only when no decision is outstanding | unchanged; it becomes the request |
| Prediction: restore the snapshot into a private control and step c[k, T) once | `planner()`, on the planner thread | unchanged, inside `next_request` on the planner's thread |
| Candidates, rollout, judge, selection | `candidates()`, `ImpedancePool`, the inline judge | the application's; `pool.rollout`, NumPy or C++ scoring, `select` |
| Bounded handoff: five preallocated plan slots with an atomic state (free, ready, pending, active) | `Plan` | unchanged; `submit` writes a free slot |
| Acceptance: on time (delivered ≤ T), newer than any seen, prediction equal at T (q, dq, arm contact) | the executor's poll and handoff | unchanged, with declared tolerances (default: exact) |
| Events: switched, late, stale, invalid, no winner | `MpcEventKind`, `MpcEvent` | reused, with `error` and `cancelled` added |
| Exhausted prefix: hold the last target | `kMpcExhausted` | one of two declared fallbacks |
| Goal reached | a tool-distance check inside the executor loop | the application's `Terminate` (#101), run on the executor |
| Deterministic clock: the executor waits at the declared delivery tick | `MpcClock::kDeterministic` | unchanged, with a bounded wait |
| Bounded logs: single-producer, single-consumer, drop and count | `Log<T>` | unchanged |
| Fault injection for tests: a republished older plan, a push on link7, the stale baseline | `MpcConfig` fields | generic test options |

The 1 ms executor, the snapshot, the prediction, the plan slots, the acceptance rules and the
logs are task-independent already. Only the candidate family, the judge, the scene and the goal
check are the sphere's. Most of `SphereMpc` therefore becomes library machinery, and the rest an
ordinary application of it ("SphereMpc as a downstream application", below).

## The Python user's view

```python
import mujoco
import mj_franka as mf

controller = mf.CartesianImpedance(panda, config)
controller.start(data)
pool = mf.make_pool(controller, workers=16)

def plan(request):                                    # your planner
    candidates = generate_candidates(request)         # from request.start, request.committed
    batch = pool.rollout(request.checkpoint, candidates, trace=["ee", "load"])
    scores = objective(batch)                         # your NumPy function
    best = batch.select(scores)
    return None if best is None else candidates[best]

mpc = mf.Mpc(controller, planner=plan, lead=0.05, period=0.05, horizon=1.0,
             fallback="hold")
mpc.start(controller.capture(data), initial)          # initial: the first committed commands
while not mpc.wait(0.05):                             # releases the GIL
    ticks, events = mpc.ticks(), mpc.events()
```

`request.checkpoint` is x̂(T), the predicted state at the handoff, not the state now. Everything
else in `plan` is #99–#101's API, unchanged. The planner never sees a thread, a lock, a slot or a
deadline: it returns commands, or None.

What a researcher supplies, and where:

| They supply | Through | Compiled? |
|---|---|---|
| Their own MuJoCo scene | the `Panda(model, config)` they build, as for any rollout | no |
| Any supported controller | the configured control `make_pool` takes; `Mpc` reads the same configuration | no |
| A candidate generator, including a learned policy | `plan(request)`: any Python | no |
| An arbitrary scoring function | NumPy over `RolloutBatch`, or C++ | no |
| Application termination during rollouts | `pool.rollout(..., terminate=...)` (#101 PR 4, #173, merged) | built-ins: no; your own: a C++ `Terminate` |
| Application termination of the run | `Mpc(..., terminate=...)`: the same `Terminate` objects, run on the executor | as above |
| Validity of a plan at handoff | `HandoffCheck`: tolerances on the measured state at T | no |
| Planning frequency, execution horizon, handoff timing | `period`, `execute`, `lead`, `horizon` | no |

No change to mj_franka is needed for a new task. C++ is needed only to stop a candidate or the run
on a condition no built-in callback covers, as #101 already states for rollouts.

## Architecture

<p align="center">
  <img width="100%" src="figures/async-mpc-architecture.svg" alt="The executor steps the simulated arm every period on its own native thread and sends it commands; the arm's state feeds back. At each decision the executor's snapshot at k goes to a native predictor, which advances it to the handoff state at T and hands it to the planner as a request. The planner, in Python or C++, sends candidates to the native rollout workers, scores the returned batch and submits the selected plan, which the executor starts at T. Everything inside the mj_franka region is native and never takes the GIL.">
</p>

Three architectures were compared:

| | 1. Native executor, bounded submission API | 2. Native executor, Python planning thread and callback | 3. Fully native planning and execution |
|---|---|---|---|
| What the library owns | executor, predictor, plan slots, acceptance | 1, plus a Python thread that calls `plan(request)` | 1, plus the planner loop, generator and scoring |
| Python planner | the application's loop: `next_request`, `submit` | the library's loop around a callback | impossible without compiling |
| C++ planner | the application's thread over the same calls | not applicable | yes |
| Executor depends on Python | never | never | never |
| A stalled interpreter | delays the planner only | delays the planner only | not applicable |
| New tasks need | Python only | Python only | C++ |
| `SphereMpc` today | | | this one, for one task |

**Recommendation: architecture 1, with 2 as a thin Python convenience over it.**
- Architecture 1 is the one native mechanism. It is what a C++ application uses directly, from its
  own planning thread, without Python.
- Architecture 2 is about 30 lines of Python in `mj_franka/mpc.py`. Its thread loops
  over `next_request`, calls `plan`, then `submit`s or `decline`s, and reports an exception through
  `fail`. It adds no native code, no state the executor reads, and no path that takes the GIL in
  native code.
- Architecture 3 is architecture 1 with a C++ planning thread. `SphereMpc` keeps that form as a
  compatibility wrapper. Nothing else needs a native planner loop in the library.

The executor and the predictor are native. The planner's thread runs the prediction inside
`next_request`, with the GIL released. The rollout workers are `make_pool`'s, unchanged. The
executor never calls the planner, waits for it (except on the deterministic clock, bounded), or
reads a Python object.

## The execution contract

### Clock and timestamps

- **The tick** is the executor's clock: an int64 count of the control's periods since `start`
  (1 ms for the 1 ms controls; `Pool`'s 10 ms tick for `Controller`). Tick t applies one command
  during [t, t + 1).
- **An observation** at tick k is the state at the *start* of tick k, before command k is applied.
  Its simulated time is `data.time` then. Its wall time is the executor's `steady_clock` reading
  when tick k began, in ns since `start`.
- **A command's timestamp.** Command i of a plan with handoff T applies during tick T + i.
- **Two simulated times in every request,** with the same names in Python and C++:
  - **`observed_time`** is x(k)'s: `data.time` at the start of tick k, when the executor captured
    the observation;
  - **`handoff_time`** is the time at which tick T will begin: `observed_time` advanced through
    the `lead` periods, one `timestep` per physics step, exactly as the executor's own `data.time`
    advances. It is a prediction, made when the request is issued. When the exact prediction runs
    to T, it equals x̂(T)'s time bitwise, which is `checkpoint`'s and `start.time`.

  `tick` (k) and `handoff` (T) count periods since `start`. Neither time assumes that the run began
  at time 0: a parent may carry any simulated time, and both times then include it.
- **Python takes seconds** (`lead`, `period`, `horizon`, `execute`, `delay`). Each must be a whole
  number of periods within 1e-9 s, else `ValueError`. C++ takes periods.

### Decisions and requests

- **A decision** has an id n = 1, 2, …, in order. Id 0 is the initial commands passed to `start`.
  The id is also the plan's generation: a plan carries the id of the request it answers.
- **A request** for decision n is issued at the start of tick k_n, with handoff T_n = k_n + lead:
  - the first at k_1 = max(0, len(initial) − lead), so its handoff is where the initial commands end;
  - each later one at k_{n+1} = max(r_n, k_n + period), where r_n is the tick at which decision n was
    resolved (switched, refused or declined). `period` is the least time between observations; its
    default, 0, observes again as soon as the previous decision is resolved.
- **One request is outstanding at a time.** The next is issued only once the previous is resolved.
  A second outstanding request would need the commands committed over its own [k, T), and those
  depend on whether the first one switches, which is not yet known. `SphereMpc` has the same rule.
- With the default `period`, this is `SphereMpc`'s schedule exactly. When a plan is on time, the
  next snapshot is taken at the previous handoff. After a late plan, it is taken at the tick that
  plan was refused, and after a decline, at the tick of the decline.

### Committed and replaceable commands

- **Committed:** c[k, T), the active plan's commands from k. If it runs out inside the window, the
  fallback's commands complete it (the hold fallback only: the stop fallback ends the run, so no
  request is issued across it). The planner cannot change them. They are the request's `committed`.
- **Replaceable:** the active plan's commands from T on. A switch at T replaces them. Otherwise they
  execute.
- **Executable:** a plan's first `execute` commands (default: all of them). It never runs past
  them. A plan's later commands are scored, but are never executed.
- A plan's commands from T + period on are executed only if the next decision does not switch.

### Prediction to the handoff

- The predictor is a second instance of the control with its own `mjData`, owned by the `Mpc` and
  used only from the planner's thread inside `next_request`.
- It restores x(k) and steps c[k, T) once, exactly as the executor will: the same control,
  configuration, model and commands. The result is x̂(T), a checkpoint at a period boundary that
  any kernel of that control accepts as a parent.
- **A robot stop inside [k, T)** (a reflex, a fault) ends the prediction. The request then has
  `running = False`. The Python layer declines it without calling the planner, and the executor
  meets the same stop at the same tick.
- **`prediction="none"`** (the stale baseline, as `SphereMpc`'s `stale`): the request's checkpoint
  is x(k), and no handoff check applies. It exists to measure what prediction buys (#52, evidence 3).

### The handoff check

At T the executor compares what it measures with what the plan was scored from. `HandoffCheck`
declares what is compared and how closely:

| Field | Compared | Tolerance | Default |
|---|---|---|---|
| `q`, `dq` | the arm's joints and velocities | the largest absolute difference per joint (rad, rad/s) | 0 |
| `contact` | the arm-contact flag | equal, or not compared | compared |
| `bodies` | named scene bodies: names or ids, resolved and checked as rollout's `bodies=` | none | none |
| `position` | each body's frame origin | the distance between origins (m) | 0 |
| `orientation` | each body's orientation | the rotation angle between the two, 2 acos(\|⟨q̂, q⟩\|) (rad) | 0 |
| `velocity` | each body's linear and angular velocity | a pair (m/s, rad/s): the norm of the linear velocity's difference against the first, the angular's against the second; or None for not compared | None |

- **A tolerance of 0 means bitwise equality** of the compared values: q, dq, or a body's position
  (3), quaternion (4) or velocity (6). A NaN never passes.
- **The body values reuse #101's observation machinery.** They are the 13 values per body of the
  terminal record's body block and the `bodies` trace group: the body frame's position and
  quaternion, then its linear and angular velocity, in world axes and after integration. One
  function computes them (`body_block`, internal to the library, on `main`) from qpos, qvel and
  mocap on a scratch `mjData`:
  - the predictor computes x̂(T)'s values on its own scratch;
  - the executor computes x(T)'s on a scratch it owns, once per handoff, without allocating.

  Both sides therefore use the same arithmetic, and an exact prediction compares bitwise.
- **How a body's velocity is compared,** when `velocity` is a pair (v_tol, w_tol). The values are
  the body block's last six: the linear velocity of the body frame's origin, v, then the angular
  velocity, ω, both in world axes (`mj_objectVelocity` for `mjOBJ_XBODY`, `flg_local` 0). For each
  named body, ‖v − v̂‖ ≤ v_tol (m/s) and ‖ω − ω̂‖ ≤ w_tol (rad/s) must both hold, beside its
  position and orientation tests; v̂ and ω̂ are x̂(T)'s. A tolerance of 0 compares the six values
  bitwise. With `velocity=None`, no velocity is compared.
- **Why velocity is separate.** A pose test sees an object that has moved. It cannot see one that is
  still where the prediction put it but moving: struck just before T, or passing back through the
  predicted pose. That object will be elsewhere a few ticks later, and the plan was scored from
  its predicted motion. Example 2 shows such a case.
- **The default is unchanged:** q, dq and the contact flag, exactly, as `SphereMpc` checks today. It
  is sound for what it claims, the arm's own state, and that is the only state an arm-only scene
  has. It cannot see a scene object that moved while the arm did not. An application with
  movable objects names them in `bodies` (decision 19).
- **The event records the errors:** q_error and dq_error as today, plus the largest body position
  and orientation errors, and, when velocity is compared, the largest linear and angular velocity
  errors.

### When a submitted plan becomes active

At the start of every tick t, the executor does the following, in this order. Steps 1–6 read only
atomics and preallocated buffers.
1. **Stop.** If a stop was requested, the run ends.
2. **Deterministic clock only.** If t is the outstanding decision's declared delivery tick, wait,
   with a bound, until the planner has resolved it.
3. **Poll the plan slots.** Each ready plan has a delivery tick d. On the real-time clock, d is
   this tick, t, the first poll that sees it. On the deterministic clock, d is the declared
   delivery tick, and the plan is considered only once t ≥ d. Then:
   - an id not above the newest id seen is `stale`, and is discarded;
   - a declined or failed decision is `no_winner` or `error`, and is resolved;
   - with d ≤ T, the plan is `pending`;
   - with d > T, it is `late`, and is resolved.
4. **Handoff.** If the pending plan's T is t, compare the measured state with x̂(T) under the
   `HandoffCheck` (above). If they agree, the plan is `switched`: it becomes active at index 0. If not, it
   is `invalid`. Either way the decision is resolved.
5. **Budget.** With `max_ticks` set, the run ends `exhausted` at tick `max_ticks`, after that
   tick's poll and handoff and before anything else: exactly `max_ticks` ticks are executed.
6. **Request.** If no decision is outstanding and t ≥ k_{n+1}, capture x(t) and c[t, t + lead) and
   publish request n + 1. With `max_decisions` reached, nothing outstanding and the active plan
   exhausted, the run ends `exhausted` instead.
7. **Command.** Apply the active plan's next command, or the fallback's once it is exhausted.
8. **Step** the control one period. The robot's checks run first. A robot stop ends the run with the
   robot's status. Then the application's `Terminate`, if any, runs after each physics step, with
   the active decision's id as `StepView::id`. A positive code ends the run `terminated`.
9. **Log** the tick.

The acceptance rules that follow from this order:
- **The plan arrives early** (d < T): it waits as `pending`, and switches at T.
- **It arrives exactly at the deadline** (d = T): it is accepted, and switches at T. In real time,
  d is the first tick whose poll sees the slot ready, so a plan published before tick T's poll
  makes it, and one published after makes it late. On the deterministic clock, `delay = lead`
  means d = T.
- **One tick late** (d = T + 1): it is refused as `late`. It never becomes active.
- **A rejected plan never becomes active:** late, stale, invalid, declined and failed plans are
  discarded at once, and their slot freed.

### Bounded storage and synchronization

| Shared item | Bound | Synchronization |
|---|---|---|
| The request | 1 outstanding | sequence number (atomic, release and acquire); the executor writes it only while none is outstanding |
| Plan slots | 5, each preallocated to `horizon` × command width | per slot, an atomic state: free, ready, pending, active |
| Tick, event and decision logs | declared sizes | single producer, single consumer rings; a full ring drops and counts |
| Stop flag | 1 | atomic |

- **The executor never blocks.** On the real-time clock it never waits on the planner.
- **The planner may block** in `next_request(timeout)`, with the GIL released in Python.
- **`submit` never blocks.** It copies the commands into a free slot and returns. With one
  outstanding request and at most one pending and one active plan, a free slot exists. If none is
  free, `submit` returns `busy`, which a correct planner never sees, and the tests plant it. A busy
  answer changes nothing: no slot, record or error is written, and the decision stays outstanding,
  so the same call may be retried.
- **The deterministic clock's wait** is bounded by `deterministic_timeout` (default 60 s of wall
  time). It then ends the run `timeout`. The real-time clock has no such wait.
  - **A limitation (#216).** The bound is wall time. On a slow or heavily loaded host, an answer
    that normally takes milliseconds can take longer than 60 s. The run then ends `timeout` early,
    at the waiting decision's delivery tick. A deterministic run is byte-identical only while each
    planner answer arrives within the bound.
  - **Raising it.** C++ callers can raise `MpcOptions::deterministic_timeout_s`, as `SphereMpc`
    and `examples/downstream/mpc_sphere.cpp` (#215) do: 1e9 s, with their own run-level liveness
    check. Python's `Mpc` does not expose it, so Python's bound is fixed at 60 s for now (#216).
  - **The planner is not interrupted.** Its call in progress continues; its next library call
    returns `ended`, and its answer is discarded. In Python the `planner=` thread runs until
    `plan()` returns.
- **Cancellation.** A request is cancelled when the run ends while it is outstanding: the planner's
  next `submit` returns `ended`, and so does `next_request`. A batch in progress is not
  interrupted. Kernels cannot cancel a batch, and this design does not add that.

### Shutdown, independent of the planner

The executor stops and is joined without the planner's cooperation.
- **`stop()`** sets a flag and returns. The executor reads it at the start of its next tick, and on
  the deterministic clock inside its bounded wait (at least every 0.1 ms). It then ends the run.
- **`wait(timeout)`** waits for the executor thread alone, and joins it. It never waits for a
  planner: Python's `wait_planner(timeout)` does that, separately (below).
- **Destruction** stops the executor, joins it, and returns. The bound is the same: one period, plus
  the operating system's wakeup latency. The functional check is `wait(1.0)` returning True after
  `stop()`, with the measured time reported.
- **The planner's library calls never block shutdown.** `next_request`, `submit`, `decline` and
  `fail` contain no application code. `next_request` wakes on the end of the run within 1 ms, and
  its prediction steps at most `lead` periods. After the run has ended:
  - `next_request` returns `ended`;
  - `submit`, `decline` and `fail` return `ended`, and the result is discarded.

**A planner that never returns.** A Python `planner=` that blocks forever, or a C++ planner thread
busy in its own code, is abandoned:
- `stop()`, `wait()` and destruction end the executor within the bound above, whatever the planner
  is doing;
- the planner thread is not joined. Python's is a daemon thread. When it eventually calls into the
  library, it gets `ended`, and whatever it computed is discarded;
- **at interpreter exit,** an `atexit` hook that mj_franka registers stops and joins every executor
  still running. It releases the GIL while it joins, and the executor never needs the GIL. An
  abandoned daemon planner is then frozen at finalization: by the interpreter in Python code, as
  Python freezes every daemon thread, and in the library's native calls by the library, which
  parks any thread but the exiting one before it takes the GIL back. No native thread of the
  library runs after finalization, and the exit status is the program's own.

**Nothing dangles.** The executor's buffers are separate from what a stalled planner can still reach:
- **The core:** the snapshot, the predictor, the plan slots and the logs are held by shared
  ownership. The `Mpc` holds it, and so does each planner handle: Python's planner thread, or a
  C++ `std::shared_ptr<Mpc<...>>` that the application gives its thread. The core is freed when
  the last holder lets go, always after the executor thread has been joined. The executor never
  touches the core after it ends.
- **A request** is the caller's copy: its checkpoints and committed commands are its own (C++
  `PlanRequest` by value, Python's as NumPy arrays and `Checkpoint` objects). An abandoned planner's
  request stays valid for as long as it is kept.
- **Plan slots** are written only inside `submit`, under the core's ownership. After the end,
  `submit` writes nothing.
- **C++ without a shared handle:** join the planner thread before destroying the `Mpc`, as the
  example below does. Calling into a destroyed `Mpc` is undefined, as for any C++ object.

### Waiting for the planner before reusing what it uses (#219)

The end of the run is not the end of the planner. When `wait()` returns true the executor has
ended, but a planner that took a request before the end may still be in its own code: in
`pool.rollout`, or writing the application's records. Its later library calls return `ended`, and
nothing it computes is used, but whatever it touches is still in use.

**The rule, on both sides: join the planner before reusing anything it uses.** That includes a pool,
which takes one caller at a time ([api.md](api.md#the-three-layers)), the next run's planner, and
the application's own records that the planner writes.
- **C++.** The planner thread is the application's, so the application joins it after `wait()`,
  as the example below does (`planner.join()`). Without a shared handle it must also do so before
  destroying the `Mpc`.
- **Python.** `wait_planner(timeout=None)` joins the `planner=` thread, releasing the GIL while it
  waits.
  - It returns True once the thread has returned, and at once for an `Mpc` without `planner=`.
  - It returns False at the timeout, with the thread still running. A planner that never returns
    cannot hang the caller, and the caller decides what to do, for example to fail rather than
    reuse the pool.
  - The thread returns once the run has ended and its current `plan()` has returned: its next
    `next_request` then returns `ended`, within 1 ms as above.
  - Waiting is opt-in. `stop()`, `wait()`, destruction and the `atexit` hook never wait for the
    planner, so shutdown stays bounded whatever the planner is doing.

**Why a separate call.** `wait_planner(timeout)` was chosen over:
- a `wait(planner=True, timeout=...)` keyword. That would give one call two threads to wait for
  and a single timeout and result for both, and it would change what `wait()`'s result means;
- a `planner_done` property, which would leave each caller to write a polling loop.

`wait_planner` is Python's form of the C++ application's own `join`, so the two sides follow the
same rule.

### The final checkpoint

Once the run has ended, `final_checkpoint()` is the executor's state where it
stopped. The executor writes it into a preallocated buffer as its last act. `final_result()`
describes it as a `RolloutResult`, with #101's meanings ([outcomes.md](outcomes.md)):

| How the run ended | `status` | State | Branchable |
|---|---|---|---|
| `stop()`, `max_ticks`, `max_decisions`, a planner error or a timeout | `complete` | at the tick boundary | yes |
| an executor `Terminate` at a period boundary (PR 5) | `judge`, `reason` its code | at the period boundary | yes |
| an executor `Terminate` inside `Pool`'s 10 ms tick (PR 5, with #173) | `judge_step` | after the stopping physics step, not at a tick boundary | **no** |
| the collision reflex | `reflex` | after the stopping step (inside `Pool`'s tick: a partial tick) | no |
| a monitored limit, `Controller` | `limit` | at the tick's end | no |
| a rejected command | `fault` | where it was rejected, before that period's physics step | no |
| the `"stop"` fallback: a halt, or a motion's `stop()` brought to rest | `stop_force` (#100's mapping of `stopped`) | where it halted | no |

- **The same rule as a child.** `branchable(final_result().status)` is true exactly when #101's
  rule says a child of that status is: `complete` and `judge`. A restart from `final_checkpoint()`
  is meant for those only. A partial tick's state can be inspected, but it is not a parent for
  exact continuation.
- **The other fields:**
  - `periods` counts the ticks attempted, including a last partial or rejected one;
  - `steps` counts the physics steps executed;
  - `stop_step` is the stopping step within the last tick, or 0;
  - elapsed simulated time is `steps × timestep`, which is `final_checkpoint`'s time minus the
    parent's (#101's elapsed-time amendment).

### Ownership and lifetime

| Item | Owner | Lifetime and allocation |
|---|---|---|
| The executor's `mjData` and control | the `Mpc` | from construction; built from the control's configuration, as `make_pool` reads it. Your `data` and control are never touched. |
| The predictor's `mjData` and control | the core (shared) | from construction; used only inside `next_request` |
| The snapshot (x(k) and c[k, T)) | the core (shared) | one, reused; written by the executor only while no request is outstanding |
| A C++ `PlanRequest` | the caller | `next_request` fills it, and allocates only on first use. It is the caller's, valid after the decision resolves. |
| A Python `PlanRequest` | the request | copies: valid after resolution, and after the `Mpc` is gone |
| Submitted commands | copied into a slot at `submit` | the caller's array may change or be freed when `submit` returns |
| Plan slots | the core (shared) | allocated at construction; never resized; written only by `submit` before the end |
| The core: snapshot, predictor, slots, logs | shared by the `Mpc` and each planner handle | freed by the last holder, after the executor is joined |
| The pool | the application | the `Mpc` never uses it. Rollouts run on the planner's thread and the pool's workers. |
| A `Terminate` | the caller | cloned once at `start`, on the calling thread; the executor uses only its copy |
| The final checkpoint | the core, copied out | `final_checkpoint()`, once the run has ended; a parent for a new `Mpc` only when branchable |

`Mpc` has one planning caller at a time: `next_request`, `submit`, `decline` and `fail` are called
from one thread. Logs are drained from any one thread.

### Controller continuity across plan switches

- **The executor's control is never restored, reset or reconfigured during a run.** A switch changes
  only which commands it reads. Its filter, rate limiter, last torque, reflex state and motion
  generator state continue.
- **The candidates see the same continuity.** They branch at x̂(T), which holds the predictor's
  control state at T. That is bitwise the executor's on matched models. A candidate whose first
  command the control would reject at T, such as a joint position discontinuity under libfranka's
  checks, faults in its rollout. It is then not eligible by default, so a plan that the
  controller cannot continue is not selected.
- **Command continuity is the application's.** A generator for a motion mode continues from the
  last committed command (`request.committed[-1]`), not from the measured state. The examples show
  it.
- **Per-plan gains are not in #102.** `ImpedancePool` can give candidates their own gains, but
  executing them would change the executor's configuration at a switch. A plan therefore carries
  commands only (decision 12).

### When the executable prefix runs out

Holding the last command is not universally safe:
- a held joint velocity or twist keeps the arm moving;
- a held torque keeps pushing;
- a held position target under a motion generator jumps from moving to stopped, which the robot's
  discontinuity checks reject.

So `fallback` is required and has no default:

| `fallback` | What the executor does | Allowed with |
|---|---|---|
| `"hold"` | repeats the last executed command, and flags each such tick `exhausted`. Decisions continue: a later plan may switch. | targets the control tracks: `Controller`'s joint targets, `CartesianImpedance`'s pose, and `JointImpedance`'s desired state if its `dq_d` is zero (below) |
| `"stop"` | ends the run `exhausted` through the control's own stop: `Motion` and `CartesianMotion` decelerate to rest (`stop()`), then end; the torque-based controls halt (`TorqueControl::halt`) | every control |

`"hold"` with a velocity, twist, torque or motion-generator mode is a `ValueError` at
construction.

**`JointImpedance` holds only a desired state at rest.** Its command is (q_d, dq_d).
- Repeating a nonzero dq_d against a fixed q_d is not a hold. The law K (q_d − q) + D (dq_d − dq)
  then keeps a damping torque D dq_d pushing the arm, toward no state that is ever reached.
- Zeroing dq_d at exhaustion would avoid that, but it executes a command no rollout scored. Its
  torque steps by D dq_d, which `JointImpedance` neither filters nor rate-limits.
- **The rule:** with `"hold"`, the last executable command of every plan, and of the initial
  commands, must have dq_d exactly zero. `submit` (and `start`) refuse any other with
  `std::invalid_argument` (`ValueError`) before touching a slot. The held command is then the
  scored one, unchanged.
- An application that ends plans while moving uses `"stop"`. The application can always make a plan end safely itself, for example by planning
to rest within its horizon. The executor does not judge that.

### How a run ends, and precedence

| Precedence | Cause | Status | Who decides |
|---|---|---|---|
| 1 | the robot: reflex, limit, fault, declared stop | `reflex` or `fault`, with the `RolloutStatus` in `robot_status` | the control, in native code; nothing overrides it |
| 2 | `stop()` | `stopped` | the application |
| 3 | the application's `Terminate` on the executor | `terminated`, with its code in `reason` | the application |
| 4 | the executable prefix exhausted under `"stop"`, or decisions exhausted | `exhausted` | the application's declared policy |
| 5 | the planner failed (`on_error="stop"`), or the deterministic wait timed out | `error` or `timeout` | the library, reporting the application's error |

On any end, the outstanding request is cancelled, any pending plan is discarded as `cancelled`,
and the final checkpoint is kept. Robot termination at a tick wins over everything else at that
tick, as #101's E5 rule does in rollouts.

### The ten situations

| Situation | Behavior |
|---|---|
| Plan arrives early | `pending` until T; switches at T if the handoff check passes |
| Plan arrives exactly at the deadline | accepted: d ≤ T, with d the first tick whose poll sees it |
| Plan arrives late | refused as `late` at d; the committed commands continue through T; the next request is issued at d (with the default `period`) |
| Older plan arrives after a newer one | refused as `stale` by id; `submit` for a decision that is not outstanding returns `obsolete` at once |
| All candidates rejected | the planner returns None (`decline`): `no_winner`; the active plan continues and the next request is issued at that tick (with the default `period`) |
| Planner throws or stalls | throws: `error`, then by default the run stops and `wait()` re-raises (`on_error="continue"` treats it as declined). Stalls: the executor continues, the plan is late, and the fallback applies when the prefix runs out |
| Executable prefix exhausted | the declared fallback: `"hold"` repeats the last command, `"stop"` ends the run through the control's stop |
| State deviates from prediction | `invalid` at T; the committed commands continue; the next request is issued at that tick, from the actual state |
| Robot reflex or fault | the run ends at that tick with the robot's status; the outstanding request is cancelled; nothing restarts it |
| User requests stop | `stop()`: the run ends at the next tick boundary; `wait()` joins the executor without waiting for the planner, whose next call returns `ended`; `wait_planner(timeout)` (Python) waits for the planner |

### Responsibilities

| | The library (`Mpc`) | The controller | The application |
|---|---|---|---|
| Timing | ticks, requests, deadlines, the deterministic clock | its period | `lead`, `period`, `horizon`, `execute` |
| State | snapshots, prediction, the handoff check | its own state and continuity | which state to trust (tolerances; #103's estimator) |
| Commands | storage, handoff, the fallback mechanics | rate limits, filters, discontinuity faults | generating them; continuity from the committed command |
| Stops | precedence, ending the run | reflexes, limits, faults | `Terminate`, `fallback`, `stop()` |
| Choice | `select` (#101), if called | none | candidates, scores, eligibility |
| Records | ticks, events, decision timings | its status and reason | scores, behaviors, anything task-specific |

## API

### Python

```python
class Mpc:                                     # mj_franka.Mpc
    def __init__(self, controller, *,
                 lead,                         # s, T - k: the bound on planning time
                 horizon,                      # s: the longest plan (slots are preallocated)
                 fallback,                     # "hold" or "stop" (above)
                 period=0,                     # s: least time between observations; 0: at resolution
                 execute=None,                 # s: the longest prefix of a plan to execute; None: all
                 planner=None,                 # plan(request) -> commands, a dict of inputs, or None
                 on_error="stop",              # or "continue"
                 check=None,                   # a HandoffCheck; None: q, dq, contact, exact
                 prediction="exact",           # or "none": the stale baseline
                 terminate=None,               # a Terminate (#101), run on the executor
                 trace=True, bodies=None,      # the tick log's rows, as rollout's trace groups
                 max_decisions=None, max_ticks=None,
                 clock=MpcClock.REAL_TIME,
                 delay=None,                   # DETERMINISTIC: s after k, one value or per decision
                 executor_cpu=None): ...       # pin the executor thread

    def start(self, parent, initial): ...      # a running Checkpoint of the control; first commands
    def stop(self): ...
    def wait(self, timeout=None): ...          # True once ended; releases the GIL; re-raises
    def wait_planner(self, timeout=None): ...  # True once planner='s thread returned (#219)
    # status, reason, robot_status, error: properties
    def ticks(self): ...                       # each drained since the last call, as SphereMpc's
    def events(self): ...
    def decisions(self): ...
    def final_checkpoint(self): ...            # once ended: where the executor stopped
    def final_result(self): ...                # its RolloutResult: status, periods, steps, ...

    # Without planner=, your own loop, on any one thread:
    def requests(self): ...                    # yields PlanRequests; the GIL is released while waiting
    def submit(self, request, commands): ...   # returns a SubmitStatus
    def decline(self, request): ...
```

- **`controller`** is any control `make_pool` takes. `Mpc` reads its type, Panda and
  configuration, as `make_pool` does, and builds its own executor and predictor instances.
- **Commands** have the shape the control's pool takes for one candidate: T × 7 joint targets,
  T × 4 × 4 poses, and so on ([rollout.md](rollout.md#the-modes)). A kernel with several inputs
  takes a dict with the pool's keyword names, for example `{"q_d": ..., "dq_d": ...}`.
- **`PlanRequest`**:

  | Attribute | Meaning |
  |---|---|
  | `decision` | n |
  | `tick`, `handoff` | k and T, in periods since `start` |
  | `observed_time` | x(k)'s simulated time, s: `data.time` at the start of tick k |
  | `handoff_time` | the predicted simulated time at the start of tick T, s: `observed_time` plus `lead` periods |
  | `checkpoint` | x̂(T): the parent for rollouts (x(k) with `prediction="none"`) |
  | `observed` | x(k), the exact checkpoint the executor captured |
  | `committed` | c[k, T), in the command layout above |
  | `start` | x̂(T)'s `RolloutOutcome` (q, dq, ee, contact), as `batch.start` |
  | `running` | False if the committed commands end in a robot stop before T |

- **`HandoffCheck`**:
  `HandoffCheck(q=0, dq=0, contact=True, bodies=None, position=0, orientation=0, velocity=None)`,
  as "The handoff check" defines. The default is `SphereMpc`'s rule.
- **`mf.stop_near`** (decision 10): a built-in `Terminate` that stops when the
  control's end effector is within a radius of a point. It is the one new built-in, and makes the
  sphere's goal check available without compiling.
- **Records.**
  - `events()`: kind, decision, tick, handoff, delivered, q_error and dq_error, as `MpcEvent`,
    and the body errors: `position_error`, `orientation_error` and `velocity_error` (a linear and
    an angular pair, 0 when velocity is not compared).
  - `decisions()`: per decision, `decision`, the ticks k (`tick`), T (`handoff`) and d
    (`delivered`), the wall times of the snapshot, the request returned and the answer
    (`wall_snapshot_ns`, `wall_request_ns`, `wall_answer_ns`), the `answer`, the plan's executable
    `length`, the predicted `q`, `dq` and `contact` at T, and `running`.
  - `ticks()`: tick, wall time, decision id, index, flags, and the traced rows with
    `trace_columns`.

  Scores are the application's, keyed by `request.decision`.

### C++

```cpp
// include/mj_franka/mpc.hpp
namespace mj_franka {

enum class MpcFallback : int { kHold = 0, kStop = 1 };
enum class MpcPrediction : int { kExact = 0, kNone = 1 };   // #103 adds an estimated source

struct HandoffCheck {
  double q = 0.0, dq = 0.0;   // rad, rad/s: max |measured - predicted|; 0 is bitwise
  bool contact = true;        // the arm-contact flags must agree
  std::vector<int> bodies;    // body ids, as TraceSpec::bodies (PR 4)
  double position = 0.0, orientation = 0.0;          // m, rad
  std::optional<std::array<double, 2>> velocity;     // m/s, rad/s; none: not compared
};

struct MpcOptions {
  int lead = 0;               // periods, >= 1
  int period = 0;             // periods between observations, at least; 0: at resolution
  int horizon = 0;            // periods: plan capacity
  int execute = 0;            // periods; 0: the whole plan
  std::optional<MpcFallback> fallback;   // required: the constructor throws without one
  MpcPrediction prediction = MpcPrediction::kExact;
  HandoffCheck check{};
  const Terminate *terminate = nullptr;   // PR 5: include/mj_franka/terminate.hpp (#173)
  TraceSpec trace{};          // the tick log's rows; default: the kernel's trace=True row
  int max_decisions = 0;      // 0: no limit
  std::int64_t max_ticks = 0; // 0: no limit; else the run ends after this many ticks
  MpcClock clock = MpcClock::kRealTime;
  std::vector<int> delay;     // deterministic: periods after k, per decision
  int default_delay = 1;
  double deterministic_timeout_s = 60.0;
  int tick_log = 1 << 17, event_log = 1024, decision_log = 1024;
  std::function<void()> on_executor_start;   // e.g. set the executor's affinity
};

struct PlanRequest {
  std::int64_t decision = 0, tick = 0, handoff = 0;   // n, k and T
  double observed_time = 0.0;   // s: x(k)'s data.time
  double handoff_time = 0.0;    // s: predicted, tick T's start (observed_time + lead periods)
  Checkpoint observed, predicted;   // filled in place: no allocation after the first request
  std::vector<double> committed;    // lead x command_width()
  RolloutOutcome start;
  bool running = true;
};

enum class SubmitStatus : int { kQueued = 0, kObsolete = 1, kEnded = 2, kBusy = 3 };
enum class RequestStatus : int { kReady = 0, kTimeout = 1, kEnded = 2 };

// Control: Controller, Motion, CartesianMotion, TorqueControl, JointImpedance or
// CartesianImpedance, explicitly instantiated in the library. The control's arguments are its
// kernel's: Mpc<CartesianImpedance>(panda, options, impedance_config).
template <class Control>
class Mpc {
 public:
  template <class... ControlArgs>
  Mpc(const PandaModel &panda, MpcOptions options, ControlArgs &&...control);
  ~Mpc();  // stops and joins

  int command_width() const;  // doubles per period: 7, 14 (q_d, dq_d), 16 (column-major), ...
  double period_s() const;

  void start(const Checkpoint &parent, const double *initial, int n);
  // The planner's side, one thread. kTimeout: no request within timeout_s, the run goes on;
  // kEnded: the run has ended, and no request will come.
  RequestStatus next_request(PlanRequest &out, double timeout_s);
  SubmitStatus submit(std::int64_t decision, const double *commands, int n);  // copies; never waits
  SubmitStatus decline(std::int64_t decision);
  // A planner error: the decision resolves as kError; with stop, the run then ends kError.
  SubmitStatus fail(std::int64_t decision, const char *message, bool stop = true);

  void stop();
  bool wait(double timeout_s = -1.0);
  MpcStatus status() const;
  int reason() const;
  RolloutStatus robot_status() const;
  std::vector<MpcTickRecord> ticks(std::vector<double> *rows = nullptr);
  std::vector<MpcEvent> events();
  std::vector<MpcRecord> decisions();
  const char *error() const;  // the last fail()'s message, or empty
  Checkpoint final_checkpoint() const;   // once ended
  RolloutResult final_result() const;    // its status, periods, steps and stop_step
};

}  // namespace mj_franka
```

- **Commands** are the per-period inputs a kernel takes, concatenated, in its C++ layout:
  column-major poses, q_d then dq_d. `submit` throws `std::invalid_argument`, before touching any
  slot, for `n < 1`, `n > horizon` or a non-finite value.
- **Ending a wait.** `wait(timeout_s)` returns false if the executor is still running at the
  timeout, and true once it has ended and been joined. A negative timeout waits without bound.
  Use one only when something else bounds the run: `max_ticks`, `max_decisions` or a stop.
- **`MpcStatus` gains** `kTerminated`, `kFault`, `kError` and `kTimeout`. `MpcEventKind` gains
  `kError` and `kCancelled`. The existing values keep their numbers. `kReached` stays
  `SphereMpc`'s.
- **A template over the six controls, not a base class.** Each instantiation's tick calls its own
  control's `step` directly. There is no virtual call or type erasure in the 1 ms loop, and no new
  controller hierarchy. Python's `Mpc` picks the instantiation from the control's type, with one
  lookup at construction, as `make_pool` does.

### Reused and new

| Reused unchanged | New |
|---|---|
| `Checkpoint`, `capture`, `restore`, `make_pool`, every kernel, `RolloutBatch`, `RolloutOutcome`, `select`, `eligible`, `branchable`, traces and `TraceSpec`, `Terminate` and its built-ins, `MpcClock`, `MpcEvent`, `MpcStatus`, the bounded `Log` | `Mpc`, `MpcOptions`, `PlanRequest`, `HandoffCheck`, `MpcFallback`, `MpcPrediction`, `SubmitStatus`, `MpcRecord`, `MpcTickRecord`, `stop_near`; Python's `Mpc` and `PlanRequest` |

## Exact checkpoints now, observations later (#103)

#102 uses **exact simulated checkpoints**. x(k) is the executor's own checkpoint: the whole world,
solver warm start and controller state. Prediction is then an exact continuation, and the handoff
check can require bitwise equality.

A physical robot gives a **timestamped observation**: measured joints, velocities and torques, the
commands it acknowledged, and object estimates. Each has its own clock, and there is no solver
state. Prediction from it is an estimate, and the check at T must have tolerances. The design keeps
the two apart in one seam:
- the request's start state comes from a **source**. In #102 the source is the exact checkpoint,
  or `prediction="none"`. #103 adds an estimated source: an observation record, plus an
  application estimator that turns it into a checkpoint;
- **the predictor does not change.** It advances whatever checkpoint the source gives through the
  committed commands, and the planner still receives x̂(T) as `request.checkpoint`;
- **the handoff check compares observations, not checkpoints.** It already reads only q, dq and the
  arm-contact flag, with declared tolerances. A robot measures q and dq; it has no contact flag, so
  #103 replaces that field, for example with an external-torque threshold;
- in #103 the request will carry the observation and mark the checkpoint as estimated.
  `request.observed` then becomes absent, so a planner cannot read hidden simulator state.
  Exact checkpoints stay available as the oracle.

This design implements none of #103: no estimator, no observation record, no hardware.

The #103 design is in [observations.md](observations.md), approved on #180; its observation path
(`prediction="observed"`) is implemented, as amended there.

### Extensions approved for #103

#103 extends this contract in observation mode only (`prediction="observed"`). Exact mode and
`prediction="none"` keep every rule above unchanged.
- **The handoff check with a delay.** The executor compares the newest *fresh* record, measured at
  m_T with m < m_T ≤ T (m: the record the estimate was built from) and no older than `max_age`,
  against the predicted state at m_T, not at T. No state is ever compared with a prediction at
  another tick. Without a fresh record the plan is refused as `stale`. With zero delay, m_T = T.
- **`HandoffCheck.contact`** compares the thresholded `joint_contact` flag of the record with the
  same rule applied to the prediction, not MuJoCo's geometric arm contact.
- **`PlanRequest` gains** `record` (the record used), `history` (the commands applied over
  [m, k)) and `estimate` (the checkpoint at m). `observed` is absent: `None` in Python, an empty
  `Checkpoint` in C++. The other fields keep their meanings.
- **`MpcStatus` gains** `unobserved` (the executable prefix ran out with no valid record) and
  `mismatch` (consecutive drift refusals); both end the run through the control's stop.
- **The prediction runs `lead + age` periods,** from m through [m, k) and then [k, T), inside
  `next_request` or `predict`, and so inside the planning budget.

## Three examples

Each is complete against the API. `terminate=`, `stop_on_contact` and `stop_in_region` are
#101's PR 4 (#173). The programs CI runs are listed under "Amended from PR 6's implementation".

### 1. Sphere avoidance: #52's demonstration

```python
import mujoco
import numpy as np
import mj_franka as mf

task = mf.SphereTask()                                  # #38's scene, arcs and weights
model = mf.sphere_scene(task)
panda = mf.Panda(model, mf.models.config("panda"))
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
mujoco.mj_forward(model, data)

config = mf.ImpedanceConfig()
config.stiffness, config.damping = mf.compliance_gains([300.0] * 3, [10.0] * 3)
controller = mf.CartesianImpedance(panda, config)
controller.start(data)
pool = mf.make_pool(controller, workers=15)
T0 = controller.pose(data)                              # every target keeps this orientation
goal, offsets, H = np.array(task.goal()), np.array(task.offsets), task.horizon

def arcs(r0):                                           # tests/mpc_reference.py's candidates
    chord = goal - r0
    u = chord / np.linalg.norm(chord)
    normal = np.array([-u[1], u[0], 0.0]) / np.hypot(u[0], u[1])
    x = np.linspace(0.0, 1.0, 201)[:, None]
    targets = np.tile(T0, (len(offsets), H, 1, 1))
    for i, b in enumerate(offsets):
        length = np.linalg.norm(np.diff(r0 + x * chord + b * np.sin(np.pi * x) * normal, axis=0),
                                axis=1).sum()
        s = np.minimum(np.arange(1, H + 1) * 0.001 * task.speed / length, 1.0)[:, None]
        targets[i, :, :3, 3] = r0 + s * chord + b * np.sin(np.pi * s) * normal
    return targets

def cost(batch):                                        # #38's score, lower is better
    n, ee, valid = batch.periods, batch.series("ee"), batch.valid
    force = np.linalg.norm(batch.series("load")[..., 7:10], axis=-1)
    end = np.linalg.norm(ee[np.arange(len(n)), n - 1] - goal, axis=1)
    path = np.where(valid[:, 1:], np.linalg.norm(np.diff(ee, axis=1), axis=-1), 0).sum(1)
    mean_force = np.where(valid, force, 0).sum(1) / np.maximum(n, 1)
    stall = (end > task.goal_tolerance) & (
        np.linalg.norm(batch.start.ee[:3, 3] - goal) - end < task.stall)
    return end / 0.1 + task.w_contact * mean_force + task.w_motion * path, stall

def plan(request):
    targets = arcs(request.committed[-1, :3, 3])        # from the last committed target
    batch = pool.rollout(request.checkpoint, targets, trace=["ee", "load"])
    score, stall = cost(batch)
    best = batch.select(score, accept=batch.eligible() & ~stall)   # stops and stalls rejected
    return None if best is None else targets[best]

# the approach: 1.5 s to the start, then 2 s holding it; the first decision hands off as it ends
f = np.sin(np.pi / 2 * np.minimum(np.arange(1, 3501), 1500) / 1500) ** 2
approach = np.tile(T0, (3500, 1, 1))
approach[:, :3, 3] = T0[:3, 3] + f[:, None] * (np.array(task.start()) - T0[:3, 3])

mpc = mf.Mpc(controller, planner=plan, lead=0.1, horizon=3.5, fallback="hold",
             terminate=mf.stop_near(controller, goal, task.goal_tolerance),
             clock=mf.MpcClock.DETERMINISTIC, delay=0.04,
             max_ticks=20000)                           # at most 20 s: wait() is bounded
mpc.start(controller.capture(data), approach)
mpc.wait()
print(mpc.status, mpc.reason, len(mpc.decisions()["decision"]))
```

- **The sphere-specific parts:** `arcs`, `cost` and the approach. The behaviors (stop, slide,
  touch, clear) are reporting only, and never change a winner, so they stay in
  `examples/mpc_sphere.py`'s printout.
- **Not bitwise against the C++ log.** NumPy's arcs and pairwise sums differ from the native code in
  the last bits: `tests/test_mpc.py` already declares positions within 1e-12 m and scores within
  1e-9. The Python run is compared with `SphereMpc`'s log by winner, rejections and scores within
  1e-9. Within its own run, the executed ticks equal the selected rollout bitwise, and the
  prediction is exact.

### 2. Contact-rich manipulation: hold a force while sliding along a sprung plate

```python
import mujoco
import numpy as np
import mj_franka as mf

robot = mf.models.path("panda")
spec = mujoco.MjSpec.from_file(str(robot))
plate = spec.worldbody.add_body(name="plate", pos=[0.55, 0.0, 0.29])   # 2 kg, sprung along x
plate.add_joint(type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[1, 0, 0], stiffness=2000.0, damping=40.0)
geom = plate.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.25, 0.15, 0.01], mass=2.0)
geom.contype, geom.conaffinity = 1, 2                   # the arm's geoms: contype 2, conaffinity 3
model = spec.compile()
panda = mf.Panda(model, mf.models.config("panda"))
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
mujoco.mj_forward(model, data)

controller = mf.CartesianImpedance(panda)               # 150 N/m: 1 cm of depth is about 1.5 N
controller.start(data)
pool = mf.make_pool(controller, workers=16)
top, want, speed, x_end = 0.30, 10.0, 0.05, 0.75        # m, N, m/s, m
forbidden = mf.stop_on_contact(model, ["link5", "link6", "link7"], "plate", reason=2)

def plan(request):
    r0 = request.committed[-1]                          # continue from the last committed target
    depth = np.linspace(0.0, 0.10, 21)                  # how far below the surface to aim, m
    s = np.arange(1, 1001) * 0.001                      # a 1 s horizon
    targets = np.tile(r0, (21, 1000, 1, 1))
    targets[..., 0, 3] = r0[0, 3] + speed * s
    ramp = np.minimum(s / 0.1, 1.0)
    targets[..., 2, 3] = r0[2, 3] + ramp * ((top - depth)[:, None] - r0[2, 3])
    batch = pool.rollout(request.checkpoint, targets, trace=["load"], terminate=forbidden)
    fz = batch.series("load")[..., 9]                   # the environment's force on the arm, +z
    err = np.where(batch.valid, (fz - want) ** 2, 0).sum(1) / np.maximum(batch.periods, 1)
    best = batch.select(np.sqrt(err))                   # complete only: reflex and forbidden stops lose
    return None if best is None else targets[best]

# At T, the arm within 2 mrad and 0.05 rad/s of its prediction, and the plate within 2 mm and
# 0.02 rad of its pose, 0.01 m/s and 0.05 rad/s of its velocity.
check = mf.HandoffCheck(q=0.002, dq=0.05, bodies=["plate"], position=0.002, orientation=0.02,
                        velocity=(0.01, 0.05))
mpc = mf.Mpc(controller, planner=plan, lead=0.05, period=0.05, horizon=1.0, fallback="hold",
             check=check,
             terminate=mf.stop_in_region(model, "hand", [x_end, -np.inf, -np.inf],
                                         [np.inf, np.inf, np.inf]),
             max_ticks=10000)                           # at most 10 s
T0 = controller.pose(data)                              # 1.5 s down to 5 cm below the surface
s = np.minimum(np.arange(1, 2001) / 1500, 1.0)[:, None]
initial = np.tile(T0, (2000, 1, 1))
initial[:, :3, 3] = T0[:3, 3] + s * (np.array([0.40, 0.0, top - 0.05]) - T0[:3, 3])
mpc.start(controller.capture(data), initial)
mpc.wait()
ev = mpc.events()                                       # the handoffs the check refused, and why
for i in np.flatnonzero(ev["kind"] == mf.MpcEventKind.INVALID):
    print(ev["decision"][i], ev["q_error"][i], ev["dq_error"][i], ev["position_error"][i],
          ev["velocity_error"][i])
```

- **A new scene, objective and termination.** Contact is the point of the task, so the reflex and
  the forbidden-link callback (#101) remove candidates during simulation, and the objective is the
  RMS force error over each candidate's valid periods.
- **`fallback="hold"` is this application's choice.** Holding a pose target below the surface keeps
  pressing at that depth. `"stop"` would halt torque control while in contact.
- **The plate is in the handoff check.** Its spring lets the sliding hand drag it. In simulation
  the prediction includes that drag exactly, and every handoff passes. The check is for what the
  prediction does not see: on a robot, any disturbance (#103); here, PR 4's injected force on the
  executor's world alone. Its tolerances are loose for the arm, as decision 6 allows for
  perturbation studies, so that the plate's own test decides.
- **The task as run** is [plate.md](plate.md) (#104), with the reflex enabled on both arms. It
  fixes what this sketch leaves illustrative: the plate's height and tilt, the gains, the
  candidate family, the contact (frictionless, as #29's) and the approach: #29's approach and
  press, since #29 found that a tool meeting a plate at 6 cm/s or more trips the reflex on impact,
  and this sketch's 1.5 s descent of about 20 cm would meet it faster.
  Its success, refusal and force measures are declared there before its results.

#### Illustrative handoff measurements, reflex off

These were measured on this sketch's scene, not on plate.md's task, and are kept as
illustrations of the handoff check's body tolerances (PR 4's qualification uses its three cases).

- **Pose agrees, velocity differs.** The cases, measured in this scene with MuJoCo 3.14.0 on macOS
  arm64 (with the reflex off, so that the force alone acts), at the first handoff, T = 2.0 s (k = 1.95 s),
  each against the undisturbed run:

  | Between k and T, on the plate alone | Arm: q, dq error | Plate: position error | Plate: velocity error | With this `check` | With `velocity=None` |
  |---|---|---|---|---|---|
  | nothing | 0, 0 | 0 | 0 | `switched` | `switched` |
  | pushed, 20 N along x over [T − 40, T − 10) | 1.1 mrad, 0.019 rad/s | 4.3 mm | 0.11 m/s | `invalid` (position) | `invalid` (position) |
  | struck, 100 N along x during tick T − 1 | 0.035 mrad, 0.035 rad/s | 0.027 mm | 0.027 m/s | `invalid` (velocity) | `switched` |

  The strike leaves the plate 0.027 mm from its predicted pose, well inside 2 mm, but moving at
  0.027 m/s, above 0.01. With velocity compared, the handoff is refused, and the event reports
  `velocity_error` (0.027, 0) beside `position_error` 2.7e-5. The committed commands continue, and
  the next request observes the moving plate. Without it, the plan switches, and executes force
  targets scored on the predicted plate, not the moving one.
- **With the default check,** exact q and dq, the arm's own joints would refuse both disturbances:
  the hand is on the plate, so the strike reaches the arm through the contact (dq error 0.035
  rad/s). The plate's test matters once the arm's tolerances are loosened, as here, and for an
  object that the arm is not touching at T.

### 3. A learned policy: propose, simulate, score, execute a prefix

```python
import mujoco
import numpy as np
import mj_franka as mf

model = mujoco.MjModel.from_xml_path(str(mf.models.path("panda")))
panda = mf.Panda(model, mf.models.config("panda"))
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
mujoco.mj_forward(model, data)

controller = mf.Motion(panda, mf.MotionConfig(mf.MotionType.JOINT_POSITION))
controller.start(data)
pool = mf.make_pool(controller, workers=16)
goal = np.array([0.45, 0.20, 0.35])                     # m, in the base frame
W = np.random.default_rng(0).normal(scale=0.1, size=(17, 7))   # an illustrative policy

def propose(request, k=64, steps=300):                  # k joint-position proposals of 0.3 s
    rng = np.random.default_rng(request.decision)       # reproducible per decision
    obs = np.concatenate([request.start.q, request.start.dq, goal])
    v = np.tanh(obs @ W) * 0.5 + 0.2 * rng.standard_normal((k, 7))   # rad/s
    q0 = request.committed[-1]                          # the last committed command, not q
    v0 = (request.committed[-1] - request.committed[-2]) / 0.001
    blend = np.minimum(np.arange(1, steps + 1) * 0.001 / 0.1, 1.0)[None, :, None]
    return q0 + np.cumsum((v0 + blend * (v[:, None, :] - v0)) * 0.001, axis=1)

def plan(request):
    proposals = propose(request)
    batch = pool.rollout(request.checkpoint, proposals, children=False)
    reach = np.linalg.norm(batch.terminal.ee[:, :3, 3] - goal, axis=1)
    best = batch.select(reach + 0.01 * np.linalg.norm(batch.terminal.dq, axis=1))
    return None if best is None else proposals[best]

mpc = mf.Mpc(controller, planner=plan, lead=0.05, period=0.1, horizon=0.3, execute=0.15,
             fallback="stop",                            # a motion decelerates to rest
             terminate=mf.stop_near(controller, goal, 0.01), max_ticks=30000)   # at most 30 s
mpc.start(controller.capture(data), np.tile(data.qpos[:7], (100, 1)))   # 100 ms at rest
mpc.wait()
```

- **Replanning every 100 ms, with 150 ms executable.** Each plan normally runs 100 ms before the next
  switches. If a decision is late or declined, the plan runs on to 150 ms, and then the motion's own
  stop brings the arm to rest. A missed decision thus ends the run, rather than executing more of an
  old proposal than was meant.
- **Continuity is visible.** The proposals continue the committed command and its velocity. A
  proposal that does not is rejected by the motion's discontinuity checks in its rollout (a fault),
  and is never selected.
- **`children=False`** keeps a 64-proposal batch cheap (#101's E11).
- **The policy is a NumPy stub.** A real one is any function from the request to proposals. There
  is no learning framework or new dependency.

### What changes, and what stays

| | Sphere | Contact force | Policy |
|---|---|---|---|
| Scene | `sphere_scene` | your `MjSpec` with a sprung plate | the packaged Panda |
| Controller | `CartesianImpedance`, 300 N/m | `CartesianImpedance`, defaults | `Motion`, joint position |
| Candidates | 15 arcs from the last committed target | 21 depths along +x | 64 proposals from a policy |
| Rollout termination | the reflex | the reflex, plus a forbidden-link `stop_on_contact` | the reflex, motion faults |
| Objective | goal, mean force, path; stall rejected | RMS force error | terminal distance and speed |
| Timing: lead, period, executable | 100 ms, at resolution, whole plan | 50 ms, 50 ms, whole plan | 50 ms, 100 ms, 150 ms |
| Fallback | hold | hold | stop |
| Handoff check | the default | the plate's pose and velocity; the arm within tolerances | the default |
| Run termination | `stop_near` the goal | `stop_in_region` past the plate | `stop_near` the goal |
| **Identical** | `make_pool`, `pool.rollout`, `RolloutBatch`, `select`, `Mpc`, `PlanRequest`, its scheduling, prediction, handoff and logs | | |

### The sphere in C++

The same application without Python, on a C++ planning thread. It is the form `SphereMpc` keeps
internally (`examples/downstream/mpc_sphere.cpp`):

```cpp
#include <mj_franka/impedance.hpp>
#include <mj_franka/mpc.hpp>
#include <mj_franka/select.hpp>

#include <cstdio>
#include <memory>
#include <span>
#include <thread>
#include <vector>

namespace mjf = mj_franka;

int main(int argc, char **argv) {
  const mjf::SphereTask task;
  mjModel *model = mjf::sphere_scene(argv[1], task);
  const mjf::PandaModel panda(model, mjf::PandaConfig::panda());
  mjf::ImpedanceConfig config;
  config.gains = mjf::compliance_gains({300, 300, 300}, {10, 10, 10});

  mjf::MpcOptions options;
  options.lead = 100, options.horizon = 3500, options.fallback = mjf::MpcFallback::kHold;
  options.clock = mjf::MpcClock::kDeterministic, options.default_delay = 40;
  options.max_decisions = 100;                          // the run's budget, as SphereMpc's
  GoalReached goal(panda, config, task);                // a Terminate: the tool within 10 mm
  options.terminate = &goal;                            // PR 5
  mjf::Mpc<mjf::CartesianImpedance> mpc(panda, options, config);

  mjf::ImpedancePool pool(panda, config, 15);
  const int n = static_cast<int>(task.offsets.size()), H = task.horizon;
  std::vector<double> targets(size_t(n) * H * 16), trace(size_t(n) * H * mjf::kImpedanceTraceWidth);
  std::vector<int> periods(n, H);
  std::vector<mjf::RolloutResult> results(n);
  std::vector<double> score(n);
  std::unique_ptr<bool[]> ok(new bool[n]);              // not rejected: no stop, no stall

  mpc.start(home_checkpoint(panda, config), approach(task).data(), 3500);
  std::thread planner([&] {
    mjf::PlanRequest request;
    for (;;) {
      const mjf::RequestStatus got = mpc.next_request(request, 0.1);
      if (got == mjf::RequestStatus::kEnded) break;
      if (got == mjf::RequestStatus::kTimeout) continue;  // the run goes on; ask again
      if (!request.running) { mpc.decline(request.decision); continue; }
      sphere_arcs(task, request.committed.data() + 16 * (options.lead - 1) + 12, targets);
      pool.rollout(request.predicted, targets.data(), size_t(H) * 16, periods.data(), n, {},
                   results.data(), nullptr, trace.data(), size_t(H) * mjf::kImpedanceTraceWidth);
      sphere_cost(task, request.start, trace, results, score, ok.get());   // #38's rule, in C++
      const int best = mjf::select(score, {}, std::span<const bool>(ok.get(), n));
      if (best < 0) mpc.decline(request.decision);
      else mpc.submit(request.decision, targets.data() + size_t(best) * H * 16, H);
    }
  });
  int code = 0;
  if (!mpc.wait(120.0)) {                               // bounded: a stuck run is a failure
    std::fprintf(stderr, "the run did not end within 120 s: stopping it\n");
    mpc.stop();
    mpc.wait(1.0);
    code = 1;
  }
  planner.join();                                       // next_request has returned kEnded
  std::printf("%s after %lld ticks\n", mjf::to_string(mpc.status()),
              static_cast<long long>(mpc.final_result().periods));
  if (mpc.status() == mjf::MpcStatus::kError || mpc.status() == mjf::MpcStatus::kTimeout) {
    std::fprintf(stderr, "error: %s\n", mpc.error());
    code = 1;
  }
  mj_deleteModel(model);
  return code;
}
```

`sphere_arcs`, `sphere_cost`, `GoalReached`, `approach` and `home_checkpoint` are the
application's, about 120 lines moved from `src/mpc.cpp`. The planner thread is the only thread
the application writes. It holds no lock and sees no slot or deadline.
- **Timeouts.** A `next_request` timeout is not the end of the run: the loop asks again, and only
  `kEnded` ends it. `wait` is bounded. A run that has not ended by then is stopped and reported
  as a failure.
- **Its PR 1 form.** `Terminate` arrives with PR 5, so PR 1's `examples/downstream/mpc_sphere.cpp`
  ends the run with `max_ticks` set to the goal tick of a `SphereMpc` run in the same process. It
  then compares the two logs (below).

## SphereMpc as a downstream application

Of `src/mpc.cpp`'s 629 lines, roughly:

| Part | Lines, about | Goes to |
|---|---|---|
| The executor loop, slots, snapshot, logs, start, stop, wait | 330 | the library's `Mpc` |
| Prediction, publication and decision records in `planner()` | 80 | the library's `Mpc` (`next_request`, `submit`) |
| Candidate arcs, the judge, the scene, the approach, the goal check | 150 | the application: `examples/downstream/mpc_sphere.cpp` and `examples/mpc_sphere.py` |
| Fault injection (republished plan, link7 push, stale baseline) | 20 | generic test options of `Mpc` |

So about two thirds of `SphereMpc` becomes reusable machinery, and the rest an ordinary
application of the public API.

**The compatibility wrapper.** `SphereMpc`, `MpcConfig`, `SphereTask`, `sphere_scene` and their
logs keep their names, fields and behavior. `SphereMpc` is reimplemented as `Mpc<CartesianImpedance>`
plus the C++ sphere planner above, written only against public headers. Acceptance:
`mpc_handoff`'s four runs and `tests/test_mpc.py` pass unchanged, with byte-identical logs on the
same build. The run also moves from `ImpedancePool`'s deprecated 0.4 result form to `RolloutResult`,
which `src/mpc.cpp` already marks as #102's ("the MPC loop moves to RolloutResult with #102"). That
changes no physics.

**Amended from PR 2's implementation.** The wrapper needs two behaviors that the public API gains
only in PR 5. Until then, each is a library-internal hook (`src/mpc_access.hpp`, not installed):
- **The goal check.** It runs at the start of each tick, after the poll and the handoff, as
  `SphereMpc`'s always has. It ends the run `reached`. PR 5's `Terminate` replaces it.
- **Every observed decision recorded.** A request already issued is predicted and returned even if
  the run ends meanwhile, so `SphereMpc` records it, as it always has. Its answer is then `ended`.
  Public `Mpc` keeps returning `ended` at once.

`mpc_handoff`'s report and printout are byte-identical to the previous build's.

**Amended from PR 5's implementation.**
- **The goal check is a `Terminate`.** `SphereMpc`'s goal is an executor `Terminate`, an internal
  `GoalReached` over `NearStop` whose "once a decision has been executed" is `StepView::id > 0`.
  The PR 2 hook is gone. The check now runs after tick t − 1's physics step, not at the start of
  tick t after the poll and the handoff. It reads the same state, and the run executes as many
  ticks. The two placements differ only when a poll or a handoff falls on the goal tick, which the
  old one processed before ending. None of `mpc_handoff`'s four runs has one, and its report and
  printout are byte-identical to the previous build's.
- **`NearStop`** is `stop_near`'s C++ form, named as `ContactStop` and `RegionStop` are:
  `NearStop(panda, F_T_NE, NE_T_EE, point, radius, reason = 1, every_step = true)`, with the end
  effector of a configuration's `F_T_NE` and `NE_T_EE`. Python's `stop_near(controller, point,
  radius)` reads them from the controller (the Franka Hand's for `Controller`, `TorqueControl` and
  `JointImpedance`, as their pools' ee traces). The point is in the robot's base frame, the frame
  of `O_T_EE` and of the ee trace.
- **The executor's copy** of the `Terminate` gets `begin(0)` once, at `start()`, and its state
  carries across plan switches. A `Terminate`'s end flags no tick. When the robot stops at the
  same step, `reason()` is 0, as a rollout's `reason` is.
- **`judge_step`** needs `Controller`'s 10 ms tick, which PR 4 adds. Its row of "The final
  checkpoint" is checked there, and PR 5 checks `judge`.
- **Python's `Mpc(..., terminate=)`** needs PR 3's `mf.Mpc`, so it comes with PR 4. PR 5 adds
  `mf.stop_near`, which rollouts take now.

**Amended from PR 4's implementation.**
- **The constructor.** `Mpc(panda, options, Config config = {})`, with `MpcControl<Control>::Config`
  the kernel's configuration: `ImpedanceConfig`, `MotionConfig`, `CartesianConfig`,
  `TorqueConfig`, and the empty `MpcNoConfig` for `Controller` and `JointImpedance`, which take
  none. `Mpc<TorqueControl>` has one more form, `(panda, options, config, check_rate)`, as
  `TorquePool`'s. These are the kernels' arguments, as proposed, without a variadic template.
- **A motion with an external torque** (`MotionConfig::external_torque`, a law beside the
  generator) is refused at construction: a plan carries the generator's commands only, so the
  law's targets have nowhere to come from.
- **The tick log's default** is the control's kernel's default trace, not none. That keeps
  `SphereMpc`'s row for `CartesianImpedance`, and `mpc_handoff`'s logs are byte-identical.
- **The stop fallback per control.** `JointImpedance` gains `halt(reason)`, as `TorqueControl`
  has, so both torque controls halt (`stop_force`, not branchable). `Controller` has no stop of
  its own: the run ends `exhausted` at the tick boundary, `complete` and branchable. `Motion`'s
  `stop()` holds the desired position, which decelerates through its rate limiter; with
  `limit_rate` off the robot rejects the hold as a velocity discontinuity, and the run ends
  `fault`. When every decision has been made and the last plan runs out, the run ends
  `exhausted` without the fallback, under either one, as in PR 1.
- **A body's errors** are reported in the event only for the bodies checked, and its velocity
  errors only when `velocity` is compared. The test scene's free box touches nothing, yet a push
  on it can still change the arm at rounding: the constraint solver's iterations run over every
  dof, the box's included. On the FR3 the arm's q differs by about 1e-15 at T; on the Panda it
  happened not to. `mpc_controls` therefore compares the arm with 1e-9 tolerances, and the box
  with the declared ones.
- **The discontinuity check** uses `CartesianMotion` with its rate limiter off. Under a rate
  limiter, as `Motion`'s default, a jump in a proposal is limited, not rejected.
- **Python's `Mpc`** with `terminate=`, `bodies`, `trace` and the other controls needs PR 3's
  `mf.Mpc`; it follows it. PR 4 is C++: `examples/downstream/mpc_controls.cpp`.
- **Example 2's three cases** are its own (PR 6); `mpc_controls` checks the push and the strike
  on a free box.

**Amended from PR 4b's implementation** (Python parity for PRs 4 and 5).
- **Commands in Python** are converted to the C++ layout in `mj_franka/mpc.py`: poses
  transposed, and `JointImpedance`'s `{"q_d", "dq_d"}` concatenated. `request.committed` comes
  back in the same form as the control's commands, a dict for `JointImpedance`.
- **`trace=True` is the default,** the kernel's default row, as C++'s amended default; `False`
  gives no row. `bodies=` names the tick log's `bodies` group, and without that group in
  `trace=` it is a `ValueError`, since the tick log has no terminal record to give them to.
- **The tick log's poses are row-major in Python,** as a rollout's trace has them: the command
  group with pose commands, and `CartesianMotion`'s desired pose. Each row then equals the
  rollout's row for the same commands, bitwise.
- **`HandoffCheck(bodies=...)`** keeps the names or ids as given, and `Mpc` resolves them
  against the controller's model at construction, as a rollout's `bodies=`.
- **"The executor's control is never restored"** is instrumented in every build, not only a test
  build: the executor's control counts its restores (one integer increment per restore, never on
  the tick path), and the binding exposes the count once the run has ended, as the private
  `_executor_restores`. A separate test build would have doubled CI's builds. A restore from a
  checkpoint of the same state changes no value, so the count is what makes it visible.
- **The tests' injected force** reaches Python as the private `Mpc(..., _faults=(body, force,
  from, to))`, so that `tests/test_async_mpc.py` checks the scene-body cases through
  `HandoffCheck`.
- **Robot-stop precedence on the other controls** is checked from Python on the five controls
  besides `CartesianImpedance` (whose check is `mpc_checks`'), on both arms: a `stop_in_region`
  on the hand first entered at the reflex's step stands in for C++'s `Terminate` at a tick.

**Amended from PR 6's implementation** (examples and documentation).
- **The programs.** Each runs from the installed wheel outside the checkout, on both arms, and CI
  writes each report twice and compares them byte for byte:

  | Example | Program | Exits 1 unless |
  |---|---|---|
  | 1, the sphere | `examples/async_mpc_sphere.py` | `stop_near` ends the run at the goal, final result `judge` and branchable; every handoff switched; every switched plan's executed ticks equal its rollout's trace bitwise, some in contact |
  | 2, the contact force | `examples/plate_mpc.py` (#104), on `mj_franka.examples.plate` | [plate.md](plate.md)'s executor checks, and with `--cpp` the C++ consumer's run |
  | 3, the policy | `examples/async_mpc_policy.py` | `stop_near` ends the run at the goal, as example 1; every handoff switched; every proposal ran to its end |
  | the sphere in C++ | `examples/downstream/mpc_sphere.cpp` | its four runs reproduce `SphereMpc`'s, ended by `GoalReached` |

  The README's "4. Execute and observe" runs the sphere through `mf.Mpc` as a short program, with
  `mj_franka.examples.sphere_reaches`' scene and arcs; `tests/doc_check.py` checks its output.
- **Example 1's arcs and score are NumPy,** written from `tests/mpc_reference.py`, not
  `SphereMpc`'s native ones, and differ from them in the last bits, so its run is not
  `SphereMpc`'s bit for bit (on the Panda it ends at the same tick, 8717, with the same 53
  switches). The bitwise parity with the native arcs stays `tests/test_async_mpc.py`'s. At the
  goal the chord is zero, so the arcs guard its norm and their length as the native code does.
  `sphere_reaches.reaches` gains the same guard on its length: an arc from the goal holds it, as
  before, without a division by zero.
- **Example 2 is the plate,** reused from #104: the sprung plate, the press, 31 candidates and
  the RMS force objective, with the reflex on. It ends by `max_ticks`, as plate.md declares, not
  by the text's `stop_in_region`.
- **Example 3 is the text above, unchanged,** with the deterministic clock (20 ms per decision)
  added so that it is reproducible. Its proposals continue the committed command; one offset by
  0.01 rad faults in every rollout and the run never reaches the goal. A step in the commanded
  velocity alone does not fault: the joint position generator's rate limiter absorbs it. So the
  continuity the text describes is required of position, and only advised for velocity.
- **The `atexit` hook** also gives the `planner=` threads up to 1 s in all to return from `plan()`,
  including threads whose `Mpc` was already destroyed. A daemon thread still inside `plan()` at
  finalization otherwise leaves the objects it holds alive, which nanobind reports as leaks. A
  planner that never returns still costs the subprocess at most this second.
- **The library parks a daemon thread at exit.** CPython ends a daemon thread that takes the GIL
  back during finalization (`pthread_exit`, before 3.14); on Linux that unwinds the binding's
  native frames and calls `std::terminate`, so a planner still in a rollout at exit aborted the
  process (exit 134). The extension registers a second `atexit` hook, run after the first, that
  closes a gate: every native call that released the GIL then parks its thread, on any thread but
  the exiting one, instead of taking the GIL back. The exit check runs a planner looping on
  rollouts through finalization.

## Qualification

`SphereMpc`'s recorded behavior is the reference. Checks keep #76's three kinds.

**Deterministic correctness.** These run on the deterministic clock and gate on every CI runner,
from the installed wheel:

| Check | What must hold |
|---|---|
| Wrapper parity | `SphereMpc` on `Mpc` gives `mpc_handoff`'s nominal, schedule, stale and perturbed logs byte for byte, as `main` does on the same build: status, ticks, digest, events, decisions |
| C++ downstream parity | `examples/downstream/mpc_sphere.cpp`, built against the installed package, gives the same digest, events, winners and scores |
| Python sphere | at every decision, the winner, the stop and stall rejections and the handoff tick equal the C++ log's; scores agree within 1e-9; within the run, x̂(T) equals the executor's state at T bitwise, and every switched plan's executed ticks equal its rollout's trace bitwise |
| Candidate scores and winners | the C++ and Python objectives agree with `tests/mpc_reference.py` on every recorded candidate, as `judge` does today |
| Predicted handoff states | for every switched decision, `request.checkpoint` equals the executor's `capture` at T bitwise; with `prediction="none"`, the error at T is reported |
| Executed prefixes and continuity | on each control and both arms, a run of two or more switches whose executed ticks equal the selected rollouts' traces bitwise; the executor's control is never restored (instrumented in the test build); a motion proposal discontinuous at T faults in its rollout and is not selected |
| Schedule | with injected delays: early (pending, then switches at T), exactly at T (switches), T + 1 (late, never active), a republished older plan (stale), a submission for a resolved decision (`obsolete`), a decline (`no_winner`, next request that tick), an exception under both `on_error` settings, a planted full slot table (`busy`) |
| Every tick | exactly one command per tick; the index advances by one or restarts at 0 at a switch; rejected plans never active; exhausted ticks only after `execute` |
| Fallback | `"hold"`: held ticks flagged, a later switch accepted; `"stop"`: a `Motion` decelerates to rest and ends `exhausted`, a torque control halts; `"hold"` with velocity or torque modes refused at construction |
| Perturbation during planning | a push on the executor's arm alone between k and T: `invalid`, committed commands continue, the next request at that tick switches; with tolerances, a push below them is accepted and reported |
| Robot and application stops | a reflex between k and T ends the run at that tick, the outstanding request is cancelled and a late `submit` returns `ended`; a `Terminate` ends it `terminated` with its code; a reflex and a `Terminate` at the same step: the reflex wins |
| Cancellation, shutdown, restart | `stop()` while the planner waits, predicts, rolls out, or holds a pending plan: the executor ends, and `wait(1.0)` returns true, with the time reported; `next_request` then returns `ended`, and so does `submit`. A new `Mpc` from a branchable `final_checkpoint()`, with the remaining commands, continues bitwise equal to the uninterrupted run |
| A planner that never returns | a C++ planner thread blocked in its own code, and (PR 3) a Python `planner=` blocked forever: `stop()`, `wait(1.0)` and destruction end the executor within the bound without the planner. Its later `submit` returns `ended`, and nothing it submits becomes active. Its request remains readable after the `Mpc` is destroyed (copies; a shared handle keeps the core). A subprocess whose `planner=` never returns exits 0 within 10 s of its last statement (the `atexit` hook) |
| Final checkpoint | `final_result()` for each end: `stop()` and `max_ticks` complete and branchable, and a kernel accepts the checkpoint as a parent; a reflex, a `"stop"` halt and a fault are not branchable, and a kernel refuses the checkpoint; elapsed time equals `steps × timestep`. With PR 5: a `Terminate` at a period boundary is `judge` and branchable; inside `Pool`'s tick it is `judge_step`, and not branchable |
| Scene bodies at handoff (PR 4) | a free box in the scene is pushed between k and T while the arm's q, dq and contact flag are unchanged at T. With the box in `bodies` the plan is `invalid`, with its position error reported; without it, `switched`. With a position tolerance above the push, `switched`. Velocity: a strike in tick T − 1 leaves the box within the position and orientation tolerances but moving. With `velocity` a pair below its speed, the plan is `invalid`, with its velocity error reported; with `velocity=None`, `switched`. Example 2's three cases, as tabled there |
| Timestamps | from a parent at a nonzero simulated time: every request's `observed_time` equals the executor's `data.time` at the start of tick k, and its `handoff_time` the executor's at the start of tick T, bitwise, and `predicted`'s time; the two differ by `lead` periods; elapsed time is `final_checkpoint`'s time minus the parent's |
| `JointImpedance` hold (PR 4) | with `"hold"`, a plan whose last executable dq_d is zero is held, (q_d, 0) repeated and flagged `exhausted`; one with a nonzero last dq_d is refused at `submit` with no slot changed, and the run continues unaffected |
| Worker and buffer ownership | a request stays valid after resolution and after its `Mpc` is destroyed; changing the submitted array after `submit` changes nothing; zero allocations on the executor thread, counted as `mpc_handoff` does; the C++ schedule test under ASan and TSan, as a separate job from timing |
| Both profiles | everything above on the Panda and the FR3 |

**GIL independence.** Functional checks on the real-time clock gate everywhere, as #76 decided:
- With a C++ planner, while a Python thread holds the GIL for 1 s, the executor ticks and decisions
  complete and switch.
- With a Python planner, during the same stall, the stalled decision is refused as late, the
  committed commands continue through its T, and the next decision is handled as declared.

**Real-time performance** follows #76 and `docs/releasing.md`'s real-time qualification. On
siddh, quiet, on the release candidate's wheel, the existing thresholds apply to the
`SphereMpc`-equivalent configuration. They are unchanged and gate there: no tick gap over 50 ms
during the stall, a switch during it, and the decision after the late one switching at its
handoff. On hosted runners they are diagnostic.

**Reported, separately, never pooled** (`bench/mpc_timing.cpp`, extended; one process, quiet
host, 10 repetitions round-robin, #105's environment record):

| Measure | From the native records |
|---|---|
| Prediction latency | snapshot at k → request returned by `next_request` |
| Planning latency | request returned → `submit` (the application's: rollouts and scoring) |
| Submission latency | `submit` → the executor's poll that sees it |
| Deadline slack | T's scheduled start → that poll (negative: late) |
| Execution jitter | each tick's lateness: median, p95, p99, max, and overruns |
| Missed decisions | late, invalid, declined and failed decisions, each counted separately |

Cases: the C++ planner at 15, 8 and 1 workers (`SphereMpc`'s existing cases); the Python sphere
planner at 15 workers; and the Python planner with a second Python thread holding the GIL. Each is
pinned and unpinned, as in [mpc.md](mpc.md#timing-on-one-host).

**Gates, kept few.** No new latency threshold.
- #76's existing real-time thresholds, on siddh.
- Zero allocation on the executor thread, in deterministic CI.
- #105's G1–G3 for the kernels, which this design does not change.

## Documentation

- This page is the normative contract. [mpc.md](mpc.md) keeps the sphere
  demonstration and links here for the machinery.
- The two figures go in this page now. The README's "4. Execute and observe" links here from its
  sphere sentence with the examples (PR 6).
- #101's guide (`docs/futures.md`) gains one question, "How do I plan while the arm moves?", that
  links here.

## Implementation, as small PRs

Each PR carries its own tests and documentation. Each is reviewed before the next starts.

| PR | Contents | Uses only | Acceptance |
|---|---|---|---|
| **1. The executor, C++** | `Mpc<CartesianImpedance>`, `MpcOptions` (with `max_ticks` and the test faults), `HandoffCheck` (q, dq, contact), `PlanRequest`, `RequestStatus`, `submit`, `decline`, `fail`, both fallbacks, the deterministic clock, logs, bounded shutdown, `final_checkpoint` and `final_result`; `examples/downstream/mpc_sphere.cpp` and `mpc_checks.cpp` | `main` | `mpc_sphere`: `SphereMpc`'s four `mpc_handoff` runs reproduced by the downstream planner, ticks, events and decisions bitwise, up to `SphereMpc`'s goal tick; `mpc_checks`: schedule, every tick, both fallbacks, shutdown with a planner that never returns, final checkpoint branchability, zero executor allocations; each report written twice and compared |
| **2. `SphereMpc` on `Mpc`** | the wrapper; the sphere code moved out of the executor; `RolloutResult` | PR 1 | wrapper parity: `mpc_handoff` and `tests/test_mpc.py` unchanged, byte-identical logs |
| **3. Python** | `mf.Mpc`, `PlanRequest`, `requests`, `submit`, `decline`, `planner=`, `on_error`, the shared core and the `atexit` hook | PR 1 | the Python sphere planner against the C++ log, ended by `max_ticks`; GIL independence; a `planner=` that never returns, and the exiting subprocess; ownership |
| **4. Scene bodies and every control** | `HandoffCheck`'s bodies; the other five instantiations, including `JointImpedance`'s hold rule; the tick log's trace groups | PR 1–3 and `main`'s `body_block` | the scene-body check; the `JointImpedance` hold; continuity on each control and both arms; refusals; robot stops and precedence |
| **5. Run termination** | an executor `Terminate`, with `StepView::id`; `stop_near`; `judge` and `judge_step` final results | #173 merged | the sphere ending at its goal without `max_ticks`, bitwise as before; the final-checkpoint rows for `judge` and `judge_step`; precedence with a reflex at the same step |
| **6. Examples and documentation** | the three Python examples, the C++ sphere with `GoalReached`, the README link, `docs/futures.md`'s question, this page as the contract | PR 1–5 and #173 | every example runs from the installed wheel in CI; deterministic outputs recorded |
| **7. Timing** | `bench/mpc_timing.cpp` over `Mpc`, Python cases | PR 1–6 | #76's thresholds on siddh; the reported measures |

Each PR promises only tests and examples that use what exists by then. PR 5 needs #173, which
has merged; PRs 1–4 do not.

## Decisions

Decisions 1–18 were approved on #175 with their defaults, and with five amendments:
- scene bodies in the handoff check ("The handoff check");
- executor shutdown independent of the planner ("Shutdown, independent of the planner");
- the final checkpoint's branchability in #101's terms ("The final checkpoint");
- `JointImpedance`'s hold ("When the executable prefix runs out");
- a bounded C++ example, and PRs that use only what exists by then ("Implementation").

Decisions 19–24, raised by the amendments, were then approved on #175 with their defaults.

1. **Architecture.** Architecture 1, a native executor with a bounded submission API, with
   `planner=` as a thin Python thread over it. *Default: yes.*
2. **Names.** `Mpc` in Python and C++, after `SphereMpc` and `MpcConfig`, rather than `MPC`. Also
   `PlanRequest`, `submit` and `decline`. *Default: these.*
3. **Units.** Python takes seconds, which must be whole periods; C++ takes periods. *Default: yes.*
4. **Scheduling.** One outstanding request. The next request at
   max(resolution, previous k + period), with `period` 0 by default. The first handoff where the
   initial commands end. *Default: yes; it reproduces `SphereMpc`.*
5. **The deadline.** A plan whose delivery tick d satisfies d ≤ T is accepted. In real time, d is
   the first poll that sees it. *Default: yes, as `SphereMpc`.*
6. **The handoff check.** Exact by default (q, dq bitwise, contact equal), with declared tolerances
   available. *Default: exact; tolerances for #103 and perturbation studies.*
7. **Fallback.** Required, either `"hold"` or `"stop"`, with `"hold"` refused for velocity, twist,
   torque and motion-generator modes. *Default: required, no implicit hold.*
8. **Planner errors.** `on_error="stop"`: the run stops and `wait()` re-raises. *Default: stop;
   `"continue"` available.*
9. **`stop()`.** Ends at the next tick boundary, in simulation. A decelerating stop for the
   motions is only the fallback's. *Default: immediate; revisit with hardware (#7).*
10. **Run termination.** The executor runs the same `Terminate` objects as rollouts, with the
    active decision as `StepView::id`, and one new built-in, `stop_near(controller, point, radius)`,
    for an end-effector goal. *Default: add it, so the sphere reproduces without compiling. The
    alternative is a downstream callback only.*
11. **`SphereMpc`.** Keep it as a compatibility wrapper over `Mpc`, unchanged in API and logs, and
    not deprecated before #104 shows the downstream form. *Default: keep.*
12. **Per-plan gains.** Not in #102; plans carry commands only. *Default: out.*
13. **Early invalidation.** Check only at T, not per tick against a predicted trajectory. *Default:
    at T only.*
14. **Records.** The library records scheduling and timing only. Scores stay with the application,
    keyed by decision id. The tick log uses #101's trace groups. *Default: yes.*
15. **The deterministic clock's wait.** Bounded by `deterministic_timeout` (60 s), after which the run
    ends `timeout`. *Default: yes.* Amended for 0.6 (#216): the bound is wall time, so a
    deterministic run is byte-identical only while each answer arrives within it ("Bounded
    storage and synchronization"). C++ can raise it; Python's stays at 60 s until #216's API
    extension, which is deferred.
16. **`start`.** Takes a running `Checkpoint` and the initial commands, rather than `MjData`.
    *Default: a checkpoint; `controller.capture(data)` is the one extra call.*
17. **`Controller`'s 10 ms tick.** Included as one of the six instantiations, with its period as the
    executor's. *Default: include, in PR 4.*
18. **Performance gates.** No new gates; #76's real-time thresholds on siddh, zero executor
    allocation and #105's G1–G3. *Default: yes.*
19. **The default handoff check** stays the arm's q, dq and contact flag. Scenes with movable objects
    name them in `bodies`. *Default: yes.* The alternative, comparing the whole integration state
    bitwise in exact mode, would also catch unnamed objects. It has no counterpart on a robot, and
    it would refuse plans on state no application asked about.
20. **Body velocities at handoff** are compared only on request (`velocity=None` by default), since a
    pose error already shows a moved object. *Default: not compared.*
21. **An abandoned planner.** Python's `planner=` thread is a daemon. `stop()`, `wait()` and
    destruction never join it, its later results are discarded as `ended`, and an `atexit` hook
    joins the executors. *Default: yes.* Amended for 0.6 (#219): the caller joins it before
    reusing what it uses, with `wait_planner(timeout)`, a separate, opt-in call ("Waiting for the
    planner before reusing what it uses").
22. **The final record** is `final_result()`, a `RolloutResult` with #101's statuses and
    branchability, beside `final_checkpoint()`. *Default: yes; no new result type.*
23. **`JointImpedance` hold:** allowed only when the last executable dq_d is zero, and refused at
    `submit` otherwise. *Default: refuse.* The alternative, zeroing dq_d at exhaustion, executes an
    unscored torque step.
24. **`max_ticks`,** a tick budget after which the run ends `exhausted`. PR 1's parity check needs
    it before `Terminate` exists (PR 5), and it bounds any run. `next_request` returns a
    `RequestStatus`, so a timeout and the end of the run are told apart. *Default: both.*

## Amendments from #104

- **Example 2 runs as [plate.md](plate.md),** with the reflex enabled on both arms, and its
  measurements above are labelled illustrative, in their own subsection ("Illustrative handoff
  measurements, reflex off"). They were taken with the reflex off on the sketch's scene; the task
  that #104 records differs in its scene, gains, contact and approach, as listed there.

## Not in #102

- state estimation, observation records and replay (#103);
- the installed-package usability study with a second task on both arms (#104), beyond the
  examples above;
- hardware execution and physical trials (#7);
- teleoperation;
- the MuJoCo migration: MuJoCo stays at 3.14.0;
- interrupting a batch in progress, speculative pipelining of several requests, and per-plan gains;
- new dependencies.
