# MPC around a sphere (#38, #52)

**Simulation only. Physical evidence: none (#7).**

A Panda reaches toward a goal on the far side of a fixed sphere, and keeps moving while it plans.
At every decision it simulates 15 possible futures, all in one batched native call, from the state
the arm will be in when the plan takes over. It scores what actually happened in each. Some press
into the sphere until the collision reflex stops them; some touch it and slide around; some clear
it. The arm switches to the best one on time, and the next decision is already under way.

![The Panda's tool-path ghosts fan out around a sphere from where the arm will be at the handoff; one reach stops against it, one slides around it, one clears it; the arm switches to the selected one without stopping.](https://raw.githubusercontent.com/personalrobotics/mj_franka/main/docs/assets/mpc_sphere.webp)

The ghosts and trails are the scored futures of each decision, drawn from their simulated traces
when the plan is delivered. The black dot is where the plan was predicted to start, the purple dot
the target the arm is following, and the black trail the executed tool path. The solid arm is what
was executed.

## Run it

The animation and historical timing results use an earlier robot model. With the 0.4.0rc1
wheel on macOS arm64, the first Panda decision had six reflex stops, five slides and four
clear reaches. The default force weight (0.05) selected a slide at +9 cm, 0.5 selected a
slide at +16 cm, and 5 selected a clear reach at −20 cm. The offsets describe the proposed
arcs. The controller replans, so a clear first choice can still lead to contact later.

| 0.4 default run | Decisions | Plans executed | Plans with contact | Goal tick |
|---|---:|---:|---:|---:|
| Panda | 54 | 53 | 20 | 8717 |
| FR3 | 62 | 61 | 18 | 9583 |

On the deterministic clock every executed tick matched its scored trace bit for bit.
The final decision on each arm was still pending when the goal was reached.


From a checkout, with the package installed ([README](../README.md#install)):

```bash
python examples/mpc_sphere.py                    # headless: one line per decision
python examples/mpc_sphere.py --out run.json     # also the log (run.json) and traces (run.npz)
python examples/mpc_sphere.py --stiffness 400    # the same scene with stiffer gains
python examples/mpc_sphere.py --w-contact 5      # the first Panda choice clears the sphere in 0.4
python examples/mpc_sphere.py --realtime         # the planner's time is the host's
python examples/mpc_sphere.py --robot fr3        # the same scene with the FR3 (docs/fr3.md)

pip install "mj-franka[viewer]"  # ssmjviser, Python 3.11+
python examples/mpc_sphere_view.py               # runs the demo with each robot, then serves
                                                 # them; a Robot control switches Panda and FR3
```

The headless run exits 1 unless:
- it reaches the goal;
- every switched plan's executed ticks equal its scored trace bitwise, at least one of them in
  contact;
- some decision shows a reflex stop, a slide and a clear among its candidates;
- on the deterministic clock (the default), every decision handed off before the end switched.

From Python, the loop is one object:

```python
task = mj_franka.SphereTask()                  # the scene, candidates and scoring rule
panda = mj_franka.Panda(mj_franka.sphere_scene(task), mj_franka.models.config("panda"))
config = mj_franka.MpcConfig()                 # gains, task, lead, clock, workers, logs
mpc = mj_franka.SphereMpc(panda, config)
mpc.start()
while not mpc.wait(0.05):                      # releases the GIL; the threads never take it
    ticks, events, decisions = mpc.ticks(), mpc.events(), mpc.decisions()
```

The logs are bounded, so copy them out while the run goes on: a full log drops entries and counts
them (`dropped_ticks` and the like). The C++ class is the same, in
[mpc.hpp](../include/mj_franka/mpc.hpp).

## The scene and the controller

- **Robot:** the packaged Panda, unchanged, or with `--robot fr3` the packaged FR3 (below). The
  packaged models have collision geometry only. For display, the viewer fetches MuJoCo
  Menagerie's model with its visual meshes once (about 33 MB, at the commit and digest the
  packaged model was derived from) and caches it in `~/.cache/mj_franka`. The FR3 wears the
  Panda source's Franka Hand, as the packaged FR3 does. It has the packaged model's bodies and joints, and simulates nothing.
  The visual meshes are not the collision geometry, so a drawn contact can look slightly open or
  slightly deep. `--collision` draws the geometry that touches the sphere instead, as does an
  offline run.
- **Sphere:** radius 9 cm, centered at (0.55, 0, 0.40) m. The start and the goal lie 25 cm either
  side of it, along +y (heading 90°). Its contact is soft (time constant 50 ms, friction 0.1)
  and takes precedence over the arm's own contact parameters. With the packaged parameters
  (4 ms), the first touch at any tested speed, even 5 cm/s, trips the collision reflex on the
  impact itself. The sphere is a soft ball, by choice, so that a reach can press into it or slide
  around it. `sphere_scene` builds it.
- **Controller:** `CartesianImpedance` ([impedance.md](impedance.md)), one setting for every
  candidate and for execution:
  - stiffness 300 N/m translational and 10 N·m/rad rotational, damping 2√k;
  - libfranka's filter and torque rate limiter on (its defaults);
  - the Panda's collision reflex at 20 N, 20 N·m.
- **Start:** from the home keyframe, the reference moves to the start (1.5 s) and holds for
  2 s. This approach is the first committed plan; the first decision hands off as it ends.

## Each decision

1. **Snapshot.** At tick k, the executor captures its checkpoint (the whole simulator and
   controller state) and the committed targets over [k, T), where T = k + `lead` (100 ticks).
2. **Prediction.** The planner runs those targets once, in private, from the checkpoint: the
   state at T.
3. **Candidates.** 15 tool-reference arcs run from the last committed target before T to the goal at
   0.10 m/s, bulging sideways at their middle by 0, ±3, ±6, ±9, ±12, ±16, ±20 and ±25 cm, then
   holding at the goal. The tool's orientation is held.
4. **One batch.** `ImpedancePool` runs all 15 from the predicted state for a 3.5 s horizon at
   the 1 ms timestep, with their traces. Each candidate computes its own feedback from its own
   state, so each meets the sphere in its own way.
5. **Behavior,** read from each trace:
   - **stop:** the control ended. In every run so far, the cause was the collision reflex.
   - **slide:** a contact episode of at least 300 ms during which the tool advanced at least
     3 cm along the reach. Contacts with gaps under 50 ms count as one episode: the soft contact
     flickers.
   - **touch:** contact that is not a slide.
   - **clear:** no contact over the horizon.
6. **Score,** on the realized states (lower is better):
   - **goal:** the tool's distance to the goal at the horizon's end, per 0.1 m;
   - **contact:** 0.05 × the mean estimated external force, per N;
   - **motion:** the tool's path length over the horizon, per m.

   A stop is rejected whatever its score, and so is a stall: a candidate that ends less than
   2 cm closer to the goal while still outside the goal tolerance. Light contact therefore
   competes with the detour on score alone.
7. **Delivery.** The winner's whole scored horizon (3500 targets) is delivered, to start at T.
8. **Repeat** from the tick this decision is resolved, until the tool is within 10 mm of the
   goal.

The weights, speeds, offsets and tolerances are `SphereTask`'s fields.
[tests/mpc_reference.py](../tests/mpc_reference.py) holds the candidate family and the scoring
rule in numpy, as #38 wrote them, as the reference the native code is checked against.

## Planning while the arm moves

The arm keeps executing its committed targets, and may touch the sphere, while the planner works.
`SphereMpc` ([mpc.hpp](../include/mj_franka/mpc.hpp), #52) runs two native threads:

- **The executor** steps its own simulated arm (`CartesianImpedance` on its own `mjData`) every
  1 ms tick, applying one committed target per tick.
- **The planner** works on one decision at a time, as above.
- **The next snapshot** is taken at the tick the previous decision is resolved: when its plan
  switches, or is refused. The first is taken `lead` ticks before the approach ends. There is no
  replanning period to choose: the arm replans as fast as the lead allows.

The executor is the task-independent `Mpc<CartesianImpedance>` ("The executor without the
sphere", below), and the planner is #38's sphere as an application of it. `SphereMpc`'s goal is
a `Terminate` on the executor: once a decision has been executed, the run ends `reached` after
the first physics step that leaves the tool within `goal_tolerance` of the goal. Its logs are the
ones it always wrote: `mpc_handoff`'s four runs give byte-identical reports.

`lead` is the one timing parameter: it is the bound on planning time. The executor switches to a
delivered plan only at its handoff tick T, and only if every one of these holds:

- the plan arrived by T;
- it is newer than every plan the executor has seen;
- the state it measures at T equals the plan's prediction: the same joints and velocities, bit
  for bit, and the same arm-contact flag.

Otherwise it logs the plan as `late`, `stale` or `invalid` and keeps its committed targets. When
those run out, after a whole horizon, it holds the last one. A reflex ends the run, and nothing
restarts it. The executor's tick never allocates or takes a lock, and it never waits for the
planner. The one exception is the deterministic clock, where each decision's completion is a
declared delay in ticks after its snapshot (40 by default). There, the executor waits at the
delivery tick until the planner has actually finished, so a run does not depend on the host's
speed.

A plan cannot start before its T: its targets were scored from the state predicted at T. The
prediction is exact, because it runs the same targets from the same checkpoint. With matched
models and on-time plans, the state the candidates branched from is the executor's state at T,
bitwise, and the executed ticks are the winner's rollout trace, bitwise. A real robot's state
will not match a prediction exactly; what it should accept there is for the hardware trials
(#7).

The task-independent form of this machinery is designed in [async_mpc.md](async_mpc.md) (#102).

[examples/downstream/mpc_handoff.cpp](../examples/downstream/mpc_handoff.cpp) checks these rules
on the deterministic clock and writes a JSON log. CI runs it, and two runs on one host give the
same log byte for byte:

```sh
mpc_handoff --out mpc-handoff.json        # exits 1 on a failed check
mpc_handoff --realtime                    # also the nominal run on the wall clock (1 ms ticks)
```

| Run | What it shows (macOS arm64 and Linux x86-64) |
|---|---|
| nominal | Every decision on time (40 ticks): a new plan every 100 ticks, 52 switches, every prediction exact. Contact begins between a snapshot and its handoff once, and is predicted. Reaches the goal at tick 8654. |
| schedule | Decisions on time, exactly at T, one tick late, then three plans late by 1200 ticks each. Each switches exactly at T, or never. A republished older plan is refused as stale. The plan that last switched runs out of targets after its 3500 and its last target is held for 200 ticks, until the next plan switches. Reaches the goal. |
| stale | The baseline that branches from the snapshot's state as if it were T's: its largest state error at T is 0.043 rad and 0.16 rad/s. It also reaches the goal here. |
| perturbed | A 20 N push on the executor's link7 alone, between a snapshot and its handoff: that plan is refused as invalid, and the next decision, snapshotted at that tick, switches. |

In every run, the executor thread allocated nothing.

In the original Panda run (before 0.4), decisions 1–11 each show a reflex stop, a
slide and a clear among their candidates, and select a slide 6 cm wide of the sphere. The arm
reaches the sphere and slides over it; 19 of the 52 switched plans execute ticks in contact. It
reaches the goal within 10 mm at tick 8654 (8.65 s), 5.15 s after the first handoff. At 400 N/m
the first decision selects a slide 9 cm wide; with `--w-contact 0.5`, a 16 cm detour.

## The executor without the sphere

`Mpc<Control>` ([mpc.hpp](../include/mj_franka/mpc.hpp), #102) is `SphereMpc`'s executor,
snapshot, prediction, plan slots and handoff rules, without its task, on any of the six controls
`make_pool` batches. The application plans on its own thread, from requests the executor issues:

```cpp
mjf::MpcOptions options;
options.lead = 100, options.horizon = 3500, options.fallback = mjf::MpcFallback::kHold;
mjf::Mpc<mjf::CartesianImpedance> mpc(panda, options, impedance_config);
mpc.start(parent, initial.data(), n_initial);          // a running checkpoint, decision 0
std::thread planner([&] {
  mjf::PlanRequest request;
  for (;;) {
    const mjf::RequestStatus got = mpc.next_request(request, 0.1);
    if (got == mjf::RequestStatus::kEnded) break;
    if (got == mjf::RequestStatus::kTimeout) continue;  // the run goes on; ask again
    const int best = plan(request);                     // branch at request.predicted, score
    if (best < 0) mpc.decline(request.decision);
    else mpc.submit(request.decision, commands(best), options.horizon);
  }
});
if (!mpc.wait(120.0)) {                                 // bounded; a stuck run is stopped
  mpc.stop();
  mpc.wait(1.0);
}
planner.join();
```

- **The control** is the template argument, with its kernel's arguments:
  `Mpc<CartesianImpedance>(panda, options, impedance_config)`, `Mpc<Motion>(panda, options,
  motion_config)`, `Mpc<CartesianMotion>(panda, options, cartesian_config)`,
  `Mpc<TorqueControl>(panda, options, torque_config, check_rate)`, and `Mpc<Controller>(panda,
  options)` and `Mpc<JointImpedance>(panda, options)`. A command is the kernel's per-period input
  in its C++ layout (`command_width()` doubles): 7 joint values for `Controller` (one 10 ms tick
  per period), `Motion` and `TorqueControl`; q_d then dq_d (14) for `JointImpedance`; a
  column-major pose (16) for `CartesianImpedance`, and a pose or a twist (6) for
  `CartesianMotion`. A motion with an external torque is refused. Each period is the control's
  own kernel's arithmetic, so an executed plan's ticks equal its rollout's trace bitwise.
- **A request** carries its decision id; the tick k of its observation and its handoff
  T = k + `lead`; x(k) as `observed`; the commands committed over [k, T); and `predicted`, the
  state at T from which candidates branch. `next_request` computes the prediction on the
  planner's thread. It returns `kTimeout` when no request comes in time, and `kEnded` once the
  run is over.
- **Two times.** `observed_time` is the simulated time of the observation, `data.time` at the
  start of tick k. `handoff_time` is the predicted time at which tick T begins: `observed_time`
  advanced through `lead` periods, as the executor's own clock advances. With the exact
  prediction it equals `predicted`'s time and `start.time`, bitwise. Ticks count from `start()`,
  and both times include the parent's simulated time, which need not be 0.
- **The schedule.** The first request is issued `lead` ticks before the initial commands end.
  Each later one is issued once the previous decision is resolved, and at least `period` ticks
  after the last (default 0). One decision is outstanding at a time.
- **Answers.** `submit` copies 1 to `horizon` commands and never waits. Only the first `execute`
  run (default: all). `decline` answers with no plan, and `fail` reports an error: with `stop`,
  the default, the run then ends `error`. An answer to a decision that is not outstanding is
  `obsolete`; after the end, `ended`. `busy` means no plan slot was free, which a correct planner
  never sees: it changes nothing, the decision stays outstanding, and the same answer can be
  retried.
- **Acceptance** is `SphereMpc`'s: a plan that arrives by T switches at T, if q, dq and the
  contact flag equal the prediction. `HandoffCheck` can give tolerances; 0 means bitwise. Its
  `bodies` adds scene bodies: each one's position, orientation and, with `velocity`, its linear
  and angular velocity at T, against the prediction's (the `bodies` trace group's values), with
  the largest errors in the event. A push on a body that touches nothing can still change the
  arm at rounding (about 1e-15 rad on the FR3), since the constraint solver iterates over every
  dof, so the exact default can refuse a plan for it: to let the body's own tolerances decide,
  give the arm small ones, such as `q` and `dq` of 1e-9.
  Otherwise the plan is `late`, `stale` or `invalid`, a declined decision is `no_winner`, and a
  failed one is `error`. A plan still pending when the run ends is `cancelled`.
- **The fallback is required.** `kHold` repeats the last command, flagging each such tick
  exhausted. It is refused for `TorqueControl`, `Motion` and `CartesianMotion`, and a
  `JointImpedance` plan under it (and the initial commands) must end with dq_d exactly zero.
  `kStop` ends the run `exhausted` through the control's own stop: the torque controls halt,
  `Motion` and `CartesianMotion` decelerate to rest first (`stop()`; a `Motion`'s goes through
  its rate limiter, and without one the robot rejects it: the run ends `fault`), and `Controller`
  ends at the tick. Under it, no request is issued whose committed window would run past the
  active plan.
- **The run ends** `stopped` (`stop()`), `terminated` (the application's `Terminate`, below),
  `exhausted` (`max_ticks`, `max_decisions`, or the stop fallback), `reflex` or `fault` (the
  robot), `error` (`fail`), or `timeout` (the deterministic clock's wait for the planner, after
  `deterministic_timeout_s`); in observation mode, also `unobserved` or `mismatch`
  ([observations.md](observations.md#what-continues-and-what-stops)).
- **Run termination.** `options.terminate` takes the same compiled `Terminate` a rollout's
  `terminate` does ([outcomes.md](outcomes.md#application-termination-a-compiled-callback)).
  `start()` refuses one built for another model, then clones it on the calling thread, which then
  no longer needs it, and calls the copy's `begin(0)` once: its state carries across plan
  switches. The executor calls `check()` after each physics step, after the robot's own checks,
  with `StepView::id` the active plan's decision, `candidate` 0 and `period` the tick. A nonzero
  code ends the run `terminated` after that tick, with the code as `reason()`, unless the robot
  stopped at the same step: then the robot's status wins, and `reason()` is 0. The built-in
  `NearStop` (Python `stop_near(controller, point, radius)`) stops when the end effector, the
  control's ee trace's, is within a radius of a point in the base frame.
- **Shutdown does not need the planner.** `stop()`, `wait()` and the destructor end and join the
  executor alone, whatever the planner is doing. `next_request` also checks for the end before
  each period of its prediction and before returning a request. The executor checks the stop flag at the start
  of each tick and again when the real-time clock wakes for it, so no command is applied after a
  `stop()` that returned before the tick began.
- **Ownership and lifetime.**
  - The `Mpc` owns the executor thread, its `mjData` and control, the predictor, the snapshot,
    the plan slots and the logs. The executor holds no reference of its own, and is always
    joined before they are freed.
  - A `PlanRequest` is the caller's copy, valid after the decision resolves and after the `Mpc`
    is gone. Submitted commands are copied into a slot, so the caller's array may change once
    `submit` returns.
  - A planner thread that may outlive the application's use of the `Mpc` holds it by
    `std::shared_ptr`, so that the last holder destroys it, never during a call. Otherwise, join
    the planner thread before destroying the `Mpc`.
  - The only call that may overlap destruction is one already in progress when it begins. It
    returns `kEnded`, and the destructor waits for it to leave. A call that starts during or
    after destruction is undefined, as for any C++ object.
  - The `PandaModel` and its `mjModel` outlive the `Mpc`, and so every shared handle to it.
- **The final checkpoint.** `final_checkpoint()` is the executor's state where the run ended.
  `final_result()` gives its status as a rollout's (#101):
  - after `stop()`, `max_ticks`, `max_decisions`, an error or a timeout it is `complete`, and so
    branchable;
  - after a `Terminate` it is `judge`, with the code as `reason` and `stop_step` 1: the state at
    the period's end, branchable. Inside `Controller`'s tick it is `judge_step`, the state after
    that physics step (`stop_step`), not branchable, as `Pool`'s;
  - after a reflex (`reflex`), a fault (`fault`) or the stop fallback's halt (`stop_force`) it is
    not, and the kernels refuse it as a parent.

  `periods` counts the ticks attempted and `steps` the physics steps. The elapsed simulated time
  is `steps` × timestep.
- **The logs** are `ticks(&rows)`, `events()` and `decisions()`. A row is the control's kernel's
  trace row after the period, of `options.trace`'s groups and bodies (default: the kernel's
  default trace, `SphereMpc`'s row for `CartesianImpedance`). The executor's tick never allocates.

Three programs check it on the deterministic clock. CI runs each twice, and the reports match
byte for byte:

```sh
mpc_sphere --out mpc-sphere-cpp.json      # exits 1 on a failed check
mpc_checks --out mpc-checks.json
mpc_controls --out mpc-controls.json
```

[examples/downstream/mpc_sphere.cpp](../examples/downstream/mpc_sphere.cpp) is #38's sphere as
an application: its candidate arcs, its scoring and `select` on its own planning thread. It runs
each of `mpc_handoff`'s four runs with `SphereMpc` and with `Mpc`, in one process. `Mpc` ends at
the goal through the application's `GoalReached`, a `Terminate` over the built-in `NearStop`, and
must end `terminated` after as many ticks as `SphereMpc` takes to reach it, its final result
`judge`. Every tick (plan, index, flags and trace row),
every event and every resolved decision (its ticks, its predicted state and its winner) must be
equal, bitwise:

| Run | macOS arm64 |
|---|---|
| nominal | 8717 ticks, 53 decisions switched: equal |
| schedule | 9192 ticks; 20 switched, 4 late, 1 stale: equal |
| stale | 8712 ticks, 53 switched: equal |
| perturbed | 8727 ticks; 52 switched, 1 invalid: equal |

[examples/downstream/mpc_checks.cpp](../examples/downstream/mpc_checks.cpp) runs the rules on a
scripted planner, without rollouts:
- **The schedule.** A plan on time, exactly at T, one tick late, a republished older one, a
  decline, a failure, and a plan late enough that the active one runs out and is held. Each
  request comes at the tick the previous decision resolved, or `period` later.
- **Every tick.** A replay of the commands the tick log names, on a fresh control, reproduces
  every trace row bitwise.
- **The handoff check.** A push between k and T makes the plan `invalid`. With tolerances above
  the push, it switches, and so it does without prediction, with the error reported.
- **Both fallbacks and every end:** the final checkpoint's status and whether a kernel accepts
  it as a parent. A restart from a `max_ticks` end continues bitwise, and so does one from a
  `Terminate`'s.
- **Run termination.** Every tick's `StepView::id` is that tick's active decision. A stop at a
  tick ends the run `terminated` after it, with its code. `NearStop` ends a move at the first tick
  whose trace row is within its radius. A callback of another model is refused at `start()`. At
  the step where the reflex stops a press, a `Terminate` loses to it; one step earlier, it ends
  the run.
- **Shutdown.** With a planner that never returns, `stop()` and `wait(1.0)` end the executor on
  both clocks, and so does destruction. A `next_request` in progress returns `kEnded`, and so
  do later calls. The planner signals that it is inside `next_request` (a test hook) before
  destruction begins, so no sleep orders the two, and the destructor returns only after that
  call has left. A stuck planner's request is whole after the `Mpc` is destroyed. A stop while
  `next_request` predicts (held inside a period by a test hook) returns `kEnded` at once, with no
  further period predicted and no request returned. The deterministic wait ends `timeout`. A stop planted while the executor
  waits for tick 60 ends the run after exactly 60 ticks.
- **Refusals.** `submit` refuses an empty, too long or non-finite plan.
- **A busy answer.** With every slot planted full, a submission and a decline each return `busy`,
  and the same answer retried is queued. The run equals one without the fault, tick for tick.
- **Times.** From a parent at 7.25 s, every request's `observed_time` and `handoff_time` equal
  the executor's `data.time` at the start of ticks k and T, bitwise.
- **Allocation.** The executor thread allocates nothing.

[examples/downstream/mpc_controls.cpp](../examples/downstream/mpc_controls.cpp) runs every
control on the Panda and the FR3, each model with a free box that touches nothing:
- **Continuity.** On each control, three plans switch at their handoffs, each continuing the last
  committed command smoothly. Every executed tick equals, bitwise, the trace row of that plan's
  rollout on the control's own pool from the request's predicted state. A `CartesianMotion`
  proposal 1 cm off at T faults in its rollout. Under the stop fallback the final checkpoint is
  not branchable.
- **The scene body.** A push on the box between k and T, the arm unchanged, makes the plan
  `invalid` with the box in `bodies`, and lets it switch without it or with a position tolerance
  above the push. A strike at T − 1 leaves the box within its pose tolerances but moving: the plan
  is `invalid` with a velocity tolerance below its speed, and switches without velocity.
- **`JointImpedance`'s hold.** A plan ending at dq_d zero is held, (q_d, 0) repeated in the tick
  log's command group, and a later plan switches. One ending with dq_d not zero is refused at
  `submit`, and the run equals one without it; at `start()` too.
- **Refusals and stops.** Hold with the torque and motion controls, and a motion with an external
  torque, are refused at construction. A torque over the rate limit ends the run `fault`. A
  `Terminate` inside `Controller`'s tick ends it `judge_step`, refused by `Pool` as a parent; at
  the tick's last step, `judge`, from which `Pool` branches.

### From Python

`mf.Mpc` is the same executor, with the planner in Python. Times are seconds, each a whole number
of the control's periods (else `ValueError`). With `planner=`, a daemon thread calls
`plan(request)` for each request and submits what it returns, or declines `None`:

```python
pool = mf.make_pool(controller, workers=15)

def plan(request):                       # request.checkpoint: the state predicted at T
    targets = candidates(request.committed[-1])          # continue from the last committed pose
    batch = pool.rollout(request.checkpoint, targets, trace=True)
    best = batch.select(score(batch))
    return None if best is None else targets[best]

mpc = mf.Mpc(controller, planner=plan, lead=0.1, horizon=3.5, fallback="hold")
mpc.start(controller.capture(data), initial)             # initial: n x 4 x 4 poses, decision 0
while not mpc.wait(0.05):                                # releases the GIL
    ticks, events = mpc.ticks(), mpc.events()
```

- **The controller** is any control `make_pool` takes: `Controller` (its period is the 10 ms
  tick), `Motion`, `CartesianMotion`, `TorqueControl`, `JointImpedance` or `CartesianImpedance`.
  `Mpc` reads its Panda and configuration, as `make_pool` does, and builds its own executor and
  predictor. Your control and data are never touched. The refusals are C++'s, as `ValueError`:
  `"hold"` with `TorqueControl`, `Motion` or `CartesianMotion`, a motion with an external torque,
  and under `"hold"` a `JointImpedance` plan (or the initial commands) whose last dq_d is not
  zero, at `submit` (`start`).
- **Commands** have the shape the control's pool takes for one candidate: n × 4 × 4 poses
  (`CartesianImpedance`, and `CartesianMotion`'s pose type), n × 6 twists, n × 7 joint values
  (`Controller`'s targets, `Motion`'s commands, `TorqueControl`'s torques), or
  `{"q_d": ..., "dq_d": ...}`, n × 7 each, for `JointImpedance`.
- **A `PlanRequest`** holds copies: `decision`, `tick` and `handoff`, `observed_time` and
  `handoff_time`, `checkpoint` (the predicted state, a rollout's parent), `observed`,
  `committed` (`lead` commands, in the same form) and `start` (the arm at the predicted state, as
  `batch.start`).
  It stays valid after its decision resolves and after the `Mpc` is gone. A request whose
  committed commands end in a robot stop (`running` False) is declined without calling `plan`.
- **Errors.** If `plan` raises, or returns commands `submit` refuses, the decision fails. With
  `on_error="stop"`, the default, the run then ends `error` and `wait()` re-raises the exception;
  with `"continue"` the decision is `error` and the run goes on.
- **Your own loop.** Without `planner=`, iterate `mpc.requests()` on one thread and answer each
  request with `mpc.submit(request, commands)` or `mpc.decline(request)`. `submit` copies the
  commands and returns a `SubmitStatus`.
- **Run termination.** `terminate=` takes the same compiled callbacks as a rollout's
  (`mf.stop_near`, `stop_on_contact`, `stop_in_region`, or your own), run on the executor: the run
  ends `TERMINATED`, with the code as `mpc.reason`, unless the robot stopped at the same step.
- **The tick log.** `trace=` and `bodies=` are a rollout's: `True` (the default) is the kernel's
  default row, `False` none, or a list of groups, with `bodies=` naming the `bodies` group's.
  `mpc.trace_columns` names the columns, and each row is the rollout's row for the same commands,
  in the same layout (poses row-major).
- **The handoff check.** `HandoffCheck(q=0, dq=0, contact=True, bodies=None, position=0,
  orientation=0, velocity=None)`, with `bodies` names or ids as a rollout's. `events()` adds
  `position_error`, `orientation_error` and `velocity_error` (n × 2).
- **The rest is C++'s:** `period`, `execute`, `prediction="none"`, `max_ticks`, `max_decisions`,
  the deterministic clock with `delay` (one value or one per decision, in seconds), `ticks()`,
  `events()` and `decisions()` as arrays, `final_checkpoint()` and `final_result()`.
- **The GIL.** The executor is native and never takes it. `wait()`, `requests()` and the
  prediction release it. A Python thread that holds it delays only the planner: its plan is then
  late, and the committed commands continue.
- **Shutdown does not need the planner.** `stop()`, `wait()` and destroying the `Mpc` end and
  join the executor, whatever `plan` is doing. The planner thread holds only a handle on the
  shared core, never the `Mpc`. A `plan` that never returns is abandoned: its thread is a daemon,
  and its late answer is `ended` and discarded. At interpreter exit an `atexit` hook stops and
  joins every executor still running, so the program exits with its own status.
- **Before reusing what `plan` uses,** such as a pool, call `wait_planner(timeout)`: a `plan` that
  took a request before the run ended can still be running after `wait()` returns. It returns
  False at the timeout, so a `plan` that never returns cannot hang the caller
  ([async_mpc.md](async_mpc.md#waiting-for-the-planner-before-reusing-what-it-uses-219)).

[tests/test_async_mpc.py](../tests/test_async_mpc.py) checks it from the installed wheel:
- **The sphere, planned in Python.** `SphereMpc.candidates`' arcs, rolled out from
  `request.checkpoint`, scored in NumPy and chosen with `batch.select`, on the deterministic
  clock as `mpc_handoff`'s nominal run, ended by `max_ticks` at its goal tick. The events, and
  each decision's ticks, winner and stop and stall rejections, equal the C++ log's, with scores
  within 1e-9 (NumPy's sums differ from the native ones in the last bits). The native arcs keep
  the targets bitwise: NumPy's, `tests/mpc_reference.py`'s, differ in the last bits, and contact
  amplifies that to 2e-6 in the scores on Linux x86-64 (2e-10 on macOS arm64). Within the
  run, the predicted state equals the executor's at T, and every switched plan's executed ticks
  equal its rollout's trace, bitwise.
- **Answers.** A decline, and an error under both `on_error` settings. Changing a submitted
  array after `submit` changes nothing, and every request is unchanged after the `Mpc` is
  destroyed.
- **Shutdown, on both clocks.** With `plan` blocked, `stop()` and `wait(1.0)` end the executor,
  and so does destruction alone. A subprocess whose `plan` never returns exits 0 after its last
  statement, its executor stopped by the hook.
- **The GIL.** While a Python thread holds it for 1 s, the executor keeps ticking. The decision
  being planned is refused as late, the committed commands continue through its handoff, and
  the next decision is handled as declared.
- **Every control, on the Panda and the FR3.** Three plans switch on each control, each a smooth
  continuation of the committed commands, and every executed tick equals its plan's rollout row
  bitwise, in a trace of every group the kernel has. The executor's control is restored once, at
  `start`, and never at a switch: a count the binding exposes for this check, since a restore
  from a checkpoint of the same state would otherwise be invisible.
- **Precedence.** On the five controls other than `CartesianImpedance` (which `mpc_checks`
  covers), a press onto a table ends the run `reflex`. A `stop_in_region` on the hand that is
  first entered at the reflex's step loses to it; one entered a tick earlier ends the run
  `terminated` there, its final result `judge`.
- **Scene bodies and refusals.** `mpc_controls`' push and strike on a free box, through
  `HandoffCheck(bodies=["box"])`, and the refusals above.

The report holds no wall time; CI writes it twice and compares the two byte for byte.

## Checked from Python

[tests/test_mpc.py](../tests/test_mpc.py) runs on the installed wheel in CI, after the C++
example. Its tolerances were declared before its first run. Its checks are of three kinds (#76):
- **Deterministic correctness:** candidates, judge and parity, on the deterministic clock. They
  gate everywhere.
- **GIL independence:** what the executor and the planner do on the real-time clock, whatever the
  host's speed. They gate everywhere.
- **Real-time performance:** the GIL and Late checks' wall-clock thresholds. They gate on a quiet
  dedicated host, where release qualification runs them
  ([releasing.md](releasing.md#real-time-qualification)). On hosted CI runners they run with
  `--timing diagnostic`: a miss is reported, warned and kept in `mpc-report.json`, but does not
  fail the job. Shared runners have missed them while the functional checks held.

| Check | Declared | macOS arm64 / Linux x86-64 (CI) |
|---|---|---|
| Candidates | the native targets equal the reference's for the start and every decision's reference: positions within 1e-12 m, orientations bitwise | 54 references, within 1.8e-15 m, bitwise (both) |
| Judge | on every candidate's recorded trace in the nominal run, the reference gives the same behavior, rejection and winner; scores within 1e-9 | 53 × 15 candidates, 0 differences, scores within 2.2e-15 / 2.7e-15 |
| Parity | nominal, schedule, stale and perturbed from Python equal the C++ example's log: status, ticks, the tick digest, events and decisions | all four equal, bitwise (each platform against its own C++ build; the digests differ across platforms) |
| GIL | real-time clock, lead 500: while Python holds the GIL for 1 s, the executor keeps ticking and a decision completes; a Python thread stalls at least 0.9 s | 2 decisions; the Python thread stalled 1.0 s (both) |
| GIL, timing | during that stall, no gap between executor ticks over 50 ms, and a plan switches | largest gap 11.6 ms / 3.7 ms; 2 switches. Hosted macOS once reached 51.4 ms (#76) |
| Late | real-time clock, lead 500: a decision delayed 700 ms is refused as late and the committed targets continue through its handoff; the next decision starts from the refusal and either switches at its handoff or is itself refused as late, with no switch at that handoff | as declared (both) |
| Late, timing | the next decision switches at its handoff | held (both). Hosted macOS missed it twice, once by one tick (#76) |

## Timing on one host

These are one host's numbers, on the real-time clock. They are not a contract. They were measured
with `bench/mpc_timing.cpp` as it was at the commits below, when it timed `SphereMpc`. It now
times the task-independent `Mpc` with the same planner, and Python cases beside it
([benchmark.md](benchmark.md#05s-final-measurements-101-102)). The earlier version ran the nominal
reach (lead 100 ms) on the wall clock and read three things from the native logs:
- **Latency:** from the start of a decision's snapshot tick to its plan being ready.
- **Slack:** the time left before the handoff tick T is due.
- **Tick lateness:** how late each 1 ms tick started after its schedule. An **overrun** is a tick
  that starts 1 ms or more late, after the next one was already due.

```sh
mpc_timing --out mpc-timing.json        # built with the tests (MJF_TESTS)
```

**The host and the protocol.**
- siddh: AMD Threadripper PRO 7975WX, 32 cores and 64 threads, Linux 7.0, `powersave` governor,
  commit 86007a1.
- One process on a quiet host (load 0.5 at the start).
- 10 repetitions, round-robin over the cases.
- **Pinned** means the pool's workers run on the first CPUs and the executor on the last (CPU 63).
  Nothing ran with real-time priority.
- The raw data: [results/mpc_timing_siddh.json](../results/mpc_timing_siddh.json), which has every
  decision and every tick's lateness.

| Case | Snapshot to ready, median / p95 / max (ms) | Slack at T, min (ms) | Plans | Reached the goal |
|---|---|---|---|---|
| 15 workers | 36.4 / 40.1 / 42.2 | 57.8 | 520 switched, 0 late | 10 of 10, at 8.65 s |
| 15, unpinned | 38.9 / 47.2 / 56.4 | 43.5 | 520 switched, 0 late | 10 of 10, at 8.65 s |
| 8 workers | 58.0 / 64.1 / 67.7 | 32.2 | 520 switched, 0 late | 10 of 10, at 8.65 s |
| 4 workers | 96.9 / 114 / 124 | −24.4 | 414 switched, 209 late | 10 of 10, mean 9.82 s |
| 1 worker | 325 / 345 / 416 | −316 | 0 switched, 499 late | 0 of 10 in 20 s |

Rolling out the 15 candidates is almost all of a decision:
- with 15 workers, the rollout takes a median 35.0 ms;
- predicting the state at T takes 0.8 ms;
- judging and publishing take 0.6 ms;
- the planner notices a snapshot within 0.26 ms.

The lead is the bound on planning time. A late plan is refused and the arm keeps its committed
targets, so 4 workers still reach the goal, only later. One worker never switches: the arm runs out
the approach's targets and holds the last one.

**Tick lateness.** In every case, the median tick starts 0.054 ms late (Linux's default timer
slack is 0.05 ms), and p99 is under 0.064 ms.

| Case | Ticks | Max lateness (ms) | Overruns |
|---|---|---|---|
| The executor alone, pinned (before the first decision) | 34,000 | 0.235 | 0 |
| 15 workers, pinned | 86,530 | 3.07 | 4 |
| 15 workers, unpinned | 86,530 | 0.415 | 0 |
| 8, 4, 1 workers, pinned | 86,530 / 98,179 / 200,292 | 3.15 / 3.41 / 2.88 | 8 / 10 / 33 |

Every overrun on siddh was a single stall of 2–3 ms, after which the next ticks catch up at about
1 ms each. They happened only with the executor pinned, mostly while a decision was running.

**Predictions vs. results.** Declared in the bench before its first run:

| Prediction | Result |
|---|---|
| P1: with 15 workers, no plan is late, the median decision is under 50 ms, and every one is under the lead | Held |
| P2: alone and with 15 workers, tick lateness p99 is under 0.1 ms, max under 1 ms, no overrun | Held alone. **Failed with 15 pinned workers.** |
| P3: one worker is late and does not reach the goal | Held |

**A diagnostic, declared after P2 failed (P4).** The hypothesis was that the process's own
unpinned threads (the planner, and the caller draining the logs) ran on the executor's CPU. So P4
reserved that CPU for the executor, keeping every other thread of the process off it, and
predicted no overrun.

**P4 failed.** The raw data are in
[results/mpc_timing_siddh_reserved.json](../results/mpc_timing_siddh_reserved.json), commit
5838a61:

| Case | Overruns |
|---|---|
| 15 workers, reserved | 10 of 86,530, max 3.49 ms |
| 15 workers, as before | 15 |
| 1 worker, reserved | 29 |
| 1 worker, as before | 24 |

So the stalls come from outside the process. siddh is a shared desktop host:
- it has no isolated CPUs;
- other users' processes may run on every CPU;
- it does not allow real-time priority (`ulimit -r` is 0).

Which task takes CPU 63 was not traced. A real-time control loop, as libfranka's, runs at
real-time priority on a CPU kept free of other work. These numbers do not show how SphereMpc's
executor would behave there.

Decision latency on this host is unaffected by any of this: the reserved runs' decisions match the
first run's (15 workers: median 36.8 ms, max 44.2).

## How the scene was chosen

`tools/sphere_sweep.py` runs the first decision across:
- 7 reach headings (30°–120°);
- 4 speeds (0.04–0.12 m/s);
- 4 stiffnesses (100–400 N/m).

It counts each candidate's behavior. A configuration qualifies when at least one candidate ends
in the reflex, one slides and one clears. **70 of 112 qualify.** The qualifying region holds every
heading at 0.08 m/s or faster and 200 N/m or stiffer:
- **0.04 m/s:** no candidate reaches the sphere within the 3.5 s horizon;
- **100 N/m:** the direct reach rarely builds up enough force to trip the reflex.

The demo uses heading 90°, 0.10 m/s and 300 N/m. All six of its neighbors in the sweep qualify
too.

| Stiffness (N/m), at 90° and 0.10 m/s | Reflex | Slide | Touch | Clear | Selected at the first decision |
|---|---|---|---|---|---|
| 100 | 0 | 8 | 2 | 5 | slide, +6 cm |
| 200 | 3 | 8 | 0 | 4 | slide, +6 cm |
| 300 (the demo) | 5 | 6 | 0 | 4 | slide, +6 cm |
| 400 | 6 | 5 | 0 | 4 | slide, +9 cm |

Stiffer gains turn more of the direct reaches into reflex stops. At 400 N/m the first decision
selects a wider slide. The sweep first ran on #38's stop-time loop; it now runs `SphereMpc`'s
first decision, which branches from the same state, and gives the same counts.

## History: the stop-time loop (#38)

#38's demo (commit 39ddc32) stopped simulated time at each decision: it rolled out the candidates
from the current state, executed the winner's first 0.5 s standalone from the same checkpoint,
and decided again. On Linux x86-64 (siddh, `runs/20261210T224200Z-sphere-demo`) it reached the
goal after 11 decisions, every executed prefix equal to its scored trace bitwise. Its batch of
15 rollouts over the 3.5 s horizon took a median 36.7 ms (p95 39.1 ms, 110 decisions, one process
on 15 workers). `SphereMpc` replaced it: on a robot, time does not stop while the planner works.

## The FR3

`--robot fr3` runs the same scene, candidates, scoring rule and gains with the packaged FR3. None
of them was retuned for it: the sweep that chose them ran on the Panda. The original FR3 run before 0.4 met
every exit condition above:
- it reaches the goal (10.0 mm) at tick 9294, against the Panda's 8654;
- 59 decisions, 58 switched and none late;
- every executed tick equals its scored trace bitwise, 21 plans of them in contact;
- a reflex stop, a slide and a clear among the candidates at decisions 1–10.

The route differs. Like the Panda, the FR3 first slides over the sphere. It slides longer, keeps
touching it around decisions 34–39, then clears it on the far side. The examples workflow runs it
on both runners. The Panda's run is unchanged by `--robot`: the same output, log and traces,
bitwise.

## The viewer and the clip

`examples/mpc_sphere_view.py` draws only from a run's log and traces. Given runs of both robots
(by default it makes them), its Robot control switches between them: the other arm is hidden and
the chosen robot's run plays from its start. It simulates nothing, and
rendering is never inside the planning. The solid arm moves at the run's own ticks (`--speed`
scales them). When a decision's plan is delivered, the view shows its scored futures:
- every scored future as a thin trail of the tool's realized path, colored and labelled by
  behavior;
- markers where a contact began or where a reach stopped;
- translucent arms for one candidate of each behavior;
- the selected future, drawn thick in green, and a black dot where it was predicted to start,
  until it switches.

The next decision's futures replace them when it is delivered. The heads-up line names the
decision, its snapshot and delivery ticks, its outcome, and the plan being executed.

`tools/record_mpc_clip.py` records the README clip from a saved run (an FR3 run's as
`mpc_sphere_fr3.webp` and `.jpg`). [docs/assets/mpc_sphere_fr3.webp](assets/mpc_sphere_fr3.webp) is the FR3 run
above, recorded this way. It steps the viewer one
frame at a time, screenshots each frame in headless Chrome, and encodes the frames with their
intended durations. The clip therefore does not depend on how fast the recording machine runs.
