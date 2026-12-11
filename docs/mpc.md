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

From a checkout, with the package installed ([README](../README.md#install)):

```bash
python examples/mpc_sphere.py                    # headless: one line per decision
python examples/mpc_sphere.py --out run.json     # also the log (run.json) and traces (run.npz)
python examples/mpc_sphere.py --stiffness 400    # the same scene with stiffer gains
python examples/mpc_sphere.py --w-contact 0.5    # contact costs ten times more
python examples/mpc_sphere.py --realtime         # the planner's time is the host's

pip install "mj-franka[viewer]"  # ssmjviser, Python 3.11+
python examples/mpc_sphere_view.py               # runs the demo, then serves it in the browser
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

- **Robot:** the packaged Panda, unchanged. The packaged model has collision geometry only. For
  display, the viewer fetches MuJoCo Menagerie's Panda with its visual meshes once (about 33 MB,
  at the commit and digest the packaged model was derived from) and caches it in
  `~/.cache/mj_franka`. It has the packaged model's bodies and joints, and simulates nothing.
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

[examples/downstream/mpc_handoff.cpp](../examples/downstream/mpc_handoff.cpp) checks these rules
on the deterministic clock and writes a JSON log. CI runs it, and two runs on one host give the
same log byte for byte:

```sh
mpc_handoff --out mpc-handoff.json        # exits 1 on a failed check
mpc_handoff --realtime                    # also the nominal run on the wall clock (1 ms ticks)
```

| Run | What it shows (macOS arm64 and Linux x86-64) |
|---|---|
| nominal | Every decision on time (40 ticks): a new plan every 100 ticks, 52 switches, every prediction exact. Contact begins between a snapshot and its handoff twice, and is predicted. Reaches the goal at tick 8653. |
| schedule | Decisions on time, exactly at T, one tick late, then three plans late by 1200 ticks each. Each switches exactly at T, or never. A republished older plan is refused as stale. The plan that last switched runs out of targets after its 3500 and its last target is held for 200 ticks, until the next plan switches. Reaches the goal. |
| stale | The baseline that branches from the snapshot's state as if it were T's: its largest state error at T is 0.043 rad and 0.18 rad/s. It also reaches the goal here. |
| perturbed | A 20 N push on the executor's link7 alone, between a snapshot and its handoff: that plan is refused as invalid, and the next decision, snapshotted at that tick, switches. |

In every run, the executor thread allocated nothing.

The nominal run, as `examples/mpc_sphere.py` prints it: decisions 1–11 each show a reflex stop, a
slide and a clear among their candidates, and select a slide 6 cm wide of the sphere. The arm
reaches the sphere and slides over it; 20 of the 52 switched plans execute ticks in contact. It
reaches the goal within 10 mm at tick 8653 (8.65 s), 5.15 s after the first handoff. At 400 N/m
the first decision selects a slide 9 cm wide; with `--w-contact 0.5`, a 16 cm detour.

## Checked from Python

[tests/test_mpc.py](../tests/test_mpc.py) runs on the installed wheel in CI, after the C++
example. Its tolerances were declared before its first run:

| Check | Declared | macOS arm64 / Linux x86-64 (CI) |
|---|---|---|
| Candidates | the native targets equal the reference's for the start and every decision's reference: positions within 1e-12 m, orientations bitwise | 54 references, within 1.8e-15 m, bitwise (both) |
| Judge | on every candidate's recorded trace in the nominal run, the reference gives the same behavior, rejection and winner; scores within 1e-9 | 53 × 15 candidates, 0 differences, scores within 2.2e-15 / 2.7e-15 |
| Parity | nominal, schedule, stale and perturbed from Python equal the C++ example's log: status, ticks, the tick digest, events and decisions | all four equal, bitwise (each platform against its own C++ build; the digests differ across platforms) |
| GIL | real-time clock, lead 500: while Python holds the GIL for 1 s, the executor keeps ticking (no gap over 50 ms), a decision completes and a plan switches; a Python thread stalls at least 0.9 s | largest gap 11.6 ms / 3.7 ms; 2 decisions and 2 switches; the Python thread stalled 1.0 s (both) |
| Late | real-time clock, lead 500: a decision delayed 700 ms is refused as late, the committed targets continue through its handoff, and the next decision switches | as declared (both) |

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

## The viewer and the clip

`examples/mpc_sphere_view.py` draws only from a run's log and traces. It simulates nothing, and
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

`tools/record_mpc_clip.py` records the README clip from a saved run. It steps the viewer one
frame at a time, screenshots each frame in headless Chrome, and encodes the frames with their
intended durations. The clip therefore does not depend on how fast the recording machine runs.
