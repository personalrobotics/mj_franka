# MPC around a sphere (#38)

**Simulation only. Physical evidence: none (#7).**

A Panda reaches toward a goal on the far side of a fixed sphere. At every decision it simulates
15 possible futures from the same state, all in one batched native call, and scores what
actually happened in each. Some press into the sphere until the collision reflex stops them;
some touch it and slide around; some clear it. The arm executes the first half second of the best
one, then decides again.

![The Panda's tool-path ghosts fan out around a sphere; one reach stops against it, one slides around it, one clears it; the arm follows the selected one.](https://raw.githubusercontent.com/personalrobotics/mj_franka/main/docs/assets/mpc_sphere.webp)

The ghosts and trails are the scored futures of each decision, drawn from their simulated traces.
The solid arm is what was executed.

## Run it

From a checkout, with the package installed ([README](../README.md#install)):

```bash
python examples/mpc_sphere.py                    # headless: one line per decision
python examples/mpc_sphere.py --out run.json     # also the log (run.json) and traces (run.npz)
python examples/mpc_sphere.py --stiffness 400    # the same scene with stiffer gains

pip install "mj-franka[viewer]"  # ssmjviser, Python 3.11+
python examples/mpc_sphere_view.py               # runs the demo, then serves it in the browser
```

The headless run exits 1 unless:
- it reaches the goal;
- every executed prefix replays bitwise;
- at least one executed prefix is in contact;
- some decision shows a reflex stop, a slide and a clear among its candidates.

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
  around it.
- **Controller:** `CartesianImpedance` ([impedance.md](impedance.md)), one setting for every
  candidate and for execution:
  - stiffness 300 N/m translational and 10 N·m/rad rotational, damping 2√k;
  - libfranka's filter and torque rate limiter on (its defaults);
  - the Panda's collision reflex at 20 N, 20 N·m.
- **Start:** from the home keyframe, the reference moves to the start (1.5 s) and holds for
  2 s. That state is the first checkpoint.

## Each decision

1. **Candidates.** 15 tool-reference arcs run from the current reference to the goal at
   0.10 m/s, bulging sideways at their middle by 0, ±3, ±6, ±9, ±12, ±16, ±20 and ±25 cm, then
   holding at the goal. The tool's orientation is held.
2. **One batch.** `ImpedancePool.rollout` runs all 15 from the same checkpoint (the whole
   simulator and controller state) for a 3.5 s horizon at the 1 ms timestep, with their traces.
   Each candidate computes its own feedback from its own state, so each meets the sphere in its
   own way.
3. **Behavior,** read from each trace:
   - **stop:** the control ended. In every run so far, the cause was the collision reflex.
   - **slide:** a contact episode of at least 300 ms during which the tool advanced at least
     3 cm along the reach. Contacts with gaps under 50 ms count as one episode: the soft contact
     flickers.
   - **touch:** contact that is not a slide.
   - **clear:** no contact over the horizon.
4. **Score,** on the realized states (lower is better):
   - **goal:** the tool's distance to the goal at the horizon's end, per 0.1 m;
   - **contact:** 0.05 × the mean estimated external force, per N;
   - **motion:** the tool's path length over the horizon, per m.

   A stop is rejected whatever its score, and so is a stall: a candidate that ends less than
   2 cm closer to the goal while still outside the goal tolerance. Light contact therefore
   competes with the detour on score alone.
5. **Execute.** The arm runs the winner's first 0.5 s (500 periods), standalone, from the same
   checkpoint. Every executed period (time, joints, tool position and the reflex's load) must
   equal the scored trace bitwise. The state it ends in is the next checkpoint.
6. **Repeat** until the tool is within 10 mm of the goal.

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
selects a wider slide.

## The frozen run

`examples/mpc_sphere.py` at its defaults, on Linux x86-64 (siddh, 39ddc32,
`runs/20261210T224200Z-sphere-demo`):
- it reaches the goal within 10 mm after 11 decisions;
- every executed prefix replays bitwise, including 5 in contact;
- decisions 0–2 each show a reflex stop, a slide and a clear.

| Decision | Candidates | Selected | Executed periods in contact (of 500) |
|---|---|---|---|
| 0 | 5 stop, 6 slide, 4 clear | slide, +6 cm | 0 |
| 1 | 5 stop, 6 slide, 1 touch, 3 clear | slide, +6 cm | 0 |
| 2 | 5 stop, 8 slide, 1 touch, 1 clear | slide, +6 cm | 0 |
| 3 | 5 stop, 9 slide, 1 touch | slide, +3 cm | 325 |
| 4 | 7 stop, 8 slide | slide, +6 cm | 486 |
| 5 | 4 stop, 11 slide | slide, 0 | 494 |
| 6 | 1 stop, 14 slide | slide, 0 | 298 |
| 7 | 3 slide, 12 touch | touch, 0 | 2 |
| 8–10 | 15 clear | clear, 0 | 0 |

The arm reaches the sphere at decision 3, slides over it for about 2 s, and comes off it at
decision 7. Ten runs in sequence repeat every decision and every trace exactly (the planning times
aside). On macOS arm64, the same commit makes the same selection, behaviors and stop periods at
every decision. Its numbers differ by rounding: scores by at most 2.0e-11, and executed tool
positions by at most 1.1e-12 m. The sweep's counts are identical on both platforms.

## Planning time

Batch size 15 and horizon 3500 periods (3.5 s) at a 1 ms timestep give 52,500 physics steps a
decision. The executed prefix is 500 periods. Planning time is the wall time of the
`ImpedancePool.rollout` call: its native rollouts and the traces they record, for 15 workers.
Scoring and rendering are outside it.

| Host | Decisions | Median | p95 | Range |
|---|---|---|---|---|
| siddh (Linux x86-64, 64 cores), one process on CPUs 0–15, load average 0.03 at the start | 110 (10 runs) | 36.7 ms | 39.1 ms | 32.3–41.0 ms |

Timing results belong to the host that measured them. The clip's on-screen times come from the
first of these runs.

## Planning while the arm moves

Above, simulated time stops while the candidates roll out. On a robot it does not: the arm
keeps executing its committed targets, and may touch the sphere, while the planner works.
`SphereMpc` ([mpc.hpp](../include/mj_franka/mpc.hpp), #52; C++ for now) runs the same reach,
candidates and scoring with two native threads, replanning continuously:

- **The executor** steps its own simulated arm (`CartesianImpedance` on its own `mjData`) every
  1 ms tick, applying one committed target per tick.
- **The planner** works on one decision at a time. At a snapshot tick k it takes the executor's
  checkpoint and the committed targets over [k, T), where T = k + `lead` (100 ticks). It runs
  those targets once, in private, to predict the state at T, branches every candidate there and
  scores it. It then delivers the winner's whole scored horizon (3500 targets), to start at T.
- **The next snapshot** is taken at the tick the previous decision is resolved: when its plan
  switches, or is refused. The first is taken `lead` ticks before the approach to the start ends.
  There is no replanning period to choose: the arm replans as fast as the lead allows.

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
declared delay in ticks after its snapshot. There, the executor waits at the delivery tick until
the planner has actually finished, so a run does not depend on the host's speed.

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

## The viewer and the clip

`examples/mpc_sphere_view.py` draws only from a run's log and traces. It simulates nothing, and
rendering is never inside the planning time. The solid arm moves in real time without pausing.
While it executes each decision's prefix, the view shows that decision's scored futures:
- every scored future as a thin trail of the tool's realized path, colored and labelled by
  behavior;
- markers where a contact began or where a reach stopped;
- translucent arms for one candidate of each behavior;
- the selected future, drawn thick in green.

When the prefix ends, the next decision's futures replace them.

`tools/record_mpc_clip.py` records the README clip. It steps the viewer one frame at a time,
screenshots each frame in headless Chrome, and encodes the frames with their intended durations.
The clip therefore does not depend on how fast the recording machine runs.
