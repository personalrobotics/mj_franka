# Hold a force while sliding along a sprung plate (#104)

**Kind of evidence: simulation only, on the installed package.** This is the second application
of #104 and example 2 of the asynchronous MPC design ([async_mpc.md](async_mpc.md#2-contact-rich-manipulation-hold-a-force-while-sliding-along-a-sprung-plate)):
a new scene, candidate family, objective and termination rule, with the collision reflex
enabled on both arms. No hardware and no assembly code are involved.

This page has two parts. The first, below, runs the task on the batch API that `main` already
offers (#99–#101): `make_pool`, `pool.rollout` with `trace=`, `terminate=` and `children=`,
`RolloutBatch.select`. Its planner is synchronous: it plans from the state the arm is in, then
executes. The second part ("Through the executor", from C++ and from Python) drives the same
task through #102's executor (`Mpc`), which plans from the state predicted at the handoff while
the arm keeps moving.

```sh
python examples/plate_slide.py                 # the Panda
python examples/plate_slide.py --robot fr3     # the FR3
python examples/plate_slide.py --out run.json  # also every decision, as JSON
```

Each step of the README's "How it works" appears here, on a task of its own:

| README figure | In this task |
|---|---|
| [1. Propose motions](../README.md#1-propose-motions) | 31 height changes along the slide, as Cartesian impedance targets |
| [2. Simulate many futures](../README.md#2-simulate-many-futures) | every candidate branches from one checkpoint taken in contact, and runs its own reflex |
| [3. Evaluate and select](../README.md#3-evaluate-and-select) | the RMS force error, and `select` among the complete candidates |
| [4. Execute and observe](../README.md#4-execute-and-observe) | 50 periods of the winner, then plan again from the state they reached; through `Mpc`, the switch at T |

## The task

A tool presses on a plate and slides 15 cm along it, holding a 10 N vertical contact force.

### The scene

`scene()` builds it with MuJoCo's `MjSpec` on the packaged model (`mj_franka.models.spec`):

| Part | What it is |
|---|---|
| The arm | the packaged Panda or FR3 with its hand, unchanged |
| The tool | a 1 cm sphere on its own massless body on `link7`, 3 cm below the hand's end effector (the flange, 0.107 m, then the hand's 0.1034 m). The controller's end effector is the sphere's center (`NE_T_EE`). It collides only with the plate |
| The plate | a 50 × 30 × 2 cm box of 2 kg, its surface 3 cm below the tool at home, from 15 cm behind the tool to 35 cm ahead of it |
| Its tilt | 5° about y, through the point under the tool at home: the surface rises 1.3 cm along the slide |
| Its spring | a slide joint along world x (horizontal), 2000 N/m and 40 N·s/m, at rest at the home keyframe |
| The contact | #29's ([impedance.md](impedance.md)): frictionless (`condim` 1), with the packaged arm's `solref` and `solimp` |

The planner is told neither the tilt nor the spring. The tilted surface pushes the plate along
its spring by the contact force's horizontal component, about 0.9 N at 10 N, or 0.44 mm of
spring; the plate moves whenever the force does.

**Why frictionless.** With friction (`condim` 3, μ = 0.2), the tool chattered once it slid:
contact made and broke every few physics steps, at micrometres of travel, with per-step forces
from 0 to 65 N about a 10 N mean. The reflex checks every physics step, so every candidate tripped
it within 0.3 s, whatever its depth. The chatter persisted with μ = 0.05 (29 N peaks), a softer
`solref` of 0.02 s (19 N), the default `impratio`, and box or cylinder tools; it vanished without
friction. These were exploratory runs, not recorded results. #29's contact is frictionless too.

### The controller and the reflex

- **Control:** `CartesianImpedance` with #29's gains: 600, 600 and 150 N/m along x, y and z of the
  base frame, 10 N·m/rad, D = 2√K, libfranka's filter and limiter on (the defaults).
- **The reflex is the configured profile's, enabled:** `mf.models.config(robot)`, 20 N or N·m on
  every channel of the external load, checked every physics step, in the executed run and in
  every candidate.
- **Switching arms:** the profile's name is the only change. `--robot fr3` passes `"fr3"` to
  `mf.models.load`, `mf.models.spec` and `mf.models.config`; nothing else in the program names
  an arm. The scene is placed from the arm's own home pose.

### Reaching contact: #29's approach and press

The arm reaches the plate with the protocol that #29 found to succeed with the reflex on
([impedance.md](impedance.md), item 4): a sin² approach over 1 s to 5 mm above the touching
height, a 3 s settle, then a press at 2 mm/s to WANT / K_z = 6.7 cm past touching, the depth the
controller's z stiffness predicts for 10 N. #29's faster ramp met the plate at 6 cm/s or more and
tripped the reflex on impact; at 2 mm/s first contact was 6.7 N there.

### The planner

Every 50 ms, from the arm's current state, in contact:

| Step | Here |
|---|---|
| Branch | `parent = control.capture(data)`: the running control in contact |
| Candidates | 31 plans of 0.5 s: each continues the slide at 5 cm/s along x (its speed ramps up over the first 0.2 s of the run), and moves the target's height from the last target by its own Δ, from 6 cm up to 9 cm down in 5 mm steps, with a smoothstep over 0.2 s |
| Robot termination | the reflex: a candidate that presses past about 20 N stops `reflex` |
| Application termination | `mf.stop_on_contact(model, ["link5", "link6", "hand", "left_finger", "right_finger"], "plate", reason=2)`: anything but the tool touching the plate stops the candidate `judge` |
| Objective | `force_error(batch)`: the RMS of F_z − 10 N over each candidate's valid periods, where F_z is the reflex's wrench estimate along +z, `batch.series("load")[..., 9]` (#29 checked it against the plate's contact force) |
| Selection | `batch.select(scores)`: the lowest error among `complete` candidates; reflex and judge stops are never selected |
| Execution | the winner's first 50 periods, on the arm's own control: `control.run(data, plan[:50])` |
| Feedback | the next decision branches from the state those 50 periods reached |
| No eligible candidate | the plan executing continues: its next 50 periods. Plans are 500 periods, so nine refusals in a row are covered |

**The run's termination rule:** the run ends at the first decision boundary after the tool's
center passes 15 cm along x from home, or after 100 decisions (5 s), whichever is first.

**The all-rejected decision.** Decision 20 replaces the family with 11 candidates from 10 to
15 cm down. Each passes 20 N within its blend, so each should end in the reflex.

**The open-loop comparison.** From the same pressed state, the same slide at the pressed depth,
without replanning, for as many periods as the planned run executed. It shows what the planner
corrects.

## Measures, declared before results were recorded

These are fixed in the commit that adds this page and the program, before the run whose results
are recorded below. The thresholds were chosen after exploratory runs of the scene during its
design (the friction runs above, and runs to check the press and the slide on both arms); those
runs are not recorded results.

**Force measures,** each over the executed slide, every period from the first decision's first
period to the last:
- the RMS of |F_z − 10 N|, and its maximum;
- the same over the slide after its first 500 periods (settled);
- the least F_z;
- the peak reflex use (the largest |load| over its threshold) over the press and the slide;
- reported, not judged: the press's first contact time and force, and its final force.

**Success checks,** on each arm. The program exits 1 if any fails:

| Check | Passes when |
|---|---|
| `press` | the press ends running, with peak reflex use below 1 |
| `ends` | the run ends by its termination rule: the tool past 15 cm, the control still running |
| `contact` | F_z ≥ 5 N at every executed slide period: the tool never leaves the plate |
| `force` | RMS error ≤ 0.5 N over the slide, and maximum error ≤ 1.0 N after its first 500 periods |
| `reflex_on` | peak reflex use below 1 over the press and the slide: the reflex never stops the arm |
| `reflex_prunes` | at every default decision, at least one candidate ends in the reflex: the reflex acts on candidates in contact |
| `replayed` | at every decision, the executed periods equal the executing plan's rollout bitwise, q and load: the selected prefix, and after the refusal, the committed continuation |
| `beats_open_loop` | the planned RMS error is below the open loop's |

**Refusal checks:**

| Check | Passes when |
|---|---|
| `refusal` | at decision 20 every candidate ends in the reflex, `select` returns None, and the arm executes the previous plan's periods 50–100 |
| `refused_once` | decision 20 is the only decision with no eligible candidate |

Reported, not judged: the number of candidates stopped by the reflex at each decision, and by the
forbidden-contact callback over the run.

**Determinism.** The `--out` report is written twice per arm in CI and compared byte for byte.

## Run 1 and its amendment

**Run 1** (79fe78e, macOS arm64, MuJoCo 3.14.0): every declared check passed on both arms, and the
two reports per arm were byte-identical. Its decision records showed the plate's spring at
−0.855 mm at every decision. The slide joint's axis had been given in the plate's tilted frame
as (1, 0, 0), so the plate slid along its own surface: gravity held it 0.855 mm downhill
(2 kg × 9.81 m/s² × sin 5° / 2000 N/m), and a frictionless contact's force, normal to that
surface, has no component along it. The spring took no part in the task, contrary to the scene
declared above.

**Amendment** (before run 2): the joint's axis is world x, as declared, written in the plate's
frame as (cos 5°, 0, −sin 5°). Nothing else changed: the task, the planner, the measures and
their thresholds are as declared.

## Results

**Run 2** (fcec0bc, macOS arm64, MuJoCo 3.14.0, from a wheel built at the declaration's library
code, in a fresh venv outside the checkout). Every check passes on both arms. Each arm's report
was written twice, and the two copies are byte-identical. With 3 workers instead of 8 the Panda's
report is identical too.

| | Panda | FR3 |
|---|---|---|
| Press: first contact | 6.637 s, 5.72 N | 15.078 s, 9.54 N |
| Press: final force, peak reflex use | 9.98 N, 0.499 | 9.68 N, 0.484 |
| Slide: decisions, periods, end | 66, 3300, 15.11 cm, running | 71, 3550, 15.07 cm, running |
| **Force error, RMS / max** | **0.203 / 0.354 N** | **0.334 / 1.756 N** |
| Force error after 500 periods, RMS / max | 0.202 / 0.354 N | 0.124 / 0.276 N |
| Least force | 9.65 N | 8.24 N |
| Peak reflex use, press and slide | 0.517 | 0.514 |
| Candidates stopped by the reflex, per default decision | 5–7 of 31 | 6–7 of 31 |
| Candidates stopped by the forbidden contact | 0 | 0 |
| Decisions refused | 20 only: 11 of 11 reflex, the plan's periods 50–100 executed | the same |
| Executed periods equal to the plan's rollout, bitwise | every decision | every decision |
| The plate's spring at the decisions | 0.422–0.452 mm | 0.357–0.449 mm |
| Open loop: force error, RMS / max | 1.688 / 3.361 N | 3.495 / 5.284 N |

- **The surface rises under the slide.** At the pressed depth, the open loop's force grows to
  13.4 N on the Panda and 15.3 N on the FR3. The planner holds it by raising the target. The
  winners on the Panda are Δ = 0 (33 decisions) and −5 mm (32). On the FR3 they are −5 mm (43),
  0 (24), +5 mm (2) and −10 mm (1).
- **The reflex removes candidates in contact at every decision.** The shallowest that trips it is
  6 to 7 cm deeper than the last target, about 20 N. None is ever selected.
- **The FR3 differs where its joint friction acts.** The packaged FR3 has Menagerie's identified
  joint friction ([fr3.md](fr3.md)); the Panda has none. At 150 N/m its tool lags the approach,
  so it meets the plate 8.4 s after the Panda does, about 1.7 cm further into the 2 mm/s press.
  The first contact step carries 9.5 N, below the 20 N reflex. As the slide starts, the force
  dips to 8.24 N (period 204, decision 4). That transient is the run's maximum error. After 500
  periods the FR3 holds the force more closely than the Panda, whose largest error, 0.35 N, comes
  at the end of the slide.
- **The same program runs both arms.** Nothing was retuned between them.

Reproduce: `python examples/plate_slide.py --robot panda --out a.json` twice, then `cmp`. The JSON
holds every decision: its candidates' statuses, the winner, its height change and score, the
shallowest reflex stop, the plate's spring, and whether the executed periods replayed the plan.

## Through the executor, from C++

[examples/downstream/plate_mpc.cpp](../examples/downstream/plate_mpc.cpp) runs the same task
through #102's `Mpc<CartesianImpedance>` ([async_mpc.md](async_mpc.md)), on a planning thread of
its own. It uses the installed package's public headers only, and is built with its CMake package
(`find_package(mj_franka)`), from the wheel or from an install:

```sh
cmake -S examples/downstream -B build \
  -DCMAKE_PREFIX_PATH="$(python -c 'import mj_franka; print(mj_franka.get_cmake_dir())')"
cmake --build build --target plate_mpc
build/plate_mpc --robot panda --out panda.json
build/plate_mpc --robot fr3 --out fr3.json
```

**What differs from the batch-API program.** The scene, the press, the candidate family, the
objective and the rollout termination are the same, written in C++ (`scene()`, `candidates()`,
the planner thread), with fused multiply-add off so that the targets round as NumPy's do. The
planner no longer plans from the state the arm is in:

| | Batch API ([plate_slide.py](../examples/plate_slide.py)) | Executor (plate_mpc.cpp) |
|---|---|---|
| Where candidates branch | the state now, while the arm waits | `request.predicted`: the state the library predicts at T = k + 50, while the arm keeps executing its committed commands |
| Their first target | continues the last executed target | continues the last committed target, `request.committed`'s row 49 |
| Execution | the program runs 50 periods of the winner | the executor switches to the winner at T, if it arrived by T and the arm's q, dq and contact at T equal the prediction bitwise (the default `HandoffCheck`) |
| Cadence | every 50 periods | `period` 50, `lead` 50: each plan runs 50 periods before the next one switches |
| No eligible candidate | the plan executing continues | `decline`: the committed commands continue, and the event is `no_winner` |
| A late answer | not possible | decision 10 is delivered at T + 1 on the deterministic clock: `late`, and the committed commands continue |
| The first commands | none: the program plans at once | the slide's first 100 periods at the pressed depth |
| The end | the tool past 15 cm | `max_ticks` 4000, until #102's executor `Terminate` (PR 5) can end it at the slide's end; the measures stop at the first tick past 15 cm |

The run uses the deterministic clock (`MpcClock::kDeterministic`), with a declared planning delay
of one tick per decision (decision 10: 51 ticks), so that it is the same on any host.

### Its measures, declared before its results

The checks were written into the program before its first run, with the batch API's thresholds,
unchanged. Over the executed ticks from the executor's start to the first tick at which the tool is past
15 cm, from the tick log's rows (`Mpc::ticks(&rows)`: the control's trace row after each tick),
with F_z its `load` column along +z:

| Check | Passes when |
|---|---|
| `press` | the press ends running, with peak reflex use below 1 |
| `ends` | the run ends `exhausted` at its 4000 ticks, its final result `complete` (no reflex, no fault), and the tool passed 15 cm before then |
| `contact` | F_z ≥ 5 N at every measured tick |
| `force` | RMS error ≤ 0.5 N over the measured ticks, and maximum error ≤ 1.0 N after the first 500 |
| `reflex_prunes` | at every default decision, at least one candidate ends in the reflex |
| `replayed` | every tick that executed a submitted plan has the tick log row of that plan's rollout at the same index, bitwise: the prediction is exact and the executed prefix is the one scored |
| `handoffs` | no `invalid` or `stale` event; decision 10 is `late`; every other submitted plan `switched` at its T, except, at most, the last, which may be `cancelled` when the run ends with it pending |
| `refusal` | decision 20's 11 candidates all end in the reflex, the planner declines, and the event is `no_winner` |

The report holds no wall time. CI writes it twice per arm and compares the copies byte for byte.

### Its results

716320a, with the largest error's tick added to the report and the approach rounded as NumPy
rounds it, macOS arm64, MuJoCo 3.14.0, built against the wheel's CMake package (`get_cmake_dir()`),
from a directory outside the checkout. Every check passes on both arms, and each arm's report is
byte-identical across two runs.

| | Panda | FR3 |
|---|---|---|
| Press: first contact, final force | 6.637 s, 9.98 N | 15.078 s, 9.68 N |
| Run | `exhausted` at 4000 ticks, final result `complete`; the tool past 15 cm at tick 3274 | the same; past 15 cm at tick 3536 |
| **Force error to that tick, RMS / max (at tick)** | **0.196 / 0.351 N (3251)** | **0.371 / 1.991 N (203)** |
| Max after 500 ticks; least force | 0.351 N; 9.65 N | 0.197 N; 8.01 N |
| Decisions | 79: 76 `switched`, decision 10 `late`, decision 20 `no_winner`, the last `cancelled` at the end | the same |
| Candidates stopped by the reflex, per default decision | 5–8 of 31 | 6–7 of 31 |
| Every executed tick of a submitted plan equals its rollout's row | bitwise | bitwise |

- **Every on-time handoff switched with the default check,** exact q, dq and contact: the state
  predicted at T is the state the executor reached, in contact with a moving plate.
- **The late decision.** Decision 10 observed at tick 500 and answered at 551, one tick after its
  T = 550. The executor discarded it, and the arm continued decision 9's plan, its index running
  past 50. Decision 11 then observed at 551 and switched at 601.
- **The all-rejected batch.** At decision 20 all 11 candidates ended in the reflex. The planner
  declined, the arm continued decision 19's plan, and decision 21 switched at 1101.
- **The FR3's largest error,** at tick 203, is the dip as its arm starts to slide, which the
  batch-API run shows at period 204.
- **Against the batch-API program.** The scene and the press are the same bitwise: the press's
  first-contact and final forces equal plate_slide.py's. The slides differ as their planners do,
  with RMS errors of 0.196 and 0.203 N on the Panda, and 0.371 and 0.334 N on the FR3.

## Through the executor, from Python

[examples/plate_mpc.py](../examples/plate_mpc.py) is the C++ consumer's run in Python, through
`mf.Mpc` with `planner=`: the executor is the same native one, and the planner is a Python
function called on the executor's planning thread. It imports only the installed package and
`mj_franka.examples.plate`:

```sh
python examples/plate_mpc.py --robot panda --out panda.json
python examples/plate_mpc.py --robot fr3 --cpp fr3-cpp.json   # also compare with plate_mpc.cpp's report
```

| | C++ (plate_mpc.cpp) | Python (plate_mpc.py) |
|---|---|---|
| The planner | a thread of the program's: `next_request`, `submit`, `decline` | `plan(request)`, passed as `planner=`: returns the winner's targets, or `None` to decline |
| Times | ticks: `lead` 50, `period` 50, delay 1 tick (decision 10: 51) | seconds: `lead` 0.05, `period` 0.05, `delay` 0.001 s (decision 10: 0.051 s) |
| Where candidates branch | `request.predicted` | `request.checkpoint` |
| The tick log | `ticks(&rows)` | `ticks()["row"]`, with the pool's `trace=True` columns (`Mpc.trace_columns`) |

Everything else (the clock, the initial commands, `max_ticks`, the candidates, objective and
selection) is the C++ consumer's.

### Its measures, declared before its results

The C++ consumer's eight checks, with the same definitions and thresholds, and one more:

| Check | Passes when |
|---|---|
| `same_as_cpp` | (with `--cpp`) the C++ consumer's report for the same arm has the same events, run status, ticks and end tick, press, force maximum, settled maximum and least force, and the same decisions (tick, handoff, family, event, winner, its height change, candidate statuses), bitwise; the RMS error and each winner's score, which the two programs sum in different orders, agree to 1e-12 |

CI runs it twice per arm, with 8 and 3 rollout workers, against the previous step's C++ report,
and compares the two copies byte for byte.

### Its results

f9e359f, merged with `main` after #183 (d86dcfa), macOS arm64, MuJoCo 3.14.0, from a wheel built
at that commit and installed in a fresh environment, run from a directory outside the checkout.
Every check passes on both arms, `same_as_cpp` included, and each arm's report is byte-identical
across its two runs (8 and 3 rollout workers).

| | Panda | FR3 |
|---|---|---|
| Run | `exhausted` at 4000 ticks; the tool past 15 cm at tick 3274 | the same; past 15 cm at tick 3536 |
| **Force error to that tick, RMS / max (at tick)** | **0.196 / 0.351 N (3251)** | **0.371 / 1.991 N (203)** |
| Decisions | 79: 76 `switched`, decision 10 `late`, decision 20 `no_winner`, the last `cancelled` | the same |
| Against plate_mpc.cpp's report | the same run: equal bitwise where compared; RMS and scores within 1e-12 | the same |

- **A Python planner on the native executor reproduces the C++ consumer's run:** the same
  winners at every decision, the same handoffs and the same executed ticks, from a function
  `plan(request)` of NumPy over `RolloutBatch`.

## Where you customize the task, and when you need C++

Everything above is Python over the installed package. The task's functions live in
`mj_franka.examples.plate` ([plate.py](../python/mj_franka/examples/plate.py), shipped in the wheel
as illustrative code outside the public API), which both Python programs import; copy it to change
them:

| You change | Where | Compiled? |
|---|---|---|
| The scene | `scene()`: any `MjSpec` edit of the packaged model | no |
| The controller and its gains | `config()`; any control `make_pool` accepts | no |
| The candidate family | `candidates()`: any array of targets | no |
| The objective | `force_error()`: NumPy over `RolloutBatch` | no |
| Which statuses may win | `batch.select(scores, accept=...)` | no |
| Stopping a candidate on contact or in a region | `mf.stop_on_contact`, `mf.stop_in_region` | no: built in |
| Stopping a candidate on any other condition, during its rollout | a C++ `Terminate` ([futures.md](futures.md#4-can-i-define-my-own-termination-conditions)) | yes |

The reflex itself, and every check the control applies, run in C++ in every candidate without any
code from you ([futures.md](futures.md#3-what-does-mj_franka-stop-for-automatically)).
