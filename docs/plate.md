# Hold a force while sliding along a sprung plate (#104)

**Kind of evidence: simulation only, on the installed package.** This is the second application
of #104 and example 2 of the asynchronous MPC design ([async_mpc.md](async_mpc.md#2-contact-rich-manipulation-hold-a-force-while-sliding-along-a-sprung-plate)):
a new scene, candidate family, objective and termination rule, with the collision reflex
enabled on both arms. No hardware and no assembly code are involved.

This page has two parts. The first, below, runs the task on the batch API that `main` already
offers (#99–#101): `make_pool`, `pool.rollout` with `trace=`, `terminate=` and `children=`,
`RolloutBatch.select`. Its planner is synchronous: it plans from the state the arm is in, then
executes. The second part drives the same task through #102's executor (`Mpc`), which plans from
the state predicted at the handoff while the arm keeps moving; it is added as the executor lands.

```sh
python examples/plate_slide.py                 # the Panda
python examples/plate_slide.py --robot fr3     # the FR3
python examples/plate_slide.py --out run.json  # also every decision, as JSON
```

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

## Where you customize the task, and when you need C++

Everything above is Python over the installed package:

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
