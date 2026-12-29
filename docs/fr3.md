# The Franka Research 3 (#17)

**Simulation only. Physical evidence: none (#18).**

The FR3 runs through the same API as the Panda, with one selection changed:

```python
model = mj_franka.models.load("fr3")
panda = mj_franka.Panda(model, mj_franka.models.config("fr3"))
```

```sh
python -m mj_franka.quickstart --robot fr3
```

```cpp
mj_franka::PandaModel panda(m, mj_franka::PandaConfig::fr3());  // m from mj_franka_FR3_XML
```

The class keeps the name `Panda` (`PandaModel` in C++) for both robots. The following work on the
FR3 as they do on the Panda:
- timed joint targets through `Controller`;
- checkpoints;
- `Pool` batches and replay;
- the motion generators `Motion` and `CartesianMotion`, `TorqueControl` and `CartesianImpedance`,
  with libfranka 0.21.3's rate limiting ([below](#rate-limiting-libfranka-0213)).

## What is modeled

| | Value | Source |
|---|---|---|
| Arm | The FR3, original revision (not FR3 v2) | MuJoCo Menagerie `franka_fr3`, commit 526cc49, which Menagerie derives from Franka's `franka_description` |
| Hand | The Franka Hand: the same product, bodies and collision geometry as the packaged Panda's; each finger collides as Franka's four boxes | Menagerie `franka_emika_panda`, commit feadf76; the boxes from `franka_description` 2.9.0 `franka_hand.xacro` |
| Arm collision geometry | Franka's FR3 collision meshes, each colliding as its convex hull, except link5 as nine convex pieces ([design](design/collision_geometry.md), #114) | `franka_description` 2.9.0 `meshes/robots/fr3/collision`; link5's pieces pinned in `tools/fr3_link5_collision` |
| Kinematics | The same as the Panda's: Craig DH a, d, α, the 0.107 m flange, the elbow flip at −0.467 rad | Franka's robot specifications ([frankarobotics/docs](https://github.com/frankarobotics/docs) at 5f28326); `src/panda_kinematics.hpp` serves both |
| Hand mount | The flange (link7 + 0.107 m along z), −45° about z, as the Panda's; the grasp site 107 mm along the hand | as `franka_description` composes `fr3` with `franka_hand` |
| Joint ranges (rad) | [−2.9007, 2.9007], [−1.8361, 1.8361], [−2.9007, 2.9007], [−3.0770, −0.1169], [−2.8763, 2.8763], [0.4398, 4.6216], [−3.0508, 3.0508] | Menagerie (2026-10-05), equal to Franka's `control-parameters-joint-fr3.csv` |
| Link inertials | link1–7: mass, center of mass and full inertia tensor as Franka states them, the same values libfranka's dynamics model uses; link0 is welded and has none (Franka's 2.3966 kg would move nothing, but would change every rollout by round-off, #119); a body's `<inertial>` alone sets its mass properties, and link0's geoms are massless, so geometry edits change no inertial; the hand's are the Panda's | `franka_description` 2.9.0 `robots/fr3/inertials.yaml`, copied as written; the hand from Menagerie `franka_emika_panda` |
| Joint armature (kg m²) | 0.195 for joints 1–4, 0.074 for joints 5–7. libfranka's dynamics model has no rotor inertia, so this armature comes on top of the rigid-body model it computes | Menagerie, identified in torque control (2025-04-25) |
| Joint damping (N m s/rad) | 0.21 | Menagerie, the same identification |
| Joint friction loss (N m) | 1.137 for joints 1–4; 0.763, 0.44, 0.248 for joints 5–7 | Menagerie, the same identification |
| Servos | libfranka's joint impedance K = 600, 600, 600, 600, 250, 150, 50 and D = 50, 50, 50, 50, 30, 25, 15, as the Panda's | libfranka's example gains (`tools/make_panda_model.py`) |
| Torque limits (N m) | 87 for joints 1–4, 12 for joints 5–7, as the servos' forcerange | Franka's `control-parameters-joint-fr3.csv` |
| Physics | 1 ms implicitfast steps, elliptic cones, impratio 10, gravity compensation, the Panda's contact parameters; robot geoms collide with the scene and with each other | as the packaged Panda's |
| Home | 0, 0, 0, −1.57079, 0, 1.57079, −0.7853, fingers open 0.04 m | Menagerie's keyframe |

The Panda's dynamics come from the assembly task the controller was extracted from
([contract.md](contract.md); `tools/make_panda_model.py`), which sets the armature from Isaac
Lab's NIST setup, zero damping and no friction. The FR3 keeps Menagerie's identified values instead. So the two arms
differ in their friction modeling as well as in their geometry, mass and limits.

At home, the grasp site's pose is the same on both robots, bitwise. Their masses differ: the arm
with hand weighs 16.25 kg on the FR3 and 17.45 kg on the Panda.

[tools/make_fr3_model.py](../tools/make_fr3_model.py) writes
[python/mj_franka/models/fr3/](../python/mj_franka/models/fr3). Its
[NOTICE](../python/mj_franka/models/fr3/NOTICE) lists every change, and
`make_fr3_model.py --check` rebuilds the model byte for byte. Both Menagerie sources are under the
Apache License 2.0, which [LICENSE](../python/mj_franka/models/fr3/LICENSE) holds.

## The profile

`PandaConfig::fr3()` (`Config.fr3()` in Python) is `panda()` with two changes:
- the robot is `"fr3"`;
- the FR3's joint limits replace the Panda's in the limit monitor:
  - q̇max is 2.62 rad/s for joints 1–4, then 5.26, 4.18 and 5.26;
  - q̈max is 10 rad/s²;
  - the jerk limit is 5000 rad/s³;
  - the torque limits (87/12 N m) and the torque rate (1000 N m/s) are the same as the Panda's.

Everything else is the same as the Panda's: one target per 10 ms tick, interpolated over 10
physics steps of 1 ms, and the collision reflex at 20 on every load.

**Which robot a model or checkpoint belongs to.**
- **The profile names its robot.** `PandaConfig::robot` is `"panda"` or `"fr3"`. The name is part
  of `config_id`, so a checkpoint restores only under the profile it was taken with.
- **The packaged FR3 model names its robot.** It carries the text `mj_franka.robot = "fr3"`. A
  model that names a robot takes only that robot's profile: the FR3 model with the Panda profile
  raises `ValueError`.
- **An unnamed model takes either profile.** The packaged Panda model and callers' own scenes
  name no robot.
- **Existing Panda artifacts.** Before #17, no configuration had a robot field. Every one of them
  was a Panda profile, and `"panda"` is the default.
- **Checkpoint IDs changed.** Adding the field changed every `config_id`, so a checkpoint made by
  an earlier build does not restore. Checkpoints never moved between builds anyway
  ([api.md](api.md#checkpoints)).

## What has been checked

[tests/test_profiles.py](../tests/test_profiles.py) runs on the installed wheel, in CI. Its checks
were declared before its first run. For each profile it does the following:
1. Runs the quickstart.
2. Presses the fingertips on a table until they are in sustained contact.
3. Splits there with a checkpoint.
4. Rolls out 25 deeper presses in one `Pool.rollout` call.
5. Replays the deepest press that held, library-stepped and caller-stepped.
6. Replays the shallowest reflex stop tick by tick.

Across the two profiles, it requires restores and mismatched models to be refused. Two runs write
the same report byte for byte.

| Check | Panda | FR3 (macOS arm64) |
|---|---|---|
| Quickstart | exit 0 | exit 0 |
| Contact before the split | 20 of 20 ticks, split at 1.24 s | 20 of 20 ticks, split at 1.43 s |
| 25 siblings, 0.002 to 0.050 rad | 15 held, 10 stopped on the reflex; 1 and 4 workers give the same children | 14 held, 11 stopped on the reflex; the same children with 1 and 4 workers |
| Replay of the deepest press that held | 0.030 rad: equal to its batch child bitwise, both ways | 0.028 rad: equal bitwise, both ways |
| Replay of the first reflex stop | 0.032 rad: tick 44, step 10, as the batch | 0.030 rad: tick 47, step 5, as the batch |
| Refused | the FR3 model with the Panda profile; a Panda checkpoint into an FR3 controller | |

The reflex's load leaves out the FR3's joint friction, as it leaves out joint limits: friction acts
before the robot's link-side torque sensors, so the robot does not see it as external. Near a
singularity, counting it would turn a newton-metre of friction into a large wrench at the grasp
site and stop the robot with nothing touching it.

The C++ package does the same split, batch and replays: `press --robot fr3`
([examples/downstream/press.cpp](../examples/downstream/press.cpp)). CI runs it.

## Rate limiting (libfranka 0.21.3)

An FR3 needs libfranka 0.10 or later. The FR3 profile follows libfranka 0.21.3, the latest release,
and the one franky's default wheel bundles. A motion's published command equals what libfranka
0.21.3 sends the robot, bitwise, as the Panda's equals libfranka 0.9.2's. The filter and limiter
arithmetic are the same in both versions; what differs:

- **Position-based joint velocity limits.** At joint position q, joint j's velocity must stay within
  - upper: min(q̇max, max(0, −q̇offset + √(2 q̈dec (q_upper − q)))) − 0.001;
  - lower: max(−q̇max, min(0, q̇offset − √(2 q̈dec (q − q_lower)))) + 0.001.

  So the velocity limit falls to zero, and then just past it, near each end of the range. libfranka
  reads q̇max, the range, q̇offset and q̈dec from the URDF the robot serves. These are
  `franka_description` 2.9.0's `robots/fr3/joint_limits.yaml` (commit 404d84e):

  | Joint | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
  |---|---|---|---|---|---|---|---|
  | q̇offset (rad/s) | 0.6520 | 0.2500 | 0.2005 | 0.3542 | 0.5738 | 0.4885 | 0.4592 |
  | q̈dec (rad/s²) | 6.0 | 2.585 | 3.5 | 4.0 | 17.0 | 5.5 | 17.0 |

  Franka's published table (`control-parameters-joint-fr3.csv`) gives q̇offset 0.6599, 0.2517,
  0.2000, 0.3533, 0.5757, 0.4878 and 0.4628. That is up to 0.008 rad/s different. The model
  follows the URDF, which libfranka reads. A real FR3's served URDF settles it (#18).
- **The reference.** A joint-position motion is limited against the reference position, and its
  velocity limits are evaluated there. A joint-velocity motion's limits are evaluated at `q_d`.
  The first command of a joint-position or Cartesian-pose motion is its own reference (libfranka's
  `initialized_filter_`). So libfranka 0.21.3 sends that command unfiltered and unlimited. A first
  command off the desired state is a step, and the robot's checks (model) refuse it.
- **The constants.** Joint acceleration 10 and jerk 5000. Cartesian translation 3.0 m/s, 9 m/s²,
  4500 m/s³; rotation 2.5 rad/s, 17 rad/s², 8500 rad/s³; elbow 1.5 rad/s, 10 rad/s², 5000 rad/s³.
  Each is less 0.001, with no allowance for lost packets (0.9.2 allows three periods). The elbow's
  1.5 rad/s is libfranka's; Franka's table gives 2.62.
- **The robot's checks (model).** These use Franka's documented FR3 limits: the joint limits of
  [the profile](#the-profile), and Cartesian 3.0/9/4500, 2.5/17/8500, elbow 2.62/10/5000. The
  joint velocity check uses the fixed q̇max, not the position-based limit.

**What libfranka 0.21.3 can command beyond those limits.** libfranka clamps the acceleration
between its two velocity bounds' safe values. When a joint moves faster than its position-based
limit allows (the limit falls faster than 10 rad/s² can follow), that clamp can ask for more than
10 rad/s², or change it faster than 5000 rad/s³. The robot's checks (model) then end the motion:

| Case | Outcome (model) |
|---|---|
| Joints 4, 6 and 7 driven toward their range ends at 0.5 rad/s | Each stops 6.2 mrad short of its end. Runs to completion. |
| The same at 1.5 rad/s | Ends after 1688 periods: `joint_motion_generator_acceleration_discontinuity`, or `velocity_discontinuity` with the filter off. |
| Seeded position jumps of up to 0.3 rad | Ends after 2658 periods (filter on) and 2772 (off): `joint_motion_generator_acceleration_discontinuity`. |

Every published command up to that end is libfranka's. Whether a real FR3 refuses such a command
is for #18.

**Joint 7 and Cartesian rotation.** libfranka 0.21.3 lets the rotation accelerate at 17 rad/s²,
and change that by 8.5 in one period. The FR3's joint 7 allows 10 rad/s². A Cartesian motion that
turns the flange at the rotational limits breaks joint 7's limit. The robot's checks (model) end
it with `cartesian_motion_generator_joint_velocity_discontinuity`.

**What has been checked.** `tests/motion_libfranka` builds `motion_libfranka_fr3` from pinned
sources (SHA-256):
- libfranka 0.21.3's own `rate_limiting.cpp`, `lowpass_filter.cpp` and
  `joint_velocity_limits.cpp`;
- tinyxml2 11.0.0, for the URDF parse;
- `franka_description` 2.9.0's `joint_limits.yaml`, written into a URDF as the robot serves it.

It runs the Panda check's cases on the packaged FR3 with its profile, plus the cases above. It
compares every published command with libfranka's.

| Claim | Result |
|---|---|
| The model's joint ranges equal the URDF's | bitwise |
| Joint motions: 47,414 periods in 15 motions; 28,521 rate-limited, 17,355 shaped by the position-based limits | bitwise |
| Cartesian motions: 20,549 periods in 12 motions; 2,072 rate-limited | bitwise |
| Torque control: 18,000 periods in 6 controls; 1,401 rate-limited | bitwise |
| A first command 2 mrad off: libfranka sends it as it is; the robot's checks (model) refuse it | bitwise; `velocity_discontinuity` |

CI runs it on Linux x86-64 and macOS arm64, next to the Panda's check against 0.9.2, whose result
is unchanged. The FR3's spin sizes its steps to joint 7's limit. Its steps do not saturate the
rotational jerk limiter, which the Panda's do.

## Timing on siddh

Results from one host, siddh: AMD Ryzen Threadripper PRO 7975WX, Ubuntu 24.04, g++ 13.3, Release.
Commit 924dc8e, clean, run as one process on a quiet host (load 0.04 at the start). Job
`bench/siddh-fr3-job.sh` (removed with the frozen reference; last in 3c17027), run
`20261212T145850Z-fr3`. Times from
other hosts are not comparable.

**The FR3 against the Panda.** [bench/profile_bench.cpp](../bench/profile_bench.cpp) uses
`press.cpp`'s contact split on each packaged robot. It then runs presses of joint 2 into the table
through `Pool::rollout`, 100 ticks each:
- one press with 1 worker;
- 25 presses with 1 worker;
- the same 25 presses with 25 workers.

It alternates the robots over 30 repetitions after 3 warmup ones, pinned to CPUs 0–24. A press the
reflex stops ends early, so the comparison is per physics step. Every repetition gave its robot's
same children, and 25 workers gave the same children as 1
([results/profile_siddh.json](../results/profile_siddh.json), sha256 `4fae054d…`).

| Case | Panda: median (p95) | FR3: median (p95) | FR3 / Panda per step [95% CI] |
|---|---|---|---|
| One press, 1 worker (1000 steps) | 9.50 ms (9.74) | 10.08 ms (10.39) | 1.063 [1.060, 1.065] |
| 25 presses, 1 worker (Panda 18,430 steps, FR3 17,744) | 175.6 ms (195.0) | 178.6 ms (198.0) | 1.051 [1.030, 1.070] |
| 25 presses, 25 workers | 14.27 ms (14.75) | 15.07 ms (16.28) | 1.098 [1.092, 1.103] |

- A physics step in contact costs the FR3 5–10% more than the Panda: 10.1 µs against 9.5 µs, with
  one worker. Its joint friction adds seven constraint rows.
- With 25 workers the 25 presses run 12.3× (Panda) and 11.8× (FR3) faster than with 1. A batch
  waits for its longest press, which runs 1000 of the batch's ~18,000 steps, so the bound is about
  18×.
- Declared before the run: the per-step ratio within 0.80–1.25 on every case, and at least 10× with
  25 workers. Both held.

**The Panda is not slower after #17.** The gate is docs/benchmark.md's: the upper bound of the 95%
interval on the median paired ratio must be at most 1.05, and the outputs must be equal.
`reference/bench.py` timed `core_bench` before #17 (79146c1, v0.1.0) against 924dc8e (both on
the frozen reference, retired since; last in 3c17027,
[contract.md](contract.md#retiring-the-frozen-reference-2026-12-29)):
- 30 interleaved pairs on the frozen corpus;
- CPUs 0–17, 10 timed repetitions after 3 warmup.

Before that, the new commit's equivalence, alloc, branching and hardware tests passed against
`reference/data/siddh` ([results/fr3_gate_siddh.json](../results/fr3_gate_siddh.json), sha256
`9d7e37c1…`).

| Case | Before #17 (µs/edge) | After / before [95% CI] | Outputs |
|---|---|---|---|
| edge-free/w1 | 31,817 | 0.9991 [0.9961, 1.0004] | equal |
| edge-contact/w1 | 47,101 | 1.0007 [0.9977, 1.0039] | equal |
| batch-free/w1 | 32,039 | 0.9988 [0.9968, 1.0016] | equal |
| batch-contact/w1 | 44,220 | 1.0017 [0.9992, 1.0030] | equal |
| batch-free/w18 | 2,190 | 1.0013 [0.9992, 1.0032] | equal |
| batch-contact/w18 | 3,255 | 1.0002 [0.9960, 1.0055] | equal |

Every case passes.

## What a reproduction needs (#58)

To reproduce one native FR3 trajectory elsewhere, for example behind an FCI server:

| | |
|---|---|
| Arm and hand | The FR3 (original revision) with the Franka Hand; `mj_franka.models.path("fr3")`, with `fr3.xml` sha256 `16ec1437a2ae9675e135af90d5fda7b17872c0784b16b841efa4336b4e6d5784` at this commit |
| Flange and tool | The flange is link7 + 0.107 m along z. `kFrankaHandF_T_NE` is −45° about z and 0.1034 m along z, libfranka's default for the Franka Hand. The grasp site is 0.107 m along the hand. |
| Payload | Only the hand: 0.73 kg plus two 0.015 kg fingers, with the inertias in `fr3.xml`. Nothing is grasped. |
| Initial state | The keyframe `home`: q = 0, 0, 0, −1.57079, 0, 1.57079, −0.7853, fingers 0.04 m, at rest |
| Controller | `PandaConfig::fr3()`: 10 ms ticks over 10 steps of 1 ms, interpolated, Coriolis feed-forward, the reflex at 20; motion generators with libfranka 0.21.3's rate limiting and `franka_description` 2.9.0's position-based limits |
| Versions | MuJoCo 3.14.0, built as the wheel is (Release, `-ffp-contract=off`). Results are bitwise only on one platform. |
