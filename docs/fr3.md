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
- `Pool` batches and replay.

**Not yet available: the motion generators.** `Motion`, `CartesianMotion`, `TorqueControl` and
`CartesianImpedance` refuse the FR3 profile, with a `ValueError`. They apply libfranka's rate
limits, which are the Panda's (libfranka 0.9.2) today. The FR3's limits (libfranka 0.21.3, with
position-based velocity limits) are #17's next part. Until then, the refusal keeps any result from
silently using the Panda's limits.

## What is modeled

| | Value | Source |
|---|---|---|
| Arm | The FR3, original revision (not FR3 v2) | MuJoCo Menagerie `franka_fr3`, commit 526cc49, which Menagerie derives from Franka's `franka_description` |
| Hand | The Franka Hand: the same product, bodies and collision geometry as the packaged Panda's | Menagerie `franka_emika_panda`, commit feadf76 |
| Kinematics | The same as the Panda's: Craig DH a, d, α, the 0.107 m flange, the elbow flip at −0.467 rad | Franka's robot specifications ([frankarobotics/docs](https://github.com/frankarobotics/docs) at 5f28326); `src/panda_kinematics.hpp` serves both |
| Hand mount | The flange (link7 + 0.107 m along z), −45° about z, as the Panda's; the grasp site 107 mm along the hand | as `franka_description` composes `fr3` with `franka_hand` |
| Joint ranges (rad) | [−2.9007, 2.9007], [−1.8361, 1.8361], [−2.9007, 2.9007], [−3.0770, −0.1169], [−2.8763, 2.8763], [0.4398, 4.6216], [−3.0508, 3.0508] | Menagerie (2026-10-05), equal to Franka's `control-parameters-joint-fr3.csv` |
| Joint armature (kg m²) | 0.195 for joints 1–4, 0.074 for joints 5–7 | Menagerie, identified in torque control (2025-04-25) |
| Joint damping (N m s/rad) | 0.21 | Menagerie, the same identification |
| Joint friction loss (N m) | 1.137 for joints 1–4; 0.763, 0.44, 0.248 for joints 5–7 | Menagerie, the same identification |
| Servos | libfranka's joint impedance K = 600, 600, 600, 600, 250, 150, 50 and D = 50, 50, 50, 50, 30, 25, 15, as the Panda's | libfranka's example gains (`tools/make_panda_model.py`) |
| Torque limits (N m) | 87 for joints 1–4, 12 for joints 5–7, as the servos' forcerange | Franka's `control-parameters-joint-fr3.csv` |
| Physics | 1 ms implicitfast steps, elliptic cones, impratio 10, gravity compensation, the Panda's contact parameters; robot geoms collide with the scene, not each other | as the packaged Panda's |
| Home | 0, 0, 0, −1.57079, 0, 1.57079, −0.7853, fingers open 0.04 m | Menagerie's keyframe |

The Panda's dynamics come from mj_assembly, which sets the armature from Isaac Lab's NIST setup,
zero damping and no friction. The FR3 keeps Menagerie's identified values instead. So the two arms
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
| Contact before the split | 20 of 20 ticks, split at 1.39 s | 20 of 20 ticks, split at 1.59 s |
| 25 siblings, 0.002 to 0.050 rad | 15 held, 10 stopped on the reflex; 1 and 4 workers give the same children | 14 held, 11 stopped on the reflex; the same children with 1 and 4 workers |
| Replay of the deepest press that held | 0.030 rad: equal to its batch child bitwise, both ways | 0.028 rad: equal bitwise, both ways |
| Replay of the first reflex stop | 0.032 rad: tick 43, step 10, as the batch | 0.030 rad: tick 45, step 6, as the batch |
| Refused | the FR3 model with the Panda profile; a Panda checkpoint into an FR3 controller | |

The reflex's load leaves out the FR3's joint friction, as it leaves out joint limits: friction acts
before the robot's link-side torque sensors, so the robot does not see it as external. Near a
singularity, counting it would turn a newton-metre of friction into a large wrench at the grasp
site and stop the robot with nothing touching it.

The C++ package does the same split, batch and replays: `press --robot fr3`
([examples/downstream/press.cpp](../examples/downstream/press.cpp)). CI runs it.

## What a reproduction needs (#58)

To reproduce one native FR3 trajectory elsewhere, for example behind an FCI server:

| | |
|---|---|
| Arm and hand | The FR3 (original revision) with the Franka Hand; `mj_franka.models.path("fr3")`, with `fr3.xml` sha256 `16ec1437a2ae9675e135af90d5fda7b17872c0784b16b841efa4336b4e6d5784` at this commit |
| Flange and tool | The flange is link7 + 0.107 m along z. `kFrankaHandF_T_NE` is −45° about z and 0.1034 m along z, libfranka's default for the Franka Hand. The grasp site is 0.107 m along the hand. |
| Payload | Only the hand: 0.73 kg plus two 0.015 kg fingers, with the inertias in `fr3.xml`. Nothing is grasped. |
| Initial state | The keyframe `home`: q = 0, 0, 0, −1.57079, 0, 1.57079, −0.7853, fingers 0.04 m, at rest |
| Controller | `PandaConfig::fr3()`: 10 ms ticks over 10 steps of 1 ms, interpolated, Coriolis feed-forward, the reflex at 20 |
| Versions | MuJoCo 3.14.0, built as the wheel is (Release, `-ffp-contract=off`). Results are bitwise only on one platform. |
