# The joint-target contract

This is the command interface that mj_franka takes over from mj_assembly (issue #1). It
describes the controller at
[`mj_assembly@881f5fa`](https://github.com/personalrobotics/mj_assembly/tree/881f5fa69b7a456831345aa0103e8efa200b898a)
`planner/arm.hpp` (`assembly::Scene`), as it runs today. The extraction (#2) must reproduce it
exactly. Any change to it is a new controller, and is versioned as one.

Values below come from the compiled model (`assembly.mjb`, sha256 `258d4eac…` on macOS arm64)
and the scene constants that `planner/export.py` writes. `reference/regenerate.sh` rebuilds both.

## Ownership

**The caller owns:**
- the task world: the model, its `mjData`, fixtures, free objects and contacts;
- the physics clock (`mjData.time`).

**The controller owns:**
- the arm's joint targets;
- its torque history and its reflex state;
- the limit monitor's history.

The controller never creates a world and never steps anything except the caller's `mjData`. A
rollout advances **the entire world** one physics step at a time: there is no separate arm
integration.

## Commands

| Item | Value |
|---|---|
| Joints | Panda joints 1–7 in that order (`joint1` … `joint7`). Index addresses (`qadr`, `dadr`, actuator ids) are resolved from the model once. |
| Units | rad |
| Rate | one 7-vector target per **tick** of 10 ms |
| Tick | 5 physics steps of 2 ms (`implicitfast`, elliptic cone, `impratio` 10, Newton, 100 iterations, tolerance 1e-8). A model whose `substeps × timestep ≠ tick` is refused. |
| Timestamp | a target applies from the tick's start time, the world time when the tick begins, for the whole tick. Targets do not interpolate within a tick. (`interpolate`, off here, instead ramps each physics step s toward the target: q_prev + (s+1)/5 (q − q_prev), equal to the target at the tick's last step.) |
| Initial target | the parent node's `command_q`, the last target held. At the start that is the reset's IK solution. |
| Terminal hold | after the last commanded target, the controller keeps holding it. An assembly edge pads its tail with the final target, and the goal hold repeats it for `hold_ticks` (100). |
| Grasp | the two finger motors get −60 N each, every tick (`grasp_force` 120 N, the total). This is hand actuation, not part of the joint-target command. |

## Control law, per physics step

```
ctrl[arm]         = q_target                     # clamped by MuJoCo to the joint range
mj_step1
qfrc_applied[arm] = qfrc_bias[arm] - qfrc_gravcomp[arm]   # Coriolis feedforward
mj_step2
```

**Servo.** The servo is a MuJoCo position actuator with gain K and bias (0, −K, −D):
τ_servo = K (q_d − q) − D q̇.
- K = 600, 600, 600, 600, 250, 150, 50
- D = 50, 50, 50, 50, 30, 25, 15

This is libfranka's joint impedance example.

**Gravity.** `gravcomp = 1` on every robot body (link0–7, hand and fingers), applied as a
passive force. The held peg is not compensated: its weight reaches the arm through contact.

**Coriolis.** On the arm DOFs, `qfrc_bias − qfrc_gravcomp` is the Coriolis/centrifugal force.
It is recomputed between `mj_step1` and `mj_step2` of every physics step, at that step's state.

**Saturation.**
- The servo force is clamped to ±87 N·m (joints 1–4) and ±12 N·m (5–7), through
  `forcerange`.
- The Coriolis feedforward and the gravity compensation are **not** clamped.
- Targets are clamped to the joint range by `ctrlrange`.
- Nothing rate-limits the targets or the torque.

**Joint torque**, for the monitor: τ = `actuator_force` + `qfrc_applied` on each arm joint,
taken after each physics step.

## Enforced and monitored

| Quantity | Treatment |
|---|---|
| Collision reflex | **Enforced.** After each physics step, the external load is computed (13 values): τ_ext from `qfrc_constraint` with the joint-limit rows' forces removed, at lower and upper limits alike (7; mj_assembly removed an upper limit's with the wrong sign, #42), and the joint friction rows' too (frictionloss, which the FR3 model has: friction acts before the robot's link-side torque sensors), then the wrench at the grasp site, pinv(Jᵀ) τ_ext (6). If any component's \|value\| / 20 > 1, the robot stops: the tick ends **at that physics step**, without its remaining steps, and `reflex` holds the world time. A stopped robot refuses further ticks. |
| Joint velocity, acceleration and jerk of the targets; measured velocity; torque; torque rate | **Monitored.** The largest fraction of a Panda limit over the tick (`limit_use`) becomes the verdict `limit` above 1. Nothing is clamped or slowed. `last_limits()` reports each term per joint (see "Limit channels"). |
| Peg–fixture penetration, net fixture force, robot–fixture contact, grasp slip | Task judgements (assembly's `judge`). They are not part of the controller, and #2 separates them from it. |

### Limit channels

`limit_use` is the largest of six terms per joint, each a fraction of its Panda limit.
`last_limits()` reports them after each `limit_use`, in three groups that differ in what the
hardware checks:

| Group | Terms | What it measures |
|---|---|---|
| Reference | `reference_velocity`, `reference_acceleration`, `reference_jerk` | Finite differences of the last four joint targets over the 10 ms tick. **Reference smoothness.** In the external torque mode (direct mapping with the Coriolis feedforward: libfranka's torque callback), libfranka checks none of them: its joint acceleration and jerk limits apply to motion-generator commands, not to a reference the callback tracks. A target reversal at an action boundary reads high here while the commanded torque stays smooth. |
| Commanded | `torque`, `torque_rate` | Peak joint torque and torque rate over the tick's physics steps: the actuator force plus the feedforward, which is the torque the callback returns. libfranka rate-limits this torque (999.999 N·m/s). |
| Measured | `measured_velocity` | The joint velocity at the end of the tick. The robot stops on a joint velocity violation. |

The verdict `limit` still uses their maximum, so `run` stops exactly as before. Reading the
groups separately is diagnostic only: it changes no command, reflex or verdict.

Every tick is judged after the tick's closing `mj_forward`. An edge ends at the first tick
whose verdict is not `ok`. The verdicts, in the order `judge` tests them, are:
1. `reflex`
2. `penetration`
3. `force`
4. `robot_fixture`
5. `grasp_lost`
6. `limit`

The limit monitor's history advances before any of these is tested.

## Node state at a tick boundary

A node is captured after a tick's physics steps and its closing `mj_forward`, before the next
target is applied. It has two parts.

**The integration state.** `mj_getState(mjSTATE_INTEGRATION)` has 270 values on this model.

| Component | Values |
|---|---|
| TIME | 1 |
| QPOS | 16 |
| QVEL | 15 |
| WARMSTART | 15 |
| CTRL | 9 |
| QFRC_APPLIED | 15 (the last Coriolis feedforward) |
| XFRC_APPLIED | 198 |
| EQ_ACTIVE | 1 |
| ACT, HISTORY, MOCAP, USERDATA, PLUGIN | 0 |

**The 48 extra scalars,** in `Scene::get_state` order:

| Offset | Size | Field | Owner |
|---|---|---|---|
| 0 | 7 | `command_q`: the joint targets held, and the next tick's IK seed | **arm** |
| 7 | 3 | commanded TCP position (robot base frame) | **command generator** (assembly's IK move) |
| 10 | 9 | commanded TCP rotation, row-major | **command generator** |
| 19 | 7 | `last_tau`: the last physics step's joint torque | **arm** (read by the monitor's torque rate) |
| 26 | 1 | `reflex`: world time of the reflex, NaN while running | **arm** |
| 27 | 21 | the three previous targets, newest first | **limit monitor** |

**How the parts compose.** Restoring a node does the following, in order:
1. `mj_resetData`
2. `mj_setState(INTEGRATION)`
3. `mj_forward`
4. assign the 48 scalars.

Nothing else is carried across a tick boundary:
- SSIK is stateless, and its seed is `command_q`.
- A move in progress is not part of a node, because assembly edges end at rest. An edge that
  would still be moving is rejected as `unfinished`.

The three owners' fields do not overlap. Each owner can therefore save and restore its own
block, as long as the world restores first.

The command generator's 12 values are written only when a tick is commanded through IK
(`Scene::command`). An edge driven by joint targets alone leaves them at the parent's values.
Everything else in its child is identical to the IK edge's child: `reference/baseline.cpp`
checks all 180 corpus edges for this.

**The library's checkpoint** (`mj_franka::Checkpoint`, #3) is this composition:
- the integration state;
- the arm's and limit monitor's 36 scalars (`command_q | last_tau | reflex | previous targets`);
- the command generator's block, carried untouched as `extra`; for assembly, the 12 TCP values.

Restoring it does steps 1–4 above. It also records the identity of the model and controller
configuration it came from, and refuses any other (`docs/api.md`). `tests/branching` shows
that a run split at any tick boundary and resumed elsewhere is bitwise the uninterrupted run,
including inside sustained contact and through the reflex. Resuming without the warmstart, or
without the controller's history, is detected as different.

## Scope of bitwise equality

The frozen reference is bitwise only on **one pinned build and platform**, the one named in
the manifest:
- the host;
- the compiler and its version;
- the flags `-O2 -DNDEBUG -ffp-contract=off -std=c++20` (`reference/pin.json`);
- the MuJoCo 3.14.0 wheel binary;
- Eigen 3.4.0;
- ssik 8.2.0.

Another CPU, OS, compiler, flag or library build may differ in the last bits. Such a run is a
new reference, compared within tolerances, not bitwise.

The difference starts before any step. From the identical pinned `nist.json` and Panda files,
MuJoCo 3.14.0 compiles a different model on siddh (Linux x86_64, sha256 `e0973349…`) than on
macOS arm64 (`258d4eac…`).
- 33 of 513 model arrays differ: mesh vertices, faces and polygons, mesh frames, and the body
  inertias, geom sizes and BVHs derived from them.
- On siddh, mj_assembly's committed plan (made on macOS) still completes and succeeds after its
  hold, but its peg pose differs from tick 1.

The committed reference is therefore siddh's (`reference/data/siddh/`). On macOS, the same
harness reproduces mj_assembly's committed plan bit for bit, which is the evidence that it runs
the original code path.

## Retiring the frozen reference (2026-12-29)

The frozen reference is removed from the tree. The last commit that has it is 3c17027. It removed:
- `reference/`: the 0.1 harness, its export, regeneration and timing scripts, `pin.json`, and
  the committed `reference/data/siddh/`;
- the `equivalence` ctest and `tests/test_python.py`, which ran against it, and the helpers in
  `tests/support.hpp`;
- the benches on its scene (`core_bench`, `profile`, `bench/py_bench.py`, `bench/sweep.py`);
- the CMake cache variables `MJF_REFERENCE_DIR`, `MJF_SCENE_DIR` and `MJF_REFERENCE_DATA`;
- the siddh jobs of the gates and studies that ran it.

**Why.** The reference was exported from a downstream assembly task, and that task is no longer
a supported consumer. Regenerating it needed that task's code on the same MuJoCo, which blocked
moving to a new MuJoCo. The library properties it protected are now tested on the packaged
models in CI (#209): exact branching (`branching`), zero steady-state allocation (`alloc`) and
the hardware path's law on recorded edges (`hardware`). Each is run twice with byte-identical
reports, and each catches planted defects. The bitwise comparison with the 0.1 harness has no
oracle without the reference, so it is retired, not ported.

The sections above that cite `reference/` describe the contract as it was checked up to 3c17027.
