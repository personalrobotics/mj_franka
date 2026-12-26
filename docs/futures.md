# Evaluate multiple futures

A motion planner expanding a search node, an MPC controller comparing candidate trajectories and a
learned policy proposing several actions share one loop: save the state, simulate several futures
from it, judge them, keep one and continue from it. This guide answers the questions that loop
raises, in the order a researcher meets them. Every program here runs from the installed wheel as
shown, and CI checks its output. No question needs C++, except a stop during simulation that the
built-in callbacks cannot express.

The contract behind it is in [rollout.md](rollout.md) (checkpoints, kernels, branching) and
[outcomes.md](outcomes.md) (termination, the terminal record, traces, selection); the reference is
[api.md](api.md#checkpoints). This guide does not repeat them.

## Three responsibilities

| | Who decides | When | What you see |
|---|---|---|---|
| **Robot termination** | mj_franka | during simulation, always | the reflexes, monitored limits and command faults of the control mode, in C++. They stop a candidate with status `reflex`, `limit`, `stop_force` or `fault`, and `batch.terminal.cause` says which channel, limit, joint or check. Their thresholds are the control's configuration; no callback can cancel or postpone them. |
| **Application termination** | your application | during simulation, optional | a compiled callback, `terminate=`: the built-ins `mjf.stop_on_contact`, `mjf.stop_in_region` and `mjf.stop_near`, or your own C++. It stops a candidate with your reason code: status `judge` (at a period's end) or `judge_step` (inside `Pool`'s 10 ms tick), the code in `batch.reason` and `batch.terminal.app_reason`. |
| **Scoring** | your application | after simulation | ordinary vectorized NumPy, or C++, over the arrays the batch returns. No framework, no registry: a function of the batch. |

**When to use which.** The robot's checks run whatever you pass; read their outcome from `status`
and `cause`. Stop a candidate yourself only when continuing is wasteful or meaningless: it has touched
something it must never touch, or it has already succeeded and the rest of its horizon tells you
nothing. Everything else, including every trade-off between objectives, is a score you compute
afterwards, where you can change the weights without simulating again.

**When they coincide.** At each physics step the robot's checks run first. If the robot and your
callback stop the same step, the robot's status and cause are kept, exactly as without the
callback, and your code goes in `batch.terminal.app_reason`. The callback cannot cancel or delay a
robot stop.

What a batch can return, and what each costs:

| | Contains | Cost | Continue from it? |
|---|---|---|---|
| Terminal observation, `batch.terminal` | the final state, per candidate: time, joints, end effector, load, contact, cause, requested bodies | per candidate | no; it is a reading |
| Complete trajectory, `trace=` | every period of a candidate that ran its horizon, the groups you ask for | per period, per column | no |
| Partial trajectory | the valid rows of a stopped candidate (`batch.valid`); the rest are NaN | the same, masked | no |
| Checkpoint, `batch.children[i]` | everything needed to resume: the scene, the solver's warm start, the controller's history | about an `mjData` copy | yes, if `batch.branchable()[i]` |

## 1. How do I simulate several motions from exactly the same state?

Capture a checkpoint of the scene and the controller, then give a pool the checkpoint and one
target sequence per candidate. Each worker restores the checkpoint and runs its own feedback loop;
your `MjData` is not advanced. The results do not depend on the number of workers or the order of
the candidates.

<!-- check: python futures-q1 -->
```python
import mujoco
import numpy as np
import mj_franka as mjf

model = mjf.models.load("panda")
panda = mjf.Panda(model, mjf.models.config("panda"))
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
mujoco.mj_forward(model, data)
controller = mjf.CartesianImpedance(panda)
controller.start(data)
parent = controller.capture(data)              # the whole scene and the controller's history

pose = controller.pose(data)                   # the end effector in the base frame, 4 x 4
targets = np.tile(pose, (4, 1000, 1, 1))       # 4 candidates x 1000 periods of 1 ms
for i, dy in enumerate([-0.10, -0.05, 0.05, 0.10]):
    targets[i, :, 1, 3] += dy * np.linspace(0, 1, 1000)

batch = mjf.make_pool(controller, workers=4).rollout(parent, targets)
again = mjf.make_pool(controller, workers=1).rollout(parent, targets)
print([mjf.RolloutStatus(s).name for s in batch.status])
same = all(a == b for a, b in zip(batch.children, again.children))
print("same children on 1 or 4 workers:", same)
print("your scene is untouched:", controller.capture(data) == parent)
print(f"candidate 3 ends {batch.terminal.ee[3, 1, 3] - pose[1, 3]:+.2f} m along y")
```

<!-- check: output futures-q1 -->
```text
['COMPLETE', 'COMPLETE', 'COMPLETE', 'COMPLETE']
same children on 1 or 4 workers: True
your scene is untouched: True
candidate 3 ends +0.08 m along y
```

`batch.children[i]` is each candidate's final checkpoint, and `batch.start` is the parent's own
record. Restoring the parent and running the same inputs again gives the same child, bit for bit,
on the same build and platform ([rollout.md](rollout.md#a-batch)).

## 2. How do I switch controllers?

Each control has its batch kernel, and `mjf.make_pool(control, workers)` builds it from the
control's own configuration:

| Control | Kernel | One candidate's input, per period |
|---|---|---|
| `Controller` | `Pool` | 7 joint targets per 10 ms tick |
| `CartesianImpedance` | `ImpedancePool` | a 4 × 4 pose target per 1 ms, optional gains |
| `TorqueControl` | `TorquePool` | 7 torques per 1 ms |
| `JointImpedance` | `JointImpedancePool` | `q_d` and `dq_d` per 1 ms |
| `Motion` | `MotionPool` | 7 joint positions or velocities per 1 ms |
| `CartesianMotion` | `CartesianMotionPool` | a pose or a twist per 1 ms |

A checkpoint belongs to the control that wrote it: a `Pool` child is not an `ImpedancePool`
parent. To continue a child under another control, start that control from the child's world
state and capture a new parent:

<!-- check: python futures-q2 -->
```python
import mujoco
import numpy as np
import mj_franka as mjf

model = mjf.models.load("panda")
panda = mjf.Panda(model, mjf.models.config("panda"))
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
mujoco.mj_forward(model, data)

# Timed joint targets, one per 10 ms tick: Controller and its kernel, Pool.
joints = mjf.Controller(panda)
joints.reset(data.qpos[:7].copy())
parent = mjf.Checkpoint.capture(panda, data, joints)
ease = 0.5 - 0.5 * np.cos(np.linspace(0, np.pi, 100))      # 0 to 1, starting and ending at rest
targets = np.tile(data.qpos[:7], (3, 100, 1))  # 3 candidates x 100 ticks (1 s)
targets[:, :, 0] += np.array([-0.1, 0.0, 0.1])[:, None] * ease  # turn joint 1
pool = mjf.make_pool(joints, workers=3)
batch = pool.rollout(parent, targets)
print(type(pool).__name__, [mjf.RolloutStatus(s).name for s in batch.status])

# Continue the chosen child under Cartesian impedance: a new parent from its world state.
child = batch.children[2]
mujoco.mj_setState(model, data, child.world, mujoco.mjtState.mjSTATE_INTEGRATION)
mujoco.mj_forward(model, data)
impedance = mjf.CartesianImpedance(panda)
impedance.start(data)
parent = impedance.capture(data)
poses = np.tile(impedance.pose(data), (2, 500, 1, 1))
poses[1, :, 2, 3] += 0.05 * (0.5 - 0.5 * np.cos(np.linspace(0, np.pi, 500)))   # rise 5 cm
pool = mjf.make_pool(impedance, workers=2)
batch = pool.rollout(parent, poses)
print(type(pool).__name__, [mjf.RolloutStatus(s).name for s in batch.status])
```

<!-- check: output futures-q2 -->
```text
Pool ['COMPLETE', 'COMPLETE', 'COMPLETE']
ImpedancePool ['COMPLETE', 'COMPLETE']
```

The new parent carries the world (joints, contacts, the solver's warm start), not the old
control's history ([rollout.md](rollout.md#switching-modes-from-a-child)).
[examples/make_pool_branching.py](../examples/make_pool_branching.py) branches across two command
modes this way.

## 3. What does mj_franka stop for automatically?

The control mode's own checks, the ones its standalone control applies, run in every rollout:
the collision reflex on every kernel, `Pool`'s monitored limits, `ImpedancePool`'s declared stop
force, and the command checks of the 1 ms modes ([matrix.md](matrix.md) says which are enforced
and which monitored). Each ends a candidate with its own status, and the terminal record says
which part of the check fired:

<!-- check: python futures-q3 -->
```python
import mujoco
import numpy as np
import mj_franka as mjf

spec = mjf.models.spec("panda")
spec.worldbody.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                        size=[0.2, 0.2, 0.245], pos=[0.55, 0.0, 0.245])   # 1.2 cm below the fingers
model = spec.compile()
panda = mjf.Panda(model, mjf.models.config("panda"))
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
mujoco.mj_forward(model, data)
controller = mjf.Controller(panda)
controller.reset(data.qpos[:7].copy())
parent = mjf.Checkpoint.capture(panda, data, controller)

ease = 0.5 - 0.5 * np.cos(np.linspace(0, np.pi, 100))
targets = np.tile(data.qpos[:7], (3, 100, 1))
targets[1, :, 1] += 0.1 * ease                       # joint 2 forward: the hand presses the table
targets[2, :, 0] += 0.1 * np.minimum(1, np.arange(1, 101) / 10)   # joint 1 at 1 rad/s at once
batch = mjf.Pool(panda, workers=3).rollout(parent, targets)
for i in range(3):
    t = batch.terminal
    print(mjf.RolloutStatus(batch.status[i]).name, mjf.RolloutCause(t.cause[i]).name,
          "index", t.cause_index[i], "after", batch.periods[i], "ticks")
```

<!-- check: output futures-q3 -->
```text
COMPLETE NONE index -1 after 100 ticks
REFLEX REFLEX index 1 after 52 ticks
LIMIT LIMIT_REFERENCE_ACCELERATION index 0 after 1 ticks
```

The press meets the table and the reflex stops it in its 52nd tick: `cause_index` 1 is joint 2's
external torque, and `cause_value` its ratio to the threshold (beyond ±1). A joint target that
starts at full speed exceeds the monitored reference acceleration in its first tick. The table of
every cause, its index and its value is in [api.md](api.md#checkpoints).

A robot stop's child is not branchable: you can read it, not continue it.

## 4. Can I define my own termination conditions?

Yes, as a compiled callback passed as `terminate=`. It runs on the candidate's worker after each
physics step (or, with `every_step=False`, after each period), always after the robot's checks.
Python cannot run inside a worker, so Python chooses and configures a compiled one:
- `mjf.stop_on_contact(model, a, b, reason=...)`: a contact between a geom of `a` and one of `b`
  (body names, geom names or ids), read from the contacts the step applied;
- `mjf.stop_in_region(model, body, lower, upper, reason=...)`: the body's position after the
  step's integration inside a box;
- `mjf.stop_near(controller, point, radius, reason=...)`: the controller's end effector within
  `radius` of `point`, in the robot's base frame;
- your own C++ `mj_franka::Terminate`, below.

<!-- check: python futures-q4 -->
```python
import mujoco
import numpy as np
import mj_franka as mjf

spec = mjf.models.spec("panda")
spec.worldbody.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                        size=[0.2, 0.2, 0.245], pos=[0.55, 0.0, 0.245])   # 1.2 cm below the fingers
model = spec.compile()
panda = mjf.Panda(model, mjf.models.config("panda"))
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
mujoco.mj_forward(model, data)
controller = mjf.Controller(panda)
controller.reset(data.qpos[:7].copy())
parent = mjf.Checkpoint.capture(panda, data, controller)

ease = 0.5 - 0.5 * np.cos(np.linspace(0, np.pi, 100))
targets = np.tile(data.qpos[:7], (3, 100, 1))
targets[1, :, 1] += 0.1 * ease                       # joint 2 forward: the hand presses the table
targets[2, :, 1] -= 0.1 * ease                       # joint 2 back: the hand rises

TOUCHED, RAISED = 2, 1                               # your codes; mj_franka only carries them
hand = ["hand", "left_finger", "right_finger"]
above = [-np.inf, -np.inf, data.body("hand").xpos[2] + 0.03]   # the hand 3 cm higher...
anywhere = [np.inf] * 3                                         # ...wherever it is
stops = {"touch": mjf.stop_on_contact(model, hand, "table", reason=TOUCHED),
         "raised, every step": mjf.stop_in_region(model, "hand", above, anywhere, reason=RAISED),
         "raised, per tick": mjf.stop_in_region(model, "hand", above, anywhere, reason=RAISED,
                                                every_step=False)}
pool = mjf.Pool(panda, workers=3)
for name, stop in stops.items():
    b = pool.rollout(parent, targets, terminate=stop)
    print(f"{name}:")
    for i in (1, 2):                                 # the press and the rise
        print(f"  {mjf.RolloutStatus(b.status[i]).name}/{mjf.RolloutCause(b.terminal.cause[i]).name}"
              f" reason {b.reason[i]} app_reason {b.terminal.app_reason[i]}"
              f" branchable {b.branchable()[i]}")
```

<!-- check: output futures-q4 -->
```text
touch:
  REFLEX/REFLEX reason 0 app_reason 2 branchable False
  COMPLETE/NONE reason 0 app_reason 0 branchable True
raised, every step:
  REFLEX/REFLEX reason 0 app_reason 0 branchable False
  JUDGE_STEP/APPLICATION reason 1 app_reason 1 branchable False
raised, per tick:
  REFLEX/REFLEX reason 0 app_reason 0 branchable False
  JUDGE/APPLICATION reason 1 app_reason 1 branchable True
```

What each line shows:
- **touch:** the press reaches the table, and the reflex trips at the same physics step as the
  contact callback. The robot's status and cause are kept; your code 2 is in `app_reason`.
- **raised, every step:** the rise enters the region at physics step 2 of a tick: `judge_step`,
  your code in `reason`, cause `APPLICATION`. The child is the state after that step, which you can
  read but not continue (`stop_step` names the step).
- **raised, per tick:** with `every_step=False` the same callback is checked only at the tick's
  end, so the stop is `judge` and its child continues exactly. The 1 ms kernels run one physics
  step per period, so their application stops are always `judge`.

The callback's state is never in a checkpoint, and a callback that never stops leaves every output
bitwise the same.

**Your own, in C++.** [examples/downstream/terminate.cpp](../examples/downstream/terminate.cpp) is a
`Terminate` with three codes of its own: success when a body's post-integration position is in a
goal box, rejection on a forbidden contact (even inside a tick), and a per-candidate step budget
that `begin(id)` resets. It is a plain CPython extension module that hands Python a
`"mj_franka.terminate.v1"` capsule, built against the installed wheel:

```sh
cmake -S examples/downstream -B build-downstream \
  -DCMAKE_PREFIX_PATH="$(python -c 'import mj_franka; print(mj_franka.get_cmake_dir())')" \
  -DMJF_PYTHON_EXECUTABLE="$(which python)"
cmake --build build-downstream --target terminate_example
python examples/downstream/terminate.py build-downstream
```

[examples/downstream/terminate.py](../examples/downstream/terminate.py) uses it from Python: each
code on `Pool` and `ImpedancePool`, `judge_step` against `judge`, and a step budget that ends at
the reflex's own step, where the robot's status and cause win and the code is `app_reason`. CI
builds and runs both. The interface (`clone`, `begin`, `check`, `every_step`, `StepView`) and its
rules (no allocation, no locks, no Python in `check`) are in
[api.md](api.md#checkpoints) and [outcomes.md](outcomes.md#application-termination-a-compiled-callback).

## 5. How do I inspect the final state of an object?

Name the scene's bodies with `bodies=`. `batch.terminal.bodies` then holds each body's frame at
every child (`pos`, `quat` w x y z, `vel`, world frame), and `batch.start.bodies` at the parent:

<!-- check: python futures-q5 -->
```python
import mujoco
import numpy as np
import mj_franka as mjf

spec = mjf.models.spec("panda")
spec.worldbody.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                        size=[0.25, 0.3, 0.24], pos=[0.65, 0.0, 0.24])
box = spec.worldbody.add_body(name="box", pos=[0.66, 0.0, 0.51])
box.add_freejoint()
box.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.03] * 3, mass=0.1,
             friction=[0.3, 0.005, 0.0001])
model = spec.compile()
panda = mjf.Panda(model, mjf.models.config("panda"))
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
data.qpos[9:] = model.qpos0[9:]                      # the home keyframe has no box: put it back
mujoco.mj_forward(model, data)
controller = mjf.CartesianImpedance(panda)
controller.start(data)
parent = controller.capture(data)

pose = controller.pose(data)
ease = 0.5 - 0.5 * np.cos(np.linspace(0, np.pi, 1500))
targets = np.tile(pose, (3, 2000, 1, 1))
for i, push in enumerate([0.0, 0.06, 0.12]):         # move the hand forward 0, 6 or 12 cm
    targets[i, :1500, 0, 3] += push * ease
    targets[i, 1500:, 0, 3] += push
batch = mjf.make_pool(controller, workers=3).rollout(parent, targets, bodies=["box"])

moved = batch.terminal.bodies.pos[:, 0] - batch.start.bodies.pos[0]      # n x 3, m
print([mjf.RolloutStatus(s).name for s in batch.status])
print("box moved, cm:", np.round(np.linalg.norm(moved, axis=1) * 100, 1).tolist())
print("box quaternion w (1: as it started):", batch.terminal.bodies.quat[:, 0, 0].round(3).tolist())
```

<!-- check: output futures-q5 -->
```text
['COMPLETE', 'COMPLETE', 'COMPLETE']
box moved, cm: [0.0, 0.6, 5.3]
box quaternion w (1: as it started): [1.0, 0.997, 1.0]
```

The poses are post-integration, computed on each worker's own scratch data, so they equal
`mj_kinematics` on the child's state. The terminal record is on by default and costs nothing
measurable (below); `bodies=` adds the bodies' kinematics.

## 6. How do I request only the trajectory quantities I need?

`trace=` takes a list of groups: `t`, `q`, `dq`, `ee`, `ee_rotation`, `contact`, `load`, `tau`,
`command`, `desired` and `bodies` ([api.md](api.md#checkpoints) lists their columns and which kernel
has which). `trace=True` is the 25 default columns. `batch.series(group)` is the n × T × width view
of one group:

<!-- check: python futures-q6 -->
```python
import mujoco
import numpy as np
import mj_franka as mjf

spec = mjf.models.spec("panda")
spec.worldbody.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                        size=[0.2, 0.2, 0.245], pos=[0.55, 0.0, 0.245])   # 1.2 cm below the fingers
model = spec.compile()
panda = mjf.Panda(model, mjf.models.config("panda"))
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
mujoco.mj_forward(model, data)
controller = mjf.Controller(panda)
controller.reset(data.qpos[:7].copy())
parent = mjf.Checkpoint.capture(panda, data, controller)

ease = 0.5 - 0.5 * np.cos(np.linspace(0, np.pi, 100))
targets = np.tile(data.qpos[:7], (2, 100, 1))
targets[1, :, 1] += 0.1 * ease                       # joint 2 forward: the hand presses the table
batch = mjf.Pool(panda, workers=2).rollout(parent, targets, trace=["ee", "load"])
print(batch.groups)                                  # each group's (offset, width) in a row
print(batch.trace.shape, batch.series("ee").shape)   # n x T x 16, and the ee group alone
print("valid rows:", batch.valid.sum(axis=1).tolist(), "periods:", batch.periods.tolist())
elapsed = batch.terminal.time - batch.start.time     # steps x timestep, not periods x 10 ms
print("elapsed, s:", elapsed.round(3).tolist(), "steps:", batch.steps.tolist())
force = np.linalg.norm(batch.series("load")[..., 7:10], axis=-1)        # n x T, NaN past the end
print("peak force, N:", np.where(batch.valid, force, 0).max(axis=1).round(0).tolist())
```

<!-- check: output futures-q6 -->
```text
{'ee': (0, 3), 'load': (3, 13)}
(2, 100, 16) (2, 100, 3)
valid rows: [100, 52] periods: [100, 52]
elapsed, s: [1.0, 0.512] steps: [1000, 512]
peak force, N: [0.0, 80.0]
```

- Row k is sampled after period k's last physics step. The parent's state is `batch.start`, not a
  row.
- A stopped candidate's rows past its end are NaN, and `batch.valid` is false there.
- Elapsed simulated time is `steps × timestep`, which `terminal.time − start.time` is. The press
  stopped two physics steps into its 52nd tick: 0.512 s, not 52 × 10 ms.

## 7. How do I write my own scoring function?

As a function of the batch that returns one number per candidate. Reduce over valid rows only,
with `np.where(batch.valid, x, 0)`, never with `np.nansum` or the NaN padding as a value, and say
whether the result compares a stopped candidate with a complete one:

<!-- check: python futures-q7 -->
```python
import mujoco
import numpy as np
import mj_franka as mjf

model = mjf.sphere_scene(mjf.SphereTask())             # a soft sphere 3 cm below the hand
panda = mjf.Panda(model, mjf.models.config("panda"))
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
mujoco.mj_forward(model, data)
controller = mjf.CartesianImpedance(panda)           # 150 N/m: the force follows the depth
controller.start(data)
parent = controller.capture(data)

depths = np.array([0.03, 0.04, 0.05, 0.06, 0.07, 0.08])         # the target below the start, m
ease = 0.5 - 0.5 * np.cos(np.linspace(0, np.pi, 1000))
targets = np.tile(controller.pose(data), (len(depths), 2000, 1, 1))
targets[:, :1000, 2, 3] -= depths[:, None] * ease
targets[:, 1000:, 2, 3] -= depths[:, None]
batch = mjf.make_pool(controller, workers=3).rollout(parent, targets, trace=["contact", "load"])


def mean_contact_force(batch):
    """N: the mean force at the reflex site over the valid periods in contact; 0 without contact.
    Comparable across lengths: it is a mean over the periods that touched."""
    force = np.linalg.norm(batch.series("load")[..., 7:10], axis=-1)     # n x T, NaN past the end
    touching = batch.valid & (batch.series("contact")[..., 0] == 1.0)    # n x T
    return np.where(touching, force, 0).sum(axis=1) / np.maximum(touching.sum(axis=1), 1)


press = mean_contact_force(batch)
best = batch.select(np.abs(press - 5.0), accept=batch.branchable())    # press with about 5 N
print([mjf.RolloutStatus(s).name for s in batch.status])
print("mean contact force, N:", press.round(1).tolist())
if best is None:
    raise SystemExit("every press stopped: replan")
print(f"selected: {depths[best] * 100:.0f} cm below the start, {press[best]:.1f} N")
```

<!-- check: output futures-q7 -->
```text
['COMPLETE', 'COMPLETE', 'COMPLETE', 'REFLEX', 'REFLEX', 'REFLEX']
mean contact force, N: [1.7, 3.2, 4.7, 11.0, 12.1, 13.2]
selected: 5 cm below the start, 4.7 N
```

The deeper presses meet the reflex. They are robot terminations, so `accept=batch.branchable()`
leaves them out whatever their score.
[examples/scoring.py](../examples/scoring.py) has the common terms as short functions to copy:
the distance to a goal, a body's distance and displacement, path length, peak contact force,
tracking error, a contact fraction written step by step in its docstring, and `weighted`.

## 8. How do I select a motion and branch again?

`batch.select(scores)` returns the best index (lowest score first, `maximize=True` for the
highest) or None; `batch.rank(scores)` returns every eligible index, best first. Non-finite scores
are never selected, and equal scores go to the lower id. Two questions stay separate:
- **Which candidates may be selected:** `batch.eligible()`, by default `complete` or `finished`.
  `accept=` replaces it with a set of statuses or a mask, for example `{RolloutStatus.JUDGE}` when
  your callback's stop means success.
- **Which can be continued exactly:** `batch.branchable()`, `complete` or `judge`. Pass it as
  `accept=` to choose only among them. A `finished` or `judge_step` child can be accepted and read,
  but not continued.

<!-- check: python futures-q8 -->
```python
import mujoco
import numpy as np
import mj_franka as mjf

model = mjf.models.load("panda")
panda = mjf.Panda(model, mjf.models.config("panda"))
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
mujoco.mj_forward(model, data)
controller = mjf.CartesianImpedance(panda)
controller.start(data)
parent = controller.capture(data)
pool = mjf.make_pool(controller, workers=4)

pose = controller.pose(data)
rises = np.array([0.02, 0.04, 0.06, 0.08])                     # m, each candidate's lift
ease = 0.5 - 0.5 * np.cos(np.linspace(0, np.pi, 1000))
targets = np.tile(pose, (len(rises), 1000, 1, 1))
targets[:, :, 2, 3] += rises[:, None] * ease
z = data.body("hand").xpos[2]
reached = mjf.stop_in_region(model, "hand", [-np.inf, -np.inf, z + 0.03], [np.inf] * 3)
batch = pool.rollout(parent, targets, terminate=reached)       # success: stop, reason 1

took = batch.terminal.time - batch.start.time                  # s, to the stop or the end
print([mjf.RolloutStatus(s).name for s in batch.status], took.round(3).tolist())
print("eligible by default:", batch.eligible().tolist())       # complete or finished
print("branchable:", batch.branchable().tolist())              # complete or judge
success = {mjf.RolloutStatus.JUDGE}
print("fastest success:", batch.select(took, accept=success))
print("ranked, any continuable:", batch.rank(took, accept=batch.branchable()).tolist())

best = batch.select(took, accept=success)
if best is None:
    raise SystemExit("no candidate reached the region: replan")
child = batch.children[best]                                   # a judge child continues exactly
back = np.tile(batch.terminal.ee[best], (1, 500, 1, 1))
again = pool.rollout(child, back)
print("from its child:", mjf.RolloutStatus(again.status[0]).name)
```

<!-- check: output futures-q8 -->
```text
['COMPLETE', 'JUDGE', 'JUDGE', 'JUDGE'] [1.0, 0.938, 0.781, 0.699]
eligible by default: [True, False, False, False]
branchable: [True, True, True, True]
fastest success: 3
ranked, any continuable: [3, 2, 1, 0]
from its child: COMPLETE
```

`judge` is branchable whatever your code means, so a planner that stops failures with a callback
should select with `batch.eligible()` (or an explicit set) and not `branchable()` alone:
[examples/plan_expand.py](../examples/plan_expand.py) does this. Always handle `None`: every
candidate may stop.

## 9. How do I do this efficiently for thousands of candidates?

Ask for what you score, and nothing else:
- **`children=False`** returns no child checkpoints, the largest per-candidate output. Rerun the
  one you choose, with its id, to get its child.
- **The terminal record** is on by default and enough for any score of where a candidate ended.
- **A trace** only with the groups you read; each group is stored per period.
- **`workers`** up to the cores you can spare. The GIL is released for the whole batch.

<!-- check: python futures-q9 -->
```python
import mujoco
import numpy as np
import mj_franka as mjf

model = mjf.models.load("panda")
panda = mjf.Panda(model, mjf.models.config("panda"))
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
mujoco.mj_forward(model, data)
controller = mjf.Controller(panda)
controller.reset(data.qpos[:7].copy())
parent = mjf.Checkpoint.capture(panda, data, controller)
pool = mjf.make_pool(controller, workers=8)

rng = np.random.default_rng(0)                       # a stand-in for a policy: 4096 actions
ease = (0.5 - 0.5 * np.cos(np.linspace(0, np.pi, 20)))[None, :, None]
actions = data.qpos[:7] + ease * rng.normal(0, 0.05, (4096, 1, 7))     # 4096 x 20 ticks x 7
goal = controller.pose(data)[:3, 3] + [0.0, 0.05, 0.0]

batch = pool.rollout(parent, actions, children=False)        # terminal record only: no copies
value = -np.linalg.norm(batch.terminal.ee[:, :3, 3] - goal, axis=1)
top = batch.rank(value, maximize=True)[:3]           # complete or finished only, by default
print(len(batch), "candidates;", np.sum(batch.eligible()), "eligible; best:", top.tolist())
if len(top) == 0:
    raise SystemExit("every action stopped: replan")

chosen = pool.rollout(parent, actions[top[:1]], ids=batch.ids[top[:1]])  # its child, this time
print("same end, bitwise:", np.array_equal(chosen.terminal.q[0], batch.terminal.q[top[0]]),
      "child:", chosen.children[0] is not None)
```

<!-- check: output futures-q9 -->
```text
4096 candidates; 2342 eligible; best: [3732, 2673, 1739]
same end, bitwise: True child: True
```

**NumPy or C++?** Every score computed after the rollout is NumPy over arrays the batch already
holds: NumPy is enough. C++ is needed only to stop a candidate during simulation, and then only
when the built-in callbacks cannot express the condition.

**What each option costs** (reported, not gated). Measured on siddh (16 workers on CPUs 0–15, 32
candidates of 1000 periods, `Pool` 100 ticks; 30 rounds whose order rotates) on the integrated head
of #101's PR 4, with `bench/trace_cost.py` (run `20261225T044917Z-i101-trace-cost`). The merged
head differs from it only in exception-safe callback cloning, on the calling thread; no worker's
step loop changed. Bare is the wall time of one rollout call; each other value is the median of
paired ratios against the same round's bare call, with a 95% bootstrap interval over rounds. The pairing is within one process, not #105's process pairs, so read these
as sizes, not as gate-grade ratios. Physics was identical to the bare call's in every
configuration.

| Unit | Bare (ms) | Terminal | `children=False` | `["ee"]` | `["ee","load"]` | `trace=True` | 2 bodies | every-step `stop_in_region` |
|---|---|---|---|---|---|---|---|---|
| Pool, free | 14.2 | 1.003 | 1.001 | 1.006 | 1.006 | 1.006 | 1.016 | 1.112 |
| ImpedancePool, free | 14.6 | 0.999 | 1.001 | 1.032 | 1.033 | 1.034 | 1.137 | 1.134 |
| MotionPool (joint position), free | 13.9 | 1.005 | 1.003 | 1.048 | 1.046 | 1.044 | 1.120 | 1.114 |
| TorquePool, free | 15.1 | 1.000 | 1.000 | 1.032 | 1.034 | 1.035 | 1.116 | 1.115 |
| Pool, contact | 14.8 | 0.997 | 0.999 | 1.003 | 1.008 | 1.004 | 1.009 | 1.108 |
| ImpedancePool, contact | 16.2 | 0.991 | 0.991 | 1.009 | 1.021 | 1.016 | 1.113 | 1.108 |
| MotionPool (joint position), contact | 15.3 | 1.000 | 1.001 | 1.026 | 1.035 | 1.035 | 1.122 | 1.110 |
| TorquePool, contact | 14.5 | 1.001 | 1.002 | 1.034 | 1.032 | 1.032 | 1.122 | 1.122 |

- **The terminal record and `children=False` cost nothing measurable:** every ratio is within
  ±1%, and every interval contains 1 or lies within 0.6% of it.
- **A trace costs 0.3–0.8% on `Pool`,** which records it once per 10 ms tick, **and 1–5% on the
  1 ms kernels,** which record it every period. The number of groups barely matters: `["ee"]`
  costs about what all 25 columns do.
- **Two traced bodies cost 1–2% on `Pool` and 11–14% on the 1 ms kernels.** Each traced period
  computes the bodies' world velocities.
- **A callback checked every step costs 11–13% on every kernel.** `stop_in_region` reads the
  post-integration pose after each physics step. A callback that reads only contacts, or one with
  `every_step=False`, avoids most of this; neither was measured.

None of this is gated: #105's protections (G1–G3 and ctest `alloc`) cover unchanged work, and
everything off by default costs nothing. After its first use a pool allocates nothing per batch,
with any combination of these outputs, apart from a callback's worker copies (one `clone()` per
worker per batch, on the calling thread).

## 10. How do I plan while the arm moves?

Give the loop above to `mjf.Mpc`. Its native executor steps the arm every 1 ms on its own thread.
At each decision it observes the arm and predicts its state at the handoff, `lead` seconds later.
It then calls your `plan(request)` on a planner thread with that state as `request.checkpoint`,
and with the targets the arm will have executed by then as `request.committed`. Your planner
branches there, scores and selects exactly as in questions 1 to 8, and returns the winner's
commands, or None to keep executing the committed ones. The executor switches to the returned
plan at the handoff only if it arrived in time and the arm is where the prediction said. If not,
it records why and the arm continues the committed commands, then `fallback` once they run out.

The responsibilities stay where they were. The robot's checks run on the executing arm as they
do in a rollout, and a reflex ends the run. `terminate=` takes the same callbacks to end the run
on the application's condition, with the robot's stop winning at the same step. Scoring stays
your code, now inside `plan`.

The README's [execute and observe](../README.md#4-execute-and-observe) runs the sphere this way,
and CI checks its output. [async_mpc.md](async_mpc.md) is the contract: the request, its timing
and prediction, the handoff, the logs and the six controls. The examples below run it on the
sphere, the plate and a learned policy.

## 11. How do I plan from measurements instead of the simulator's state?

On a robot the planner never sees the executor's world. It sees timestamped measurements, late,
noisy and sometimes missing. `mjf.Mpc(prediction="observed", observe=, policy=, estimator=)`
plans that way in simulation. Each request carries the newest valid `request.record`, measured
at tick m before the request's k, and the camera's newest frames. Your `estimator(record)`
returns a checkpoint built from what you estimate, through `mjf.estimate(controller, record,
joints=...)`, or None to decline. mj_franka advances that estimate through the commands applied
since m and the committed ones to the handoff, with the same predictor, kernels and checkpoints
as above. At the handoff the plan switches only on a fresh measurement that agrees with the
prediction at that measurement's own tick. The executor's exact state, `mpc.oracle()`, is
available only after the run, for evaluation.

The division of labor stays the same: the application estimates the state, and mj_franka
predicts forward from it. [observations.md](observations.md) is the contract: the record, the
estimate, the timing rules, the refusals with their record and command ids, and what a robot
integration must provide. Its replay study compares exact, ideal, noisy and delayed observations
on the sphere and the plate.

## Examples

Each program runs from the installed wheel, writes a report, and CI runs it twice and compares the
reports byte for byte. `mj_franka.examples.sphere_reaches` is a module the README and `scoring.py`
import; it ships with the package as illustrative code, outside the API's compatibility guarantees
([semver_policy.md](semver_policy.md)).

| File | Shows |
|---|---|
| [examples/scoring.py](../examples/scoring.py) | the scoring terms as short functions to copy, and one written from scratch in its docstring, on the README's scene |
| [mj_franka.examples.sphere_reaches](../python/mj_franka/examples/sphere_reaches.py) | the README's scene and its 25 arcs, as a module to import: candidate generation only |
| [examples/plan_expand.py](../examples/plan_expand.py) | motion planning: branch from a node, reject by status (the robot's reflex and the planner's own contact stop) and by the box's terminal pose, rank, expand the best three children |
| [examples/mpc_weights.py](../examples/mpc_weights.py) | MPC on the sphere: the first decision of [mpc.md](mpc.md)'s demo from the batch API, every term scored once, then re-weighted without rerunning physics; it agrees with `SphereMpc`'s own record, and [tests/check_mpc_weights.py](../tests/check_mpc_weights.py) with #38's reference |
| [examples/plate_slide.py](../examples/plate_slide.py) | contact-rich MPC on both arms with the reflex on: hold a force while sliding along a sprung plate, branching in contact every 50 ms, with an all-rejected decision; [plate.md](plate.md) declares its measures and records them |
| [examples/async_mpc_sphere.py](../examples/async_mpc_sphere.py) | question 10 on the sphere, both arms: #38's arcs, score and stall rejection in NumPy, planned through `mjf.Mpc` while the arm moves, ended by `stop_near` at the goal; every executed tick equals its plan's rollout bitwise |
| [examples/plate_mpc.py](../examples/plate_mpc.py) | question 10 on the plate, both arms, reflex on: [plate.md](plate.md)'s force-holding slide through `mjf.Mpc`, with a late decision and an all-rejected one, checked against the C++ consumer |
| [examples/observation_study.py](../examples/observation_study.py) | question 11 on the sphere and the plate, both arms: [observations.md](observations.md)'s replay study, exact against ideal, noisy and delayed records, the corruptions, open-loop replay of the recorded observations, and the numerical checks that gate apart from the reported estimation error |
| [examples/observation_stale.py](../examples/observation_stale.py) | question 11's failure case: a sensing gap while the plate is pushed, deferred and recovered under the policy, and planned on the pre-push state without it, with the decision, record and command ids of each step |
| [examples/async_mpc_policy.py](../examples/async_mpc_policy.py) | question 10 for a learned policy: 64 joint position proposals per decision from a NumPy stub with `children=False`, 150 ms of each executable, `fallback="stop"` |
| [examples/policy_batch.py](../examples/policy_batch.py) | a learned policy's 4096 proposals with `children=False`, an illustrative NumPy value function, and only the chosen one rerun for its child |
| [examples/downstream/terminate.cpp](../examples/downstream/terminate.cpp), [terminate.py](../examples/downstream/terminate.py) | your own C++ stop, built with CMake against the installed wheel and used from Python through the capsule |
