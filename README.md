<h1 align="center">mj_franka</h1>

<p align="center">
  <a href="https://pypi.org/project/mj-franka/"><img src="https://img.shields.io/pypi/v/mj-franka.svg" alt="PyPI"></a>
  <a href="https://pypi.org/project/mj-franka/"><img src="https://img.shields.io/pypi/pyversions/mj-franka.svg" alt="Python"></a>
  <a href="https://github.com/personalrobotics/mj_franka/blob/main/LICENSE"><img src="https://img.shields.io/badge/license-MIT%20%2B%20Apache--2.0-blue.svg" alt="License: MIT and Apache-2.0"></a>
</p>

<p align="center"><strong>Fast, repeatable simulation of the Franka Panda and FR3 for planning, control and learning.</strong></p>

<p align="center">
  <img width="100%" src="https://raw.githubusercontent.com/personalrobotics/mj_franka/e27afbb41369eaa98eb48fc1a03b8bd435823a32/docs/figures/overview.svg" alt="A planner, policy or MPC branches from one checkpoint, evaluates simulated futures and receives state feedback after executing the selected motion.">
</p>

A planner can try several pushes to free a part. Given a hand path from a learned policy,
you can try several elbow trajectories to keep the forearm clear. Model predictive control
(MPC) can weigh a short slide along an obstacle against a longer reach around it.

To compare those motions, start each one from **the same scene and controller state**.
`mj_franka` lets you save that state in [MuJoCo](https://mujoco.org/), simulate alternatives
in parallel and branch again from any outcome. Each candidate runs its own C++ feedback
loop, so contact can deflect the arm or trigger a collision reflex. From Python
or C++, you can compare the resulting motions and replay the one you choose.

<p align="center">
<picture>
  <source media="(prefers-reduced-motion: reduce)" srcset="https://raw.githubusercontent.com/personalrobotics/mj_franka/4871bc93ce7a30276540e813dfea7072540c8d87/docs/assets/mpc_sphere_weights.jpg">
  <img src="https://raw.githubusercontent.com/personalrobotics/mj_franka/4871bc93ce7a30276540e813dfea7072540c8d87/docs/assets/mpc_sphere_weights.webp" width="100%" alt="A simulated Panda ranks 15 reaches. A higher contact penalty changes the first choice from a slide to a clear arc. Both runs reach the goal.">
</picture>
</p>

**One goal, 15 possible reaches.** Should the Panda slide along the sphere or go around it?
Six reaches trigger the collision reflex, five slide and four clear the sphere.
The controller picks a slide. Give contact force 100 times the weight and
[score the same futures again](https://github.com/personalrobotics/mj_franka/blob/main/examples/mpc_weights.py).
This time a clear arc wins.

Both runs replan every 100 ms. With the higher penalty, the Panda spends less time
in contact (0.208 s versus 1.526 s) and takes longer to reach the goal (6.05 s versus 5.22 s).

[Run the demo](https://github.com/personalrobotics/mj_franka#run-the-sphere-demo) · [Watch the FR3](https://raw.githubusercontent.com/personalrobotics/mj_franka/c5c55c1/docs/assets/mpc_sphere_fr3.webp) · [Watch the plate demo](https://github.com/personalrobotics/mj_franka#hold-10-n-while-sliding-along-a-plate) · [Compare three motions](https://github.com/personalrobotics/mj_franka#compare-three-motions) · [Evaluate multiple futures](https://github.com/personalrobotics/mj_franka#evaluate-multiple-futures) · [Command modes](https://github.com/personalrobotics/mj_franka#command-modes)

## Where to start

| If you want to… | Start here |
|---|---|
| Compare actions in a planner or policy | [Branch from a checkpoint](https://github.com/personalrobotics/mj_franka#compare-three-motions) in your process, without a server. |
| Test an existing [libfranka](https://github.com/frankarobotics/libfranka) or [franky](https://github.com/TimSchneider42/franky) program | [Serve a simulated Panda or FR3](https://github.com/personalrobotics/mj_franka#serve-a-libfranka-client) through [franky-sim](https://github.com/TimSchneider42/franky-sim) on Linux. |
| Reuse a controller on hardware | [Share a C++ torque law](https://github.com/personalrobotics/mj_franka/blob/main/docs/hardware.md#torque-laws-on-a-robot) between simulation and a libfranka adapter. Hardware testing is offline only. |
| Match your lab setup | [Mount a tool](https://github.com/personalrobotics/mj_franka#mount-your-own-tool) or [apply measured parameters](https://github.com/personalrobotics/mj_franka#calibrate-your-robot). |

## Install

```sh
pip install mj-franka
python -m mj_franka.quickstart
python -m mj_franka.quickstart --robot fr3
```

Each quickstart moves one simulated joint and reports tracking error and limit use.
You need no robot, server or libfranka installation. The wheels include both arms,
[C++ headers, a static library and a CMake package](https://github.com/personalrobotics/mj_franka/blob/main/docs/cpp.md).

CPython 3.11–3.14 · Linux x86-64 (glibc 2.28+) and macOS arm64 (11+) · MuJoCo 4.2.0 and NumPy.

## Compare three motions

How fast can you move joint 4 by 0.3 radians without the controller stopping the motion?
Try three durations from the same checkpoint. The pool runs all three without advancing
your scene.

With a pool and candidate targets ready, the decision takes four steps: capture, roll out,
choose, run.

```python
start = mjf.Checkpoint.capture(arm, data, control)
batch = pool.rollout(start, targets, ticks)
done = np.flatnonzero(mjf.branchable(batch.status))
if len(done) == 0:
    raise SystemExit("every motion stopped: replan")
best = int(done[0])
control.run(data, targets[best, :ticks[best]])
```

The candidates are ordered by duration. The 100 ms motion exceeds a monitored limit,
so the first one to finish successfully is the 500 ms motion. If every motion stops, there is
nothing to choose: check before indexing.

<details>
<summary>Run the complete example and verify the replay bit for bit</summary>

<!-- check: python branch -->
```python
import mujoco
import numpy as np
import mj_franka as mjf

robot = "panda"  # or "fr3"
model = mjf.models.load(robot)
arm = mjf.Panda(model, mjf.models.config(robot))
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
mujoco.mj_forward(model, data)
control = mjf.Controller(arm)
home = data.qpos[:7].copy()
control.reset(home)
start = mjf.Checkpoint.capture(arm, data, control)

# Move joint 4 by 0.3 rad in 0.1, 0.5 or 1 second. Each tick is 10 ms.
ticks = np.array([10, 50, 100], dtype=np.int32)
targets = np.tile(home, (len(ticks), ticks.max(), 1))
for i, n in enumerate(ticks):
    targets[i, :n, 3] += 0.15 * (1 - np.cos(np.linspace(0, np.pi, n + 1)[1:]))

pool = mjf.Pool(arm, workers=3)
batch = pool.rollout(start, targets, ticks)
# Candidates are ordered by duration. Pick the shortest one that ran to its end.
done = np.flatnonzero(mjf.branchable(batch.status))
if len(done) == 0:
    raise SystemExit("every motion stopped: replan")
best = int(done[0])

control.run(data, targets[best, :ticks[best]])
end = mjf.Checkpoint.capture(arm, data, control)
predicted = batch.children[best]
assert end.world.tobytes() == predicted.world.tobytes()
assert end.controller.tobytes() == predicted.controller.tobytes()
print(f"Replayed {ticks[best]} ticks. Scene and controller match bit for bit.")
```

<!-- check: output branch -->
```text
Replayed 50 ticks. Scene and controller match bit for bit.
```

The assertions compare the simulated scene and controller history with the selected
rollout's final checkpoint. Change `robot` to `"fr3"` to try the same code on the FR3.
Both profiles use the `Panda` class.

</details>

[Move one joint](https://github.com/personalrobotics/mj_franka/blob/main/docs/guide.md#move-one-joint) · [Branch during contact](https://github.com/personalrobotics/mj_franka/blob/main/docs/guide.md#a-contact-checkpoint-and-its-siblings) · [Use your own scene](https://github.com/personalrobotics/mj_franka/blob/main/docs/api.md) · [C++ example](https://github.com/personalrobotics/mj_franka/blob/main/docs/guide.md#the-same-in-c)

## Evaluate multiple futures

A motion planner expanding a search node, an MPC controller comparing candidate trajectories and a
learned policy proposing several actions all do the same thing: simulate several futures from one
state, then keep one. Three responsibilities decide what happens to each future, and they never mix.

| | Who decides | When | What you see |
|---|---|---|---|
| **Robot termination** | mj_franka | during simulation, always | its reflexes, limits and faults stop a candidate: `batch.status` and `batch.terminal.cause` |
| **Application termination** | your application | during simulation, optional | a compiled callback, `terminate=`, stops a candidate with your code: status `judge` or `judge_step`, the code in `reason` and `terminal.app_reason` |
| **Scoring** | your application | after simulation | your own NumPy (or C++) over the arrays the batch returns |

Stop a candidate during simulation only when continuing is wasteful or meaningless, for example
once it touches something it must never touch. Otherwise let it run and score it afterwards.
When the robot and your callback stop the same step, the robot's status and cause are kept and
your code goes in `app_reason`.

<p align="center">
  <img width="100%" src="https://raw.githubusercontent.com/personalrobotics/mj_franka/aa1bb763c65cb153002d6b8b1f83a215ce9cd448/docs/figures/evaluate-futures.svg" alt="One checkpoint branches into five futures. The robot's reflex stops one, and the application's own condition stops another. The three that complete receive the application's costs, 0.42, 0.17 and 0.55. The future with cost 0.17 is selected, and its final checkpoint becomes the parent of the next rollouts.">
</p>

**One checkpoint, five futures.** The robot's reflex ends one (red, robot termination). The
application's own condition ends another (amber, application termination). Your code scores the
three that complete (purple, scoring afterwards), and the child of the selected one, 0.17, becomes
the parent of the next rollouts.

In the example below, a fixed sphere stands between the hand and a goal. From one checkpoint, 25
reaches run in parallel, each an arc that bulges down or up by its own offset and moves the tool
at a nominal average speed of 10 cm/s, so a wide arc is still on its way when the 3.5 s horizon
ends.
[`mj_franka.examples.sphere_reaches`](https://github.com/personalrobotics/mj_franka/blob/main/python/mj_franka/examples/sphere_reaches.py)
builds the scene and the arcs, so the program shows only the calls you make. It ships with the
package as illustrative code, outside the API's
[compatibility guarantees](https://github.com/personalrobotics/mj_franka/blob/main/docs/semver_policy.md).
The reflex stops the arcs that dive into the sphere. The application's cost is the distance left
to the goal plus a weight times the peak contact force, from a `load` trace and nothing else. With
0.002 m/N, a slide along the sphere wins; with 0.2 m/N, an arc that clears it. The second batch starts from the
selected future's final checkpoint.

<!-- check: python futures -->
```python
import sys

import numpy as np
import mj_franka as mjf
from mj_franka.examples.sphere_reaches import OFFSETS, reaches, scene  # the scene, 25 arcs

panda, data, goal = scene()
controller = mjf.CartesianImpedance(panda)          # 1. choose a controller
controller.start(data)
pool = mjf.make_pool(controller, workers=8)         #    and build its batch kernel
parent = controller.capture(data)                   # 2. capture a checkpoint
batch = pool.rollout(parent, reaches(controller.pose(data), goal), trace=["load"])  # 3. roll out


def peak_force(batch):                              # N: the largest force at the reflex site
    force = np.linalg.norm(batch.series("load")[..., 7:10], axis=-1)
    return np.where(batch.valid, force, 0).max(axis=1)


def cost(batch, weight):                            # m left to the goal + weight (m/N) x peak N
    return np.linalg.norm(batch.terminal.ee[:, :3, 3] - goal, axis=1) + weight * peak_force(batch)


print(f"{np.sum(batch.status == mjf.RolloutStatus.REFLEX)} of 25 stopped by the reflex")
ok = batch.branchable()                             # 4. the futures that can be continued
best = batch.select(cost(batch, 0.002), accept=ok)  # 5. score and select: an index, or None
around = batch.select(cost(batch, 0.2), accept=ok)
if best is None or around is None:
    sys.exit("every reach stopped: keep the parent and replan")
print(f"0.002 m/N: the arc at {OFFSETS[best] * 100:+.1f} cm, peak {peak_force(batch)[best]:.0f} N")
print(f"0.2 m/N: the arc at {OFFSETS[around] * 100:+.1f} cm, peak {peak_force(batch)[around]:.0f} N")

child = batch.children[best]                        # 6. branch again from where it ended
again = pool.rollout(child, reaches(batch.terminal.ee[best], goal), trace=["load"])
then = again.select(cost(again, 0.002), accept=again.branchable())
if then is None:
    sys.exit("every reach from the child stopped: replan")
left = np.linalg.norm(again.terminal.ee[then, :3, 3] - goal)
print(f"then: the arc at {OFFSETS[then] * 100:+.1f} cm ends {left * 1000:.0f} mm from the goal")
```

<!-- check: output futures -->
```text
10 of 25 stopped by the reflex
0.002 m/N: the arc at +2.5 cm, peak 13 N
0.2 m/N: the arc at +10.0 cm, peak 0 N
then: the arc at -2.5 cm ends 1 mm from the goal
```

`accept=batch.branchable()` selects only among futures that can be continued exactly, and `select`
returns None when none qualifies: check it before indexing. All of this
is simulation; the hardware adapters have been tested offline only.

[Guide: evaluate multiple futures](https://github.com/personalrobotics/mj_franka/blob/main/docs/futures.md) · [Write a scoring function](https://github.com/personalrobotics/mj_franka/blob/main/examples/scoring.py) · [Your own stop in C++](https://github.com/personalrobotics/mj_franka/blob/main/docs/futures.md#4-can-i-define-my-own-termination-conditions)

## Run the sphere demo

From a [source checkout](https://github.com/personalrobotics/mj_franka) with the package installed,
compare the arms, vary stiffness or increase the penalty on force.

```sh
python examples/mpc_sphere.py
python examples/mpc_sphere.py --robot fr3
python examples/mpc_sphere.py --stiffness 400
python examples/mpc_sphere.py --w-contact 5
python examples/async_mpc_sphere.py               # the planner in NumPy, through mf.Mpc
python examples/async_mpc_sphere.py --robot fr3
```

For the interactive [ssmjviser](https://pypi.org/project/ssmjviser/) viewer, install
`pip install "mj-franka[viewer]"` on Python 3.11+ and run `python examples/mpc_sphere_view.py`.

## How it works

### 1. Propose motions

<p align="center">
  <img width="100%" src="https://raw.githubusercontent.com/personalrobotics/mj_franka/e27afbb41369eaa98eb48fc1a03b8bd435823a32/docs/figures/propose-motions.svg" alt="A planner, learned policy or MPC proposes motions using joint or Cartesian commands, Cartesian impedance or torque control.">
</p>

In the sphere demo, the controller proposes 15 arcs for the tool. Each starts where the
moving arm is predicted to be in 100 ms, when the next plan can take over. Each rollout
runs Cartesian impedance control at 1 kHz for up to 3.5 seconds. You can also hold the target path fixed and vary the
stiffness and damping to compare how the arm responds to contact.

Each command mode has a batch kernel. `Pool` takes timed joint targets and `ImpedancePool` Cartesian
impedance. `TorquePool`, `JointImpedancePool`, `MotionPool` (joint position and velocity) and
`CartesianMotionPool` (pose and twist) take the other command modes ([rollout.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/rollout.md)).
For any control, `mj_franka.make_pool(control, workers=8)` builds its batch kernel:
[examples/make_pool_branching.py](https://github.com/personalrobotics/mj_franka/blob/main/examples/make_pool_branching.py)
branches across two command modes with it.
The [command modes](https://github.com/personalrobotics/mj_franka#command-modes) determine how each candidate drives the arm.

### 2. Simulate many futures

A **checkpoint** saves the state needed to resume a simulation at a control boundary.
Imagine a Franka pressing against a surface. Joint positions and velocities alone tell
you neither the last torque the controller commanded nor how the solver resolved contact.

<p align="center">
  <img width="100%" src="https://raw.githubusercontent.com/personalrobotics/mj_franka/e27afbb41369eaa98eb48fc1a03b8bd435823a32/docs/figures/simulate-futures.svg" alt="Each Cartesian impedance rollout restores MuJoCo state, solver warm start, last published torque and reflex state. It runs its own 1 kHz feedback loop and returns a final checkpoint, status and optional trace.">
</p>

The checkpoint includes MuJoCo’s integration state for the whole scene, including the
solver’s warm start, and the controller’s history. For [Cartesian impedance](https://github.com/personalrobotics/mj_franka/blob/main/docs/impedance.md),
that history includes the last published torque and the collision reflex state. You supply
the target poses and gains for each candidate.

Each worker restores the same checkpoint without advancing your scene. A reflex can stop
one rollout while the others continue. Each **final checkpoint** captures the state where
that rollout ended. Branch again from there, or restore the original checkpoint and replay
the same inputs bit for bit on the same build and platform.

### 3. Evaluate and select

The robot's reflex rejects some reaches on its own; your code scores the rest after the rollout
([Evaluate multiple futures](https://github.com/personalrobotics/mj_franka#evaluate-multiple-futures)).
In the [sphere example](https://github.com/personalrobotics/mj_franka/blob/main/docs/mpc.md), the
score is the final distance to the goal, the mean contact force and the path length, and a stall
is rejected too.

<p align="center">
  <img width="100%" src="https://raw.githubusercontent.com/personalrobotics/mj_franka/ff1076545fd463bc7343ecda3651b59bcc315147/docs/figures/evaluate-select.svg" alt="Six stops, five slides and four clear paths. The selected arc changes from a slide at +9 cm to a clear path at −20 cm.">
</p>

At the first Panda decision, a force weight of `0.05` selects a slide with a +9 cm arc offset, and
`--w-contact 5` a clear reach at −20 cm, from the same candidates
([examples/mpc_weights.py](https://github.com/personalrobotics/mj_franka/blob/main/examples/mpc_weights.py)
re-weights them without rerunning physics).

### 4. Execute and observe

<p align="center">
  <img width="100%" src="https://raw.githubusercontent.com/personalrobotics/mj_franka/e27afbb41369eaa98eb48fc1a03b8bd435823a32/docs/figures/execute-observe.svg" alt="Timed joint targets share a joint impedance law across MuJoCo and the Panda and FR3 hardware adapters. State feedback drives control and replanning. Hardware adapters have been tested offline only.">
</p>

For timed joint targets, [the same C++ controller](https://github.com/personalrobotics/mj_franka/blob/main/docs/guide.md#one-target-sequence-three-paths)
interpolates the reference and computes joint torques from simulated or measured state.
In the sphere demo, the arm follows the start of the winning trajectory while the planner
uses the latest observation to choose the next one.

`mj_franka.Mpc` runs that loop for any control. Its native executor steps the arm every 1 ms on
its own thread. Each decision observes the arm, predicts its state at the handoff, and calls your
`plan(request)` with that prediction as a checkpoint, while the arm keeps executing its committed
targets. The executor switches to your plan at the handoff if it arrived in time and the arm is
where the prediction said. Below, the planner is the futures example's:

<!-- check: python async-mpc -->
```python
import numpy as np
import mj_franka as mjf
from mj_franka.examples.sphere_reaches import reaches, scene  # the scene, 25 arcs

panda, data, goal = scene()
controller = mjf.CartesianImpedance(panda)
controller.start(data)
pool = mjf.make_pool(controller, workers=8)


def plan(request):                                  # on the planner's thread, while the arm moves
    targets = reaches(request.committed[-1], goal)  # from the last committed target
    batch = pool.rollout(request.checkpoint, targets, trace=["load"])  # at the predicted handoff
    force = np.linalg.norm(batch.series("load")[..., 7:10], axis=-1)
    peak = np.where(batch.valid, force, 0).max(axis=1)
    left = np.linalg.norm(batch.terminal.ee[:, :3, 3] - goal, axis=1)
    best = batch.select(left + 0.002 * peak, accept=batch.branchable())
    return None if best is None else targets[best]  # None: keep executing the committed plan


mpc = mjf.Mpc(controller, planner=plan, lead=0.1, horizon=3.5, fallback="hold",
              terminate=mjf.stop_near(controller, goal, 0.01),   # end the run at the goal
              clock=mjf.MpcClock.DETERMINISTIC, delay=0.04,      # 40 ms of planning, declared
              max_ticks=20000)                                   # at most 20 s
mpc.start(controller.capture(data), np.tile(controller.pose(data), (100, 1, 1)))  # 100 ms at rest
mpc.wait()
kinds = [mjf.MpcEventKind(int(k)).name.lower() for k in mpc.events()["kind"]]
final = mpc.final_result().status
print(f"{mpc.status.name.lower()} at the goal: {final.name.lower()}, "
      f"branchable {mjf.branchable(final)}")
print(f"every handoff switched: {kinds.count('switched') == len(kinds) > 0}")
```

<!-- check: output async-mpc -->
```text
terminated at the goal: judge, branchable True
every handoff switched: True
```

The deterministic clock charges each decision its declared delay, so the run is the same on any
host; the default clock measures the planner's real time.

[Plan while the arm moves](https://github.com/personalrobotics/mj_franka/blob/main/docs/async_mpc.md) · [The sphere demo in Python](https://github.com/personalrobotics/mj_franka/blob/main/examples/async_mpc_sphere.py) · [A learned policy's proposals](https://github.com/personalrobotics/mj_franka/blob/main/examples/async_mpc_policy.py)

**Hardware status.** The [hardware adapters](https://github.com/personalrobotics/mj_franka/blob/main/docs/hardware.md)
use [libfranka](https://github.com/frankarobotics/libfranka) (0.9.2 for the Panda, 0.21.3 for the FR3)
or, on the Panda, [franky](https://github.com/TimSchneider42/franky), for timed joint targets.
They have been tested offline only. On a physical arm, the
application must estimate the scene state from observations. Exact replay applies to
simulation.

#### Hold 10 N while sliding along a plate

How should the arm move to keep pressing with 10 N as the surface rises? The simulated
Panda slides 15 cm along a plate that rises 13 mm. With a fixed target height, the arm
presses harder as it moves uphill. Every 50 ms, MPC tries 31 target heights in simulation
and compares the predicted forces over the next half second.

<p align="center">
<picture>
  <source media="(prefers-reduced-motion: reduce)" srcset="https://raw.githubusercontent.com/personalrobotics/mj_franka/09af4dfd26a7e57d4ebe6a88e471d4fbcf4b6708/docs/assets/mpc_plate.jpg">
  <img width="100%" src="https://raw.githubusercontent.com/personalrobotics/mj_franka/09af4dfd26a7e57d4ebe6a88e471d4fbcf4b6708/docs/assets/mpc_plate.webp" alt="A simulated Panda slides uphill. Open-loop force rises to 13.3 N while MPC stays near 10 N. At one decision, six of 31 futures trigger the reflex and MPC selects the remaining trajectory with the smallest RMS force error.">
</picture>
</p>

At the decision shown, six futures trigger the collision reflex. Of the remaining 25,
MPC picks the one with the smallest RMS force error, executes its first 50 ms and replans.
Over the same 3.275 s slide, the RMS error is 1.669 N with a fixed target height and
0.196 N with MPC.

[Run the plate example](https://github.com/personalrobotics/mj_franka/blob/main/examples/plate_mpc.py) · [See the setup and results for both arms](https://github.com/personalrobotics/mj_franka/blob/main/docs/plate.md)

## Command modes

For joint, Cartesian and torque commands, we check filtering and rate limiting against
[libfranka](https://github.com/frankarobotics/libfranka) 0.9.2 for the Panda and
[0.21.3 for the FR3](https://github.com/personalrobotics/mj_franka/blob/main/docs/fr3.md). MuJoCo simulates the mechanics.
The robot’s internal tracking and collision reflexes are simulation models.

| What you send | Simulation on either arm | Hardware adapter (Panda: libfranka 0.9.2; FR3: 0.21.3) |
|---|---|---|
| Timed joint targets | [`Controller`](https://github.com/personalrobotics/mj_franka/blob/main/docs/contract.md) | Joint impedance via libfranka, or on the Panda via [franky](https://github.com/TimSchneider42/franky) |
| Joint positions or velocities | [`Motion`](https://github.com/personalrobotics/mj_franka/blob/main/docs/motion.md) | libfranka joint commands |
| Tool poses or velocities | [`CartesianMotion`](https://github.com/personalrobotics/mj_franka/blob/main/docs/cartesian.md) | libfranka Cartesian commands |
| Seven joint torques | [`TorqueControl`](https://github.com/personalrobotics/mj_franka/blob/main/docs/torque.md) | C++ `TorqueLaw` via libfranka |
| Tool pose, stiffness and damping | [`CartesianImpedance`](https://github.com/personalrobotics/mj_franka/blob/main/docs/impedance.md) | Same external impedance law via libfranka |
| A desired joint state each millisecond | [`JointImpedance`](https://github.com/personalrobotics/mj_franka/blob/main/docs/api.md#the-three-layers): the robot's internal joint impedance controller alone, with no filter or rate limiter | Simulation only. Used by the [FCI server](https://github.com/personalrobotics/mj_franka#serve-a-libfranka-client). |
| Motion generator with internal Cartesian impedance | [Modeled controller](https://github.com/personalrobotics/mj_franka/blob/main/docs/motion.md#under-the-internal-cartesian-impedance-controller) | Simulation only |
| Motion generator with an external torque law | [Combined motion](https://github.com/personalrobotics/mj_franka/blob/main/docs/motion.md#with-an-external-torque) | Simulation only |

No adapter has run on a physical robot yet. [What runs where, and how each is checked](https://github.com/personalrobotics/mj_franka/blob/main/docs/matrix.md)

## Serve a libfranka client

<p align="center">
  <img width="100%" src="https://raw.githubusercontent.com/personalrobotics/mj_franka/e27afbb41369eaa98eb48fc1a03b8bd435823a32/docs/figures/existing-client.svg" alt="An existing libfranka or franky client sends commands to a local franky-sim FCI server. mj_franka simulates a Panda or FR3 and returns state and contact forces.">
</p>

Already have a [libfranka](https://github.com/frankarobotics/libfranka) or
[franky](https://github.com/TimSchneider42/franky) application?
Point your client at `127.0.0.1` to control a simulated Panda or FR3 through the Franka Control
Interface (FCI). [franky-sim](https://github.com/TimSchneider42/franky-sim) handles the protocol.
`mj_franka` simulates the arm and returns contact forces to your program. In the
[franky test](https://github.com/personalrobotics/mj_franka/blob/main/docs/fci.md#franky-sim),
the client presses down until its force reaction stops the motion, then lifts.
Remove the table and the same client reaches its timeout.

From a source checkout on Linux x86-64, choose the environment that matches your client.
Use separate virtual environments for the two arms.

```sh
# Panda, protocol v5 (libfranka 0.9.2)
pip install mj-franka -r tests/requirements-fci-franky-sim-panda.txt
python -m mj_franka.fci_franky_sim --robot panda --host 127.0.0.1
```

```sh
# Original FR3, protocol v10 (libfranka 0.18–0.21)
pip install mj-franka -r tests/requirements-fci-franky-sim.txt
python -m mj_franka.fci_franky_sim --robot fr3 --host 127.0.0.1
```

The Panda server needs a C compiler on first use. For simulation on a kernel without
real-time support, set `RealtimeConfig::kIgnore` in the client. See the
[FCI guide](https://github.com/personalrobotics/mj_franka/blob/main/docs/fci.md) for protocol versions, feedback and limitations.
[libfranka-sim](https://github.com/BarisYazici/libfranka-sim) is a separate server.

## Mount your own tool

Load either arm without the hand and attach your tool at the `flange` site, libfranka's flange
frame, with MuJoCo's `MjSpec`. Mark the tool center point and the wrench reference with sites. The
tool's mass, center of mass and inertia are the robot's end effector, the values Desk configures,
not an additional `setLoad` payload. Checkpoints record the tool, so a restore into a different
attachment is refused.

```sh
python examples/mounted_tool.py --robot panda
python examples/mounted_tool.py --robot fr3
```

The example, from a source checkout, mounts a pusher with an offset, rotated TCP on each arm. It
checks the frames against Franka's kinematics, gravity compensation, the wrench estimate for an
off-axis contact and bitwise replay from a checkpoint in contact.
[Models, frames and loads](https://github.com/personalrobotics/mj_franka/blob/main/docs/api.md#models)

## Calibrate your robot

If you measure joint friction on your arm, apply it to a fresh model and keep the
packaged defaults for comparison. The baseline ID ties the measurement to the model
you started from.

<!-- check: python readme-calibration -->
```python
from mj_franka import models

calibration = {
    "schema_version": 1,
    "robot": "fr3",
    "base_model": models.baseline_id("fr3"),
    "joints": {"joint2": {"frictionloss": 0.18}},  # illustrative, in N·m
}
model = models.load("fr3", calibration=calibration)
print(model.joint("joint2").frictionloss[0])
```

<!-- check: output readme-calibration -->
```text
0.18
```

You can also pass a JSON file, or a YAML file with `pip install "mj-franka[calibration]"`.
Use `models.spec()` for direct MuJoCo edits. The [model guide](https://github.com/personalrobotics/mj_franka/blob/main/docs/api.md#models)
shows how to audit the changes and export the compiled model to C++.

## Performance and fidelity

| What we checked | Result |
|---|---|
| Replay | On both arms in the [0.4 sphere example](https://github.com/personalrobotics/mj_franka/blob/main/docs/mpc.md#run-it), every executed step matched the selected trace bit for bit, including during contact. Exact continuation requires the same model, configuration, build and platform. |
| Planning time | In an [earlier Panda benchmark](https://github.com/personalrobotics/mj_franka/blob/main/docs/mpc.md#timing-on-one-host) on a Linux Threadripper PRO 7975WX, 15 CPU workers evaluated 15 reaches with a 3.5 s horizon in a median 36.4 ms per decision. [0.4 benchmark results](https://github.com/personalrobotics/mj_franka/blob/main/docs/benchmark.md#04-against-03-98) cover native rollouts and controller timing. |
| Franka behavior | We compare commands against pinned libfranka versions. The internal controllers, contact response and reflexes are simulation models. See [known gaps](https://github.com/personalrobotics/mj_franka/blob/main/docs/matrix.md#known-gaps) for Panda dynamics differences and FR3 false self-contacts. |

## Upgrading from 0.5

0.6 moves to MuJoCo 4.2.0 and drops CPython 3.10; it supports 3.11–3.14. C++ consumers should use
`find_package(mj_franka 0.6 CONFIG REQUIRED)`. Under 4.2 the packaged models compile to the same
physics values within round-off, but simulated results are not bitwise 0.5's: a trajectory may
differ in the last bits from the first tick, and a run near a threshold, such as a reflex, may
end a few periods earlier or later.

**Every `model_id` value changes in 0.6** (#220). Under MuJoCo 4.2 the compiled model stores
each asset file's full path. In 0.5 that path was part of the hashed model, so the same model
loaded from two directories or installations had two ids, and their checkpoints were refused
across them. 0.6 hashes every compiled value except the asset paths
([design](https://github.com/personalrobotics/mj_franka/blob/main/docs/design/model_identity.md)).
A model now has one id wherever it is loaded, and every real model change still changes it. Ids
recorded by 0.5, such as `calibration_report()["model_id"]`, are not comparable with 0.6's.
Checkpoints live in memory only, so none carries a 0.5 id into 0.6.

0.6 removes the 0.4 rollout forms that 0.5 deprecated. Code that ran without deprecation warnings
on 0.5 needs no change for this. The supported raw-buffer forms stay: C++ `Pool::rollout(const
Batch&)` with `Batch::rollout_results`, and Python's `Pool.rollout(parent_world,
parent_controller, targets, ticks)`, which still returns its dict.

- **C++.** `Pool::rollout`'s `RunResult*` overloads, `Batch::results`, and `ImpedancePool::rollout`'s
  `ImpedanceResult*` overload are gone, with `ImpedanceResult`. Pass `RolloutResult*` instead.
  `Controller::run` still returns a `RunResult`.

  ```cpp
  // 0.5, deprecated
  std::vector<mj_franka::RunResult> results(n);
  pool.rollout(cp, targets, T * 7, ticks, n, children, results.data());
  if (results[i].stop == mj_franka::Stop::kReflex) ...  // results[i].ticks, .stop_substep
  batch.results = run_results;                          // Batch's 0.4 field

  // 0.6
  std::vector<mj_franka::RolloutResult> results(n);
  pool.rollout(cp, targets, T * 7, ticks, n, children, results.data());
  if (results[i].status == mj_franka::RolloutStatus::kReflex) ...  // .periods, .stop_step
  batch.rollout_results = rollout_results;
  ```

- **Python.** A `RolloutBatch` is no longer subscriptable: read its attributes. `Pool.rollout`
  no longer takes `ticks=`, and `ImpedancePool.rollout` no longer takes `checkpoint=`. Float
  `periods` raise `TypeError`; pass int32.

  ```python
  # 0.5, deprecated
  out = pool.rollout(cp, targets, ticks=n)
  out["children"], out["stop"], out["ticks"], out["stop_substep"]
  out = ipool.rollout(checkpoint=cp, targets=targets, periods=np.full(8, 1000.0))
  out["status"], out["periods"], out["trace"]

  # 0.6
  out = pool.rollout(cp, targets, n)        # or periods=n
  out.children, out.status, out.periods, out.stop_step
  out = ipool.rollout(cp, targets, np.full(8, 1000, np.int32))
  out.status, out.periods, out.trace
  ```

  `status` holds `RolloutStatus` values: `COMPLETE` where 0.4 said `Stop.NONE` or
  `MotionStatus.RUNNING`, `REFLEX`, `LIMIT`, `JUDGE` for `Stop.TASK`, and `STOP_FORCE` for
  `MotionStatus.STOPPED`. `stop_step` is 0 for a run that did not stop, where 0.4's
  `stop_substep` gave the tick's substeps. The
  [compatibility table](https://github.com/personalrobotics/mj_franka/blob/main/docs/rollout.md#compatibility-with-04)
  maps every 0.4 call.

## Upgrading from 0.4

0.5 adds a common rollout and checkpoint contract, outcomes, selection and application
termination, and planning while the arm moves. C++ consumers should use
`find_package(mj_franka 0.5 CONFIG REQUIRED)`.

- Checkpoints have a new layout (`world | controller | control | law | extra`), and a 0.4
  checkpoint is refused. A tick checkpoint migrates with `Checkpoint::from_state(...)`, as in
  0.4; a 1 ms control's must be re-captured, and its state is now `control()`, not `extra()`.
- `TorqueLaw` gained `state_size()`, `save_state`, `restore_state` and `state_id()`: recompile
  C++ laws. A batch kernel refuses a law that leaves `state_size()` undeclared; a law without
  state returns 0.
- The 0.4 batch calls still work in 0.5, with deprecation warnings; 0.6 removes them. The
  [compatibility table](https://github.com/personalrobotics/mj_franka/blob/main/docs/rollout.md#compatibility-with-04) maps each to its 0.5 form.
- Python periods are int32 on every kernel. `ImpedancePool` counts only executed physics
  steps when the torque rate check rejects a command, so `steps` can be one less than in 0.4.
- C++ code using `SphereMpc` must be recompiled. `MpcStatus` and `MpcEventKind` keep their
  values and gain new ones.

See [the API](https://github.com/personalrobotics/mj_franka/blob/main/docs/api.md#checkpoints) for detail.

## Upgrading from 0.3

0.4 adds Panda server support, internal Cartesian impedance, combined motions and
per-robot calibration. It also changes collision geometry, finger dynamics and FR3 link
inertials. C++ consumers should use `find_package(mj_franka 0.4 CONFIG REQUIRED)`.

- Every packaged model changed, so a checkpoint made on a 0.3 model is refused.
- `grasp_force` now specifies the total across both fingers. The default 60 N applies
  30 N per finger. To match a previous per-finger command, double it only if the result
  fits the packaged hand's 70 N maximum. Higher totals are refused.
- Arm links now collide with each other and with a mounted tool, except the pairs Franka's
  description excludes.
- `FrankaRobot(host, robot)` takes the robot's name, `"panda"` or `"fr3"`.
- `TorqueControl` checks the torque rate as the robot does. With libfranka's limiter off, a
  step of more than 1 N m in one period faults; `check_rate=False` turns the check off.

[What runs where](https://github.com/personalrobotics/mj_franka/blob/main/docs/matrix.md) ·
[Known gaps](https://github.com/personalrobotics/mj_franka/blob/main/docs/matrix.md#known-gaps) ·
[Release notes](https://github.com/personalrobotics/mj_franka/releases/tag/v0.4.0) · [Compatibility policy](https://github.com/personalrobotics/mj_franka/blob/main/docs/semver_policy.md)

## License

[MIT](https://github.com/personalrobotics/mj_franka/blob/main/LICENSE) for the library. The [Panda](https://github.com/personalrobotics/mj_franka/blob/main/python/mj_franka/models/panda/NOTICE)
and [FR3](https://github.com/personalrobotics/mj_franka/blob/main/python/mj_franka/models/fr3/NOTICE) models and the
[libfranka rate limiter and filter](https://github.com/personalrobotics/mj_franka/blob/main/src/franka_rate.hpp) retain their Apache-2.0 licenses.
