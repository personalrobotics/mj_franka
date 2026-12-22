<h1 align="center">mj_franka</h1>

<p align="center">
  <a href="https://pypi.org/project/mj-franka/"><img src="https://img.shields.io/pypi/v/mj-franka.svg" alt="PyPI"></a>
  <a href="https://pypi.org/project/mj-franka/"><img src="https://img.shields.io/pypi/pyversions/mj-franka.svg" alt="Python"></a>
  <a href="https://github.com/personalrobotics/mj_franka/blob/main/LICENSE"><img src="https://img.shields.io/badge/license-MIT%20%2B%20Apache--2.0-blue.svg" alt="License: MIT and Apache-2.0"></a>
</p>

<p align="center"><strong>Simulate many futures. Choose one. Execute it in simulation or on your Franka. Repeat.</strong></p>

<p align="center">
  <img width="100%" src="https://raw.githubusercontent.com/personalrobotics/mj_franka/e27afbb41369eaa98eb48fc1a03b8bd435823a32/docs/figures/overview.svg" alt="A planner, policy or MPC branches from one checkpoint, evaluates simulated futures and receives state feedback after executing the selected motion.">
</p>

Which push will free a part without triggering the collision reflex? If a learned policy
gives you one path for the hand, which elbow trajectory keeps the forearm clear?
Can a moving arm reach its goal faster by sliding along an obstacle?

`mj_franka` lets you try each motion from the same [MuJoCo](https://mujoco.org/) and
controller state. Run the alternatives in parallel on a **Franka Panda** or **Franka Research 3**
from Python or C++. Each simulated arm runs its own feedback loop in C++.

<p align="center">
<picture>
  <source media="(prefers-reduced-motion: reduce)" srcset="https://raw.githubusercontent.com/personalrobotics/mj_franka/06c98ba/docs/assets/mpc_sphere.jpg">
  <img src="https://raw.githubusercontent.com/personalrobotics/mj_franka/06c98ba/docs/assets/mpc_sphere.webp" width="100%" alt="A simulated Panda chooses among paths that stop at a sphere, slide over it or go around it.">
</picture>
</p>

**One goal, 15 possible reaches.** The Panda keeps moving while model predictive control
(MPC) evaluates the paths shown above. Each starts where the arm is predicted to be
100 ms later. At the first decision, five reaches trigger the collision reflex, six slide
along the sphere and four clear it. The planner picks a slide.

On [one Linux host](https://github.com/personalrobotics/mj_franka/blob/main/docs/mpc.md#timing-on-one-host),
15 CPU workers took a median **36.4 ms** to look **3.5 seconds ahead**. Every executed
step in the simulated Panda run matched the selected rollout bit for bit, including in contact.

[Run the demo](https://github.com/personalrobotics/mj_franka#run-the-sphere-demo) · [Watch the FR3](https://raw.githubusercontent.com/personalrobotics/mj_franka/c5c55c1/docs/assets/mpc_sphere_fr3.webp) · [Compare three motions](https://github.com/personalrobotics/mj_franka#compare-three-motions) · [Command modes](https://github.com/personalrobotics/mj_franka#command-modes) · [Existing clients](https://github.com/personalrobotics/mj_franka#serve-a-libfranka-client)

## Install

```sh
pip install mj-franka
python -m mj_franka.quickstart
python -m mj_franka.quickstart --robot fr3
```

Each quickstart moves one simulated joint and reports tracking error and limit use.
You need no robot, server or libfranka installation. The wheels include both arms,
[C++ headers, a static library and a CMake package](https://github.com/personalrobotics/mj_franka/blob/main/docs/cpp.md).

CPython 3.10–3.14 · Linux x86-64 (glibc 2.28+) and macOS arm64 (11+) · MuJoCo 3.14.0 and NumPy.

## 1. Propose motions

<p align="center">
  <img width="100%" src="https://raw.githubusercontent.com/personalrobotics/mj_franka/e27afbb41369eaa98eb48fc1a03b8bd435823a32/docs/figures/propose-motions.svg" alt="A planner, learned policy or MPC proposes motions using joint or Cartesian commands, Cartesian impedance or torque control.">
</p>

A planner can try different pushes. A learned policy can sample several action sequences.
An MPC controller can vary the next reach. You can also keep the same tool trajectory
and vary the stiffness and damping to see how the arm responds to contact.

Both arms come with a hand or a bare flange for [your own tool](https://github.com/personalrobotics/mj_franka#mount-your-own-tool).
The [command modes](https://github.com/personalrobotics/mj_franka#command-modes) determine how each candidate drives the arm.

## 2. Simulate many futures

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

## 3. Evaluate and select

You choose the objective. In the [sphere example](https://github.com/personalrobotics/mj_franka/blob/main/docs/mpc.md),
we use the execution status and trajectory trace to reject stops and stalls. We score
the remaining reaches by their final distance to the goal, mean external force and path length.

<p align="center">
  <img width="100%" src="https://raw.githubusercontent.com/personalrobotics/mj_franka/e27afbb41369eaa98eb48fc1a03b8bd435823a32/docs/figures/evaluate-select.svg" alt="At the first decision, five reaches stop, six slide and four clear the sphere. Raising the force weight tenfold changes the winner from a 6 cm slide arc to a 16 cm detour.">
</p>

With a small penalty on force, the arm slides along the sphere. Increase that penalty
tenfold and the same set of candidates yields a longer, contact-free detour.

## 4. Execute and observe

<p align="center">
  <img width="100%" src="https://raw.githubusercontent.com/personalrobotics/mj_franka/e27afbb41369eaa98eb48fc1a03b8bd435823a32/docs/figures/execute-observe.svg" alt="Timed joint targets share a joint impedance law across MuJoCo and the Panda hardware adapters. State feedback drives control and replanning. Hardware adapters have been tested offline only.">
</p>

For timed joint targets, [the same C++ controller](https://github.com/personalrobotics/mj_franka/blob/main/docs/guide.md#one-target-sequence-three-paths)
interpolates the reference and computes joint torques from simulated or measured state.
Your planner can use the resulting observations to propose the next set of motions.

**Hardware status.** The [hardware adapters](https://github.com/personalrobotics/mj_franka/blob/main/docs/hardware.md)
use [libfranka](https://github.com/frankarobotics/libfranka) (0.9.2 for the Panda, 0.21.3 for the FR3)
or, on the Panda, [franky](https://github.com/TimSchneider42/franky), for timed joint targets.
They have been tested offline only. On a physical arm, the
application must estimate the scene state from observations. Exact replay applies to
simulation.

## Compare three motions

How fast can you move joint 4 by 0.3 radians without the controller stopping the motion?
Try three durations from the same checkpoint. The pool runs all three without advancing
your scene.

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
# Candidates are ordered by duration. Pick the shortest one that finished.
best = next(i for i, stop in enumerate(batch["stop"]) if stop == mjf.Stop.NONE)

start.restore(arm, data, control)
control.run(data, targets[best, :ticks[best]])
end = mjf.Checkpoint.capture(arm, data, control)
predicted = batch["children"][best]
assert end.world.tobytes() == predicted.world.tobytes()
assert end.controller.tobytes() == predicted.controller.tobytes()
print(f"Replayed {ticks[best]} ticks. Scene and controller match bit for bit.")
```

<!-- check: output branch -->
```text
Replayed 50 ticks. Scene and controller match bit for bit.
```

The 100 ms motion exceeds a monitored limit. Both longer motions finish, so we replay
the 500 ms one. The assertions check the full saved state, including controller history.
Change `robot` to `"fr3"` to run the same experiment on the original FR3. Both profiles use the `Panda` class.

[Move one joint](https://github.com/personalrobotics/mj_franka/blob/main/docs/guide.md#move-one-joint) · [Branch during contact](https://github.com/personalrobotics/mj_franka/blob/main/docs/guide.md#a-contact-checkpoint-and-its-siblings) · [Use your own scene](https://github.com/personalrobotics/mj_franka/blob/main/docs/api.md) · [C++ example](https://github.com/personalrobotics/mj_franka/blob/main/docs/guide.md#the-same-in-c)

## Run the sphere demo

From a [source checkout](https://github.com/personalrobotics/mj_franka) with the package installed,
compare the arms, vary stiffness or increase the penalty on force.

```sh
python examples/mpc_sphere.py
python examples/mpc_sphere.py --robot fr3
python examples/mpc_sphere.py --stiffness 400
python examples/mpc_sphere.py --w-contact 0.5
```

For the interactive [ssmjviser](https://pypi.org/project/ssmjviser/) viewer, install
`pip install "mj-franka[viewer]"` on Python 3.11+ and run `python examples/mpc_sphere_view.py`.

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

Motion generators under the robot’s internal Cartesian impedance controller, and with an external
torque, are simulation models; on a robot they are
[not offered](https://github.com/personalrobotics/mj_franka/blob/main/docs/motion.md#supported-combinations).
No adapter has run on a physical robot yet. [What runs where, and how each is checked](https://github.com/personalrobotics/mj_franka/blob/main/docs/matrix.md)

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

## Serve a libfranka client

<p align="center">
  <img width="100%" src="https://raw.githubusercontent.com/personalrobotics/mj_franka/e27afbb41369eaa98eb48fc1a03b8bd435823a32/docs/figures/existing-client.svg" alt="An existing libfranka or franky client sends commands to a local franky-sim FCI server. mj_franka simulates the FR3 and returns state and contact forces.">
</p>

Already have a [libfranka](https://github.com/frankarobotics/libfranka) or
[franky](https://github.com/TimSchneider42/franky) application?
Point your client at `127.0.0.1` to control a simulated FR3 through the Franka Control
Interface (FCI). [franky-sim](https://github.com/TimSchneider42/franky-sim) handles the protocol.
`mj_franka` simulates the arm and returns contact forces to your program. In the
[franky test](https://github.com/personalrobotics/mj_franka/blob/main/docs/fci.md#what-the-shim-was-checked-against),
the client presses down until its force reaction stops the motion, then lifts.
Remove the table and the same client reaches its timeout.

From a source checkout on Linux x86-64, run the optional server.

```sh
pip install mj-franka -r tests/requirements-fci-franky-sim.txt
python -m mj_franka.fci_franky_sim --host 127.0.0.1
```

The optional server supports the original FR3 on Linux x86-64 over robot protocol v10
(libfranka 0.18–0.21), and the Panda over v5 (libfranka 0.9.2) with `--robot panda`. Torque control, joint position and velocity, and Cartesian pose
and velocity run in lockstep with the client. The requirements file pins franky-sim.
On a kernel without real-time support, set `RealtimeConfig::kIgnore` in the client.

[libfranka-sim](https://github.com/BarisYazici/libfranka-sim) is a
separate simulated robot server, independent of mj_franka. [What the server supports and how it was checked](https://github.com/personalrobotics/mj_franka/blob/main/docs/fci.md) ·
[Which client and mode on which arm](https://github.com/personalrobotics/mj_franka/blob/main/docs/matrix.md)

## Upgrading from 0.3

0.4 serves the Panda as well as the FR3, models the robot's internal Cartesian impedance
controller and motion generators with an external torque, adds model calibration, and makes
the packaged models follow Franka's description: self-collision on, Franka's collision geometry,
the Franka Hand's drive and the FR3's link inertials. Use `find_package(mj_franka 0.4 CONFIG REQUIRED)`.
- Every packaged model changed, so a checkpoint made on a 0.3 model is refused.
- `grasp_force` is the total over both fingers. 0.3 gave each finger the full value: to keep a
  0.3 grasp, double it.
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
