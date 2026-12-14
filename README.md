# mj_franka

[![PyPI](https://img.shields.io/pypi/v/mj-franka.svg)](https://pypi.org/project/mj-franka/)
[![Python](https://img.shields.io/pypi/pyversions/mj-franka.svg)](https://pypi.org/project/mj-franka/)
[![License: MIT and Apache-2.0](https://img.shields.io/badge/license-MIT%20%2B%20Apache--2.0-blue.svg)](https://github.com/personalrobotics/mj_franka/blob/main/LICENSE)

**Roll out many futures for a Franka Panda or FR3 in [MuJoCo](https://mujoco.org/). Replay the one you choose.**

Which push will free a part without triggering the collision reflex? Should a moving arm
slide along an obstacle or steer around it? If a learned policy gives you one path for
the hand, which elbow trajectory keeps the forearm clear?

Each question calls for trying several motions from **exactly the same state**. Even at
the same joint positions and velocities, a Franka pressing against a surface can respond
differently depending on the target it was tracking and the last torque it commanded.

`mj_franka` saves the physics and controller history in one checkpoint. From Python or C++,
call `pool.rollout` to try a batch in parallel without advancing your scene. Each simulated
arm runs its own feedback loop in C++. Restore the checkpoint and replay a candidate
**bit for bit on the same build and platform**, even in sustained contact.

<picture>
  <source media="(prefers-reduced-motion: reduce)" srcset="https://raw.githubusercontent.com/personalrobotics/mj_franka/06c98ba/docs/assets/mpc_sphere.jpg">
  <img src="https://raw.githubusercontent.com/personalrobotics/mj_franka/06c98ba/docs/assets/mpc_sphere.webp" width="100%" alt="A simulated Panda chooses among paths that stop at a sphere, slide over it or go around it.">
</picture>

**One goal, 15 possible reaches.** The Panda keeps moving while model predictive control
(MPC) evaluates the paths you see here. Each starts where the arm is predicted to be
100 ms later and recomputes its impedance torque every millisecond. At the first decision,
five reaches trigger the collision reflex, six slide along the sphere and four clear it.
**The planner picks a slide.**

With 15 CPU workers, looking **3.5 seconds ahead** took a median **36.4 ms** per decision
[on one Linux host](https://github.com/personalrobotics/mj_franka/blob/main/docs/mpc.md#timing-on-one-host).
Every executed step in the simulated Panda run matched the selected rollout bit for bit.
[Run the demo](https://github.com/personalrobotics/mj_franka#run-the-sphere-demo)
· [Watch the FR3](https://raw.githubusercontent.com/personalrobotics/mj_franka/c5c55c1/docs/assets/mpc_sphere_fr3.webp)
· [How the planner works](https://github.com/personalrobotics/mj_franka/blob/main/docs/mpc.md)

## Where mj_franka fits

| What you want to do | Where to start |
|---|---|
| Compare motions in your own planner or policy | [Branch in Python or C++](https://github.com/personalrobotics/mj_franka#compare-three-motions) on a Panda or FR3 with the hand, a bare flange or [your own tool](https://github.com/personalrobotics/mj_franka#mount-your-own-tool). No server required. |
| Test an existing [libfranka](https://github.com/frankarobotics/libfranka) or [franky](https://github.com/TimSchneider42/franky) program | Connect the client to a [simulated FR3](https://github.com/personalrobotics/mj_franka#serve-a-libfranka-client) through [franky-sim](https://github.com/TimSchneider42/franky-sim) on Linux. |
| Take a controller from simulation to a Panda | [Keep the same timed targets and joint impedance law](https://github.com/personalrobotics/mj_franka/blob/main/docs/guide.md#one-target-sequence-three-paths) and switch to libfranka or franky. The hardware adapters have been tested offline only. |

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

## Run the sphere demo

From a [source checkout](https://github.com/personalrobotics/mj_franka) with the package installed,
compare the two arms or increase stiffness to see how it changes the selected path.

```sh
python examples/mpc_sphere.py
python examples/mpc_sphere.py --robot fr3
python examples/mpc_sphere.py --stiffness 400
```

For the interactive [ssmjviser](https://pypi.org/project/ssmjviser/) viewer, install
`pip install "mj-franka[viewer]"` on Python 3.11+ and run `python examples/mpc_sphere_view.py`.

## Command modes

For joint, Cartesian and torque commands, we check filtering and rate limiting against
[libfranka](https://github.com/frankarobotics/libfranka) 0.9.2 for the Panda and
[0.21.3 for the FR3](https://github.com/personalrobotics/mj_franka/blob/main/docs/fr3.md). MuJoCo simulates the mechanics.
The robot’s internal tracking and collision reflexes are simulation models.

| What you send | Simulation on either arm | Panda hardware adapter |
|---|---|---|
| Timed joint targets | [`Controller`](https://github.com/personalrobotics/mj_franka/blob/main/docs/contract.md) | Joint impedance via libfranka or [franky](https://github.com/TimSchneider42/franky) |
| Joint positions or velocities | [`Motion`](https://github.com/personalrobotics/mj_franka/blob/main/docs/motion.md) | libfranka joint commands |
| Tool poses or velocities | [`CartesianMotion`](https://github.com/personalrobotics/mj_franka/blob/main/docs/cartesian.md) | libfranka Cartesian commands |
| Seven joint torques | [`TorqueControl`](https://github.com/personalrobotics/mj_franka/blob/main/docs/torque.md) | C++ `TorqueLaw` via libfranka |
| Tool pose, stiffness and damping | [`CartesianImpedance`](https://github.com/personalrobotics/mj_franka/blob/main/docs/impedance.md) | Same external impedance law via libfranka |
| A desired joint state each millisecond | [`JointImpedance`](https://github.com/personalrobotics/mj_franka/blob/main/docs/api.md#the-three-layers): the robot's internal joint impedance controller alone, with no filter or rate limiter | None; an FCI server builds on it ([below](https://github.com/personalrobotics/mj_franka#serve-a-libfranka-client)) |

**Moving to hardware.** The [Panda adapters](https://github.com/personalrobotics/mj_franka/blob/main/docs/hardware.md)
compute feedback from measured robot state, so the resulting motion can differ from a rollout.
FR3 support covers the original model in simulation only,
including libfranka clients through the [FCI server](https://github.com/personalrobotics/mj_franka#serve-a-libfranka-client).
The robot’s internal Cartesian impedance mode and combined motion and external torque commands
are [outside the supported set](https://github.com/personalrobotics/mj_franka/blob/main/docs/motion.md#supported-combinations).

## Serve a libfranka client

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

- **What it serves:** the FR3 over robot protocol v10 (libfranka 0.18 to 0.21), in lockstep with
  the client. Torque control, joint position and velocity, and Cartesian pose and velocity
  motion generators, with contact, the collision reflex, its error bits and recovery.
- **Optional:** franky-sim is not a dependency, and `import mj_franka` never imports the server.
  The requirements file pins franky-sim's commit until a release includes it.
- **No realtime kernel?** The client needs `RealtimeConfig::kIgnore`, a one-line change.

The Panda is not served. [libfranka-sim](https://github.com/BarisYazici/libfranka-sim) is a
separate simulated robot server, independent of mj_franka. [What the server supports and how it was checked](https://github.com/personalrobotics/mj_franka/blob/main/docs/fci.md)

## Upgrading from 0.2

0.3 adds models without the hand (a `flange` site for mounting your own tool) and with visual
geometry, the internal joint impedance controller (`JointImpedance`), and the optional
[FCI server](https://github.com/personalrobotics/mj_franka#serve-a-libfranka-client).
Use `find_package(mj_franka 0.3 CONFIG REQUIRED)`. The default models are unchanged, and nothing
that 0.2 provided was removed or renamed.
[Models](https://github.com/personalrobotics/mj_franka/blob/main/docs/api.md#models) ·
[Release notes](https://github.com/personalrobotics/mj_franka/releases/tag/v0.3.0) · [Compatibility policy](https://github.com/personalrobotics/mj_franka/blob/main/docs/semver_policy.md)

## License

[MIT](https://github.com/personalrobotics/mj_franka/blob/main/LICENSE) for the library. The [Panda](https://github.com/personalrobotics/mj_franka/blob/main/python/mj_franka/models/panda/NOTICE)
and [FR3](https://github.com/personalrobotics/mj_franka/blob/main/python/mj_franka/models/fr3/NOTICE) models and the
[libfranka rate limiter and filter](https://github.com/personalrobotics/mj_franka/blob/main/src/franka_rate.hpp) retain their Apache-2.0 licenses.
