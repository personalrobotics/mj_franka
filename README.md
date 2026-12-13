# mj_franka

[![PyPI](https://img.shields.io/pypi/v/mj-franka.svg)](https://pypi.org/project/mj-franka/)
[![Python](https://img.shields.io/pypi/pyversions/mj-franka.svg)](https://pypi.org/project/mj-franka/)
[![License: MIT and Apache-2.0](https://img.shields.io/badge/license-MIT%20%2B%20Apache--2.0-blue.svg)](https://github.com/personalrobotics/mj_franka/blob/main/LICENSE)

Many robotics applications need to simulate a Franka arm forward more than once from the
same instant. A motion planner tries several actions from a search node. A model predictive
controller compares the next few seconds of motion before choosing what to do now. A learned
policy might specify a path for the hand while leaving the elbow free: given several joint
trajectories for that same hand path, which one keeps the forearm clear of the table?

On a Franka arm, sending seven joint positions to libfranka and returning seven joint torques
from a control callback ask the robot to do different things. A useful rollout must capture
what happens between the command and the motion: how the command is filtered and rate-limited,
how the controller responds to contact, and when a collision reflex stops the arm.

`mj_franka` brings those command interfaces into MuJoCo for the Franka Emika Panda and the
Franka Research 3. Its native C++ implementation reproduces libfranka’s command processing for
the supported modes. The Panda uses libfranka 0.9.2's processing. The FR3 uses 0.21.3's, whose
joint velocity limits depend on joint position. MuJoCo simulates the arm’s response. From Python or C++, capture the scene and controller state, roll out a batch
of candidates, then restore that exact checkpoint to execute the one you choose. For timed
joint targets, you can also give the same sequence to the hardware adapter: it runs the shipped
joint impedance law on measured Panda state through libfranka’s torque callback.
[Command modes and hardware support](#command-modes)

<picture>
  <source media="(prefers-reduced-motion: reduce)" srcset="https://raw.githubusercontent.com/personalrobotics/mj_franka/06c98ba/docs/assets/mpc_sphere.jpg">
  <img src="https://raw.githubusercontent.com/personalrobotics/mj_franka/06c98ba/docs/assets/mpc_sphere.webp" width="100%" alt="Simulation: a Panda reaches past a sphere without stopping to plan. At each decision, colored trails and translucent arms show 15 simulated futures from where the arm will be when the plan takes over, some stopping against the sphere, some sliding over it, some clearing it; the arm switches to the selected one, slides over the sphere and reaches the goal.">
</picture>

*Reaching past a sphere in simulation, planning while the arm moves.* Each ghost is one of 15
futures scored by MPC, branched from the state the arm is predicted to reach when the plan takes
over. A direct reach trips the collision reflex, a grazing reach slides over the sphere, and a
wider reach clears it. The arm never stops to plan: it switches to each new plan at its handoff
tick. Across 52 plans, every executed tick matched its scored trace bit for bit on the same
build, including 20 plans in contact. [Replay results and timing](https://github.com/personalrobotics/mj_franka/blob/main/docs/mpc.md)

<picture>
  <source media="(prefers-reduced-motion: reduce)" srcset="https://raw.githubusercontent.com/personalrobotics/mj_franka/c5c55c1/docs/assets/mpc_sphere_fr3.jpg">
  <img src="https://raw.githubusercontent.com/personalrobotics/mj_franka/c5c55c1/docs/assets/mpc_sphere_fr3.webp" width="100%" alt="Simulation: a Franka Research 3 reaches past the same sphere with the same planner. At the first decisions its futures again stop against the sphere, slide over it or clear it; it slides over the sphere for longer than the Panda, touches it once more, then clears it and reaches the goal.">
</picture>

*The same scene with the Franka Research 3 (`--robot fr3`), not retuned.* The FR3 slides over
the sphere for longer, then clears it and reaches the goal at tick 9359; the Panda reaches it at
8653. Across 59 plans, every executed tick again matched its scored trace bit for bit, including
21 plans in contact. [The FR3 run](https://github.com/personalrobotics/mj_franka/blob/main/docs/mpc.md#the-fr3)

## Install

```sh
pip install mj-franka
```

Prebuilt wheels cover CPython 3.10 to 3.14 on Linux x86-64 (glibc 2.28 or later) and macOS arm64
(11.0 or later). Elsewhere pip builds the native extension from the source distribution, which
needs CMake 3.24 or later and a C++20 compiler; those platforms are not tested. To install the
current development version from GitHub, which also builds from source:

```sh
pip install "mj-franka @ git+https://github.com/personalrobotics/mj_franka"
```

It installs two dependencies: `mujoco==3.14.0` (pinned exactly, because the extension links that
build of MuJoCo) and `numpy`. CI checks the commands below on Linux x86-64 and macOS arm64.

The same install is enough for C++. Each wheel carries the headers, a static library and a CMake
package. A program or a Python extension built against them uses the same MuJoCo as
`import mujoco`. Give CMake `mj_franka.get_cmake_dir()`; without CMake, use `get_include()` and
`get_library()`. [C++ from the wheel](https://github.com/personalrobotics/mj_franka/blob/main/docs/cpp.md)

**Upgrading from 0.1.0.** 0.2.0 adds the FR3 and the C++ package in the wheel. For existing code:
- A CMake project asks for `find_package(mj_franka 0.2 ...)`. The package accepts only requests
  for its own minor version, so a request for 0.1 does not find it.
- A checkpoint captured by 0.1.0 does not restore. The profile's new `robot` field is part of
  `config_id`. Checkpoints never moved between builds.
- Panda results are unchanged: on the frozen benchmark corpus, 0.2.0's outputs equal 0.1.0's.

[Release notes](https://github.com/personalrobotics/mj_franka/releases/tag/v0.2.0)

## Try the decision in the animation

With the package installed, run these commands from the repository checkout. The first runs
headless and prints each decision. The second increases the arm’s stiffness from 300 to
400 N/m: more direct reaches trip the reflex and the first decision selects a wider slide. The
third runs the same scene with the FR3.

```sh
python examples/mpc_sphere.py
python examples/mpc_sphere.py --stiffness 400
python examples/mpc_sphere.py --robot fr3
```

`mj_franka.SphereMpc` runs the loop on two native threads, with the sphere, candidate paths and
scoring rule as its configuration: an executor steps the arm every millisecond, and a planner
decides from a snapshot of its state. Each decision makes the calls the library also offers in
Python:

```python
checkpoint = control.capture(data)                       # the arm at tick k
control.restore(scratch, checkpoint)
control.run(scratch, committed[:100])                    # the arm at the handoff, T = k + 100
batch = pool.rollout(control.capture(scratch), targets, trace=True)  # all 15 paths, from T
# Score the traces and deliver the winner. The executor switches to it at T if it arrived by
# then and the arm's state at T is the predicted one, bit for bit.
```

Here `targets` holds one sequence of tool poses per candidate. Each rollout uses the shipped
Cartesian impedance controller, which follows libfranka 0.9.2’s example law and recomputes torque
from its own simulated arm state every millisecond. For candidate joint trajectories, the
joint-target pool offers the same checkpoint-and-branch workflow.
[Sphere example and optional browser viewer](https://github.com/personalrobotics/mj_franka/blob/main/docs/mpc.md)
· [Joint-target branching example](https://github.com/personalrobotics/mj_franka/blob/main/examples/press.py)
· [Controller fidelity checks](https://github.com/personalrobotics/mj_franka/blob/main/docs/impedance.md)

## Move one joint

<!-- check: run quickstart -->
```sh
python -m mj_franka.quickstart
```

It loads the packaged Panda, moves joint 4 by 0.3 rad over one second, holds it, and prints what
was commanded and what the joint did. It needs no checkout, download, viewer or robot:

<!-- check: output quickstart -->
```text
panda: joint 4 from -1.5708 rad by +0.3000 rad over 1.0 s, then held 0.5 s
one target per 10 ms tick, 10 physics steps of 1 ms each
 t [s]  commanded [rad]  measured [rad]  limit use
  0.10          -1.5634         -1.5693      0.114
  0.20          -1.5421         -1.5589      0.125
  0.30          -1.5090         -1.5359      0.173
  0.40          -1.4671         -1.5015      0.205
  0.50          -1.4208         -1.4589      0.217
  0.60          -1.3744         -1.4126      0.214
  0.70          -1.3326         -1.3672      0.200
  0.80          -1.2994         -1.3270      0.166
  0.90          -1.2781         -1.2961      0.117
  1.00          -1.2708         -1.2773      0.118
  1.10          -1.2708         -1.2710      0.018
  1.20          -1.2708         -1.2704      0.011
  1.30          -1.2708         -1.2708      0.005
  1.40          -1.2708         -1.2710      0.004
  1.50          -1.2708         -1.2709      0.002
final error -0.0001 rad; worst limit use 0.217; reflex: none
as a single step, the first tick's limit use is 240.0: over 1 exceeds a Panda limit (docs/contract.md)
```

The measured joint lags the command while it moves and settles on it afterwards. A limit use
over 1 would mean the motion exceeds one of the Panda's velocity, acceleration, jerk, torque or
torque-rate limits. The last line shows the same move sent as a single step, which would.

## The same in your own program

The command above is [python/mj_franka/quickstart.py](https://github.com/personalrobotics/mj_franka/blob/main/python/mj_franka/quickstart.py). Its core
is the program below. Change `JOINT` or `DELTA` and run it again:

<!-- check: python first-motion -->
```python
import math

import mujoco

import mj_franka

ROBOT, JOINT, DELTA = "panda", 4, 0.3  # the robot profile, a joint (1-7), a change in rad

model = mj_franka.models.load(ROBOT)  # the packaged headless scene: the arm on a floor
panda = mj_franka.Panda(model, mj_franka.models.config(ROBOT))
data = mujoco.MjData(model)  # the simulation state is yours; the controller steps it
mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
mujoco.mj_forward(model, data)

controller = mj_franka.Controller(panda)
home = data.qpos[:7].copy()  # the arm's joints, in rad
controller.reset(home)  # start by holding the arm where it is
target, worst = home.copy(), 0.0
for k in range(100):  # 100 ticks of 10 ms: a smooth move over 1 s
    target[JOINT - 1] = home[JOINT - 1] + DELTA * (1 - math.cos(math.pi * (k + 1) / 100)) / 2
    controller.tick(data, target)  # one target; 10 physics steps of 1 ms on data
    worst = max(worst, controller.limit_use(data))  # over 1 would exceed a Panda limit
print(f"joint {JOINT}: commanded {target[JOINT - 1]:+.4f} rad, "
      f"measured {data.qpos[JOINT - 1]:+.4f} rad, worst limit use {worst:.3f}")
```

It prints:

<!-- check: output first-motion -->
```text
joint 4: commanded -1.2708 rad, measured -1.2773 rad, worst limit use 0.217
```

**Defaults.**

- **Time.** The controller takes one joint target per 10 ms tick. Each tick runs 10 physics steps
  of 1 ms, and the target ramps from the previous one over those steps. That matches the real
  robot's 1 kHz control loop.
- **Units and frames.** Joint positions are in radians, in the model's joint order (joint 1 at
  the base to joint 7 at the flange). The arm's base is at the world origin.
- **Who advances physics.** You own the `MjData`. `controller.tick(data, q)` steps it
  (`mj_step1`, the control law, `mj_step2`, ten times, then `mj_forward`) and returns. Nothing
  runs in the background. To step physics yourself instead, see the embedding path in
  [docs/api.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/api.md).
- **The robot.** `ROBOT` selects a profile in `mj_franka.models.ROBOTS`: `"panda"` (Franka Emika
  Panda) or `"fr3"` (Franka Research 3), each with the Franka Hand. The FR3 takes the same
  operations, with libfranka 0.21.3's rate limiting in its motion generators
  ([docs/fr3.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/fr3.md)). The packaged models are MuJoCo Menagerie's with collision
  geometry only. Their NOTICE files ([Panda](https://github.com/personalrobotics/mj_franka/blob/main/python/mj_franka/models/panda/NOTICE),
  [FR3](https://github.com/personalrobotics/mj_franka/blob/main/python/mj_franka/models/fr3/NOTICE)) say what was changed, and their LICENSE files how
  they are licensed.

## Command modes

The simulation runs in process without a robot connection or a libfranka installation. Every mode
below runs on both simulated arms. For joint and Cartesian motion generators and external torque
commands, tests compare the outgoing commands against libfranka's own filter and rate-limiter
code: 0.9.2's for the Panda, 0.21.3's for the FR3. The arm dynamics, internal
tracking, and collision response are simulation models. Physical Panda validation is pending.
[Command comparison](https://github.com/personalrobotics/mj_franka/blob/main/docs/motion.md)
· [Hardware validation](https://github.com/personalrobotics/mj_franka/issues/7)

| What you command | MuJoCo interface | Panda hardware adapter (the FR3 has none yet, #18) |
|---|---|---|
| Timed joint targets tracked by the shipped joint impedance law | `Controller` | Torque callback through C++ libfranka or Python franky |
| Joint position or joint velocity each period | `Motion` | `JointPositions` or `JointVelocities` through C++ libfranka |
| Cartesian pose or Cartesian velocity each period | `CartesianMotion` | `CartesianPose` or `CartesianVelocities` through C++ libfranka |
| Seven user-computed joint torques each period | `TorqueControl` | A C++ `TorqueLaw` through a `TorqueSession`: `Torques` through C++ libfranka; torques computed in Python stay in simulation |
| Tool pose and stiffness tracked by libfranka’s external Cartesian impedance example law | `CartesianImpedance` | The same law as `CartesianImpedanceLaw` through a `TorqueSession`: `Torques` through C++ libfranka |

**Taking timed joint targets to a Panda.** Keep the target sequence and its timing. The C++
example submits it to a `Session` and calls `robot.run(session)` on a `FrankaRobot` connected
to the arm. The adapter reads measured joints and computes torque every millisecond. The C++
build requires libfranka and `-DMJF_LIBFRANKA=ON`. The Python example accepts
`--hardware HOST` with a compatible franky installation. Both paths have been checked offline.
[Same sequence in simulation and on hardware](https://github.com/personalrobotics/mj_franka/blob/main/docs/guide.md#one-target-sequence-three-paths)

Motion generators use a model of the Panda’s internal joint impedance controller. The external
Cartesian impedance law above is a user-space torque controller. The robot’s internal Cartesian
impedance mode and combined motion-generator-plus-external-torque commands are outside the
current implementation. [Supported combinations](https://github.com/personalrobotics/mj_franka/blob/main/docs/motion.md#supported-combinations)

## What is supported

Each claim names the versions it was checked with and links its evidence. A blank combination has
not been tested.

| Robot | Simulation tested | Hardware adapter build-tested | Physically validated |
|---|---|---|---|
| Panda (FER, with hand) | Yes: MuJoCo 3.14.0, Python 3.12, on Linux x86-64 (Ubuntu 24.04) and macOS arm64. The [examples workflow](https://github.com/personalrobotics/mj_franka/actions/workflows/examples.yml) runs the quickstart, the guide's examples and the C++ package; `tests/test_python.py` checks the packaged arm against the reference arm. | Yes: libfranka 0.9.2 and Poco 1.12.5p2 built from source, Ubuntu 24.04 x86-64, gcc 13.3. It compiles, links and loads; it has never connected to a robot ([hardware.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/hardware.md#what-has-been-checked), #19). The direct franky frontend is verified against recorded observations and native simulation; physical Panda validation pending. Its settings were checked against franky-control 2.1.0+libfranka.0.9.2 ([hardware.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/hardware.md#the-franky-frontend), #26). | **No.** The lab arm's system image and libfranka are not yet identified (#7). |
| FR3 (original revision, with hand) | Timed joint targets, checkpoints and batches: MuJoCo 3.14.0, Python 3.14 on macOS arm64; the examples workflow runs them on Linux x86-64 and macOS arm64 (`tests/test_profiles.py`, `press --robot fr3`). Motion generators and torque control: published commands equal libfranka 0.21.3's bitwise, on Linux x86-64 and macOS arm64 (`motion_libfranka_fr3`, [fr3.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/fr3.md#rate-limiting-libfranka-0213)). Speed: a physics step in contact costs 5–10% more than the Panda's, and the Panda is no slower than in 0.1.0 ([fr3.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/fr3.md#timing-on-siddh)). | **No** (#18). | **No** (#18). |

| Capability | How to get it | Status |
|---|---|---|
| Python package (`mj_franka`, `mj_franka.models`, `mj_franka.hardware`) | `pip install`, above | Linux x86-64 and macOS arm64, checked in CI |
| C++ package (headers, static library, CMake config, models) | the wheel: `mj_franka.get_cmake_dir()`, `get_include()`, `get_library()` ([cpp.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/cpp.md)); or `cmake --install` from a checkout ([guide](https://github.com/personalrobotics/mj_franka/blob/main/docs/guide.md#the-same-in-c)) | Linux x86-64 and macOS arm64, checked in CI on every release wheel: programs built from the wheel alone match the source build's output, and an extension matches the Python API bitwise. The wheel's library is as fast as a source build ([cpp.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/cpp.md#what-is-checked)). |
| libfranka hardware backend (`mj_franka_hardware`) | `-DMJF_LIBFRANKA=ON`, C++ only ([hardware.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/hardware.md)) | Build-tested only; never run on a robot |
| franky hardware frontend (`mj_franka.franky_io`) | the wheel, plus franky for a robot ([hardware.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/hardware.md#the-franky-frontend)) | Verified against recorded observations and native simulation (CI, `tests/test_franky.py`); physical Panda validation pending (#7) |
| Simulator server for franky clients (franky-sim) | none | Deferred prototype work (#24–25); not part of this release |
| Viewer | Optional `ssmjviser` browser viewer for the sphere demo | The rollouts run headless. You can also use MuJoCo’s viewer on your `MjData`. |

## Next

- [docs/guide.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/guide.md): stepping physics yourself, a contact checkpoint with sibling
  actions in one batch call, replaying the selected one, and reading a rollout the reflex stopped.
- [docs/fr3.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/fr3.md): the Franka Research 3: what is modeled, from which sources,
  and what has been checked.
- [docs/api.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/api.md): attaching the controller to your own scene, batches of rollouts
  on a worker pool, checkpoints, threading, and C++ use.
- [docs/cpp.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/cpp.md): building C++ programs and Python extensions against the
  installed wheel, and the supported compilers and C++ ABI.
- [docs/motion.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/motion.md): joint-position and joint-velocity motion generators
  in simulation, and which parts are libfranka's and which are a model.
- [docs/cartesian.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/cartesian.md): Cartesian-pose and Cartesian-velocity motion generators
  in simulation: the frames, the tool transform, the elbow, and the robot's modeled inverse
  kinematics.
- [docs/torque.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/torque.md): external torque control in simulation: who supplies
  gravity and Coriolis, libfranka's filter and rate limiter, and what the arm receives.
- [docs/mpc.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/mpc.md): the sphere demo: candidates, scores, the sweep that chose
  its scene, replay checks and planning time.
- [docs/impedance.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/impedance.md): an external Cartesian impedance controller,
  batches of candidates from one checkpoint, and the experiments it is checked against.
- [docs/contract.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/contract.md): what a tick does, exactly. This covers units, timing, the
  control law, and what is enforced and what is monitored.
- [docs/hardware.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/hardware.md): the real robot's side. It covers the torque session, its
  libfranka and franky frontends, and what has been checked on hardware, which is no physical
  trials yet. Hardware
  commands are separate from everything above.
- [docs/benchmark.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/benchmark.md): speed, and the regression gate.
- [docs/reproducing.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/reproducing.md): for contributors, how to rebuild the frozen research
  reference that the library is checked against.
- [docs/releasing.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/releasing.md): for maintainers, the supported
  platforms, the compatibility policy and the release procedure.
- [docs/semver_policy.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/semver_policy.md): what is public, and what
  each part of the version number allows.

## License

mj_franka is MIT-licensed ([LICENSE](https://github.com/personalrobotics/mj_franka/blob/main/LICENSE)). The packaged Panda and FR3
models keep their Apache-2.0 licenses, as above. So does `src/franka_rate.hpp`, which ports
libfranka's joint rate limiter and low-pass filter (0.9.2 and 0.21.3).
