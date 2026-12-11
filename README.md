# mj_franka

Many robotics applications need to simulate a Franka Panda forward more than once from the
same instant. A motion planner tries several actions from a search node. A model predictive
controller compares the next few seconds of motion before choosing what to do now. A learned
policy might specify a path for the hand while leaving the elbow free: given several joint
trajectories for that same hand path, which one keeps the forearm clear of the table?

A fair comparison starts every candidate with the same scene, joint velocities, and controller
history, even if the arm is already pressing against an object. Each candidate then needs its
own feedback loop: as contact changes the arm’s motion, the controller changes its torque.
`mj_franka` packages the Panda model, controllers, and a native C++ rollout pool for Python
and C++. Capture one checkpoint, simulate a batch of joint or Cartesian target sequences,
and score what the arm actually did. Restore the checkpoint to reproduce the selected motion
in MuJoCo or try another decision from exactly that state.

<picture>
  <source media="(prefers-reduced-motion: reduce)" srcset="https://raw.githubusercontent.com/personalrobotics/mj_franka/13be36a/docs/assets/mpc_sphere.jpg">
  <img src="https://raw.githubusercontent.com/personalrobotics/mj_franka/13be36a/docs/assets/mpc_sphere.webp" width="100%" alt="Simulation: a Panda reaches past a sphere. At each decision, colored trails and translucent arms show 15 simulated futures, some stopping against the sphere, some sliding over it, some clearing it; the arm then follows the selected one, slides over the sphere and reaches the goal.">
</picture>

*Reaching past a sphere in simulation.* Each ghost is one of 15 futures scored by MPC. A
direct reach trips the collision reflex, a grazing reach slides over the sphere, and a wider
reach clears it. The solid arm executes the first half-second of the selected motion and
plans again. Across 11 decisions, its execution reproduced the selected trace bit for bit
on the same build, including five segments in contact. [Replay results and timing](https://github.com/personalrobotics/mj_franka/blob/main/docs/mpc.md)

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

## Try the decision in the animation

With the package installed, run these commands from the repository checkout. The first runs
headless and prints each decision. The second increases the arm’s stiffness from 300 to
400 N/m: more direct reaches trip the reflex and the first decision selects a wider slide.

```sh
python examples/mpc_sphere.py
python examples/mpc_sphere.py --stiffness 400
```

The example supplies the sphere, candidate paths, and scoring rule. The library handles
branching and execution. With the controller and worker pool initialized, the calls at one
decision are:

```python
checkpoint = control.capture(data)
batch = pool.rollout(checkpoint, targets, trace=True)  # one call for all 15 paths
# The example scores the returned traces and picks the lowest-cost feasible index, winner.
control.restore(data, checkpoint)
control.run(data, targets[winner, :500])              # execute 0.5 s at 1 kHz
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
- **The robot.** `ROBOT` selects a profile in `mj_franka.models.ROBOTS`. Today that is only the
  Panda (Franka Emika Panda, with its hand); the FR3 is #17. The packaged model is MuJoCo
  Menagerie's Panda with collision geometry only. Its
  [NOTICE](https://github.com/personalrobotics/mj_franka/blob/main/python/mj_franka/models/panda/NOTICE) and
  [LICENSE](https://github.com/personalrobotics/mj_franka/blob/main/python/mj_franka/models/panda/LICENSE) say what was changed and how it is licensed.

## What is supported

Each claim names the versions it was checked with and links its evidence. A blank combination has
not been tested.

| Robot | Simulation tested | Hardware adapter build-tested | Physically validated |
|---|---|---|---|
| Panda (FER, with hand) | Yes: MuJoCo 3.14.0, Python 3.12, on Linux x86-64 (Ubuntu 24.04) and macOS arm64. The [examples workflow](https://github.com/personalrobotics/mj_franka/actions/workflows/examples.yml) runs the quickstart, the guide's examples and the C++ package; `tests/test_python.py` checks the packaged arm against the reference arm. | Yes: libfranka 0.9.2 and Poco 1.12.5p2 built from source, Ubuntu 24.04 x86-64, gcc 13.3. It compiles, links and loads; it has never connected to a robot ([hardware.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/hardware.md#what-has-been-checked), #19). The direct franky frontend is verified against recorded observations and native simulation; physical Panda validation pending. Its settings were checked against franky-control 2.1.0+libfranka.0.9.2 ([hardware.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/hardware.md#the-franky-frontend), #26). | **No.** The lab arm's system image and libfranka are not yet identified (#7). |
| FR3 | **No:** not modeled (#17). | **No** (#18). | **No** (#18). |

| Capability | How to get it | Status |
|---|---|---|
| Python package (`mj_franka`, `mj_franka.models`, `mj_franka.hardware`) | `pip install`, above | Linux x86-64 and macOS arm64, checked in CI |
| C++ package (headers, library, CMake config, Panda model) | `cmake --install` ([guide](https://github.com/personalrobotics/mj_franka/blob/main/docs/guide.md#the-same-in-c)) | Linux x86-64 and macOS arm64, checked in CI |
| libfranka hardware backend (`mj_franka_hardware`) | `-DMJF_LIBFRANKA=ON`, C++ only ([hardware.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/hardware.md)) | Build-tested only; never run on a robot |
| franky hardware frontend (`mj_franka.franky_io`) | the wheel, plus franky for a robot ([hardware.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/hardware.md#the-franky-frontend)) | Verified against recorded observations and native simulation (CI, `tests/test_franky.py`); physical Panda validation pending (#7) |
| Joint-position motion generator (`mj_franka.Motion`) | the wheel ([motion.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/motion.md)) | Simulation model; published commands bitwise equal to libfranka 0.9.2's (CI). libfranka frontend (`MotionSession`, [hardware.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/hardware.md#joint-motion-generators-on-a-robot)): build-tested, offline agreement with the native motion; never run on a robot (#7). franky: not supported (no per-period joint hook in franky 2.1.0). Physical evidence: none |
| Joint-velocity motion generator (`mj_franka.Motion`) | the wheel ([motion.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/motion.md)) | Simulation model; published commands bitwise equal to libfranka 0.9.2's (CI). libfranka frontend (`MotionSession`, [hardware.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/hardware.md#joint-motion-generators-on-a-robot)): build-tested, offline agreement with the native motion; never run on a robot (#7). franky: not supported (no per-period joint hook in franky 2.1.0). Physical evidence: none |
| Cartesian-pose motion generator (`mj_franka.CartesianMotion`) | the wheel ([cartesian.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/cartesian.md)) | Simulation model, including the robot's inverse kinematics; published commands bitwise equal to libfranka 0.9.2's (CI). No hardware frontend. Physical evidence: none (#7) |
| Cartesian-velocity motion generator (`mj_franka.CartesianMotion`) | the wheel ([cartesian.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/cartesian.md)) | Simulation model, including the robot's inverse kinematics; published commands bitwise equal to libfranka 0.9.2's (CI). No hardware frontend. Physical evidence: none (#7) |
| External torque control (`mj_franka.TorqueControl`) | the wheel ([torque.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/torque.md)) | Simulation model; published torques bitwise equal to libfranka 0.9.2's (CI). No hardware frontend. Physical evidence: none (#7) |
| External Cartesian impedance controller (`mj_franka.CartesianImpedance`, `mj_franka.ImpedancePool`) | the wheel ([impedance.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/impedance.md#the-controller)) | Simulation model: libfranka 0.9.2's example law, computed natively on `TorqueControl`; batched candidates bitwise equal to standalone runs (CI). No hardware frontend. Physical evidence: none (#7) |
| The robot's internal Cartesian impedance controller | none | Not modeled; refused ([motion.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/motion.md#supported-combinations)) |
| Simulator server for franky clients (franky-sim) | none | Deferred prototype work (#24–25); not part of this release |
| Viewer | Optional `ssmjviser` browser viewer for the sphere demo | The rollouts run headless. You can also use MuJoCo’s viewer on your `MjData`. |

## Next

- [docs/guide.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/guide.md): stepping physics yourself, a contact checkpoint with sibling
  actions in one batch call, replaying the selected one, and reading a rollout the reflex stopped.
- [docs/api.md](https://github.com/personalrobotics/mj_franka/blob/main/docs/api.md): attaching the controller to your own scene, batches of rollouts
  on a worker pool, checkpoints, threading, and C++ use.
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

## License

mj_franka is MIT-licensed ([LICENSE](https://github.com/personalrobotics/mj_franka/blob/main/LICENSE)). The packaged Panda model
keeps its Apache-2.0 license, as above, and so does `src/franka_rate.hpp`, which ports libfranka's
joint rate limiter and low-pass filter.
