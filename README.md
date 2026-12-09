# mj_franka

One way to command a real Franka Panda is to give it a sequence of desired joint angles.
Your planner or policy chooses where the seven joints should go. A joint-space impedance
controller runs in a libfranka torque callback: every millisecond it reads the arm's
position and velocity, pulls each joint toward its target like a damped spring, and adds
Coriolis feedforward. When the arm meets resistance, the next torque depends on what the
arm actually did.

You should be able to develop that motion in MuJoCo and take it to the Panda by changing
where the commands go. `mj_franka` gives the two backends a common command: seven joint
angles in radians every 10 ms. Both interpolate those targets at 1 kHz and implement the
same impedance law. Your planner can supply the same target stream to either. Each backend
computes torque from its own joint measurements.

If you already have a planner or policy that produces joint targets, `mj_franka` lets you
test those targets inside the MuJoCo scene you own. At a tick boundary, even during contact,
save the scene **and the controller history**. Pass several candidate target sequences to
one native batch call, then restore the checkpoint and replay the one you choose. On a pinned
build, the [branching test](docs/benchmark.md) checks that continuation against uninterrupted
execution bit for bit. The [embedding guide](docs/guide.md) shows the calls.

The same rollout interface supports **model predictive control (MPC)**. At each update,
initialize the simulated arm and task from the latest state estimate, roll out several short
sequences of joint targets, and score their predicted outcomes. Execute the first few targets
of the best sequence, observe again, and repeat. Your application defines the candidates and
cost. In [Push-T's tracking experiment](https://github.com/personalrobotics/mj_pusht/blob/main/docs/execution.md#tracking-mpc-under-physics-mismatch),
this feedback recovered two of four open-loop misses under friction mismatch in simulation.

This serves a different workflow from [franky](https://github.com/TimSchneider42/franky),
which provides high-level joint and Cartesian motions, and
[franky-sim](https://github.com/TimSchneider42/franky-sim), which lets an existing libfranka
client connect to a simulator through the robot's network interface. Here the planner calls
the controller directly in its own process and controls when simulation time advances.

| Where the targets go | How you run them today |
|---|---|
| MuJoCo | In Python or C++, attach the controller to your scene or load the packaged Panda. Step through the targets, or branch from a saved contact state to try several motions. |
| Physical Panda | In C++, queue the targets in a `Session` and pass it to `FrankaRobot::run`. The optional adapter has been build-tested against libfranka 0.9.2. Physical validation is pending. [Hardware setup and evidence](docs/hardware.md) |

## Try it in MuJoCo

Until the first PyPI release (#15), install from GitHub. This builds the native extension, so it
needs a C++20 compiler:

```sh
pip install "mj-franka @ git+https://github.com/personalrobotics/mj_franka"
```

It needs Python 3.10 or later, and installs its two dependencies: `mujoco==3.14.0` (pinned exactly,
because the extension links that build of MuJoCo) and `numpy`. CI checks the commands below on
Linux x86-64 and macOS arm64.

### Move one joint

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

### Drive the arm from your own program

The command above is [python/mj_franka/quickstart.py](python/mj_franka/quickstart.py). Its core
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
  [docs/api.md](docs/api.md).
- **The robot.** `ROBOT` selects a profile in `mj_franka.models.ROBOTS`. Today that is only the
  Panda (Franka Emika Panda, with its hand); the FR3 is #17. The packaged model is MuJoCo
  Menagerie's Panda with collision geometry only. Its
  [NOTICE](python/mj_franka/models/panda/NOTICE) and
  [LICENSE](python/mj_franka/models/panda/LICENSE) say what was changed and how it is licensed.

## What is supported

Each claim names the versions it was checked with and links its evidence. A blank combination has
not been tested.

| Robot | Simulation tested | Hardware adapter build-tested | Physically validated |
|---|---|---|---|
| Panda (FER, with hand) | Yes: MuJoCo 3.14.0, Python 3.12, on Linux x86-64 (Ubuntu 24.04) and macOS arm64. The [examples workflow](https://github.com/personalrobotics/mj_franka/actions/workflows/examples.yml) runs the quickstart, the guide's examples and the C++ package; `tests/test_python.py` checks the packaged arm against the reference arm. | Yes: libfranka 0.9.2 and Poco 1.12.5p2 built from source, Ubuntu 24.04 x86-64, gcc 13.3. It compiles, links and loads; it has never connected to a robot ([hardware.md](docs/hardware.md#what-has-been-checked), #19). | **No.** The lab arm's system image and libfranka are not yet identified (#7). |
| FR3 | **No:** not modeled (#17). | **No** (#18). | **No** (#18). |

| Capability | How to get it | Status |
|---|---|---|
| Python package (`mj_franka`, `mj_franka.models`, `mj_franka.hardware`) | `pip install`, above | Linux x86-64 and macOS arm64, checked in CI |
| C++ package (headers, library, CMake config, Panda model) | `cmake --install` ([guide](docs/guide.md#the-same-in-c)) | Linux x86-64 and macOS arm64, checked in CI |
| libfranka hardware backend (`mj_franka_hardware`) | `-DMJF_LIBFRANKA=ON`, C++ only ([hardware.md](docs/hardware.md)) | Build-tested only; never run on a robot |
| Viewer | None: mj_franka is headless | Use MuJoCo's own viewer on your `MjData` |

## Next

- [docs/guide.md](docs/guide.md): stepping physics yourself, a contact checkpoint with sibling
  actions in one batch call, replaying the selected one, and reading a rollout the reflex stopped.
- [docs/api.md](docs/api.md): attaching the controller to your own scene, batches of rollouts
  on a worker pool, checkpoints, threading, and C++ use.
- [docs/contract.md](docs/contract.md): what a tick does, exactly. This covers units, timing, the
  control law, and what is enforced and what is monitored.
- [docs/hardware.md](docs/hardware.md): the real robot's side. It covers the libfranka torque
  session and what has been checked on hardware, which is no physical trials yet. Hardware
  commands are separate from everything above.
- [docs/benchmark.md](docs/benchmark.md): speed, and the regression gate.
- [docs/reproducing.md](docs/reproducing.md): for contributors, how to rebuild the frozen research
  reference that the library is checked against.
