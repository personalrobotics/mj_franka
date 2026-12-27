# Embedding, branching, and the hardware boundary

Start with [one joint](#move-one-joint) or [compare three motions](../README.md#compare-three-motions). This guide covers the following topics.

1. who steps physics;
2. how to save a contact checkpoint and try sibling actions from it in one batch call;
3. how to replay the action you select;
4. how to read a rollout that the reflex stopped;
5. joint-position and joint-velocity commands, libfranka's motion generators, in simulation;
6. Cartesian pose and velocity commands, in simulation;
7. where simulation ends and the real robot begins.

To simulate many candidate futures, stop them for your own reasons, score them and branch again,
see [futures.md](futures.md).

Every program here runs as shown, and CI checks its output. The full reference is
[api.md](api.md). What a tick does, exactly, is [contract.md](contract.md), and how fast it runs is
[benchmark.md](benchmark.md).

## Move one joint

<!-- check: run quickstart -->
```sh
python -m mj_franka.quickstart
```

It loads the packaged Panda, moves joint 4 by 0.3 rad over one second, holds it, and prints what
was commanded and what the joint did. It runs headless from the installed package.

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

### The same in your own program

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

The final line compares the target and measured angle.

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

## Who steps physics

You own the `mujoco.MjModel` and `mujoco.MjData`. The controller holds neither. It reads and
writes the `MjData` you pass, during the call, and nothing runs in the background. There are two
ways to advance a tick, and they give the same bytes.

**The library steps physics.** `controller.tick(data, q)` runs one tick: `panda.config.substeps`
physics steps, then `mj_forward`. `controller.run(data, targets)` runs one tick per row and stops
at a reflex or limit stop. Call `controller.limit_use(data)` once after each tick to advance the
limit monitor; `run` does this for you.

**You step physics.** Use this when your loop already calls `mj_step1` and `mj_step2`, for example
to add your own forces or sensing between them. The controller then hooks into your loop:

```python
controller.begin_tick(data, q)           # the tick's target
for _ in range(panda.config.substeps):   # 10 physics steps of 1 ms for the Panda profile
    mujoco.mj_step1(model, data)
    controller.after_step1(data)         # the interpolated reference and the feedforward
    mujoco.mj_step2(model, data)
    if controller.after_step2(data):     # the collision reflex: True stops the tick
        break
mujoco.mj_forward(model, data)
controller.limit_use(data)
```

`tick()` is exactly these calls. Both paths share the controller's code, so they cannot drift
apart. The example below checks that they produce the same bytes.

## A contact checkpoint and its siblings

[examples/press.py](../examples/press.py) works through a complete contact task. It adds a table
under the packaged Panda's hand, lowers the fingertips until they touch it, and saves a
checkpoint in contact. From that one checkpoint it tries eight press depths on joint 2 in one
batch call. It selects the deepest press that held, replays it from the checkpoint with each
stepping path, and requires both replays to equal the batch's result. It then reads back the
shallowest press that the reflex stopped. Run it from a checkout of this repository, with
mj_franka installed:

<!-- check: run press repo -->
```sh
python examples/press.py
```

<!-- check: output press -->
```text
contact checkpoint at t = 1.210 s, joint 2 target +0.0386 rad
8 siblings in one Pool.rollout call:
 depth [rad]    stop  ticks  joint 2 [rad]
       0.006    NONE    100         0.0394
       0.012    NONE    100         0.0409
       0.018    NONE    100         0.0423
       0.024    NONE    100         0.0438
       0.030    NONE    100         0.0453
       0.036  REFLEX     38         0.0431
       0.042  REFLEX     33         0.0426
       0.048  REFLEX     30         0.0424
selected depth 0.030 rad; replayed from the checkpoint, the batch's child equals: library-stepped True, caller-stepped True
depth 0.036 rad stopped on the reflex in tick 38, physics step 3 of 10 (batch: tick 38, step 3)
  requested joint 2 +0.0697 rad, measured +0.0431 rad
  reflex use 1.002: force z at the grasp site +20.03 against its threshold 20
```

The calls that matter:

```python
cp = mj_franka.Checkpoint.capture(panda, data, controller)        # the state at a tick boundary
pool = mj_franka.Pool(panda, workers=4)
batch = pool.rollout(cp, targets, np.full(8, ticks, np.int32))    # 8 x ticks x 7 targets
# batch.children[i]: Checkpoint after sibling i; batch.status, .periods, .steps, .stop_step
cp.restore(panda, data, controller)                               # back to the checkpoint
controller.run(data, targets[best])                               # replay the selected sibling
```

- **0.4's dict keys.** `examples/press.py` is unchanged from 0.4 and reads `out["stop"]`,
  `out["ticks"]` and `out["stop_substep"]`. These still work in 0.5 and warn
  `DeprecationWarning`. [rollout.md](rollout.md#compatibility-with-04) maps each one to its
  attribute.
- **The batch is one native call.** `Pool.rollout` runs every sibling on the pool's worker
  threads, in C++, and releases Python's GIL for the whole batch. Each sibling restores the
  parent checkpoint and runs its targets independently of the others, so its result does not
  depend on which worker ran it or in what order.
- **A checkpoint's contents.** A checkpoint holds the world state (`mjSTATE_INTEGRATION`, which
  includes the solver's warm start), the controller's 36-number block and any `extra` numbers
  you attach. `restore` resets the `MjData`, sets that state, runs `mj_forward` and restores the
  controller. That is everything a tick depends on, so continuing from a restored checkpoint is
  bitwise the run that never stopped.
- **Compatibility.** A checkpoint records which compiled model and which controller
  configuration made it. Restoring it with a different one raises `ValueError`, naming what
  differs.
- **Scope of exact replay.** Replay is exact on one platform and one build of MuJoCo and
  mj_franka. Checkpoints do not move between platforms. The numbers above are the same on the
  Linux x86-64 and macOS arm64 runners because they are printed rounded; the underlying bytes
  are only guaranteed to match within one platform. [contract.md](contract.md) states the
  bitwise scope, and [api.md](api.md#checkpoints) covers the details.

## Reading a stopped rollout

The deep presses ended early. In each row, `stop` says why: `NONE` (all ticks ran), `REFLEX` (the
collision reflex), `TASK` (a judge function's verdict; the C++ API takes one), or `LIMIT` (a Panda limit exceeded). `ticks`
counts the ticks that ran, including the stopping tick, and `stop_substep` gives the physics step
within that tick. Three different things are involved, and only the reflex event explains a stop:

- **Requested target.** This is the joint target you sent for the tick, here +0.0697 rad. The
  controller ramps its reference to it over the tick.
- **Measured joints.** This is where the arm is, here +0.0431 rad: the table holds the hand up.
  The gap between the two loads the servo, and that load pushes on the table.
- **Reflex event.** The robot stops when an estimated external joint torque or wrench at the
  grasp site exceeds its threshold, which is 20 (N·m or N). `reflex use` is the largest ratio of
  load to threshold. Here the vertical force reached 20.03 N in physics step 3 of tick 38. In
  your own loop, `controller.tick` returns this in `TickResult`: `reflex`, `reflex_use`, `load`
  and `substeps`.

The real robot draws the same distinction. A hardware session's trace records the requested
`target`, the measured `q` and the robot's collision flags, and a stopped session's status is
`reflex` ([hardware.md](hardware.md#the-trace)).

## The same in C++

[examples/downstream/press.cpp](../examples/downstream/press.cpp) is the same program, written
against the installed C++ package. Its `CMakeLists.txt` is all a downstream project needs:
`find_package(mj_franka)`, `target_link_libraries(... mj_franka::mj_franka)`, and
`mjf_link_mujoco(...)`, which points the program at the MuJoCo library it was built against. The
package also installs the Panda model, and `mj_franka_PANDA_XML` gives its path.

With mj-franka installed from a wheel, `-DCMAKE_PREFIX_PATH` set to `mj_franka.get_cmake_dir()`
is all the build needs ([cpp.md](cpp.md)). From a checkout, build and install the package first.
To build it, you need CMake 3.24 or later, a C++20 compiler, and a Python with `mujoco==3.14.0`.
The build links that wheel's MuJoCo library, so the C++ program and the Python package run the
same MuJoCo:

```sh
python -m pip install mujoco==3.14.0
cmake -S . -B build -DMJF_TESTS=OFF -DMJF_PYTHON_EXECUTABLE="$(which python)" \
  -DCMAKE_INSTALL_PREFIX="$PWD/prefix"
cmake --build build -j && cmake --install build
cmake -S examples/downstream -B build-downstream -DCMAKE_PREFIX_PATH="$PWD/prefix" \
  -DMJF_PYTHON_EXECUTABLE="$(which python)"
cmake --build build-downstream -j
./build-downstream/press
```

It prints exactly what the Python example prints. CI checks this on both runners:

<!-- check: output cpp-press -->
```text
contact checkpoint at t = 1.210 s, joint 2 target +0.0386 rad
8 siblings in one Pool.rollout call:
 depth [rad]    stop  ticks  joint 2 [rad]
       0.006    NONE    100         0.0394
       0.012    NONE    100         0.0409
       0.018    NONE    100         0.0423
       0.024    NONE    100         0.0438
       0.030    NONE    100         0.0453
       0.036  REFLEX     38         0.0431
       0.042  REFLEX     33         0.0426
       0.048  REFLEX     30         0.0424
selected depth 0.030 rad; replayed from the checkpoint, the batch's child equals: library-stepped True, caller-stepped True
depth 0.036 rad stopped on the reflex in tick 38, physics step 3 of 10 (batch: tick 38, step 3)
  requested joint 2 +0.0697 rad, measured +0.0431 rad
  reflex use 1.002: force z at the grasp site +20.03 against its threshold 20
```

The C++ calls have the same names as the Python ones:
- `Checkpoint::capture(panda, d, controller)`;
- `pool.rollout(cp, targets, stride, ticks, n, children, results)`, with `RolloutResult`
  results, which can also take a judge whose nonzero code stops a rollout with status `judge`;
- `controller.run(d, targets, n, judge)`;
- the embedding path, `begin_tick`, `after_step1` and `after_step2`.

[api.md](api.md) is the reference for both languages.

## Joint position and velocity commands

Everything above commands 10 ms joint targets. A libfranka program can instead return joint
positions or joint velocities every 1 ms, through the robot's motion generators.
`mj_franka.Motion` runs those in simulation:
- each command becomes the published command exactly as libfranka 0.9.2 makes it (its 100 Hz
  low-pass filter, then its rate limiter);
- the robot's desired state, checks, internal joint impedance controller and stop are a
  simulation model.

[motion.md](motion.md) says which is which, and what is refused.

[examples/joint_motion.py](../examples/joint_motion.py) runs recorded command sequences from
`home`:
- **position:** joint positions along `A sin²(πt / 3 s)` for 1.5 s, then held for 1 s;
- **velocity:** joint velocities `V sin²(πt / 1 s)` for 1 s, then zero for 1 s;
- **stop:** the position commands, interrupted after 0.7 s by `stop()`, which brings the arm to
  rest at libfranka's limits;
- **switch:** a velocity motion, a position motion and a velocity motion, each started where the
  previous one finished.

<!-- check: run joint-motion repo -->
```sh
python examples/joint_motion.py
```

<!-- check: output joint-motion -->
```text
position: 1 motion, 2500 periods, finished; max |q_d - q| 0.0037 rad, 6.8e-05 rad at the end
velocity: 1 motion, 2000 periods, finished; max |q_d - q| 0.0097 rad, 9e-05 rad at the end
stop: 1 motion, 731 periods, stopped; max |q_d - q| 0.0039 rad, 0.0039 rad at the end
switch: 3 motions, 6500 periods, finished, finished, finished; max |q_d - q| 0.011 rad, 9e-05 rad at the end
```

`|q_d - q|` is the internal controller's tracking error: the desired state against the measured
joints. The stop ends when the desired state is at rest, while the arm is still catching up. No
motion generator has run on a Panda (#7).

On a robot, the same commands go to libfranka through a `MotionSession`
([hardware.md](hardware.md#joint-motion-generators-on-a-robot)).
[examples/downstream/joint_motion.cpp](../examples/downstream/joint_motion.cpp), built with the
downstream project above, runs the position and velocity cases natively and through a session,
with libfranka and the robot simulated by `run_simulated`. CI checks this on both runners:

```sh
./build-downstream/joint_motion
```

<!-- check: output cpp-joint-motion -->
```text
position: 2500 periods natively and through the motion session, published command, q_d, q and dq bitwise; the session finished one period later, at rest
velocity: 2000 periods natively and through the motion session, published command, q_d, q and dq bitwise; the session finished one period later, at rest
```

## Cartesian pose and velocity commands

A libfranka program can also command the end effector: a pose or a twist every 1 ms, optionally
with the elbow (joint 3). `mj_franka.CartesianMotion` runs those in simulation:
- each command becomes the published command exactly as libfranka 0.9.2 makes it (its Cartesian
  low-pass filter, then its rate limiter);
- the robot's inverse kinematics, checks, internal joint impedance controller and stop are a
  simulation model.

[cartesian.md](cartesian.md) gives the frames and units, the tool transform, the elbow, and which
part is which.

On a robot, the same commands go to libfranka through a `CartesianSession`
([hardware.md](hardware.md#cartesian-motion-generators-on-a-robot)), with the same stop.
[examples/downstream/cartesian_motion.cpp](../examples/downstream/cartesian_motion.cpp) runs a pose
and a velocity motion natively and through a session, with libfranka and the robot simulated by
`run_simulated`.

[examples/cartesian_motion.py](../examples/cartesian_motion.py) runs recorded sequences from
`home`, with a tool both offset and turned from the hand's frame, so a frame mistake would show:
- **pose, velocity:** linear and angular motion of the end effector;
- **pose_rotate, velocity_rotate:** turns about the end effector's own origin, which stays put;
- **elbow:** the pose held while the commanded elbow sweeps joint 3;
- **stop_pose, stop_velocity:** interrupted by `stop()`;
- **unreachable, fast:** a target beyond reach, and a twist over the robot's 1.7 m/s limit, each
  ending in the fault the robot model raises.

<!-- check: run cartesian-motion repo -->
```sh
python examples/cartesian_motion.py
```

<!-- check: output cartesian-motion -->
```text
pose: pose, 2500 periods, finished; max |p_c - p| 0.0022 m; at the end 4.7e-06 m, 0.00017 rad
pose_rotate: pose, 2500 periods, finished; max |p_c - p| 0.0012 m; at the end 6.2e-06 m, 0.00011 rad
velocity: velocity, 2000 periods, finished; max |p_c - p| 0.0034 m; at the end 4.6e-06 m, 0.00014 rad
velocity_rotate: velocity, 2000 periods, finished; max |p_c - p| 0.0012 m; at the end 4.6e-06 m, 0.00013 rad
elbow: pose, 2500 periods, finished; max |p_c - p| 0.0011 m; at the end 1.2e-06 m, 3.2e-06 rad
stop_pose: pose, 1102 periods, stopped; max |p_c - p| 0.0033 m; at the end 0.0028 m, 0.0028 rad
stop_velocity: velocity, 1047 periods, stopped; max |p_c - p| 0.0031 m; at the end 0.0017 m, 0.0016 rad
unreachable: pose, 679 periods, fault (cartesian_motion_generator_joint_velocity_limits_violation)
fast: velocity, 1226 periods, fault (cartesian_motion_generator_velocity_limits_violation)
```

`|p_c - p|` is the end effector's tracking error: the desired pose against the pose of the
measured joints. Every trajectory here is a simulation reference; no Cartesian motion has run on a
Panda (#7), and there is no hardware frontend for these modes.

## Torque commands

A libfranka program can also return joint torques every 1 ms: external torque control, the mode
a custom controller uses. `mj_franka.TorqueControl` runs it in simulation:
- each torque becomes the published torque exactly as libfranka 0.9.2 makes it (its low-pass
  filter, then its torque rate limiter);
- the robot refuses a torque that changes by more than 1 N m in one period, as the robot does
  (with libfranka's limiter on, it never does);
- the robot applies it for one physics step, with gravity compensated, then runs the collision
  reflex. That part is a simulation model.

You supply the torque without gravity and add Coriolis yourself, from `coriolis(data)`, as
libfranka's examples do. [torque.md](torque.md) says who supplies what, where the torque is
limited, and what each period records.

[examples/impedance_press.py](../examples/impedance_press.py) writes libfranka's Cartesian
impedance example against `TorqueControl`. A sphere on the end effector presses into a plate:
- **press, defaults:** 5 cm past touching, held, with libfranka's filter and limiter off, then on;
  the plate pushes back the stiffness times the end effector's offset from its target;
- **reflex:** 15 cm past touching, until the plate force passes 20 N and the reflex stops the
  robot;
- **checkpoint:** captured in contact, then continued two ways (pressing deeper, lifting off);
  the first continuation, replayed from the restored checkpoint, is bitwise the same.

<!-- check: run impedance-press repo -->
```sh
python examples/impedance_press.py
```

<!-- check: output impedance-press -->
```text
press: 40500 periods, running; over the last 0.5 s plate F_z 7.5 N, z - z_d 50 mm, K_z (z - z_d) 7.5 N
defaults: 40500 periods, running; over the last 0.5 s plate F_z 7.5 N, z - z_d 50 mm, K_z (z - z_d) 7.5 N
reflex: reflex at 73.167 s, plate F_z 20 N, tripped by F_z
checkpoint: at 35.500 s, plate F_z 7.5 N; deeper ends at 10.5 N, lift at 0 N; deeper replayed from the checkpoint: bitwise equal
```

On a robot, a torque law written in C++ as a `TorqueLaw` runs once per period from the robot's
state in a `TorqueSession` through libfranka
([hardware.md](hardware.md#torque-laws-on-a-robot)). The example's law ships as
`CartesianImpedanceLaw`.
[examples/downstream/torque_law.cpp](../examples/downstream/torque_law.cpp) writes a joint-space
law and runs it natively and through a session, with libfranka and the robot simulated by
`run_simulated`.

These are simulation references; no torque controller has run on a Panda (#7).

## One target sequence, three paths

Everything above is simulation. On the real Panda, the same 10 ms joint targets reach the arm as
1 kHz torque commands through a hardware `Session`. Its reference ramp and torque law are the
shipped C++ ones, the same as the simulated servo's. The session runs on a robot through either
of two frontends:
- **libfranka**, in C++, built only on request;
- **franky**, in Python.

Each frontend takes the same timed target sequence and controller configuration as the native
run. [hardware.md](hardware.md) has the commands, settings, traces, and what has been checked.

**Natively and through franky.** [examples/franky_panda.py](../examples/franky_panda.py) defines
one sequence: each joint leaves `home` and returns along `A sin²(πt / 2 s)`, then holds `home`
for 0.5 s. It also defines one configuration, `hardware.Config()`, which is the packaged Panda's
servo. The program runs the sequence natively, then replays every recorded 1 ms observation
through the franky frontend. That frontend is the code that would run on the robot, here driven
by an offline stand-in for franky:

<!-- check: run franky-panda repo -->
```sh
python examples/franky_panda.py
```

<!-- check: output franky-panda -->
```text
native MuJoCo and the franky frontend (offline): 2500 periods, reference bitwise, torque within the 1e-12 N*m tolerance; the session finished after its 50-tick hold
```

On a Panda, the same program takes `--hardware HOST`. That mode needs franky built for the
robot's server version; for a Panda on system version 4.2.1 or later:

```sh
pip install "franky-control==2.1.0+libfranka.0.9.2" \
  --extra-index-url https://timschneider42.github.io/franky/whl/by-robot-server-version/5/
python examples/franky_panda.py --hardware <robot-ip>   # moves the arm
```

**Natively and through libfranka.**
[examples/downstream/timed_targets.cpp](../examples/downstream/timed_targets.cpp) is the same
sequence formula in C++, built with the downstream project above. It runs the sequence natively,
then replays the observations through the `Session` with `run_recorded`, exactly as libfranka's
torque callback would call it. CI checks this on both runners:

```sh
./build-downstream/timed_targets
```

<!-- check: output cpp-timed -->
```text
native MuJoCo and the libfranka session path (offline): 2500 periods, reference bitwise, torque within the 1e-12 N*m tolerance; the session finished after its 50-tick hold
```

On a robot, the session is submitted to the libfranka backend, `FrankaRobot`. It is built with
`-DMJF_LIBFRANKA=ON` against libfranka 0.9.2, which also builds this program as
`timed_targets_franka`:

```cpp
mj_franka::Session session;                // HardwareConfig{}: the packaged Panda's servo
session.submit(targets.data(), ticks);     // ticks x 7, one per 10 ms
session.finish(hold_ticks);
mj_franka::FrankaRobot robot(host, "panda");  // libfranka 0.9.2: connects
mj_franka::SessionStatus status = robot.run(session);  // refused unless the arm is at the start
```

**What has run where.** No path has run on a physical Panda yet; that is #7.

| Path | Native simulation | Recorded observations (offline) | Built against | Physical Panda |
|---|---|---|---|---|
| Native MuJoCo (`Controller`) | this guide, CI | n/a | n/a | n/a |
| franky frontend (`mj_franka.franky_io`) | closed loop on the external-torque path, CI | CI, `tests/test_franky.py` | franky-control 2.1.0+libfranka.0.9.2 (settings checked; never connected) | pending (#7) |
| libfranka backend (`FrankaRobot`) | n/a | CI (this program); the `hardware` ctest on the reference scene | libfranka 0.9.2 (compiles and links; never connected) | pending (#7) |

The franky frontend is verified against recorded observations and native simulation; physical
Panda validation is pending. `FrankaRobot` with libfranka 0.21.3 targets the FR3 and
has run end to end only against a served FR3 ([hardware.md](hardware.md#the-fr3-libfranka-0213)). Serving a libfranka or franky client
through franky-sim is in [fci.md](fci.md); nothing on this page needs it.
[matrix.md](matrix.md) lists every path, client and test.
