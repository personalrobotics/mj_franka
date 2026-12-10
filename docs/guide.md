# Embedding, branching, and the hardware boundary

This guide builds on the [quickstart](../README.md#move-one-joint). It covers:

1. who steps physics;
2. how to save a contact checkpoint and try sibling actions from it in one batch call;
3. how to replay the action you select;
4. how to read a rollout that the reflex stopped;
5. where simulation ends and the real robot begins.

Every program here runs as shown, and CI checks its output. The full reference is
[api.md](api.md). What a tick does, exactly, is [contract.md](contract.md), and how fast it runs is
[benchmark.md](benchmark.md).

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
contact checkpoint at t = 1.390 s, joint 2 target +0.0404 rad
8 siblings in one Pool.rollout call:
 depth [rad]    stop  ticks  joint 2 [rad]
       0.006    NONE    100         0.0417
       0.012    NONE    100         0.0434
       0.018    NONE    100         0.0451
       0.024    NONE    100         0.0467
       0.030    NONE    100         0.0483
       0.036  REFLEX     38         0.0459
       0.042  REFLEX     33         0.0454
       0.048  REFLEX     30         0.0450
selected depth 0.030 rad; replayed from the checkpoint, the batch's child equals: library-stepped True, caller-stepped True
depth 0.036 rad stopped on the reflex in tick 38, physics step 4 of 10 (batch: tick 38, step 4)
  requested joint 2 +0.0715 rad, measured +0.0459 rad
  reflex use 1.002: force z at the grasp site +20.04 against its threshold 20
```

The calls that matter:

```python
cp = mj_franka.Checkpoint.capture(panda, data, controller)        # the state at a tick boundary
pool = mj_franka.Pool(panda, workers=4)
out = pool.rollout(cp, targets, np.full(8, ticks, np.int32))      # 8 x ticks x 7 targets
# out["children"][i]: Checkpoint after sibling i; out["stop"], out["ticks"], out["stop_substep"]
cp.restore(panda, data, controller)                               # back to the checkpoint
controller.run(data, targets[best])                               # replay the selected sibling
```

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

- **Requested target.** This is the joint target you sent for the tick, here +0.0715 rad. The
  controller ramps its reference to it over the tick.
- **Measured joints.** This is where the arm is, here +0.0459 rad: the table holds the hand up.
  The gap between the two loads the servo, and that load pushes on the table.
- **Reflex event.** The robot stops when an estimated external joint torque or wrench at the
  grasp site exceeds its threshold, which is 20 (N·m or N). `reflex use` is the largest ratio of
  load to threshold. Here the vertical force reached 20.04 N in physics step 4 of tick 38. In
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
contact checkpoint at t = 1.390 s, joint 2 target +0.0404 rad
8 siblings in one Pool.rollout call:
 depth [rad]    stop  ticks  joint 2 [rad]
       0.006    NONE    100         0.0417
       0.012    NONE    100         0.0434
       0.018    NONE    100         0.0451
       0.024    NONE    100         0.0467
       0.030    NONE    100         0.0483
       0.036  REFLEX     38         0.0459
       0.042  REFLEX     33         0.0454
       0.048  REFLEX     30         0.0450
selected depth 0.030 rad; replayed from the checkpoint, the batch's child equals: library-stepped True, caller-stepped True
depth 0.036 rad stopped on the reflex in tick 38, physics step 4 of 10 (batch: tick 38, step 4)
  requested joint 2 +0.0715 rad, measured +0.0459 rad
  reflex use 1.002: force z at the grasp site +20.04 against its threshold 20
```

The C++ calls have the same names as the Python ones:
- `Checkpoint::capture(panda, d, controller)`;
- `pool.rollout(cp, targets, stride, ticks, n, children, results)`, which can also take a judge
  that stops a rollout with `Stop::kTask`;
- `controller.run(d, targets, n, judge)`;
- the embedding path, `begin_tick`, `after_step1` and `after_step2`.

[api.md](api.md) is the reference for both languages.

## The hardware boundary

Everything above is simulation. The real robot is driven by a separate session, which turns the
same 10 ms targets into libfranka's 1 kHz torque commands with the same control law. That
session runs on a robot through libfranka (C++, built only on request) or through franky
(Python). Its commands, settings and trace are in
[hardware.md](hardware.md), along with what has been checked. No physical trials have been run
yet.
