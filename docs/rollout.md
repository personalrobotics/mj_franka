# The rollout and checkpoint contract (0.5, #99)

Status: **design, approved on #99 (2026-12-23) with the amendments recorded at the end**. Nothing
here is implemented yet. Once it is, this page is
the canonical statement of how a planner branches, evaluates and continues rollouts. `docs/api.md`
then keeps the per-type reference and links here.

## Why

A planner should be able to change its motion representation, from joint targets per tick to
Cartesian impedance per period, and keep the same loop:

```
parent = capture(...)                 # a checkpoint, in contact if need be
children, results = kernel.rollout(parent, candidates, periods)
best = choose(results)                # the application's rule
children2, results2 = kernel.rollout(children[best], candidates2, periods2)
```

In 0.4 the two batch kernels cannot be swapped in that loop:

| | `Pool` | `ImpedancePool` |
|---|---|---|
| Parent argument (Python) | `parent` | `checkpoint` |
| Length | `ticks`, int32 | `periods`, float64 holding whole numbers |
| Result (C++) | `RunResult{stop, task_code, ticks, steps, stop_substep}` | `ImpedanceResult{status, periods}` |
| Result (Python) | dict: `children, stop, ticks, steps, stop_substep` | dict: `children, status, periods[, trace]` |
| "Ran everything" | `Stop::kNone` | `MotionStatus::kRunning` |
| Trace | none | 25 columns, NaN past the end |

Checkpoints have no control-type tag either. The 1 ms controls keep their own state in `extra`, the
slot that `Pool` reserves for the caller's generator state. They tell each other apart only by
`extra_size()`.

0.5 keeps both kernels, which are specialized and allocation-free. It gives them one contract,
below, and keeps every 0.4 call working as a tested, deprecated form through 0.5 (the
compatibility section). #100 adds the remaining command modes under the same contract. #101 adds
scoring and full traces.

## Terms

| Term | Meaning |
|---|---|
| **Kernel** | A batch runner over persistent workers: `Pool` (joint targets) or `ImpedancePool` (Cartesian impedance), and with #100 one per remaining control ([below](#every-command-mode-05-100)). In 0.5 `Pool` keeps its name; the generic word is *kernel*, not a new class. |
| **Period** | One command period of the kernel: Pool's tick (`PandaConfig::tick`, 10 ms of 10 physics steps by default) or ImpedancePool's 1 ms (one physics step). `kernel.period_s()` and `kernel.steps_per_period()` declare it. |
| **Horizon** | A candidate's number of periods, `periods[i]`, int32, `0 ≤ periods[i] ≤ max_periods` (the target array's second dimension). |
| **Candidate** | Item i of a batch: its targets, its horizon and, where the kernel allows, its gains. |
| **Child** | The checkpoint at the candidate's last executed period. |

## Who owns which state

A checkpoint holds four blocks. Restoring it and continuing is bitwise the uninterrupted run, on
any worker, in any order (`docs/contract.md`). Each block has one owner:

| Block | Owner | Holds | Size |
|---|---|---|---|
| **world** | MuJoCo | `mjSTATE_INTEGRATION`: positions, velocities, actuator activations, the constraint solver's **warm start**, time | `state_size()` |
| **controller** | `Controller`, the tick law and limit monitor | targets held (`command_q`), `last_tau`, **reflex** state, **previous targets** (interpolation and limit history) | 36 |
| **control** | the 1 ms control that wrote it | its status and period, plus the control's own state: `TorqueControl`'s `tau_J_d` (its **filter and limiter** run from it); `JointImpedance`'s status; `Motion`'s and `CartesianMotion`'s desired state, stop ramp, last command, elbow; `ExternalTorque`'s applied torque and load | 0 for Pool's checkpoints; per layout below |
| **extra** | the **caller** | the command generator's own state, for example assembly's commanded TCP pose, or a **custom law's state**. The library carries it untouched. | the caller's choice |

**Configuration is not state.** These are never in a checkpoint:
- `PandaConfig`, which is covered by `config_id`;
- `TorqueConfig`, `ImpedanceConfig`, `MotionConfig` and `CartesianConfig`;
- the end-effector frames `F_T_NE` and `NE_T_EE`;
- `stop_force` and `check_rate`;
- the **gains**.

A kernel is built with one configuration, and every candidate runs under it. The only exception is
the per-candidate gains below.

**Gains per candidate.** Only the impedance gains vary per candidate: `ImpedancePool`, a 6 × 6
stiffness and damping per candidate. `Pool`'s gains are the tick law's, part of `PandaConfig` and
of `config_id`, and do not vary per candidate. A planner that needs other gains builds another
`PandaModel`, and its checkpoints are then not interchangeable.

## The checkpoint (0.5 layout)

```
[ world: state_size() | controller: 36 | control: control_size | extra: extra_size ]
identity: model_id, config_id, layout, control_config_id
```

- **`layout`** says which control wrote the control block, and so what it holds:

  | Layout | Written by | control_size |
  |---|---|---|
  | `tick` | `Checkpoint::capture` with a `Controller`, `Pool` | 1: the status |
  | `torque` | `TorqueControl`, `CartesianImpedance`, `ImpedancePool` | 9 |
  | `joint_impedance` | `JointImpedance` | 2 |
  | `motion` | `Motion` (with an external torque or the internal Cartesian controller) | 134 |
  | `cartesian_motion` | `CartesianMotion` | 100 |
  | `cartesian_motion_external` | `CartesianMotion` with an external torque | 221 |

  The external-torque `CartesianMotion` is a separate layout value, not a size to infer. A
  `Motion` checkpoints only in the two cases named, with one block size.
- **`extra` is the caller's only.** It is carried untouched by every control and every kernel, and
  children inherit the parent's (below).
- **Configuration compatibility.** `control_config_id` is a hash of the configuration of the
  control whose state the block holds. It covers every field that changes what the block means,
  or how that control continues from it:
  - for `torque`, `TorqueControl`'s `TorqueConfig` (rate limiter, filter cutoff) and
    `check_rate`;
  - for `motion`, `cartesian_motion` and `cartesian_motion_external`, all of `MotionConfig` or
    `CartesianConfig`;
  - for `tick` and `joint_impedance`, nothing beyond `PandaConfig`, which `config_id` covers
    (`control_config_id` = 0).

  A checkpoint taken under one configuration restores only into a control with the same one. In
  0.4 a limiter-on checkpoint restored silently into a limiter-off control, whose filter then
  started from the other's history.

  A `torque` checkpoint holds `TorqueControl`'s state only. The law that `CartesianImpedance`
  runs above it is configuration of the law, like its targets: its gains, its frames `F_T_NE`
  and `NE_T_EE`, and `stop_force`. That configuration is not in the hash, so `TorqueControl`'s
  and `CartesianImpedance`'s checkpoints stay interchangeable, as in 0.4. ImpedancePool runs
  every candidate under its own law configuration, with gains per candidate where given.
- **Identity checks happen before anything is mutated.** The checks are
  `check(panda, layout, control_config_id)` and `compatible(...)`. `restore`, `capture_into` and
  every kernel run them first, with their own layout and configuration. Each names what differs:
  the model, the `PandaConfig`, the layout, the control's configuration (both ids), or a block's
  size. `restore` into the wrong control is refused by layout, where 0.4 refused it only by size.
- **The 1 ms controls' checkpoints** are still tied to their 1 ms `PandaModel`. Its `config_id` is
  that of `one_period(panda)`.

**From 0.4.** 0.4 had no serialized format. A checkpoint crosses versions only as the arrays a
caller saved: `world`, `controller` and `extra`.
- **`from_state(panda, world, controller, extra)`, with 0.4's signature,** builds a `tick` checkpoint
  with `extra` as the caller's and status `complete`. That is what it meant in 0.4, so no 0.4 Pool
  caller changes.
- **A 0.4 1 ms checkpoint** stored its control state in `extra`. Rebuilt with `from_state`, it is a
  `tick` checkpoint, and restoring it into a 1 ms control is refused by layout. There is no
  migration for it, so recapture it with 0.5. 0.4 documented no way to save a 1 ms control's
  checkpoint and reload it.
- **`data()`** keeps returning the whole buffer in the new order. Its first `state_size() + 36`
  scalars are unchanged from 0.4.

## The caller's state: ownership and evolution

`extra` belongs to the caller, from its first capture onward.
- **The library never reads or changes its meaning.** It copies `extra` into every child, checks
  only its size, and never resizes it on the caller's behalf.
- **Within a batch it does not evolve.** No caller code runs inside a 0.5 kernel. A child's `extra`
  is therefore the parent's, bit for bit. A generator or law whose state advances with the
  rollout, for example a commanded pose integrated from the targets, writes each chosen child's
  `extra` after the batch, from the result and its own rule, before branching again. Its rule must
  be a function of the child's checkpoint and the candidate's inputs, so that a replay of the
  chosen prefix reproduces it.
- **A native law's state, run inside the worker loop (#101), is not `extra`.** #101 gives such an
  extension its own block, with its own size and configuration identity. The rules here apply to
  it unchanged: the extension owns its block, and the library carries it and checks its identity.
- **Across versions, the caller versions `extra`.** The library cannot tell two meanings of the same
  size apart. The documented convention is that the first scalar is the caller's schema tag (an
  integer it chooses and changes with every change of meaning). The example and the tests follow
  it. The library itself checks only the size.
- **Across library versions, the library versions its own blocks.** `controller` and `control`
  change only with a new `layout`, `config_id` or `control_config_id`, so an old checkpoint is
  refused, never misread. The release notes list each change and its migration.

## A batch

**Input**, the same for both kernels:

| Argument | C++ | Python |
|---|---|---|
| parent | `const Checkpoint &`, the kernel's layout, running | `parent` |
| targets | `const double *`, stride per candidate | `n × T × 7` (Pool) or `n × T × 4 × 4` row-major (ImpedancePool), float64 |
| periods | `const int *`, n values | `periods`, int32, `n` values; default T for all |
| gains | ImpedancePool only: `const ImpedanceGains *`, n values or null | `stiffness`, `damping`: `n × 6 × 6` or None |
| children | `std::span<Checkpoint>`, at least n | returned |
| results | `RolloutResult *`, n values or null | returned |
| trace | ImpedancePool only (Pool's is #101): `double *`, stride per candidate | `trace=True` |

- **Shapes and units.**
  - Joint targets are in rad.
  - Cartesian targets are `O_T_EE_d`: the end effector's pose in the robot base frame, in m. They
    are 16 values column-major in C++ and 4 × 4 row-major in Python.
  - Times are s. `steps` counts physics steps.
- **Validation before any worker is touched**, each failure throwing `std::invalid_argument`
  (`ValueError` in Python). The kernel and its workers are then unchanged, and the next valid batch
  is bitwise a fresh kernel's. It checks:
  - the parent's identity and layout, and that the parent is running;
  - `n ≥ 0` and the children count;
  - every `periods[i]` in `[0, T]`;
  - array shapes and dtypes, with no silent cast that loses information;
  - every target and gain finite.
- **Partial horizons.** A candidate ends at its horizon or at the first stop, whichever is first.
  `n = 0` is a valid empty batch.
- **Zero-period candidates are identity rollouts.** A candidate with `periods = 0` runs nothing:
  - its child is its parent, bit for bit, `extra` included;
  - its result is status `complete`, 0 periods and 0 steps;
  - no worker state leaks into it.

  It lets a planner keep "stay" in the same batch as its moves.

**Output, `RolloutResult`**, per candidate:

| Field | Meaning |
|---|---|
| `status` | `complete` (ran its whole horizon), `finished` (the candidate's finishing period, at rest: the motion modes of #100), `reflex`, `limit` (a monitored Panda limit), `judge` (the caller's judge, Pool only), `stop_force` (ImpedancePool's declared stop, or a motion brought to rest by `stop()`), `fault` (a command the robot rejects) |
| `reason` | the judge's nonzero code when `status == judge`, else 0 |
| `periods` | periods executed, including the one that stopped |
| `steps` | physics steps executed |
| `stop_step` | the physics step within the last period at which it stopped (1-based); 0 if complete |

**Which children may be branched from.** A kernel accepts a parent only if its control can continue
the same command. It refuses any other parent before mutating a worker, naming the status:

| Child's status | Its control | As a parent |
|---|---|---|
| `complete` | still running | **yes** |
| `judge` | still running; the caller's rule rejected it | **yes**: the library does not interpret the caller's code, and the application decides |
| `finished` | ended at rest | **no** for the same command. It may seed a new one: restore, then `start()` (#100) |
| `stop_force` | halted (`TorqueControl::halt`) | **no** |
| `reflex` | halted by the robot | **no**. On a robot this needs error recovery; restore, then `start()`, is that recovery |
| `limit` | halted by the limit monitor | **no** |
| `fault` | rejected command | **no** |

The status is in the checkpoint's control block (the 1-scalar block of `tick`, and the 1 ms
controls' own status), so the rule holds for children reloaded from saved arrays too.
- The checkpoint records the control's state, not the caller's verdict. A child the judge
  rejected records `complete`, because its control still runs; `judge` appears only in its
  result.
- Only a kernel knows that it stopped a candidate on a limit. `Checkpoint::capture` records
  `reflex` if the controller's reflex has stopped the robot, and `complete` otherwise.
- A `tick` checkpoint built by the 0.4-signature `from_state` records `complete`, as 0.4 took it.

**Children.** The caller owns them. They are reshaped on first use and reused without allocating
from then on. A child carries the parent's `extra`.

**Ordering and determinism.** Results and children come back in candidate order. A candidate's
outcome does not depend on:
- the worker that ran it;
- the number of workers;
- its neighbors in the batch, or their order;
- whether a neighbor ended early.

The parent is only read.

**Concurrency.** A kernel runs one batch at a time, from one caller. Python releases the GIL for the
whole batch. A judge, where a kernel takes one, is called concurrently from several workers and
must be thread-safe.

**Traces** (ImpedancePool in #99). There is one row per candidate and period.
- `valid[i, k]` is true for `k < results[i].periods`. It is the contract's validity mask. NaN past
  the end stays for compatibility, but is no longer the marker.
- The columns are declared per kernel and given by `kernel.trace_columns()`. ImpedancePool's 25 are
  unchanged:
  - t;
  - q (7);
  - the end effector's position after the period (3);
  - an arm-contact flag;
  - the reflex's load (13).
- Python returns `trace` (n × T × width) and `valid` (n × T).

## Python

Both kernels return one `RolloutBatch` object with attributes:
- `children`, a list of `Checkpoint`;
- `status`, `reason`, `periods`, `steps` and `stop_step`, each an int array;
- `trace` and `valid`, or None.

`periods` is int32. Another integer dtype is range-checked, then cast. Whole-number floats are
0.4's form and warn `DeprecationWarning`. `RolloutStatus` holds the status constants
(`COMPLETE`, ..., `FAULT`). `period_s`, `steps_per_period` and `trace_columns` are properties of
both kernels.

`Checkpoint` gains:
- `layout`, a str;
- `control`, a copy.

`Checkpoint.extra` is the caller's only.

## The complete public addition

#99 adds exactly this, and nothing else:
- **C++:**
  - `RolloutStatus` and `RolloutResult`;
  - `bool branchable(RolloutStatus)`;
  - `Checkpoint::layout()`, `control()`, `control_config_id()` and `status()`, and the
    `Layout` enum;
  - `RolloutResult*` overloads of the two kernels' `rollout`, and `Batch::rollout_results`;
  - `Pool::rollout_result(const RunResult &)`, the mapping of 0.4's result;
  - `period_s()`, `steps_per_period()` and `trace_columns()` on both kernels.
- **Python:**
  - `RolloutBatch`;
  - `branchable(status)`, vectorized;
  - the status constants, `RolloutStatus`;
  - `Checkpoint.layout` and `Checkpoint.control`;
  - the same kernel properties.

There is no new kernel, base class, template or registry. The kernels keep their specialized
loops: the contract is the arguments, results and checks around them.

## Compatibility with 0.4

The deprecated forms are kept through 0.5. Their removal is targeted for 0.6, subject to the
downstream projects having migrated, and the release notes of 0.5 announce it.

| 0.4 call | 0.5 form | 0.4 call in 0.5 |
|---|---|---|
| C++ `Pool::rollout(parent, targets, stride, ticks, n, children, RunResult*, judge, forward)` | the same arguments with `RolloutResult*` | works; `RunResult` overload marked `[[deprecated]]` |
| C++ `Pool::rollout(const Batch&)` (raw buffers) | unchanged; results in the new `Batch::rollout_results` (`RolloutResult*`) | works; `Batch::results` (`RunResult*`) `[[deprecated]]` |
| C++ `ImpedancePool::rollout(..., ImpedanceResult*, gains, trace, stride)` | `RolloutResult*` | works; `ImpedanceResult` overload `[[deprecated]]` |
| C++ `checkpoint.extra()` on a 1 ms control's checkpoint | `checkpoint.control()` | returns the caller's (empty) extra; code that read the control state from `extra()` must move to `control()`; listed in the release notes |
| C++ `Checkpoint::from_state(panda, world, controller, extra)` | the same, for `tick` | works, meaning `tick` as in 0.4; a 0.4 1 ms checkpoint's arrays are refused by layout (above) |
| Python `Pool.rollout(parent, targets, ticks, forward)` | `Pool.rollout(parent, targets, periods, forward=)` | works (third argument positional; the `ticks=` keyword warns `DeprecationWarning`); returns `RolloutBatch`, whose `["stop"]`, `["ticks"]`, `["steps"]`, `["stop_substep"]`, `["children"]` still give 0.4's values with a `DeprecationWarning` |
| Python `Pool.rollout(world, controller, targets, ticks, forward)` (raw arrays) | unchanged | works |
| Python `ImpedancePool.rollout(checkpoint, targets, periods (float64), stiffness, damping, trace)` | `rollout(parent, targets, periods (int32), ...)` | `checkpoint=` keyword and whole-number floats work with a `DeprecationWarning`; `["status"]` gives 0.4's MotionStatus values, `["periods"]`, `["trace"]`, `["children"]` as in 0.4 |
| Python `Checkpoint.extra` on a 1 ms control's checkpoint | `Checkpoint.control` | as in C++ |

The public examples of 0.3 and 0.4 (`examples/press.py`, `examples/downstream/press.cpp`) run unchanged in CI, and their deprecation warnings are checked. #98's matrix (`docs/matrix.md`) gives the qualified mode set. Its refusal table gains the layout row.

## The example, in both languages

`examples/branch_again.py` and `examples/downstream/branch_again.cpp` are built and run from the
installed wheel. From a parent in contact, each does this:
1. runs a joint-target batch through `Pool`;
2. picks one child by the application's rule among those that may be branched from (here the
   deepest press, then the widest sweep);
3. branches again from that child;
4. does the same with Cartesian impedance through `ImpedancePool`: the longest slide along x,
   then along y;
5. asserts that each parent's bytes are unchanged and that the chosen path replays bitwise.

```python
batch = pool.rollout(parent, targets, periods)
ok = mj_franka.branchable(batch.status)          # complete or judge, per the table above
if not ok.any():
    raise NoCandidate(batch.status)              # every candidate stopped: replan, don't branch
best = int(np.flatnonzero(ok)[np.argmin(cost(batch)[ok])])
again = pool.rollout(batch.children[best], targets2, periods2)
```

```cpp
std::vector<mj_franka::RolloutResult> res(n);
pool.rollout(parent, targets.data(), T * 7, periods.data(), n, children, res.data());
const int best = choose(res, children);  // the application's rule; -1 if none is branchable
if (best < 0) return replan(res);        // all rejected: never branch from a stopped child
pool.rollout(children[best], targets2.data(), T * 7, periods2.data(), n, children2, res.data());
```

The examples exercise the all-rejected case as well: a batch whose every candidate meets the
reflex, which must end in `replan` and never branch.

## Every command mode (0.5, #100)

Status: **design, for review on #100**. Nothing in this section is implemented. It extends the
contract above to every native command mode that #98's matrix ([matrix.md](matrix.md)) supports.
Everything above applies unchanged: the checkpoint and its identity, validation before any worker
is touched, identity rollouts, `RolloutResult`, the branching rule, ordering and determinism.

### The modes

Each mode is batched by the kernel of the control class that runs it alone. A mode is chosen by
that control's configuration, as it is today, so one kernel covers several modes. Every mode runs
on the Panda and the FR3, from C++ and from Python.

| Mode | Control | Kernel | Layout | Period | Targets, C++ (per period) | Targets, Python | Gains per candidate |
|---|---|---|---|---|---|---|---|
| Timed joint targets | `Controller` | `Pool` (0.4) | `tick` | 10 ms, 10 steps | 7, rad | `n × T × 7` | no |
| Joint position | `Motion`, `kJointPosition` | `MotionPool` (new) | `motion_joint_impedance` (new) | 1 ms, 1 step | 7, q_c, rad | `n × T × 7` | no |
| Joint velocity | `Motion`, `kJointVelocity` | `MotionPool` | `motion_joint_impedance` | 1 ms | 7, dq_c, rad/s | `n × T × 7` | no |
| Cartesian pose | `CartesianMotion`, `kPose` | `CartesianMotionPool` (new) | `cartesian_motion` | 1 ms | 16, O_T_EE_c, column-major, m; elbow 2 or none | `n × T × 4 × 4` row-major; elbow `n × T × 2` or None | no |
| Cartesian velocity (twist) | `CartesianMotion`, `kVelocity` | `CartesianMotionPool` | `cartesian_motion` | 1 ms | 6, O_dP_EE_c, m/s and rad/s; elbow as above | `n × T × 6`; elbow as above | no |
| Torque | `TorqueControl` | `TorquePool` (new) | `torque` | 1 ms | 7, tau, N m, without gravity | `n × T × 7` | no |
| Joint impedance alone | `JointImpedance` | `JointImpedancePool` (new) | `joint_impedance` | 1 ms | q_d 7 (rad) and dq_d 7 (rad/s), two arrays | `q_d`, `dq_d`: `n × T × 7` each | no |
| External Cartesian impedance | `CartesianImpedance` on `TorqueControl` | `ImpedancePool` (0.4) | `torque` | 1 ms | 16, O_T_EE_d, column-major | `n × T × 4 × 4` row-major | **yes**, 6 × 6 K and D |
| Joint motion under the internal Cartesian impedance controller (#96) | `Motion`, `kCartesianImpedance` | `MotionPool` | `motion` | 1 ms | as joint position or velocity | as joint position or velocity | no: K_x is configuration |
| Cartesian motion under the internal Cartesian impedance controller (#96) | `CartesianMotion`, `kCartesianImpedance` | `CartesianMotionPool` | `cartesian_motion_external` | 1 ms | as Cartesian pose or velocity | as Cartesian pose or velocity | no |
| Joint motion with an external torque (#97) | `Motion`, `external_torque`, a `TorqueLaw` | `MotionPool` with laws | `motion` | 1 ms | the command (7) and the law's target (`target_width()`) | command `n × T × 7`; `law_targets`, `n × T × target_width` | no (below) |
| Cartesian motion with an external torque (#97) | `CartesianMotion`, `external_torque`, a `TorqueLaw` | `CartesianMotionPool` with laws | `cartesian_motion_external` | 1 ms | the command, the elbow, and the law's target | as above, plus `law_targets` | no |

- **Not batched.** The MPC (`SphereMpc`) and the hardware frontends: they are not native command
  modes of a simulated arm. Served clients reach the arm through `fci.Arm`, one arm per server.
- **The gaps this closes.**
  - A `Motion` under the joint impedance controller cannot checkpoint today. #100 adds its
    capture and restore, with layout `motion_joint_impedance`. Its controller block is the
    motion's `Controller`, and its control block is the motion's status, stop state, period,
    desired state and last command. `CartesianMotion` already checkpoints this way, as
    `cartesian_motion`.
  - `Motion` and `CartesianMotion` gain `capture_into`, as `TorqueControl` and `JointImpedance`
    have, so that a kernel reuses its children without allocating.
  - `ImpedancePool`, and Python's `Motion` and `CartesianMotion`, are checked on the Panda only
    in 0.4's matrix. #100 qualifies them on the FR3 too.
- **The status of each candidate.** `MotionStatus` maps to `RolloutStatus`:
  - `running` is `complete`;
  - `finished` is `finished`;
  - `stopped` is `stop_force` (amendment 6 above);
  - `reflex` is `reflex`;
  - `fault` is `fault`, whatever the rejected command.

  `stop_step` is 1 when a 1 ms candidate stopped, else 0.

### The kernels

Each new kernel has `Pool`'s and `ImpedancePool`'s shape and nothing more:

```cpp
MotionPool(const PandaModel &panda, MotionConfig config, int workers, bool pin = true);
MotionPool(const PandaModel &panda, MotionConfig config, std::span<TorqueLaw *const> laws,
           bool pin = true);  // external_torque: one law per worker
void rollout(const Checkpoint &parent, const double *commands, size_t commands_stride,
             const int *periods, int n, std::span<Checkpoint> children,
             RolloutResult *results = nullptr, const double *law_targets = nullptr,
             size_t law_stride = 0, const bool *finish = nullptr, double *trace = nullptr,
             size_t trace_stride = 0);
int workers() const;  double period_s() const;  int steps_per_period() const;
static std::span<const char *const> trace_columns();
```

- `CartesianMotionPool` is the same with `CartesianConfig` and an `elbows` pointer and stride
  after the commands. `TorquePool(panda, TorqueConfig, check_rate, workers, pin)` takes torques.
  `JointImpedancePool(panda, workers, pin)` takes `q_d` and `dq_d`, each with its stride.
- **`finish`**, n values or null. `finish[i]` makes candidate i's last period its finishing one.
  The candidate then ends `finished` if at rest, or `fault` if not, as `step(..., finished)` does.
- **Laws.** With an external torque, the kernel runs one law per worker, which the caller owns.
  A worker calls only its own law. `check_target` runs in the validation pass, on every target to
  be run. Python takes one native law (`JointImpedanceLaw`, `CartesianImpedanceLaw`) and gives each
  worker a copy.
  - The law's configuration, such as its gains, is the kernel's configuration, as `ImpedancePool`'s
    law configuration is.
  - A law's own state across periods is not in any checkpoint ("The caller's state" above). In
    #100 a law must have none. Both native laws have none. A law with state needs its own block,
    which is #101's.
- **Traces.** Every 1 ms kernel's trace has `ImpedancePool`'s 25 columns, with the same meaning
  and the same `valid` mask: t, q (7), the end effector's position (3), arm contact, and the
  reflex's load (13). Per-mode columns (the desired state, the published command, flags) are
  #101's, with Pool's trace.
- **A finished or stopped child is not a parent for the same command** (the branching table). To
  start a new command from it, restore it into a standalone control, call `start()`, capture, and
  branch from that running checkpoint. The kernels take no `start` option.
- **Python.** Each kernel is a class of the same name. `rollout(parent, commands, periods=None,
  ..., trace=False)` returns a `RolloutBatch`, with keywords for the optional arrays: `elbows`,
  `law_targets`, `finish`, and `q_d` and `dq_d` for `JointImpedancePool`. Each releases the GIL
  for the whole batch.

### The calling thread (#153)

The calling thread prepares a batch while every worker waits, so its work is serial. In 0.4,
`ImpedancePool`'s Python binding copied every target to column-major order, then zero-filled and
NaN-filled the trace, all on the calling thread. That was about 8% of a batch at 16 workers
(#153). Every kernel, the new ones and `ImpedancePool`, follows this rule instead. The calling
thread does O(n) work per batch, never O(n · T):

1. **Arrays are read in place, in the caller's layout.** The binding passes a C-contiguous float64
   array's own pointer: no serial copy, transpose or interleave.
   - Where the native step takes another layout, the worker converts one period at a time, exactly,
     into its own stack storage. For example, NumPy's 4 × 4 row-major pose becomes the 16
     column-major values the step takes.
   - This is why `JointImpedancePool` takes `q_d` and `dq_d` as two arrays, not one interleaved
     `n × T × 14` array.
   - The conversion is internal: the public C++ API keeps column-major transforms
     (`src/impedance_batch.hpp` is `ImpedancePool`'s).
2. **Per-period checks run on the workers.** The finiteness and range checks, and a law's
   `check_target`, run in a read-only pass before any worker state is touched.
   - At or above a measured number of values, the pass is spread over the pool's workers
     (`Pool::each`). It touches only the caller's arrays. Below that number, one worker hand-off
     costs more than the checks it saves, and the pass runs on the calling thread.
   - Either way, the error thrown is the lowest failing candidate's, with the serial loop's
     message, and nothing has been mutated.
   - Per-candidate checks of O(1), such as period counts and gain shapes, may stay serial.
3. **Each worker writes its candidate's whole trace.** The binding allocates the trace without
   initializing it. Each candidate's worker writes all T of its rows, NaN past the candidate's end.
   In the C++ form, rows past the end are left as the caller wrote them, as in 0.4.
4. **Results are O(n).** Children, results, statuses and the `valid` mask are built per
   candidate. The mask's O(n · T) bytes are the one exception, and are a byte per period.

The check of the rule is a horizon sweep: the calling thread's time must not grow with T at a
fixed n. It uses #153's instrument (`bench/pygap`): a native and a Python consumer, timed in the
same process, with MuJoCo's timer callback left as the `mujoco` package sets it.

### Tests and evidence, per mode

#100's acceptance criteria, as checks. Each runs for every kernel in the table, on both arms. It
runs from the installed wheel, in Python, and in C++ where the C++ consumer is built.

| Check | What must hold |
|---|---|
| batch vs standalone | Each candidate's child, result and trace rows are bitwise a standalone control's run from the same parent with the same inputs, on the same build. Scenarios: free flight, sustained contact, changing targets, `stop()` (Motion kernels: a command that brings the arm to rest, then `finish`), a fault (a command the robot rejects; the torque rate), and the reflex. Each is covered where the mode can reach it |
| uninterrupted vs restored | A run interrupted at period k, captured, restored and continued is bitwise the uninterrupted run |
| siblings A, B, A | From one parent: A, then B, then A again on the same worker; both A's bitwise equal |
| permuted candidates | The batch permuted: each candidate's outcome unchanged |
| 1 vs many workers | 1, 4 and 16 workers: bitwise the same |
| second generation | A batch from a chosen child equals a standalone run continued from that child |
| prefix replay | The chosen candidate's first k periods, run standalone, reproduce its trace rows, its child (a batch with periods = k) and its stop decision, bitwise |
| per-candidate gains | `ImpedancePool` only: a candidate with its own K and D equals a standalone run with those gains. For the other modes, the stateful parts are the control's own filter, limiter and desired state, which the checks above cover |
| early exit | A neighbor that ends at period 1 (the reflex, a fault) leaves the other candidates' outcomes bitwise unchanged |
| planted leakage | A kernel that skips one block's restore (the controller block, the control block, the worker's mjData warm start) must fail the A, B, A check. These are defects planted in a test build |
| omitted history | A restore that zeroes the control's history (the filter's previous command, the limiter's last rate, the previous desired state) must fail the restored-vs-uninterrupted check |
| refusals | Zero-length horizons and `n = 0` (valid); oversized, malformed and wrong-dtype arrays; nonfinite values; a target a law's `check_target` rejects; a parent of another layout, model or configuration; a finished or stopped parent; laws without `external_torque`, or `external_torque` without laws. Each is refused before any worker is touched, and the next valid batch is bitwise a fresh kernel's. Large batches exercise the parallel checks |
| alloc | `tests/alloc.cpp`: after first use, a batch of each kernel, with and without trace, allocates nothing |
| calling thread | The horizon sweep above |
| timing | #105's protocol and its gates, unchanged ([bench/RELEASE_0_5.md](../bench/RELEASE_0_5.md)): paired processes, 40 pairs, the bootstrap of the median. `Pool`'s and `ImpedancePool`'s units must still pass G1 to G3 against the frozen baseline. The new kernels have no 0.4 baseline. For each, the same identical work is reported with and without a trace, and against the standalone control in a loop on one worker, with the predictions declared before the run |

Each new end-to-end test writes a report that is run twice and compared with `cmp`, as
`tests/test_rollout_contract.py`'s is. `docs/matrix.md` gains a batch row for each mode, which
`tests/check_matrix.py` checks.

### The public addition (#100)

- **C++:**
  - `MotionPool`, `CartesianMotionPool`, `TorquePool` and `JointImpedancePool`;
  - `Layout::kMotionJointImpedance`;
  - `Motion::capture_into` and `CartesianMotion::capture_into`;
  - `Motion::capture` and `restore` under the joint impedance controller, which refuse today.
- **Python:**
  - the four kernels;
  - the layout string `"motion_joint_impedance"`;
  - `Motion.capture` and `restore` under the joint impedance controller.

No 0.4 call changes. There is no base class, template or registry. Each kernel keeps its own
specialized loop.

### Open decisions

| # | Decision | Recommended default |
|---|---|---|
| D1 | One kernel per control class (four new classes), or fewer: `TorquePool` folded into `ImpedancePool`, or `JointImpedancePool` left out of 0.5 | four kernels, one per control. Each mode is a configuration of a control that already exists, and folding would make one kernel take two target shapes |
| D2 | The layout name for a joint motion under the joint impedance controller | `motion_joint_impedance`, a new value; the existing values are unchanged |
| D3 | Gains per candidate outside `ImpedancePool` (laws, K_x) | none in #100. Gains are kernel configuration, as `control_config_id` says. A planner that needs other gains builds another kernel |
| D4 | Laws with state | refused by documentation in #100 (both native laws have none); a law's own block is #101's |
| D5 | A per-candidate `stop()` period for the Motion kernels | none in #100. A stop is evaluated as a command that brings the arm to rest, then `finish`. Add a `stop_at` array only if a planner needs `stop()`'s own ramp |
| D6 | A `start` option, to branch a new command from a finished child | none. Restore into a standalone control, `start()`, capture, then branch |
| D7 | Trace columns for the new kernels | `ImpedancePool`'s 25; per-mode columns with #101 |
| D8 | The order of the work | `TorquePool` and `JointImpedancePool` first (the smallest controls), then `MotionPool` with its new layout, then `CartesianMotionPool`, then the laws. One PR per kernel, each with its tests and its matrix rows |

### Not in #100

- scoring, objectives, Pool's trace, per-mode trace columns and native law state (#101);
- the MPC loop (#102 to #104);
- any physical robot (#7, #18);
- served clients and hardware frontends: no batch path.

## Not in #99

- the further command modes (#100);
- Pool's trace, scoring, objectives and native extensions (#101);
- the MPC loop (#102 to #104).

## Amendments from review (2026-12-23)

1. `finished` added to the statuses.
2. Zero-period candidates are identity rollouts, not refusals.
3. Removal of the deprecated forms is targeted for 0.6, subject to downstream migration.
4. Configuration compatibility is tightened by `control_config_id`. Only the gains are excluded.
5. The ownership and evolution of the caller's state are specified, and a native law's state
   (#101) gets its own block.
6. The example handles the all-rejected batch.
7. Which statuses may be branched from is defined, and the kernels enforce it. `tick` checkpoints
   gain a 1-scalar status block for it.

## Amendments from implementation (2026-12-23)

The implementation (#99's second PR) differs from the design posted for review in these points:
1. `torque`'s `control_config_id` covers `TorqueControl`'s configuration only (`TorqueConfig`,
   `check_rate`). The posted design also listed `F_T_NE`, `NE_T_EE` and `stop_force`, which
   configure `CartesianImpedance`'s law, not the state in the block. Including them would have
   made `TorqueControl`'s and `CartesianImpedance`'s checkpoints refuse each other.
2. There is no `from_state` with a layout. No 0.4 1 ms checkpoint can be restored in 0.5: it is
   refused by layout, and recaptured.
3. The layouts are `motion`, `cartesian_motion` and `cartesian_motion_external`. There is no
   `motion_external`, because a `Motion` checkpoints only with an external torque or the internal
   Cartesian controller, with one block size.
4. `Batch::results` keeps its type and is deprecated, and the new results go in
   `Batch::rollout_results`. Changing the field's type would have broken 0.4 callers at compile
   time.
5. Gains are checked for finiteness, not symmetry, as in 0.4. No law here needs symmetric gains.
6. `stop_force` also reports a motion brought to rest by `stop()`.
