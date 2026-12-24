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
| **Kernel** | A batch runner over persistent workers: `Pool` (joint targets) or `ImpedancePool` (Cartesian impedance). In 0.5 `Pool` keeps its name; the generic word is *kernel*, not a new class. |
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

**The calling thread** (#153). Only the physics runs on the workers, so any per-period work on the
calling thread is serial and grows with the batch. Every kernel and binding keeps the calling thread
to work per candidate. It does not copy, convert, check or fill per-period values:
- The binding reads NumPy's arrays in place, in their own layout. It does not copy or transpose
  targets: the worker converts each period as it runs it.
- Validation of per-period values (finite targets) is a read-only pass before any worker state is
  touched. Above a measured size, the workers run it, and the lowest failing candidate's error is
  thrown, with the message a serial loop gives.
- A trace is allocated uninitialized. Each candidate's worker writes all of its rows, NaN past its
  end.

The one per-period array the calling thread still writes is Python's `valid` mask, one byte per
period, from the results.

ImpedancePool follows the rule from #153. Pool still checks its targets on the calling thread: 7
values per 10 ms tick, 23 times fewer per second than ImpedancePool's 16 per 1 ms period. The modes
of #100 follow the rule from the start.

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
