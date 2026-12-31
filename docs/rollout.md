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
below, and kept every 0.4 call working as a tested, deprecated form through 0.5. 0.6 removes those
forms (the compatibility section). #100 adds the remaining command modes under the same contract. #101 adds
outcomes, application termination, selective traces and selection.

#101's design is in [outcomes.md](outcomes.md). It separates three responsibilities:
- robot termination, which mj_franka always applies;
- application termination, an optional compiled callback;
- scoring, the application's own code after the batch.

It adds a terminal record with requested body poses, candidate ids, selective traces,
deterministic selection, `children=False`, and a checkpoint block for a stateful law's state,
which lifts D4's refusal.

## Terms

| Term | Meaning |
|---|---|
| **Kernel** | A batch runner over persistent workers: `Pool` (joint targets) or `ImpedancePool` (Cartesian impedance), and with #100 one per remaining control ([below](#every-command-mode-05-100)). In 0.5 `Pool` keeps its name; the generic word is *kernel*, not a new class. |
| **Period** | One command period of the kernel: Pool's tick (`PandaConfig::tick`, 10 ms of 10 physics steps by default) or ImpedancePool's 1 ms (one physics step). `kernel.period_s()` and `kernel.steps_per_period()` declare it. |
| **Horizon** | A candidate's number of periods, `periods[i]`, int32, `0 ≤ periods[i] ≤ max_periods` (the target array's second dimension). |
| **Candidate** | Item i of a batch: its targets, its horizon and, where the kernel allows, its gains. |
| **Child** | The checkpoint at the candidate's last executed period. |

## Who owns which state

A checkpoint holds five blocks, the law's empty unless a stateful torque law wrote it (#101).
Restoring it and continuing is bitwise the uninterrupted run, on any worker, in any order
(`docs/contract.md`). Each block has one owner:

| Block | Owner | Holds | Size |
|---|---|---|---|
| **world** | MuJoCo | `mjSTATE_INTEGRATION`: positions, velocities, actuator activations, the constraint solver's **warm start**, time | `state_size()` |
| **controller** | `Controller`, the tick law and limit monitor | targets held (`command_q`), `last_tau`, **reflex** state, **previous targets** (interpolation and limit history) | 36 |
| **control** | the 1 ms control that wrote it | its status and period, plus the control's own state: `TorqueControl`'s `tau_J_d` (its **filter and limiter** run from it); `JointImpedance`'s status; `Motion`'s and `CartesianMotion`'s desired state, stop ramp, last command, elbow; `ExternalTorque`'s applied torque and load | 0 for Pool's checkpoints; per layout below |
| **law** | the **torque law** of a motion with an external torque, through the motion (#101) | the state a law declares (`TorqueLaw::state_size()`), written by `save_state` at capture and read by `restore_state` at restore | `law_size`: the law's `state_size()`, 0 for every other checkpoint |
| **extra** | the **caller** | the command generator's own state, for example assembly's commanded TCP pose, or the state of a law the library does not run. The library carries it untouched. | the caller's choice |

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
[ world: state_size() | controller: 36 | control: control_size | law: law_size | extra: extra_size ]
identity: model_id, config_id, layout, control_config_id, law_id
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
  | `motion_joint_impedance` | `Motion` under the internal joint impedance controller (#100) | 32 |

  The external-torque `CartesianMotion` is a separate layout value, not a size to infer. A
  `Motion` with an external torque or the internal Cartesian controller checkpoints as `motion`,
  with one block size; under the joint impedance controller, as `motion_joint_impedance` (#100).
- **`law` is a stateful law's (#101).** `law_size` is the law's declared `state_size()` and
  `law_id` its `state_id()`, the identity of what the state means; both are 0 for every checkpoint
  without a law block: every layout but `motion` and `cartesian_motion_external`, those two
  without an external torque's law or with a law that declares no state (both native laws), and
  every checkpoint captured before #101. With `law_size` 0 the buffer and every offset are exactly
  what they were without the block, so no existing checkpoint changes. The motion owns the block:
  `Motion` and `CartesianMotion` write it in `capture` and `capture_into` and read it in
  `restore`, through the law ([outcomes.md](outcomes.md#stateful-native-laws)).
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
  `check(panda, layout, control_config_id)`, which also requires no law block,
  `check(panda, layout, control_config_id, law_size, law_id)`, and `compatible(...)` with the same
  arguments. `restore`, `capture_into` and every kernel run them first, with their own layout,
  configuration and law block. Each names what differs: the model, the `PandaConfig`, the layout,
  the control's configuration (both ids), the law block (both sizes and ids), or a block's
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
  scalars are unchanged from 0.4. A law block, when there is one, sits between `control` and
  `extra`.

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
- **A native law's state, run inside the worker loop (#101), is not `extra`.** #101 gives such a
  law its own block, the law block, with its own size and identity (`law_id`). The rules here
  apply to it unchanged: the law owns its block's meaning, and the library carries it and checks
  its identity.
- **Across versions, the caller versions `extra`.** The library cannot tell two meanings of the same
  size apart. The documented convention is that the first scalar is the caller's schema tag (an
  integer it chooses and changes with every change of meaning). The example and the tests follow
  it. The library itself checks only the size.
- **Across library versions, the library versions its own blocks.** `controller` and `control`
  change only with a new `layout`, `config_id` or `control_config_id`, so an old checkpoint is
  refused, never misread. The release notes list each change and its migration. The law block is
  versioned by its law: `law_id` changes whenever the meaning of the law's state does, so a
  checkpoint of another law, of another version of it, or without its state is refused.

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
| trace | `double *`, stride per candidate; groups and bodies by `TraceSpec` (#101) | `trace=True` or a list of groups ([outcomes.md](outcomes.md#selective-traces)) |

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
| `status` | `complete` (ran its whole horizon), `finished` (the candidate's finishing period, at rest: the motion modes of #100), `reflex`, `limit` (a monitored Panda limit), `judge` (an application stop at a period's end: Pool's judge, or any kernel's `terminate=` callback, [outcomes.md](outcomes.md#application-termination-a-compiled-callback)), `judge_step` (a `terminate=` callback's stop after a physics step inside Pool's tick, #101), `stop_force` (ImpedancePool's declared stop, or a motion brought to rest by `stop()`), `fault` (a command the robot rejects) |
| `reason` | the application's nonzero code when `status` is `judge` or `judge_step`, else 0 |
| `periods` | periods executed, including the one that stopped |
| `steps` | physics steps executed (a period that rejects its command before its physics step executes none) |
| `stop_step` | the physics step within the last period at which it stopped (1-based); 0 if complete, or if it stopped before that period's first physics step (`status` is then `fault`) |

**Which children may be branched from.** A kernel accepts a parent only if its control can continue
the same command. It refuses any other parent before mutating a worker, naming the status:

| Child's status | Its control | As a parent |
|---|---|---|
| `complete` | still running | **yes** |
| `judge` | still running; the caller's rule rejected it | **yes**: the library does not interpret the caller's code, and the application decides |
| `judge_step` | stopped by the application inside Pool's tick, mid-tick (#101) | **no**: the tick is incomplete, so there is no exact continuation |
| `finished` | ended at rest | **no** for the same command. It may seed a new one: restore, then `start()` (#100) |
| `stop_force` | halted (`TorqueControl::halt`) | **no** |
| `reflex` | halted by the robot | **no**. On a robot this needs error recovery; restore, then `start()`, is that recovery |
| `limit` | halted by the limit monitor | **no** |
| `fault` | rejected command | **no** |

The status is in the checkpoint's control block (the 1-scalar block of `tick`, and the 1 ms
controls' own status), so the rule holds for children reloaded from saved arrays too.
- The checkpoint records the control's state, not the caller's verdict. A child the judge
  rejected records `complete`, because its control still runs; `judge` appears only in its
  result. A `judge_step` child records `judge_step`, so that no batch branches from its
  incomplete tick.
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
- #101 adds trace groups, `bodies=`, `batch.series` and `Pool`'s trace
  ([outcomes.md](outcomes.md#selective-traces)); `trace=True` keeps these 25 columns.

## Python

Both kernels return one `RolloutBatch` object with attributes:
- `children`, a list of `Checkpoint`;
- `status`, `reason`, `periods`, `steps` and `stop_step`, each an int array;
- `trace` and `valid`, or None.

#101's first PR adds `terminal`, `start` and `ids`, and the keywords `ids=`, `terminal=` and
`children=` (`children=False` gives `children` None), on every kernel; its second adds the methods
`eligible`, `rank`, `select` and `branchable`; its fourth adds `terminate=`, a compiled callback
that may stop a candidate during the rollout, the status `judge_step` and `terminal.app_reason`
([outcomes.md](outcomes.md#application-termination-a-compiled-callback)). [outcomes.md](outcomes.md) owns them;
[api.md](api.md#checkpoints) lists them.

`periods` is int32. Another integer dtype is range-checked, then cast. Floats are refused with
`TypeError` (0.6; 0.5 accepted whole-number floats, 0.4's form, with a `DeprecationWarning`).
`RolloutStatus` holds the status constants
(`COMPLETE`, ..., `FAULT`, `JUDGE_STEP`). `period_s`, `steps_per_period` and `trace_columns` are properties of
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

0.5 kept the deprecated forms, and the release notes of 0.5 announced their removal. 0.6 removes
them; the README's "Upgrading from 0.5" shows each change in both languages.

| 0.4 call | 0.5 form | 0.4 call in 0.5 | in 0.6 |
|---|---|---|---|
| C++ `Pool::rollout(parent, targets, stride, ticks, n, children, RunResult*, judge, forward)` | the same arguments with `RolloutResult*` | works; `RunResult` overload marked `[[deprecated]]` | removed: a `RunResult*` does not compile |
| C++ `Pool::rollout(const Batch&)` (raw buffers) | unchanged; results in the new `Batch::rollout_results` (`RolloutResult*`) | works; `Batch::results` (`RunResult*`) `[[deprecated]]` | supported; `Batch::results` removed |
| C++ `ImpedancePool::rollout(..., ImpedanceResult*, gains, trace, stride)` | `RolloutResult*` | works; `ImpedanceResult` overload `[[deprecated]]` | removed, with `ImpedanceResult` |
| C++ `checkpoint.extra()` on a 1 ms control's checkpoint | `checkpoint.control()` | returns the caller's (empty) extra; code that read the control state from `extra()` must move to `control()`; listed in the release notes | as in 0.5 |
| C++ `Checkpoint::from_state(panda, world, controller, extra)` | the same, for `tick` | works, meaning `tick` as in 0.4; a 0.4 1 ms checkpoint's arrays are refused by layout (above) | as in 0.5 |
| Python `Pool.rollout(parent, targets, ticks, forward)` | `Pool.rollout(parent, targets, periods, forward=)` | works (third argument positional; the `ticks=` keyword warns `DeprecationWarning`); returns `RolloutBatch`, whose `["stop"]`, `["ticks"]`, `["steps"]`, `["stop_substep"]`, `["children"]` still give 0.4's values with a `DeprecationWarning` | the positional form is the 0.5 form; `ticks=` and subscripting a `RolloutBatch` are removed (`TypeError`) |
| Python `Pool.rollout(world, controller, targets, ticks, forward)` (raw arrays) | unchanged | works | supported, unchanged: a dict of `world`, `controller`, `stop`, `ticks`, `steps`, `stop_substep` |
| Python `ImpedancePool.rollout(checkpoint, targets, periods (float64), stiffness, damping, trace)` | `rollout(parent, targets, periods (int32), ...)` | `checkpoint=` keyword and whole-number floats work with a `DeprecationWarning`; `["status"]` gives 0.4's MotionStatus values, `["periods"]`, `["trace"]`, `["children"]` as in 0.4 | removed: `checkpoint=`, float periods and subscripting are a `TypeError` |
| Python `Checkpoint.extra` on a 1 ms control's checkpoint | `Checkpoint.control` | as in C++ | as in 0.5 |

In 0.6 the public examples of 0.3 and 0.4 (`examples/press.py`, `examples/downstream/press.cpp`) use the supported forms, and CI runs `press.py` with deprecation warnings as errors. #98's matrix (`docs/matrix.md`) gives the qualified mode set. Its refusal table gains the layout row.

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

Status: **design, for review on #100**, with the decisions of 2026-12-24 recorded below.
Implemented: `TorquePool` and `JointImpedancePool` (D8's first PR), `MotionPool` with the
layout `motion_joint_impedance` (D8's second), `CartesianMotionPool` (D8's third), and both
motion kernels with an external torque (#97) with D4's check (D8's fourth), and `make_pool`
(D10, the last PR), with the amendments under
[Amendments from implementation (#100)](#amendments-from-implementation-100). The mode switch,
the horizon sweep and the timing in "Tests and evidence" are not run yet. It extends the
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

  `stop_step` is 1 when a 1 ms candidate stopped after its last period's physics step, else 0
  (see "Steps and `stop_step`" under the amendments).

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
  - A law's own state across periods is in the checkpoint's law block when the law declares it
    (#101, [outcomes.md](outcomes.md#stateful-native-laws)). A kernel refuses a law that leaves it
    undeclared (D4, under [Decisions](#decisions-2026-12-24)).
- **Traces.** Every 1 ms kernel's trace has `ImpedancePool`'s 25 columns, with the same meaning
  and the same `valid` mask: t, q (7), the end effector's position (3), arm contact, and the
  reflex's load (13). Per-mode columns (`tau`, `command`, `desired`) are #101's trace groups,
  with Pool's trace ([outcomes.md](outcomes.md#selective-traces)).
- **A finished or stopped child is not a parent for the same command** (the branching table). To
  start a new command from it, restore it into a standalone control, call `start()`, capture, and
  branch from that running checkpoint. The kernels take no `start` option.
- **Python.** Each kernel is a class of the same name. `rollout(parent, commands, periods=None,
  ..., trace=False)` returns a `RolloutBatch`, with keywords for the optional arrays: `elbows`,
  `law_targets`, `finish`, and `q_d` and `dq_d` for `JointImpedancePool`. Each releases the GIL
  for the whole batch.

### The calling thread (#153)

Every new kernel follows "The calling thread" under [A batch](#a-batch), which owns the rule: no
per-period copy, conversion, check or fill on the calling thread. What #100 adds to it:
- Where a step takes another layout, the worker converts one period at a time into its own stack
  storage. This is why `JointImpedancePool` takes `q_d` and `dq_d` as two arrays, not one
  interleaved `n × T × 14` array.
- A law's `check_target` runs in the same read-only validation pass as the finiteness and range
  checks.
- The check of the rule is a horizon sweep: at a fixed n, the calling thread's time must not grow
  with T. It uses #153's instrument (`bench/pygap`), with MuJoCo's timer callback left as the
  `mujoco` package sets it.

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
| stateful laws (D4, #101) | A planted law that leaves its state undeclared (−1), or declares state with `state_id()` 0, is refused at kernel construction, naming the law's position. A law declaring 0 is accepted. Both native laws declare 0. A law that declares state with a `state_id` runs with its state in the law block: `tests/law_state.cpp` checks it as this table does (batch vs standalone, restored vs uninterrupted, A, B, A, workers, a judge stop, a second generation, refusals, a planted restore that skips the law's state). A planted law that declares 0 but keeps hidden state must fail the A, B, A check: the declaration is trusted, not verified |
| mode switch | From a child of one mode, switching to each other mode (below) gives a parent bitwise equal to a standalone control started from a fresh `mjData` set to the same world state. A child is never accepted as a parent of another layout |
| make_pool (D10) | For each supported control, `make_pool` returns the matching kernel class; its batch is bitwise the directly constructed kernel's. An unsupported control is a `TypeError`, a stateful law a `ValueError` |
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
  - `Motion::capture` and `restore` under the joint impedance controller, which refuse today;
  - `TorqueLaw::state_size()` (D4).
- **Python:**
  - the four kernels;
  - the layout string `"motion_joint_impedance"`;
  - `Motion.capture` and `restore` under the joint impedance controller;
  - `make_pool` and the read-only `panda` and `law` properties it needs (D10).

No 0.4 call changes. There is no base class, template or registry. Each kernel keeps its own
specialized loop.

### A factory over the kernels: `make_pool` (evaluated, D9 and D10)

The kernels stay as above (D9). The evaluation is of one thin Python function over them:

```python
pool = mj_franka.make_pool(controller, workers=16, pin=True)
```

- **What it reads.** The configured standalone control the application already has, and nothing
  else:
  - the control's type picks the kernel, with one lookup at construction;
  - its Panda gives the model;
  - its own configuration (`controller.config`) and its law, where it has one, give the kernel's
    configuration.

  No configuration is passed or copied a second time, and there is no mode value: the control's
  type and configuration already say the mode.

| Control | Pool returned |
|---|---|
| `Controller` | `Pool(panda, workers, pin)` |
| `Motion` (joint position, velocity, #96, #97) | `MotionPool(panda, motion.config, ...)`, with the law when `external_torque` |
| `CartesianMotion` (pose, twist, #96, #97) | `CartesianMotionPool(panda, motion.config, ...)`, likewise |
| `TorqueControl` | `TorquePool(panda, control.config, ...)` |
| `JointImpedance` | `JointImpedancePool(panda, ...)` |
| `CartesianImpedance` | `ImpedancePool(panda, control.config, ...)` |

- **What it returns** is the specialized kernel itself, not a wrapper. `rollout` calls go straight
  to that class, with its own signature and its own help. Nothing dispatches per batch, let alone
  inside the rollout loop.
- **What it refuses:**
  - a type it does not know, with `TypeError` naming the type and the supported controls;
  - a control whose configuration cannot be batched, with `ValueError`: a law that leaves its
    state undeclared (D4), or a law defined in Python rather than natively.
- **What it does not do.** It reads configuration, not state. The control's current state goes
  into a batch only through a checkpoint, as the parent.
- **What it costs:**
  - one public function;
  - read-only `panda` and `law` properties on the controls, which the bindings keep but do not
    expose today;
  - one table to keep in step with the kernels.
- **How it is tested:** the `make_pool` row in the tests above.

**Recommendation: add `make_pool` in #100's last PR**, after the four kernels, as D8 orders the work.
- It is the one entry point a planner that switches modes needs.
- It adds no type and no configuration path.
- What it returns is the kernel a user would otherwise construct.

D10 takes it.

`examples/make_pool_branching.py` runs it from the installed wheel, in CI on both OSes. From a
joint position motion's parent in contact, it runs a batch through `make_pool(motion)`, rejects
the children that are not complete or finished (a press deep enough for the reflex), and picks
one by its own rule. It switches that child to joint impedance ("Switching modes from a child"),
runs a batch through `make_pool(joint_impedance)`, picks again, and branches again from the
chosen child. A batch whose candidates are all rejected leaves nothing to branch from. No batch
changes its parent's bytes.

**Considered and not taken:** one Python `RolloutPool(panda, mode, config, workers)` with a
`RolloutMode` enum and a per-mode schema.
- It adds a second spelling for each mode, the enum, beside the control that already names the
  mode.
- It repeats the configuration the application gave its control.
- It checks arguments against a schema at run time, where the per-class signatures check them in
  the binding.
- It keeps a second Python spelling of `Pool` and `ImpedancePool`.

### The same planner, every mode

One downstream planning application, a minimal sampling planner. It is written once, then switched
across every mode, first with the kernel classes and then with `make_pool`:
- sample candidates around a nominal command sequence;
- roll them out from a parent;
- score each accepted child;
- keep the best, and branch again from its child.

The only thing that changes between modes is how the switch is written. This is **proposed API**:
none of it runs yet.

Each mode is given by its nominal command, the noise scale of its samples, and a score of the child
state. These are the same in both forms.

```python
import numpy as np
import mj_franka

T, N = 200, 32                      # periods per candidate, candidates per batch
rng = np.random.default_rng(0)

def perturb(nominal, scale):        # nominal: T x ..., one command per period
    return nominal[None] + scale * rng.standard_normal((N, *nominal.shape))

def pose_noise(nominal, scale):     # 4 x 4 poses: perturb the translation only
    out = np.repeat(nominal[None], N, 0).copy()
    out[:, :, :3, 3] += scale * rng.standard_normal((N, T, 3))
    return out

# per mode: (nominal commands, sampler, noise scale); `home`, `pose0` and friends come from the
# application's own scene
MODES = {
    "tick":                (q_path[: T // 10], perturb, 0.01),   # 10 ms ticks: T / 10 rows
    "joint_position":      (q_path, perturb, 0.005),
    "joint_velocity":      (np.zeros((T, 7)), perturb, 0.05),
    "cartesian_pose":      (pose_path, pose_noise, 0.002),
    "cartesian_velocity":  (np.zeros((T, 6)), perturb, 0.01),
    "torque":              (np.zeros((T, 7)), perturb, 0.5),
    "joint_impedance":     ((q_path, np.zeros((T, 7))), None, 0.005),  # q_d and dq_d
    "cartesian_impedance": (pose_path, pose_noise, 0.002),
    # #96: joint and Cartesian motion under the internal Cartesian impedance controller
    "joint_position_internal_ci": (q_path, perturb, 0.005),
    "cartesian_pose_internal_ci": (pose_path, pose_noise, 0.002),
    # #97: joint and Cartesian motion with an external torque law
    "joint_position_external":    (q_path, perturb, 0.005),
    "cartesian_pose_external":    (pose_path, pose_noise, 0.002),
}
```

**Selection.** A candidate is accepted when its status is `complete` or `finished`, and rejected
otherwise: `reflex`, `limit`, `judge`, `stop_force` or `fault`. Rejected candidates never take part
in the selection.

If a whole batch is rejected, the planner does not pick the least bad child. It keeps its parent,
halves the sampling scale and reports the generation. After three such generations in a row it
stops and returns the parent, with the reason. The same function serves both forms:

```python
ACCEPTED = {mj_franka.RolloutStatus.COMPLETE, mj_franka.RolloutStatus.FINISHED}

def select(batch):
    """The best accepted child's index, or None when every candidate was rejected."""
    ok = [i for i, s in enumerate(batch.status) if s in ACCEPTED]
    if not ok:
        return None
    return max(ok, key=lambda i: score(batch.children[i]))

def run(kernel, rollout, restart, parent, nominal, sample, scale, generations=5, patience=3):
    rejected_in_a_row = 0
    for g in range(generations):
        batch = rollout(kernel, parent, nominal, sample, scale)
        best = select(batch)
        if best is None:                        # every candidate rejected: hold, narrow, report
            rejected_in_a_row += 1
            print(f"generation {g}: all {len(batch.status)} candidates rejected "
                  f"({sorted({str(s) for s in batch.status})}); holding the parent")
            if rejected_in_a_row == patience:
                return parent, "every candidate rejected in %d generations" % patience
            scale *= 0.5
            continue
        rejected_in_a_row = 0
        parent = batch.children[best]           # branch again from the chosen child
        if batch.status[best] == mj_franka.RolloutStatus.FINISHED:
            parent = restart(parent)            # a finished child is not a parent (D6)
    return parent, "ran %d generations" % generations
```

**Design 1: one class per kernel.** The switch picks the kernel class, its configuration and the
keyword its targets go in:

```python
KERNELS = {  # mode -> (kernel factory, the keyword of a batch's targets)
    "tick":               (lambda: mj_franka.Pool(panda, workers=16), "targets"),
    "joint_position":     (lambda: mj_franka.MotionPool(panda, joint_position_cfg, 16), "commands"),
    "joint_velocity":     (lambda: mj_franka.MotionPool(panda, joint_velocity_cfg, 16), "commands"),
    "cartesian_pose":     (lambda: mj_franka.CartesianMotionPool(panda, pose_cfg, 16), "commands"),
    "cartesian_velocity": (lambda: mj_franka.CartesianMotionPool(panda, twist_cfg, 16), "commands"),
    "torque":             (lambda: mj_franka.TorquePool(panda, torque_cfg, 16), "commands"),
    "joint_impedance":    (lambda: mj_franka.JointImpedancePool(panda, 16), ("q_d", "dq_d")),
    "cartesian_impedance": (lambda: mj_franka.ImpedancePool(panda, impedance_cfg, 16), "targets"),
    "joint_position_internal_ci": (lambda: mj_franka.MotionPool(panda, internal_ci_cfg, 16), "commands"),
    "cartesian_pose_internal_ci": (lambda: mj_franka.CartesianMotionPool(panda, pose_ci_cfg, 16), "commands"),
    "joint_position_external": (lambda: mj_franka.MotionPool(panda, external_cfg, laws=law), "commands"),
    "cartesian_pose_external": (lambda: mj_franka.CartesianMotionPool(panda, pose_ext_cfg, laws=law), "commands"),
}

def rollout_by_key(key):
    def rollout(kernel, parent, nominal, sample, scale):
        if isinstance(key, tuple):              # JointImpedancePool: q_d and dq_d
            return kernel.rollout(parent, q_d=perturb(nominal[0], scale),
                                  dq_d=np.repeat(nominal[1][None], N, 0))
        return kernel.rollout(parent, **{key: sample(nominal, scale)})
    return rollout

def plan(mode, parent):
    make, key = KERNELS[mode]
    nominal, sample, scale = MODES[mode]
    make_control, _ = CONTROLS[mode]            # builds the mode's standalone control, below
    restart = lambda child: switch(child, make_control, model, scratch_data)
    return run(make(), rollout_by_key(key), restart, parent, nominal, sample, scale)
```

**With `make_pool` (D10).** The switch is the application's standalone control for the mode. It
builds controls of that configuration anyway, to capture the parent and to restart a finished
child, so there is no second configuration table. Each entry builds a fresh control, because a
control's `start()` runs once (a second one raises "already running"):

```python
CONTROLS = {  # mode -> a function building the configured standalone control, and its keyword
    "tick": (lambda: mj_franka.Controller(panda), "targets"),
    "joint_position": (lambda: mj_franka.Motion(panda, joint_position_cfg), "commands"),
    "torque": (lambda: mj_franka.TorqueControl(panda, torque_cfg), "commands"),
    "joint_impedance": (lambda: mj_franka.JointImpedance(panda), ("q_d", "dq_d")),
    "cartesian_impedance": (lambda: mj_franka.CartesianImpedance(panda, impedance_cfg), "targets"),
    "joint_position_external": (lambda: mj_franka.Motion(panda, external_cfg, law), "commands"),
    # ... one entry per mode, as in KERNELS
}

def plan(mode, parent):
    make_control, key = CONTROLS[mode]
    nominal, sample, scale = MODES[mode]
    pool = mj_franka.make_pool(make_control(), workers=16)   # the specialized kernel itself
    restart = lambda child: switch(child, make_control, model, scratch_data)
    return run(pool, rollout_by_key(key), restart, parent, nominal, sample, scale)
```

In both forms, `score` reads only the child's world state, so it is the same for every mode.

In C++ there is no factory: the kernels are the API. A C++ planner is the same loop over one kernel
type, with the switch as a template parameter or a `std::variant` of kernels, and the same
selection:

```cpp
std::optional<int> select(const std::vector<Checkpoint> &children,
                          const std::vector<RolloutResult> &results) {
  std::optional<int> best;
  for (int i = 0; i < int(results.size()); ++i) {
    const RolloutStatus s = results[i].status;
    if (s != RolloutStatus::kComplete && s != RolloutStatus::kFinished) continue;  // rejected
    if (!best || score(children[i]) > score(children[*best])) best = i;
  }
  return best;  // empty: every candidate rejected
}

template <class Kernel, class Restart>  // Restart: a finished child to a running parent (D6)
Checkpoint plan(Kernel &kernel, Checkpoint parent, Sampler &sample, Restart restart,
                int generations) {
  std::vector<Checkpoint> children(N);
  std::vector<RolloutResult> results(N);
  std::vector<int> periods(N, T);
  for (int g = 0, rejected = 0; g < generations; ++g) {
    const std::vector<double> &commands = sample();  // N x T x width, the kernel's layout
    kernel.rollout(parent, commands.data(), size_t(T) * sample.width(), periods.data(), N,
                   children, results.data());
    const std::optional<int> best = select(children, results);
    if (!best) {  // hold the parent, narrow the samples, give up after three
      if (++rejected == 3) break;
      sample.narrow(0.5);
      continue;
    }
    rejected = 0;
    parent = children[*best];
    if (results[*best].status == RolloutStatus::kFinished) parent = restart(parent);  // D6
  }
  return parent;
}
```

### Switching modes from a child

A child of one layout is never a parent of another: the layout check refuses it. A planner that
changes mode starts a new parent from the child's world state:

```python
def switch(child, make_control, model, data):
    """A running parent of a new control's layout, started from child's world state."""
    mujoco.mj_setState(model, data, child.world, mujoco.mjtState.mjSTATE_INTEGRATION)
    mujoco.mj_forward(model, data)
    control = make_control()     # a fresh control: start() runs once per control
    control.start(data)          # Controller: control.reset(q measured), as below
    return control.capture(data)
```

- **What is carried over** is the world state, `mjSTATE_INTEGRATION`:
  - time, joints and velocities;
  - the solver's warm start;
  - controls and applied forces (the new control overwrites `ctrl` in its first period).
- **What is not carried over:**
  - the old control's controller block and control block. Its previous commands, filter and
    limiter history, desired state and reflex state belong to the old mode.
  - the caller's `extra`, unless the application copies it into the new parent explicitly.
- **How the new control starts**, as `start()` does for it alone today:
  - its previous command and desired state are initialized from the measured state;
  - its filter and limiter start at rest;
  - its reflex state is reset;
  - its period counter starts at 0.

  For the tick `Controller`, `reset(q)` with the measured joints plays the role of `start()`, and
  the checkpoint is `Checkpoint.capture(panda, data, controller)`.
- **It is a new parent, not a continuation.** The bitwise guarantees hold within a mode: batch
  against standalone, uninterrupted against restored, and prefix replay. Across a switch, the
  guarantee is the "mode switch" check in the tests above. The new parent equals a standalone
  control started from a fresh `mjData` given the same world state.
- **A finished or stopped child** is switched the same way. This is the branching rule's
  restore, `start()` and capture, with the new mode's control. `start()` after `restore()` works
  only for a child whose control has halted (`finished`, `reflex`, `stop_force`, `fault`): a
  running one is already started.
- **A `Pool` child stopped by the limit monitor** records `limit`, which `Checkpoint.capture`
  never records (it records `reflex` or `complete`, as the branching table says). Such a child is
  never a parent, so it is switched, not continued: `reset(q)` with its measured joints and a new
  capture. If its world state still exceeds the limit, the new parent's first tick stops on it
  again.

A planner that changes mode mid-plan:

```python
parent, why = plan("cartesian_pose", parent)          # approach in Cartesian pose
make_control, _ = CONTROLS["joint_impedance"]
parent = switch(parent, make_control, model, scratch_data)  # joint impedance, same world
parent, why = plan("joint_impedance", parent)          # then hold and comply in joint impedance
```

### `make_pool` against constructing the kernel

| | The kernel class directly | `make_pool(controller, workers=...)` |
|---|---|---|
| **Type safety, C++** | the kernels; `make_pool` is Python only | the same |
| **Type safety, Python** | the class's own signature | the same object and signature: the factory returns the class itself. Its one run-time check is the control's type, at construction |
| **Type safety, configuration** | the constructor's parameter types | the control's own, already validated configuration; nothing is retyped |
| **Performance** | the kernel's own loop | the same kernel: one type lookup at construction, nothing per batch, nothing in the loop. The make_pool test shows it bitwise; there is no timing to show |
| **API complexity** | four new classes | the same four, plus one function, two read-only properties and a table |
| **Discoverability** | the class named for the control | one function from the control the user already has |
| **Error messages** | the binding's and the contract's | plus `TypeError` for an unsupported control and `ValueError` for an unbatchable one, both at construction |
| **Extensibility, #101** | per kernel | per kernel; the table gains a row only for a new kernel |
| **Migration from 0.4** | none | none |

### Decisions (2026-12-24)

Taken on review of the design (D10 on 2026-12-24, after the evaluation above):
- **D1, four kernels**, one per control class: `MotionPool`, `CartesianMotionPool`, `TorquePool`
  and `JointImpedancePool`.
- **D2, the layout** `motion_joint_impedance` for a joint motion under the joint impedance
  controller; existing values unchanged.
- **D3, no gains per candidate outside `ImpedancePool`.** Gains are kernel configuration; a planner
  that needs others builds another kernel.
- **D4, stateful laws are detected and refused until #101.**
  - `TorqueLaw` gains `virtual int state_size() const`, the doubles of state the law keeps across
    periods. The default is −1, undeclared.
  - `CartesianImpedanceLaw` and `JointImpedanceLaw` override it to return 0.
  - A kernel constructed with laws checks every law's `state_size()` before it builds a worker. A
    law other than 0 is refused with `std::invalid_argument` (`ValueError` in Python), naming the
    law's position and #101, for example "law 3 declares state (state_size 12), which a batch
    cannot checkpoint until #101".
  - An undeclared law is refused the same way. Only a law that says it has no state is batched.
  - `TorqueSession` and the standalone motions do not check it: they never restore a law.
  - #101 uses `state_size()` for the law's own checkpoint block.
  - The declaration is trusted, not verified. The planted hidden-state test shows what an
    untruthful law does.
- **D5, no per-candidate `stop()` period.** A stop is a command to rest, then `finish`.
- **D6, no `start` option.** Restore, `start()`, capture, then branch, as "Switching modes" does.
- **D7, trace columns:** `ImpedancePool`'s 25. Per-mode columns come with #101.
- **D8, the order of the work:**
  1. `TorquePool` and `JointImpedancePool`;
  2. `MotionPool`, with its new layout;
  3. `CartesianMotionPool`;
  4. the laws, with D4's check.

  One PR per kernel, each with its tests and its matrix rows.
- **D9, design 1:** the specialized kernels, in C++ and in Python. No `RolloutPool` and no mode
  enum.

- **D10, `make_pool(controller, workers=...)`: taken.** It ships in #100's last PR, after the four
  kernels, over the specialized kernels kept by D9. It returns the kernel itself, reads the
  control's own configuration, and adds no enum and no dispatch.

### Amendments from implementation (#100)

**Steps and `stop_step`** (every kernel of #100, from the review of #160). A period runs its
physics step unless the control rejects its command first (a fault: `TorqueControl`'s rate check
or a nonfinite published torque, a motion's libfranka check). Such a period counts in `periods`,
as the one that stopped, but not in `steps`, and its `stop_step` is 0: no physics step of that
period ran, and `status` (`fault`) tells it from `complete`. This is Pool's `stop_step`, the
physics steps the last tick ran (`RunResult::stop_substep`), for a period that ran none; Pool's
ticks never stop before stepping. So `steps` is the physics steps executed, and the child's
simulated time is the parent's plus `steps` timesteps. The stopping period's trace row stays valid
(`valid[i, k]` for `k < periods`): t and q are the state the command was rejected at (no step
since the previous row), the end effector's position follows q, and the load is zero, since no
physics step measured one (TorqueControl's step row keeps its previous load). Rows from the next
period on are NaN and invalid.

`TorquePool` and `JointImpedancePool` (D8's first PR) differ from the design above in these points:
1. **No `finish`.** Neither takes a `finish` array. Their standalone controls have no finishing
   period (`TorqueControl::step` and `JointImpedance::step` take none), so a batch has nothing to
   be bitwise equal to. `finished` and `stop_force` are unreachable: a `TorquePool` candidate ends
   `complete`, `reflex` or `fault` (a torque the robot's rate check refuses), a
   `JointImpedancePool` candidate `complete` or `reflex` (its only fault, a nonfinite desired
   state, is refused before the batch).
2. **Python's constructor order.** Python's is `TorquePool(panda, config, workers, pin=True,
   check_rate=True)`, so that `TorquePool(panda, torque_cfg, 16)` (the planner above) and
   `ImpedancePool`'s order hold; C++ keeps `TorquePool(panda, config, check_rate, workers, pin)`.
   The torques' keyword is `commands`.
3. **The trace's end effector** is the Franka Hand's (`kFrankaHandF_T_NE`, `NE_T_EE` the
   identity), `CartesianImpedance`'s default: neither control configures an end effector.
4. **Dtypes.** As `ImpedancePool`'s, the binding converts a numeric array of another dtype or
   order to C-contiguous float64 (a copy, on the calling thread); a non-numeric one is a
   `TypeError`.
5. **The parallel checks** use `ImpedancePool`'s measured threshold (2^14 command values per
   worker), not one measured for these kernels.
6. **Planted defects** live in a test build of the library (`MJF_TEST_PLANTS`, for
   `tests/batch_kernels.cpp`), in the kernels' restore of the parent; the library proper compiles
   none of that code.

`MotionPool` (D8's second PR) differs from the design above in these points:
7. **`finish` is kept.** `Motion::step(..., finished)` is a finishing period to be bitwise equal
   to, so `finish[i]` makes candidate i's last run period (`periods[i] - 1`) its finishing one. A
   candidate ends `complete`, `finished`, `reflex` or `fault`. `stop_force` is unreachable: there
   is no per-candidate `stop()` (D5). In Python `finish` is n booleans; an array of another dtype
   is a `TypeError`, not converted.
8. **No laws yet.** The C++ `rollout` keeps the design's `law_targets` and `law_stride`
   parameters, so that #97's PR does not change the signature; until then a non-null
   `law_targets` is refused, and a configuration with `external_torque` throws at construction,
   as `Motion`'s constructor without a law does. There is no constructor with laws and no Python
   `law_targets` keyword yet.
9. **The trace's joints and load.** `MotionPeriod` has no load. A row's load is the reflex's load
   at the period's physics step (the internal joint impedance controller's, or under the internal
   Cartesian controller the torque plant's), and zero for a period that rejected its command
   before its physics step (a fault). A row's q is the joints measured after the period: after a
   physics step these are `MotionPeriod::q` bitwise; a rejecting period has no physics step and
   `MotionPeriod::q` is then stale. The end effector is the configuration's `F_T_NE · NE_T_EE`
   (default the Franka Hand's, as amendment 3).
10. **`motion_joint_impedance`'s control block** is the 32 values `motion`'s ends with (status,
    stopping, stop periods, period, q_d, dq_d, ddq_d, the last published command), so the status
    is its first value. Its controller block is the motion's servo `Controller`.
11. **No allocation in a worker.** `Motion` reserves its reason string's capacity, and the torque
    plumbing under the internal Cartesian controller reuses its plant's checkpoint in `capture`
    and `restore`. Checkpoints and steps are unchanged, bitwise.
12. **Python's `Motion` on the FR3** is qualified by `tests/test_batch_kernels.py`: the standalone
    Python `Motion` on the FR3, under both internal controllers, in each declared scenario
    (complete, the reflex, faults with libfranka's names, finishing at rest and while moving), and
    its checkpoint round trip. There is no pinned FR3 trace like `tests/data/motion_reference.json`;
    the FR3's published command is checked against libfranka 0.21.3 in C++
    (`tests/motion_libfranka`).

`CartesianMotionPool` (D8's third PR) differs from the design above in these points:
13. **The elbow is one array for the batch.** C++ takes `elbows` and `elbows_stride` after the
    commands (2 values per period), or null for no elbow; Python takes `elbows`, `n × T × 2`, or
    None. Every candidate of a batch then commands an elbow, or none does; a planner that mixes
    them runs two batches. A nonfinite elbow, like a nonfinite pose or twist, is refused in the
    validation pass (the standalone motion would fault on it).
14. **Poses on the calling thread.** Python's `n × T × 4 × 4` row-major poses are read in place
    (amendment 4's conversion aside), and the worker transposes each period's pose into
    column-major stack storage before `CartesianMotion::step`, a copy of the 16 values with no
    arithmetic. The finiteness check reads the row-major array as it is. C++ takes the 16
    column-major values per period, as `CartesianMotion::step` does.
15. **`finish` and the statuses** are `MotionPool`'s (amendment 7): `finish[i]` makes candidate
    i's last run period `CartesianMotion::step(..., finished)`'s finishing one. A candidate ends
    `complete`, `finished`, `reflex` or `fault`; `stop_force` is unreachable (D5).
16. **No laws yet**, as amendment 8: a non-null `law_targets` is refused, and a configuration with
    `external_torque` throws at construction, as `CartesianMotion`'s constructor without a law
    does. Its layout is therefore `cartesian_motion` under the internal joint impedance
    controller and `cartesian_motion_external` under the internal Cartesian impedance
    controller, both unchanged from #99.
17. **The trace's joints and load**, as amendment 9: q is `CartesianPeriod::q`, the joints
    measured after the period's physics step, or for a period that rejected its command (a
    fault) the joints it was rejected at, which `CartesianMotion` records then. The load is the
    reflex's at the physics step (the internal joint impedance controller's, or under the internal
    Cartesian controller the torque plant's), and zero for a rejecting period. The end effector is
    the configuration's `F_T_NE · NE_T_EE`.
18. **No allocation in a worker**, as amendment 11: `CartesianMotion` reserves its reason string's
    capacity (its longest reason is under 128 characters), and gains `capture_into`, which under
    the internal Cartesian controller reuses the torque plumbing's plant checkpoint. Checkpoints
    and steps are unchanged, bitwise.
19. **Python's `CartesianMotion` on the FR3** is qualified by `tests/test_batch_kernels.py`, as
    amendment 12: the standalone Python `CartesianMotion` on the FR3, in pose and twist, with and
    without the elbow, under both internal controllers, in each declared scenario (complete,
    the reflex, faults named as libfranka names them, finishing at rest and while moving), and
    its checkpoint round trip. There is no pinned FR3 trace; the FR3's published command is
    checked against libfranka 0.21.3 in C++ (`tests/motion_libfranka`).
20. **The C++ check** (`tests/batch_kernels.cpp`) runs five Cartesian modes: pose and twist
    under each internal controller, a twist with start()'s elbow held, and a pose with an elbow
    that moves (q3 0.03 rad over the horizon), so that it differs from no elbow. Python's covers
    all six modes. Its load columns are a replay independent of the kernel, as `MotionPool`'s.
21. **No allocation on the stop paths** (every 1 ms kernel of #100). `tests/alloc.cpp` also runs
    batches in which candidates fault at their first period and after 50 (`TorquePool`,
    `MotionPool`, `CartesianMotionPool`), or reflex (`JointImpedancePool`), on 1 and 4 workers.
    It found two allocations, both now fixed. `TorqueControl` and `JointImpedance` now reserve
    their reason string's capacity, as `Motion` and `CartesianMotion` do. The other is a worker
    that runs its first item after the first batch: its control's first restore computed its
    one-period model's identity, which allocates. Each kernel now prepares every worker's
    control at construction with a capture and restore of its own state. No checkpoint, step
    or result changes, bitwise.

The external-torque laws and D4 (D8's fourth PR) differ from the design above in these points,
and replace amendments 8 and 16's refusals:
22. **Python's constructors.** `MotionPool(panda, config, workers, pin=True, laws=None)` and
    `CartesianMotionPool(...)` the same: `laws` is one native law (`JointImpedanceLaw` or
    `CartesianImpedanceLaw`), of which the pool makes `workers` copies at construction; the
    caller's law is not used afterwards, so changing its gains changes no batch of that pool.
    `workers` stays required, as without laws.
23. **Law targets are required with laws.** A batch with laws and no `law_targets` is refused;
    there is no zero default. C++ takes `target_width()` values per period from `law_targets + i *
    law_stride`; Python takes `n × T × target_width`, converted as the commands are (amendment 4).
    `law_targets` without laws is refused. `CartesianImpedanceLaw`'s target is the 16 values of
    a pose column-major, as the law and the standalone motion take it, not a 4 × 4 array.
24. **`finish` with laws** finishes the generator: `finish[i]` runs candidate i's last period with
    `MotionFinish::kGenerator`, as the Python standalone motion's `finished=True` does. A law cannot
    end a candidate.
25. **`check_target` in the parallel pass** runs on each item's worker's own law (in the serial
    pass, law 0's). Every law of a pool must have law 0's `target_width()`; a pool whose laws
    differ in it is refused at construction. A target that is nonfinite is refused as such before
    `check_target` sees it.
26. **More refusals at construction**, each `std::invalid_argument` (`ValueError`) before any
    worker is built: a null law, the same law at two positions ("each worker needs its own law"),
    no laws, and laws without `external_torque`. `external_torque` with the constructor that takes
    a worker count is refused by the motion's own constructor (it needs a law), after the pool's
    threads exist; nothing is run.
27. **D4 in Python** is reachable only through the native laws, which declare 0: a law defined in
    Python, including a subclass of a native law, is refused with `ValueError`, since the pool's
    copies run natively. `TorqueLaw.state_size` is a read-only property. The refusal of a law
    declaring state or leaving it undeclared is checked in C++ (`tests/batch_kernels.cpp`).
28. **Ownership is checked, and so is its planted defect.** `tests/batch_kernels.cpp` runs 16
    candidates on 4 workers, each worker's law one that faults when called from a thread other
    than its first caller's; the planted `kShareLaw` (every worker's motion on law 0) must fail
    that check. So that neither run passes on a schedule in which one thread took every
    candidate, the test holds each pool thread at its first law call until all 4 have made one:
    every worker then runs a candidate, whatever the schedule, and either run fails if the gate
    did not see all 4 (or, without the plant, if any worker's law went unused). Pool's schedule is
    unchanged. A shared native law would not be caught by a bitwise check, because it keeps no
    state: sharing is refused by pointer.
29. **The C++ check's report** gains entries (the two law kernels per arm and the D4 block); the
    entries it had are unchanged.
30. **No allocation in a worker**, as amendment 21: each worker's motion with its law is prepared
    at construction with a capture and restore of its own state, which do not call the law.

`make_pool` (D10, #100's last PR) differs from the design above in these points:
31. **Python only**, as the design's table says ("`make_pool` is Python only"; "In C++ there is no
    factory"). Its checks are therefore Python's, in `tests/test_batch_kernels.py`, for all six
    kernels (the four, with and without laws, and `Pool` and `ImpedancePool`) on both arms.
32. **The signature** is `make_pool(controller, workers, pin=True)`. `workers` is required, as it
    is for every kernel; the examples above pass it by keyword.
33. **The lookup is by exact type.** A subclass of a control defined in Python is refused with
    `TypeError`, like any other type, since its kernel would not run the subclass's code.
34. **`panda` is a property of all six controls**, `law` of `Motion` and `CartesianMotion` (None
    without an external torque). Each returns the object the control was built with, which the
    control's keep-alive holds. `Controller` and `JointImpedance` have no configuration a kernel
    takes, so their pools read only `panda`. `TorqueControl`'s pool also reads its `check_rate`.
35. **An unbatchable law is the kernel's refusal**, not a second check in `make_pool`. The native
    laws declare no state (D4), so the reachable case is a law defined in Python, which the
    kernel's constructor refuses with `ValueError` before any worker is built (amendment 27).
36. **Configuration is read once, at `make_pool`.** The pool keeps its own copy of the control's
    configuration and, with an external torque, a copy of its law per worker (amendment 22). So
    `CartesianImpedance.set_gains` (and `CartesianImpedanceLaw.set_gains` on a motion's law)
    before `make_pool` gives the pool of a directly built kernel with those gains, and after it
    changes no batch of that pool: call `make_pool` again. The other controls have no
    configuration setter, and `config` returns a copy, so assigning to its fields changes
    neither the control nor a pool. `tests/test_batch_kernels.py` checks both orders.
37. **Lifetimes.** The pool keeps the control's Panda alive, and the Panda its model; it holds no
    reference to the control. A pool whose control, Panda and model have gone out of scope
    (`del`, `gc.collect()`) runs batches bitwise as before. A law's copies belong to the pool.
38. **The switch builds a fresh control (2026-12-24, from the mode-switch tests).** The design's
    `switch(child, control, ...)` and `CONTROLS` reused one control object, whose second
    `start()` raises "a control is already running" (or "a motion is already running"): the
    documented switch failed the second time a mode was entered. `switch` now takes a function
    that builds the configured control and calls it once per switch, and `CONTROLS` holds such
    functions; `make_pool` is given one control built by it. No API changes. A motion could
    instead be stopped and stepped until it halts before `start()` again, but that steps the
    world; `JointImpedance`, `TorqueControl` and `CartesianImpedance` have no such path from
    Python, so a fresh control is the one switch for every mode.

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
7. **ImpedancePool's steps (2026-12-24, from #100's review).** A period whose torque libfranka's
   rate check rejects runs no physics step. This is reachable only with the rate limiter off.
   - Before: `steps` counted it, and `stop_step` was 1.
   - Now: `steps` counts only executed physics steps, so the child's time is the parent's plus
     `steps` timesteps, and `stop_step` is 0.
   - The rejecting period's trace row stays valid, with zero load. Before, it repeated the previous
     period's load.
   - `ImpedanceResult` (0.4's form) is unchanged.
   - Checked by `tests/test_rollout_contract.py`'s stops section.
