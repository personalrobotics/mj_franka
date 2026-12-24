# MuJoCo 3.14.0 against 4.2.0 on siddh: protocol (#154)

Fixed on 2026-12-23, before any timing comparison. #105's frozen baseline (`bench/RELEASE_0_5.md`,
run `20261223T080821Z-i105-baseline`), its gates, the production pins and every golden reference
are unchanged by this study. Amendments, if any, go at the end, dated, and never edit what is
above them.

## Question

Is MuJoCo 4.2.0 worth adopting during mj_franka 0.5, or as a separate migration afterwards?
#154's decision guidance applies to the representative workloads below:

| Speedup, time(3.14) / time(4.2) | Guidance |
|---|---|
| below 1.10 | defer |
| 1.10 to 1.20 | schedule after 0.5 |
| 1.20 to 1.40 | consider for 0.5 |
| 1.40 or above | prioritize a migration review |

The guidance is subject to fidelity (below) and to the intervals. A mixed result is shown as
mixed.

## Builds

| | A | B |
|---|---|---|
| Source | `ae6bb01` (v0.4.0's library plus #105's instrument) | `5fe4eb5` = `ae6bb01` plus `port.patch` |
| MuJoCo | `mujoco==3.14.0` (official wheel) | `mujoco==4.2.0` (official wheels: `mujoco`, `mujoco-core`, `mujoco-studio`) |

`port.patch` (branch `mujoco-4.2-port`) changes:
- the engine pin in `cmake/mujoco.cmake`;
- the build requirement, dependency, `requires-python` (≥ 3.11, since MuJoCo 4.0 dropped Python
  3.10), classifiers and cibuildwheel's CPython list in `pyproject.toml`.

No source file changes: the library, the bindings, the tests and the examples compile unchanged
against 4.2.0's headers, with no new warnings (macOS arm64, Apple clang 21).

Both arms on siddh:
- **Python:** a fresh uv venv each, CPython 3.12 (uv-managed), with `uv pip install <source>`. The
  same scikit-build-core, nanobind, compiler (the host's g++), flags and build process. Both
  wheels are built from source the same way. The released 0.4.0 wheel is not used, because
  B cannot have a released counterpart.
- **Native:** `bench/mujoco42/CMakeLists.txt` builds #105's `rollout_bench.cpp` (unchanged) and
  this study's `study_bench.cpp` against each venv's own mj-franka archive and the libmujoco beside
  it (`mjf_link_mujoco`), with the same flags (Release, `-ffp-contract=off`).
- **Recorded before timing:** every SHA, the patch's sha256, wheel and binary hashes, `uv pip
  freeze` of both venvs, and `ldd` of every binary and of `_core*.so` (the libmujoco each loads).

## Scenes and inputs

- **Identical sources.** Both engines compile the same model files: the packaged Panda and FR3
  from `ae6bb01`, the sphere MPC's scene from them (`sphere_scene`), and the Push-T scene from the
  sources mj_pusht compiles it from (`export_pusht.py`, `build_pusht.py`).
  - Under 3.14.0, `build_pusht.py` must give mj_pusht's compiled scene byte for byte.
  - Each engine compiles its own model. No MJB or checkpoint is loaded in the other engine.
- **Audit.** `audit_models.py` records every numeric mjModel field and option of each compiled
  model in each engine, and reports the differences. Seen in the Mac smoke run (below):
  - compiled physics values equal to within 2.1e-14;
  - convex-hull polygon data reordered;
  - `geom_solmix` removed, with every value 1 in A, which 4.x's default `opt.solmix = average`
    reproduces;
  - `opt.fricmix = max`, which is 3.14's rule.
- **Fixed settings.** The 1 ms step, the integrator (implicitfast), the solver, tolerances,
  collision settings and the controllers are fixed. Nothing is retuned.
- **Equivalent inputs.** States are given as positions, velocities, controls and time, and each
  engine derives the rest with `mj_forward`. Controller history is mj_franka's 36 scalars, which
  do not depend on the engine.
  - Push-T's per-action boundaries come from mj_pusht's own open-loop replay under 3.14.0.
  - Pool's joint targets for fidelity come from A once (`fidelity.py inputs`).
  - #105's `pool-*` timing units derive their targets inside each process, as frozen, so across
    engines they time slightly different targets. Their steps and early exits are reported beside
    the ratio.
- **Default timers.** MuJoCo's default timer behaviour is kept on both frontends: `import mujoco`
  sets `mjcb_time` in both versions (#153), and native processes have no hook. Nothing from #153
  is applied.

## Workloads (units)

All units below are timed natively. The 12 Python units are also timed through Python (see
Trials).

- **#105's 28 native units, unchanged:**
  - Pool and ImpedancePool, free and contact;
  - ImpedancePool with and without the trace;
  - Panda and FR3, at 1 and 16 workers;
  - capture and restore of joint and torque checkpoints on the Panda.
- **#105's 12 Python units:** the Panda's Pool and ImpedancePool cases at 1 and 16 workers.
- **This study's 8 native units (`study_bench.cpp`):**
  - **`sphere-mpc:{panda,fr3}:{1,16}`.** The sphere MPC's first decision: 15 candidates of 3500
    periods with traces, through ImpedancePool, from the checkpoint after #38's approach.
  - **`pusht-free:panda:{1,16}` and `pusht-contact:panda:{1,16}`.** Batches of frozen Push-T edges
    through Pool on Push-T's profile:
    - the bare Panda, no fingers, the reflex at `flange`;
    - limits monitored but not stopping, as mj_pusht runs them (mj_pusht#73).
- **The Push-T corpus.** mj_pusht `a9f2d91` (mj_pusht#69's re-pin on 0.4.0) with its committed
  `examples/plans/linux-x86_64/swap_three.npz`, exported on siddh under that checkout's own
  environment. Each of the plan's actions (33 ticks) is classified once, from 3.14.0's replay:
  - **free:** no physics step of the action has a tool–T contact;
  - **contact:** every tick has one;
  - **mixed:** anything else. Mixed actions are not timed.

  If either class is empty, that unit is reported as missing coverage and the study proceeds.

**Primary (representative) workloads for the decision:**
- `pool-contact` and `impedance-contact` on both robots at 1 and 16 workers;
- `sphere-mpc` on both robots at 1 and 16 workers;
- `pusht-free` and `pusht-contact` at 1 and 16 workers.

**Secondary:** the free cases, the traced cases, capture and restore, and the Python units.

## Trials

`bench/rollout_compare.py`, unchanged, on quiet siddh. Each launcher dispatches on the case
prefix: `sphere-*` and `pusht-*` go to `study_bench`, everything else to `rollout_bench`.
- **Pinning:** `taskset -c 0-15`.
- **Pairing:** 40 paired rounds (#105's A/A rule), alternating AB and BA, with the units rotating
  within a pair.
- **Repetitions:** 3 warmups and 10 timed repetitions per process. A process's value is its median
  repetition.
- **Intervals:** a percentile bootstrap of the median paired ratio, 10,000 resamples, seed 0.

Stages:
- **T1, native A against B:** 36 units (28 + 8).
- **T2, Python A against B:** #105's 12 Python units, each frontend against its own engine. The
  native units of T1 are their counterparts. Python and native are never mixed in one ratio.

Reported per unit:
- absolute medians and p95 per batch;
- throughput: physics steps/s and candidates/s;
- steps executed and early exits;
- peak RSS;
- B/A, and the speedup A/B with its 95% interval (the reciprocal of B/A's).

**Fixed work against end-to-end.** The batch units are fixed work only where both engines run the
same steps. A unit whose step count differs is end-to-end task timing, reported as such, with its
speedup per physics step beside it. A faster reflex exit is not a physics speedup. The sphere
MPC's full deterministic run (`examples/mpc_sphere.py`) and the whole Push-T plan replay are
end-to-end tasks. Their fidelity is compared; they are not timed against the guidance.

**Quiet host.** `tmux ls` and the load are logged at the start and in every pair line. No other
benchmark of ours runs alongside. Other users' jobs are recorded, not stopped.

## Fidelity

`fidelity.py` records identical inputs in each engine; `fidelity_compare.py` compares them. The
sphere MPC's deterministic runs (`examples/mpc_sphere.py --out`, both robots) and both engines'
standalone CI checks (`screen.sh`) are compared alongside.

### Within each engine (required; a failure blocks adoption until explained)

| Check | Requirement |
|---|---|
| repeat | A second recording is bitwise the first, and every timing unit gives one digest across its 40 pairs. |
| pool_batch | Pool at 1 and 16 workers, and in reversed item order, ends every item in the tick-by-tick chain's state and stop, bitwise (sibling and worker independence). |
| continuation | ImpedancePool's and the Controller's checkpoints taken mid-run in contact, restored into fresh data and continued, end bitwise where the uninterrupted run ends. |
| prefix | A selected candidate's prefix, replayed standalone, gives the batch trace bitwise. |

### Across engines (declared tolerances)

Bitwise equality across engines is not expected, and it is not required.

| | Tolerance |
|---|---|
| T1, stops | Every candidate, edge and replay stops or runs on in both engines. A stop's tick is within 1 tick (10 ms), or its period within 10 periods, and its channel (the largest component of the 13-value load) is the same. |
| T2, contact | The same candidates touch anything at all. First contact is within 5 periods or 1 tick. |
| T3, free motion | Candidates with no contact in either engine: the largest joint difference is at most 1e-6 rad, and the end effector's at most 1e-6 m. |
| T4, contact trajectories | In #105's contact scenes, the end effector's end position is within 2 mm and peak reflex use within 10%. |
| T5, Push-T | At each edge's end, the tool and each T are within 1 px (0.78 mm), and each T within 1° (0.01745 rad). Per-step tool–T contact flags agree on at least 99% of steps. Peak tool force is within 10%. The open-loop plan gives the same pose-goal verdict per T (within `task_pose_epsilon` of the goal) in both engines. |
| T6, sphere MPC | Both runs reach the goal. Decision 1 has the same 15 behaviours and the same winner. The goal tick is within 5%. |

A failed T1, T2, T5 verdict or T6 is consequential. It is investigated, and the first divergence
is localized (step, contacts, constraint rows, solver iterations, the forces involved) before any
recommendation to adopt. T3 and T4 are reported against their tolerances. Gripper behaviour is
read from the hand's finger joints in every #105 rollout (the fingers are driven at the grasp
force throughout) and from the screen's motion and model checks. Self-collision is read from
`test_self_collision.py`'s report in both engines.

## Predictions (declared before timing)

1. **Primary native units:** a speedup of 1.15 to 1.45, with contact at least as large as free.
   This follows from MuJoCo's reported CPU gains (4.1 about 1.4× and 4.2 about 1.09× on x86-64)
   and #106's profile: narrow phase 37–38% of a step, the solver 11–17%.
2. **Capture:** within 3% of 1.0 (copies). **Restore:** 1.05 to 1.30, since it ends in `mj_forward`.
3. **Python units:** each Python unit's speedup is within 3% of its native counterpart's. Both
   versions carry the `mjcb_time` hook.
4. **Traces and workers:** traced against untraced, and 16 against 1 worker, change the speedup
   by at most 5%.
5. **#105 scenes:** T1–T4 hold.
6. **Push-T:** T5 fails. The Mac smoke run below already showed edge-end errors of several pixels
   and one changed open-loop verdict on another platform's corpus, so this is not blind.
7. **Sphere MPC:** T6 holds.

## Failure handling

- **Operational failures stop the stage** (a build, a process exit, a digest that varies between
  pairs). The log ends `EXIT=1`, and partial outputs are kept and marked incomplete. Nothing is
  silently rerun; a rerun is recorded here as an amendment.
- **A within-engine check failure** is reported and investigated. It is not waived.
- **Stalls:** declared at 20 minutes without a log line (a pair takes about 6 minutes).
- **Runs are never overwritten.** Paid compute is not used.

## Seen before this freeze

All on the Mac (macOS arm64, busy), as instrument checks only. No timing comparison was made.

- **Screen (both engines, 23 standalone CI checks).** A passes 23. B passes 21. B's
  `test_motion.py` and `test_cartesian.py` fail only on their version-pinned reference ("pinned
  with mujoco 3.14.0, running 4.2.0"); every behavioural check in them passes.
- **Fidelity smoke (mj_pusht's darwin `gap_rotate.npz` corpus, 12 actions).**
  - #105's scenes: every candidate's stop is equal, and the largest joint difference is 2e-15 rad.
  - Push-T: 11 of 12 edges stop alike. T poses at edge ends differ by up to 17 px, and per-step
    contact flags agree on 41% of one edge's steps. The open-loop verdict changes: A meets both
    Ts' goals, B misses T0's by 35 px.
- **Smoke timings (one repetition each, busy host, not evidence):** printed by `study_bench`, not
  compared.
- **Compile warning (B only).** ssrobot's `compile_world` attaches its scene with an empty prefix,
  and 4.2 warns that the model may not save correctly. This is a downstream observation.

## Commands

The job is `bench/mujoco42/siddh-mujoco42-job.sh`, run in tmux:

```sh
bash bench/mujoco42/siddh-mujoco42-job.sh <TS>
```

It writes `~/code/mj_franka/runs/<TS>-i154/` and a log ending `EXIT=`. Its stages are:
1. tools;
2. both venvs and wheels;
3. native builds;
4. the Push-T export;
5. the audit;
6. the screens and the sphere runs;
7. fidelity;
8. T1;
9. T2;
10. the summary (`summarize.py`).

## Amendments

1. **2026-12-23, before any run on siddh.** Another session's paired timing study (#153,
   `mjf-prep-20261223T233212Z`) was running on CPUs 0–15 when this study was ready. Two
   operational changes keep the two studies apart. The protocol's measurements, units, statistics,
   tolerances and predictions are unchanged.
   - **Setup CPUs.** The non-timing stages run on `SETUP_CPUS` (default 24–31 and their SMT
     siblings 56–63, one CCD), which share no core with the timing CPUs. These stages are the
     builds, the export, the audit, the screens and fidelity.
   - **The quiet gate.** T1 and T2 each start only when no other benchmark process runs, after
     waiting up to 6 hours, with the wait logged. A smoke run (`PAIRS=1`) skips the gate and times
     on CPUs 24–31 instead, so it touches no other study's cores. Smoke timings are not evidence.
2. **2026-12-24, after the smoke run (`20261224T003316Z-smoke`, 1 pair, CPUs 24–31, exit 0), before
   the gated run.** `fidelity_compare.py` read the sphere MPC's logs under the wrong field names.
   It now reads `examples/mpc_sphere.py`'s own (`selected`, `ticks`, each candidate's `behavior`,
   `status` and `periods`) and evaluates T6 as declared. The tolerances and everything else are
   unchanged. The smoke's timings are not evidence (1 pair, on CPUs 24–31).
