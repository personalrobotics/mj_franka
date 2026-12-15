# Speed regression gate and the frozen baseline

This document fixes how the controller is timed, from its extraction (#2, #3) on, and the gate
a change must pass. It also records the pre-extraction baseline.
The threshold, the procedure and the rule for the trial count were committed before any timing
was compared.

## The threshold

**Gate.** For each primary case, the new implementation passes if the upper bound of the 95%
confidence interval on the median paired ratio (new / baseline) is **at most 1.05**.
- If the lower bound is above 1.05, it fails.
- Otherwise the result is inconclusive, which needs more pairs, not a verdict.
- p95 is reported separately and does not gate.

**Outputs must agree.** Both implementations must produce the same output digest on every
case: each edge's verdict and child state. If they do not, the timing is not a comparison.

## Primary cases

All cases are on the frozen corpus.

| Case | Edges | Workers |
|---|---|---|
| `edge-free` | one free-motion edge | 1 |
| `edge-contact` | one sustained-contact edge | 1 |
| `batch-free` | one expansion: the 18 siblings of the free parent | 1 and 18 |
| `batch-contact` | one expansion: the 18 siblings of the contact parent | 1 and 18 |

An expansion has 18 candidates, the actions of the frozen reference's `planner/rim.json`.

**What one repetition times.** The complete planner-facing operation:
- restore the parent into each worker;
- apply the edge's per-tick joint targets;
- step the whole world and monitor and judge every tick;
- write each child's state and verdict into result buffers that persist across repetitions.

Cold initialization (loading the model and creating the first worker) is reported separately.

**Secondary cases (`ik-*`).** The same edges through assembly's `Scene::edge`, with seeded SSIK
on every moving tick. This is the baseline for #4's gate on the migrated native successor.

**Physics floor (`floor-*`).** The same edges with only what any controller must do:
- restore the parent;
- write the targets and the grasp command;
- apply the per-step Coriolis feedforward;
- run exactly the physics steps the edge executed.

It skips the external-load estimate, the closing `mj_forward` and the judging. Its final
integration state must equal the edge child's bit for bit, which the harness checks. So it is
the same physics, and what it leaves out is the controller's own cost.

The floor still runs every step's `mj_step1` in full. After a closing `mj_forward`, the
library skips the first of these, which would only recompute the same stages bit for bit. That
step is about 1/5 of a tick's position and velocity work, so the library can come in under the
floor. The floor is therefore a fixed yardstick, not a lower bound.

## Speed target

The 1.05 parity gate is a regression floor, not the goal. The extracted core must also meet
these targets on siddh:

| Target | Requirement |
|---|---|
| Controller overhead | Time over the physics floor is **≤ 10%**, on both primary single-worker batches. The pre-extraction code spends about 20% there. Nearly all of it goes to each tick's closing `mj_forward` (`bench/profile.cpp`); the reflex's load estimate costs under 1%. |
| Scaling | Completed edges/s is reported from 1 worker up to 32, the physical core count. The report also says where scaling flattens and why. |
| Python | A batch through the Python binding is ≤ 1.05× the same native batch (#3). |

## Corpus

`baseline reference` builds the corpus with fixed rules, so that it is the same on every run
of the pinned build.

**Parents.** Ten nodes the planner reaches:
- the rim start;
- the seven nodes of the frozen reference's committed plan (`+y +rx +y fine -z -z -z -z`);
- two accepted children of the start: `start+z` (peg lifted clear) and `start-z` (peg pressed
  onto the rim).

**Edges.** Every parent × every action gives 180 edges. Each one records:
- its per-tick joint targets, its verdict and the ticks and physics steps it executed;
- the ticks spent in peg–fixture contact, where contact is a peg–hole or net fixture force over
  0.01 N;
- its stratum:

| Stratum | Rule |
|---|---|
| free | accepted; no contact on any tick |
| contact | accepted; contact on every tick |
| mixed | accepted; contact on some ticks |
| early termination | rejected by a tick's judgement before the horizon |

**How the timed cases are chosen.**
- The free parent is `start+z`. The contact parent is the parent with the most children in
  sustained contact.
- `edge-free` and `edge-contact` are the first such edge of each of those parents.

Because executed physics steps and verdicts are recorded per edge, a rollout that stops early
cannot pass for a faster one.

## Procedure

**Host.** `siddh`: AMD Ryzen Threadripper PRO 7975WX, 32 cores / 64 threads, Ubuntu 24.04,
g++ 13.3.
- Release build with `reference/pin.json`'s flags, OpenMP.
- Processes are pinned with `taskset -c 0-17`: 18 distinct physical cores, since CPUs 0–31 are
  one thread per core. `OMP_PROC_BIND=true`, `OMP_PLACES=cores`.
- The load is recorded at the start and after every pair. Timing runs only on a quiet host.

**Trials.**
- `reference/bench.py` runs both implementations as alternating processes: AB on even pairs,
  BA on odd ones. Every case runs in every pair.
- Each process warms up for 3 repetitions, then times 10. A trial's value is its median
  repetition.
- The ratio of one pair is candidate / baseline. The interval is a percentile bootstrap of the
  median ratio over pairs: 10,000 resamples, seed 0.

**Pair count.** The pilot is an A/A comparison, the baseline against itself, with 30 pairs. Let
w be the largest half-width of the A/A interval over the primary cases. The pair count for every
comparison is then:

N = max(30, ⌈30 · (w / 0.02)²⌉), rounded up to a multiple of 10.

This puts the interval's half-width near 2% or less, so that an implementation with a true
ratio of 1.03 or less passes the gate.

## Results

**Pilot and baseline on siddh** (`results/reference_siddh.json`, the A/A pilot):
- 30 pairs of the baseline against itself, at commit 3ea94d8, clean.
- Baseline binary sha256 `c43e29a7a927a78d…`.
- Pinned to CPUs 0–17, with 3 warmup repetitions and 10 timed ones.
- Load average was 0.84 at the start and 1.32 at the end.
- Every case's outputs were equal across all 60 processes.
- A fresh clone regenerated `reference/data/siddh` and matched all 45 files.

| Case / workers | Trial median (ms) | Per edge (ms) | Edges/s | Trial p95 (ms) | Trial CV | A/A ratio [95% CI] | Half-width |
|---|---|---|---|---|---|---|---|
| edge-free/w1 | 44.4 | 44.42 | 22.5 | 48.2 | 4.0% | 0.9962 [0.9935, 1.0001] | 0.33% |
| edge-contact/w1 | 63.1 | 63.11 | 15.8 | 66.6 | 1.9% | 0.9985 [0.9959, 1.0030] | 0.36% |
| batch-free/w1 | 798.9 | 44.38 | 22.5 | 845.0 | 1.8% | 0.9996 [0.9982, 1.0013] | 0.15% |
| batch-contact/w1 | 1061.4 | 58.97 | 17.0 | 1113.2 | 2.8% | 1.0012 [0.9994, 1.0026] | 0.16% |
| batch-free/w18 | 46.7 | 2.60 | 385.1 | 50.6 | 3.7% | 0.9971 [0.9904, 1.0040] | 0.68% |
| batch-contact/w18 | 67.1 | 3.73 | 268.4 | 71.3 | 1.1% | 1.0056 [0.9962, 1.0084] | 0.61% |
| ik-edge-free/w1 | 45.3 | 45.33 | 22.1 | 46.5 | 0.7% | 0.9970 [0.9936, 1.0044] | 0.54% |
| ik-edge-contact/w1 | 64.2 | 64.18 | 15.6 | 67.6 | 2.0% | 0.9992 [0.9977, 1.0025] | 0.24% |
| ik-batch-free/w1 | 817.8 | 45.43 | 22.0 | 829.0 | 1.0% | 0.9985 [0.9965, 1.0036] | 0.35% |
| ik-batch-contact/w1 | 1079.9 | 60.00 | 16.7 | 1091.2 | 1.3% | 0.9998 [0.9975, 1.0009] | 0.17% |
| ik-batch-free/w18 | 48.0 | 2.67 | 375.1 | 56.3 | 4.7% | 1.0006 [0.9968, 1.0047] | 0.40% |
| ik-batch-contact/w18 | 68.4 | 3.80 | 263.2 | 74.4 | 3.1% | 0.9998 [0.9883, 1.0054] | 0.85% |

- **Pair count.** Over the primary cases w = 0.68% (batch-free/w18), so
  N = max(30, ⌈30 · 0.34²⌉) = **30**.
- **Scaling.** 18 workers give 17.1× the one-worker batch throughput in free space and 15.8× in
  contact.
- **Cold initialization.** Loading the model and starting the workers takes 0.13–0.14 s per
  process.

**The library on siddh** (#2):
- Commit f832552, clean, against the rebuilt baseline binary (sha256 `6c568f59…`, with the floor
  mode). 30 pairs, pinned to CPUs 0–17.
- Load average was 2.5 at the start.
- Raw data: `results/core_siddh.json` (parity and floor) and `results/python_siddh.json`
  (Python against native). Bench command:
  ```
  reference/bench.py --baseline <baseline> --candidate <core_bench> --floor --pairs 30 --cpus 0-17
  ```
  The Python run swaps in `--raw`, `--baseline <core_bench>` and
  `--candidate <a launcher of bench/py_bench.py>`.
- Before timing, the same build passed:
  - equivalence against `reference/data/siddh`, bitwise on all 180 edges, a 4-worker pool batch
    and all 5 traces;
  - the allocation test;
  - the wheel test in a fresh environment.

| Case / workers | Baseline (ms/edge) | Library (ms/edge) | Library / baseline [95% CI] | Baseline / floor | Library / floor [95% CI] |
|---|---|---|---|---|---|
| edge-free/w1 | 44.38 | 31.79 | 0.720 [0.716, 0.731] | 1.205 | 0.865 [0.862, 0.879] |
| edge-contact/w1 | 63.09 | 47.05 | 0.746 [0.745, 0.748] | 1.202 | 0.896 [0.894, 0.901] |
| batch-free/w1 | 44.37 | 31.91 | 0.719 [0.718, 0.720] | 1.203 | 0.865 [0.864, 0.866] |
| batch-contact/w1 | 58.92 | 44.19 | 0.750 [0.748, 0.751] | 1.197 | 0.898 [0.897, 0.899] |
| batch-free/w18 | 2.59 | 2.19 | 0.844 [0.839, 0.849] | 1.209 | 1.016 [1.012, 1.022] |
| batch-contact/w18 | 3.73 | 3.30 | 0.884 [0.877, 0.891] | 1.199 | 1.063 [1.052, 1.070] |

- **Parity.** Every case passes, and every output digest is equal.
- **Speed target.** The overhead target is met: the library is under the floor with one worker
  and at most 1.07× it with 18.
- **Throughput with 18 workers.** 456 edges/s in free space (baseline 386) and 303 edges/s in
  contact (baseline 268).
- **Cold initialization.** 0.12–0.14 s, against the baseline's 0.13–0.14 s.
- **Thread pinning.** The pool pins its threads (`docs/api.md`). Without pinning, the
  18-worker cases ran 1.25× and 1.39× the baseline. The threads migrated between the CPU's four
  L3 domains, whereas OpenMP binds the baseline's threads.

| Python against native (no task judge) | Native (ms/edge) | Python (ms/edge) | Python / native [95% CI] |
|---|---|---|---|
| raw-edge-free/w1 | 31.82 | 32.66 | 1.025 [1.019, 1.030] |
| raw-edge-contact/w1 | 47.04 | 47.90 | 1.019 [1.016, 1.022] |
| raw-batch-free/w1 | 31.95 | 32.77 | 1.026 [1.024, 1.029] |
| raw-batch-contact/w1 | 44.23 | 45.03 | 1.019 [1.017, 1.020] |
| raw-batch-free/w18 | 2.20 | 2.23 | 1.013 [1.011, 1.016] |
| raw-batch-contact/w18 | 3.25 | 3.33 | 1.024 [1.017, 1.030] |

- **Python gate.** Every case passes, with equal digests. The extra cost is a steady 2–3% of the
  run, not a fixed amount per call. It does not come from the binding, because the GIL is released
  for the whole batch. #3 profiles it.
- **Python cold start.** 0.18–0.19 s including the imports, against 0.12–0.14 s native.


**Checkpoints and throughput on siddh** (#3):
- Commit 7254e47, clean. The job is `bench/siddh-job.sh`.
- Raw data:
  - `results/parity_siddh_issue3.json`: parity and floor, 30 pairs, CPUs 0–17;
  - `results/python_siddh_issue3.json`: Python against native, 30 pairs;
  - `results/sweep_siddh_issue3.json`: the worker sweep;
  - `results/branching_siddh_issue3.json`: the branching artifact.
- The load average was 0.7 at the start.
- Before timing, the same build passed equivalence, the allocation test and the branching test
  (`ctest`) against `reference/data/siddh`. The branching artifact is byte-identical to the
  macOS run's (sha256 `2af688c6…`). The wheel test also passed in a fresh environment.

The phases of a complete edge, from `bench/profile.cpp` on one worker pinned to CPU 0. Each is
the median of 5 runs over the 18 edges of one expansion, and the children equal `run()`'s:

| Phase | batch-contact (ms) | Share | batch-free (ms) | Share |
|---|---|---|---|---|
| restore (reset, setState, forward, controller) | 3.47 | 0.4% | 2.27 | 0.3% |
| physics (the floor's steps) | 746.02 | 80.7% | 534.57 | 79.6% |
| control and monitor (feedforward, monitor, reflex) | 1.75 | 0.2% | 1.91 | 0.3% |
| closing `mj_forward` | 173.39 | 18.7% | 132.87 | 19.8% |
| judge | 0.24 | 0.0% | 0.16 | 0.0% |
| output (getState, save) | 0.01 | 0.0% | 0.01 | 0.0% |
| total | 924.88 | | 671.78 | |

- **Physics dominates.** The library's own work (restore, control, monitor, reflex and output)
  is under 1% of an edge.
- **The closing forward is the rest.** It is the `mj_forward` each tick ends with, so that the
  task's judge sees current positions, contacts and forces. Skipping it changes what the judge
  reads, so it would be a different experiment.

| Case / workers | Library (ms/edge) | Library / baseline [95% CI] | Baseline / floor | Library / floor |
|---|---|---|---|---|
| edge-free/w1 | 31.79 | 0.719 [0.717, 0.722] | 1.211 | 0.870 |
| edge-contact/w1 | 47.03 | 0.746 [0.744, 0.750] | 1.204 | 0.898 |
| batch-free/w1 | 31.89 | 0.720 [0.718, 0.722] | 1.202 | 0.865 |
| batch-contact/w1 | 44.20 | 0.751 [0.750, 0.754] | 1.200 | 0.902 |
| batch-free/w18 | 2.19 | 0.849 [0.845, 0.851] | 1.205 | 1.018 |
| batch-contact/w18 | 3.26 | 0.877 [0.874, 0.882] | 1.202 | 1.054 |

- **Parity.** Every case passes with equal digests. The ratios repeat #2's to within 0.01, so
  checkpoints cost nothing on the existing paths.

| Python against native (no task judge) | Python / native [95% CI] |
|---|---|
| raw-edge-free/w1 | 1.024 [1.020, 1.027] |
| raw-edge-contact/w1 | 1.019 [1.018, 1.021] |
| raw-batch-free/w1 | 1.024 [1.022, 1.027] |
| raw-batch-contact/w1 | 1.018 [1.016, 1.020] |
| raw-batch-free/w18 | 1.012 [1.010, 1.014] |
| raw-batch-contact/w18 | 1.015 [1.012, 1.018] |

- **Python gate.** Every case passes with equal digests.
- **The 1–2.5% is still unexplained.** The following were ruled out:
  - the libmujoco binary (an identical sha256);
  - the `mmap` threshold;
  - the controller code (0.2% of an edge);
  - the binding, which releases the GIL for the whole batch.

  `perf` is unavailable on siddh (`perf_event_paranoid` is 4).

**Worker sweep.** `bench/sweep.py` sweeps 10 rounds over CPUs 0–31, with a seeded order per round
and outputs equal at every point:
- one expansion (18 edges, batch-contact) over 1–18 workers;
- the 180-edge corpus over 1–32 workers.

| Workers | 1 | 4 | 8 | 12 | 16 | 18 | 24 | 32 |
|---|---|---|---|---|---|---|---|---|
| One expansion (edges/s) | 22.6 | 74.8 | 140.8 | 170.1 | 240.6 | 308.4 | | |
| Efficiency | 1.00 | 0.83 | 0.78 | 0.63 | 0.67 | 0.76 | | |
| Corpus (edges/s) | 26.9 | 97.1 | | | | 415.8 | 543.9 | 692.1 |
| Efficiency | 1.00 | 0.90 | | | | 0.86 | 0.84 | 0.81 |

- **One expansion flattens from 9 to 15 workers.** Its 18 edges then take two rounds on some
  workers, so the batch waits for its slowest worker: throughput rises only from 155.8 to
  180.3 edges/s. It reaches
  13.65× at 18 workers, one edge each.
- **The corpus scales to all 32 cores**, with efficiency falling slowly from 0.90 to 0.81
  across the CPU's four L3 domains. The best throughput is 692 edges/s at 32 workers.
- **Batch planning.** Batches of 18 waste capacity between 9 and 17 workers. A search
  should use 18 workers per expansion, or batch across expansions as the corpus does.

## Where a 1 ms step goes (#106)

An earlier measurement on a planar pushing scene found that MuJoCo's physics is about 93% of an
edge's time, and the controller about 3%. So a further speedup must come from physics or from
parallelism. This section fixes the protocol for stage 1, the physics stages, before any of its
timing is compared. It uses this document's statistics: one process per trial; the trial value
is its median repetition; a percentile bootstrap of the median paired ratio over rounds, 10,000
resamples, seed 0; and the A/A rule for the round count.

**Corpus.** An external planar pushing scene with three Ts: its committed Linux plan, pinned by
sha256 `cd47a680a9bef358…`.
- **Builds.** Two builds of the scene, both at 10 × 1 ms with the same control law, cadence,
  feedforward, interpolation and reflex:
  - **P:** this library's bare Panda and its Panda profile;
  - **L:** the Menagerie Panda with libfranka's gains.
  The model, contact geometry and solver are the scene's. MuJoCo is 3.14.0 on both.
- **Parents.** Each build replays the plan's targets with its own rollout, which gives its own
  states. The corpus is the prefix both builds complete.
- **Candidates per parent:** the scene's 24-direction ring and the plan's own action (25).
- **Strata,** from P's rollouts:
  - free: accepted, and no T moves on any tick;
  - contact: accepted, and a T moves on every tick.
- **Parent rules:**
  - the free parent is the first boundary;
  - the contact parent is the boundary with the most contact candidates (ties: the earliest).
- **Exported per build, per parent** (a hook in a bench-only copy of the scene's build):
  - the compiled model (`.mjb`);
  - the parent's integration state;
  - for each candidate, every physics step's `ctrl` and `qfrc_applied` as the controller wrote
    them, and the final integration state of the candidate's full rollout.
- **Export check.** A fresh `mjData` restored to the parent and stepped with those inputs must
  end in that final state bit for bit, or the export fails.

**Cases.**
- `edge-free`: the free parent's first free candidate.
- `edge-contact`: the contact parent's first contact candidate.
- `batch-free`, `batch-contact`: all 25 candidates of each parent, including any that stop early.

**Instrument.** `bench/step_profile.cpp` replays a case with nothing but MuJoCo: restore, then per
step `mj_step1`, the recorded inputs, `mj_step2`.
- **Modes:**
  - **plain:** no timer callback;
  - **timed:** `mjcb_time` set to a steady clock.
- **Stages,** with no nested timer counted twice (the partition is in the file's header):
  - kinematics, inertia, broad phase, narrow phase, the rest of collision;
  - constraint making, projection, the rest of position;
  - velocity, actuation, solve, integration, the rest of the step;
  - outside the step.
- **Replay check.** Every replay must end in the exported final state bit for bit, before and
  after timing, or the run is invalid. The digest of the final states must be equal across
  processes and modes.
- **Counters** per step: contacts, constraint rows, solver iterations.

**Trials.** `bench/step_profile.py`, on siddh.
- Each round runs one process per variant and case: P plain, P timed, L plain, L timed, and P
  plain again (A/A). The variant order rotates per round.
- Each process is pinned to CPU 2 with `OMP_NUM_THREADS=1`, and runs 3 warmup repetitions and 10
  timed ones.
- The load is recorded before each process. Runs start only on a quiet host (load under 1).
- 30 rounds to start. Then N = max(30, ⌈30 (w / 0.02)²⌉), rounded up to 10, where w is the
  largest half-width of the A/A interval over the four cases. If N > 30, run the remaining rounds.

**Reported.**
- **Speed:** for each case and build, the plain time per step.
- **Timer overhead:** timed / plain. The stage shares stand as measured only where the upper
  bound of its interval is at most 1.05. Elsewhere they are reported as indicative.
- **Stages:** each stage's time per step and its share, and the counters.
- **L against P:** L / P per step, with its interval.
- **Ranked table:** each stage's share, and the largest end-to-end gain that removing it could
  give, by Amdahl's law. For each stage, where a change would belong: this library, MuJoCo, or
  the scene.

**The L–P difference.** The earlier measurement found P about 8% cheaper than L in contact. That
was on another plan, now lost; this corpus measures the gap again.
- A model table compares the two: dimensions, bodies, geoms, mesh sizes, actuators, joint
  armature and damping, contact filters, solver options and Jacobian representation.
- One difference at a time is moved from L to P with `MjSpec`, and the case is rolled out again.
- A moved difference changes the trajectory, so costs are compared per contact, per constraint
  row and per solver iteration, stage by stage, not as raw totals.
- The cause is reported, or everything that was ruled out.

### Results, stage 1 (siddh)

Raw data:
- `results/step_profile_siddh.json`: the stage profile;
- `results/step_profile_bench_siddh.json`: the bench variants;
- `results/second_geom_siddh.json`: the extra-geom study.

The provenance of each is in the file: corpus hashes, the commit, the binary and the runs.

**Setup.**
- Commit cc83318, clean; CPU 2.
- 30 rounds per study. The A/A interval's half-width is under 0.4%, so 30 rounds suffice.
- The corpus prefix is 22 boundaries. The free parent is boundary 0: 20 free candidates and 5
  stopped early. The contact parent is boundary 3: 25 candidates in sustained contact.
- Every replay in every process ended bit for bit in its exported final state.
- The timer overhead (timed / plain) has medians 1.044–1.053. The upper bound of its interval
  exceeds 1.05 on five of the eight case and build pairs, the batch cases of P among them. So the
  stage times below are indicative, as the protocol requires; the plain times and ratios are not
  affected.
- The load at each process start was 0.89–1.26 (median 1.09). About 1 of it is the benchmark's own
  pinned process; the host was otherwise idle (0.07 at the start).

**Where a step goes** (P, the batch cases; µs per step from the timed runs; the largest gain is
Amdahl's 1 / (1 − share), from removing the stage entirely):

| Stage | Free | Share | Largest gain | Contact | Share | Largest gain | Where a change would belong |
|---|---|---|---|---|---|---|---|
| narrow phase | 4.32 | 38% | 1.62× | 4.74 | 37% | 1.60× | the scene (below), MuJoCo |
| solve | 1.27 | 11% | 1.13× | 2.16 | 17% | 1.21× | MuJoCo (the solver settings are fixed fidelity) |
| broad phase | 1.25 | 11% | 1.12× | 1.23 | 10% | 1.11× | MuJoCo; the model's geom count |
| velocity | 1.05 | 9% | 1.10× | 1.06 | 8% | 1.09× | MuJoCo |
| kinematics | 1.00 | 9% | 1.10× | 1.01 | 8% | 1.09× | MuJoCo; the model's geom count |
| make | 0.81 | 7% | 1.08× | 0.78 | 6% | 1.07× | MuJoCo |
| integrate | 0.50 | 4% | 1.05× | 0.50 | 4% | 1.04× | MuJoCo |
| the rest (inertia, step, position, actuation, collision, project, outside) | 1.15 | 10% | | 1.18 | 9% | | |

The step costs 10.79 µs in free motion and 12.09 µs in contact (plain). Each step carries about
3 contacts, 11–12 constraint rows and 2.2–2.8 solver iterations.

**L against P.**
- L / P per step is 1.006 [1.003, 1.007] free and 1.047 [1.045, 1.051] in contact (batch cases).
  So P is cheaper in contact, as the earlier measurement found, by about 5% rather than 8%.
- The arms' collision geometry, poses, bounding volumes, collision options and solver are
  identical in the two models.
- L carries 49 non-collidable visual meshes on the arm links and one extra body. These cost it
  about +0.35 µs in kinematics and +0.45 µs in broad phase.
- P spends +0.4 to +0.9 µs more in narrow phase. In P, about 6 arm-link pairs with the bench (a
  large static box) reach a narrow-phase test every step, and none ever makes a contact.
- The cause is MuJoCo's path for two bodies that each have exactly one geom: it skips the
  bounding-box tests and keeps only the bounding-sphere filter, which a large box always passes.
  P's links have one collision geom each, except link5, and link5 is never tested. L's links carry
  their visual meshes, so their pairs go through the box tests and are pruned.
- Joint armature and damping differ too (L: 0.1 and 1.0; P: 0.21–0.61 and 0). That difference
  cannot be moved without changing the trajectory. It accounts at most for L's 3% more solver
  iterations in contact.

**Making the bench non-collidable** changes no physics: every replay is bitwise equal.
- P becomes 0.854–0.874× as costly per step on the four cases. Its narrow phase falls from 4.32
  to 2.92 µs (free) and from 4.74 to 3.37 µs (contact).
- L becomes 0.948–0.968×. Here the saving is the pusher–bench pair, which also takes the
  single-geom path.
- Bench–T pairs are never offered.

So the largest cheap gain found is in the scene: excluding the bench from the moving bodies, 13–15%
per step on this corpus. This holds only where nothing reaches the bench.

**Ruled out: a second geom on each single-geom link of the packaged arms.** This change would
route every link through the box tests in any scene (`bench/second_geom.py`). It was tested on
the Panda and FR3, bare, with a table on the world body, and with a table as its own body.
- It removes 7–9 narrow-phase tests per step, and every trajectory is bitwise equal.
- But it costs 1.010–1.040× per step, on every case.
- Those wasted tests are nearly free where the scenery is not close to the links. The box-test
  path and the extra geoms cost more than they save.
- The packaged models are unchanged.
