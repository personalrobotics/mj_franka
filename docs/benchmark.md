# Speed regression gate and the frozen baseline

This document fixes how the controller is timed, from its extraction (#2, #3) on, and the gate
a change must pass. It also records the pre-extraction baseline.
The threshold, the procedure and the rule for the trial count were committed before any timing
was compared.

Every measurement recorded here was taken with MuJoCo 3.14.0, and stays a record of that engine.
mj-franka now builds against 4.2.0 (#158); #154's study measured 4.2.0 against 3.14.0. A timing
compared with these numbers must first be re-measured on 4.2.0, as must the baseline it gates
against.

The threshold, the paired procedure and the pair-count rule still govern speed gates; 0.5's
rollout gates apply them with their own instrument ([bench/RELEASE_0_5.md](../bench/RELEASE_0_5.md)).
The primary cases, the corpus and the results through 0.4 were measured on the frozen reference,
retired after 3c17027 ([contract.md](contract.md#retiring-the-frozen-reference-2026-12-29)): those
sections, and the files and jobs they name, are history.

## The threshold

**Gate.** For each primary case, the new implementation passes if the upper bound of the 95%
confidence interval on the median paired ratio (new / baseline) is **at most 1.05**.
- If the lower bound is above 1.05, it fails.
- Otherwise the result is inconclusive, which needs more pairs, not a verdict.
- p95 is reported separately and does not gate.

**Outputs must agree.** Both implementations must produce the same output digest on every
case: each edge's verdict and child state. If they do not, the timing is not a comparison.

## Primary cases

*History: this gate ran on the frozen reference's corpus and its benches (`core_bench`,
`reference/bench.py`), which were retired after 3c17027
([contract.md](contract.md#retiring-the-frozen-reference-2026-12-29)). Check out 3c17027 to rerun
it.*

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
| Controller overhead | Time over the physics floor is **≤ 10%**, on both primary single-worker batches. The pre-extraction code spends about 20% there. Nearly all of it goes to each tick's closing `mj_forward` (`bench/profile.cpp`, last in 3c17027); the reflex's load estimate costs under 1%. |
| Scaling | Completed edges/s is reported from 1 worker up to 32, the physical core count. The report also says where scaling flattens and why. |
| Python | A batch through the Python binding is ≤ 1.05× the same native batch (#3). |

## Corpus

*History: this corpus was the frozen reference's, built by its harness and timed with its benches
(`core_bench`, `reference/bench.py`), which were retired after 3c17027
([contract.md](contract.md#retiring-the-frozen-reference-2026-12-29)). Check out 3c17027 to
rebuild it.*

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

The files this section names, `reference/pin.json` and `reference/bench.py`, were retired with the
frozen reference (last in 3c17027). Later gates follow the same procedure with their own
instruments, such as `bench/rollout_compare.py` ([bench/RELEASE_0_5.md](../bench/RELEASE_0_5.md)).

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

*History: every result in this section ran on the frozen reference's corpus and its benches
(`core_bench`, `reference/bench.py`), which were retired after 3c17027
([contract.md](contract.md#retiring-the-frozen-reference-2026-12-29)). Check out 3c17027 to rerun
it.*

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

### Collision time by geom-pair class (siddh)

Narrow phase is the largest stage. This measurement asks which geom pairs spend that time, and
whether any are pairs that can never touch.
- **Instrument.** `bench/collision_profile.cpp` replays a corpus case once, checking it bit for
  bit, and records the positions that each step's collision detection sees. It then times
  `mj_collision` alone at those positions, on a variant of the model.
- **Variants.** `bench/collision_classes.py` gives each class of geoms its own collision bit.
  Classes: arm links, tool, bench, board, objects; for the packaged scenes, arm, hand and
  environment. It then removes one class pair at a time, or keeps only one.
- **Oracle.** The variant that keeps every allowed pair must reproduce every step's contacts bit
  for bit. It did, in every case, with a cost ratio within [0.995, 1.005] of the unchanged model.
- **Packaged scenes.** They use the workload of `bench/second_geom.py`: 8 × 2000 steps.
- 30 rounds; CPU 2; mj_franka at 9c387a0.
- The predictions were declared in the job's header before the run.
- Raw data: `results/collision_classes_siddh.json`.

**P on the pushing scene** (µs per position; "saved" is what removing the class pair saves,
with its interval):

| Class pair | Free | Contact | Narrow-phase pairs per step | Contacts per step |
|---|---|---|---|---|
| object–board (the objects' support feet) | 2.44 [2.43, 2.46] | 2.28 [2.27, 2.29] | 3 / 2.6 | 3 / 2.6 |
| arm–bench | 1.12 [1.10, 1.15] | 1.02 [1.02, 1.03] | 6 / 5.7 | 0 |
| tool–object | 0 | 0.57 [0.56, 0.58] | 0 / 0.7 | 0 / 0.19 |
| tool–board | 0.30 | 0.29 | 0 | 0 |
| tool–bench | 0.20 | 0.23 | 1 | 0 |
| arm–board | 0.19 | 0.18 | 0 | 0 |
| object–bench | 0.13 | 0.14 | 0 | 0 |
| arm–arm, arm–tool | not tested: the arm's bits (2, 1) allow no such pair | | | |
| broad phase, no pair allowed | 1.13 | 1.09 | | |
| all of `mj_collision` | 5.51 | 5.87 | | |

- **The four categories.**
  - **Arm self-collision costs nothing.** This library's arms collide only with the
    environment, by their bits.
  - **Arm–environment:** 1.3 µs, all of it pairs that never touch.
  - **Tool–environment:** 0.5 µs, also never touching.
  - **Object–environment:** the support contacts, 2.3–2.4 µs. The cost is the midphase between
    each 3-geom object and the board's 17 geoms. These contacts are real.
  - **Object–object** pairs never reach narrow phase on this corpus.
- **L self-collision.** L's arm bits allow self-collision, and it costs L 0.43–0.44 µs per
  position. That is one pair per step, never touching. The prediction was under 0.3 µs; it
  failed.

**Pairs that cannot touch within the joint limits.**
- **On this scene.** Every moving arm geom stays at least 14.2 cm from the bench over the
  scene's whole working envelope and every replay; the pusher stays at least 16.6 cm away.
  link1 turns only about the vertical axis, so its 14.2 cm holds at any joint value. Those pairs
  cost P 1.3 µs per step (11%), and the fix belongs to the scene:
  - A second, non-collidable geom on the bench body sends its pairs through MuJoCo's
    bounding-box test. That makes a step 0.906–0.912× as costly, with every replay bitwise
    equal.
  - Making the bench collide only with the objects (bits 0 and 4) gives 0.879–0.896×. That was
    predicted at 0.84–0.89; the contact cases fell outside the range.
- **In this library's own scenes.** With the packaged floor alone, the arm's 6–7 link–floor
  tests cost 0.06–0.09 µs per step and the hand's 0.11–0.13 µs. That is under 4% of a 5.6–6.0 µs
  bare step together, so the pairs that can never touch the floor cost under 2%. With a table,
  the cost is the hand's real contacts. The broad phase alone is 0.76–0.85 µs.
- **Verdict.** No library-wide change qualifies. Self-collision is already off, and an exclusion
  list for unreachable link–floor pairs would save under 2% of a step. (Since 0.4, #110 turns
  self-collision on; its cost is measured there.) The gain is in scene
  geometry: single-geom static bodies near the arm, and multi-geom supports.

### Parallel scaling, stage 2 (siddh)

`bench/scale_bench.cpp` and `bench/scale.py`:
- **Physics only.** The corpus's 25-candidate batches, and the contact batch cycled to 256 items,
  replayed through `Pool::each`, each item checked bit for bit.
- **Rollouts.** `Pool::rollout` on the packaged Panda and FR3 profiles, 256 items of 100 ticks:
  free motion with and without the hand; presses on the press example's table that hold
  (contact) or that the reflex partly stops (mixed: 96 or 128 of 256 stop early); a 32-item
  press batch; and 0- and 1-tick items.
- **Pinning.** Each worker count is pinned to that many CPUs, one per physical core first, then
  the SMT siblings (CPU i and i + 32 share a core).
- **Rounds.** 10 rounds, the points shuffled per round; commit 8915323.
- **Load.** The host was quiet at the start (0.68). The load recorded before each process,
  median 2–3, includes the benchmark's own threads from the previous point.
- **Digests.** Every case's output digest is equal across all worker counts and rounds.
- Raw data: `results/scale_siddh.json`.

| Case (items) | 1 worker (items/s) | 16 | 32 | 64 | Efficiency at 32 | 64 / 32 |
|---|---|---|---|---|---|---|
| Panda free, bare (256) | 324 | 15.7× | 29.9× | 35.1× | 0.94 | 1.17 |
| Panda free, hand (256) | 169 | 15.7× | 29.9× | 35.9× | 0.93 | 1.20 |
| Panda contact (256) | 100 | 15.7× | 29.8× | 35.6× | 0.93 | 1.19 |
| Panda mixed (256) | 130 | 15.6× | 29.8× | 34.5× | 0.93 | 1.16 |
| FR3 free, bare (256) | 213 | 15.6× | 29.4× | 34.8× | 0.92 | 1.18 |
| FR3 free, hand (256) | 154 | 15.7× | 29.8× | 36.0× | 0.93 | 1.21 |
| FR3 contact (256) | 94 | 15.7× | 29.9× | 35.9× | 0.93 | 1.20 |
| FR3 mixed (256) | 136 | 15.6× | 29.7× | 33.5× | 0.93 | 1.13 |
| Physics only, contact (256) | 222 | 15.8× | 30.2× | 36.7× | 0.94 | 1.22 |
| Panda contact (32) | 99 | 14.8× | 28.7× | 19.1× | 0.90 | 0.67 |
| Physics only, free (25) | 255 | 12.6× | 22.9× | 14.0× | 0.71 | 0.61 |
| Physics only, contact (25) | 222 | 12.4× | 22.3× | 14.5× | 0.70 | 0.65 |

- **Large batches scale to every core.** Efficiency is 0.92–0.94 at 32 workers. The prediction
  was 0.75–0.90; this is better.
- **SMT adds 1.13–1.22× at 64 workers.** Peak throughput: 11.4 M simulated steps/s (bare Panda,
  free), 3.6 M in contact.
- **Where the rest goes.** The pool's dynamic schedule was simulated on each item's solo time.
  - In free motion, the loss at 32 workers is slowdown (1.16–1.20× per item, running together),
    not imbalance (1.00–1.01).
  - In contact and mixed batches it is imbalance (1.06–1.10), because item lengths differ, with
    no slowdown (0.98–0.99).
  - The prediction, mostly slowdown, held only for free motion.
- **Small batches flatten between 16 and 24 workers.**
  - Above 16 workers, a 25- or 32-item batch gives some workers a second item, so throughput
    rises only from 12.4–14.8× to 12.9–16.1×.
  - It peaks with one item per worker: 22.3–22.9× for 25 items at 32 workers, 28.7× for 32.
  - SMT slows these batches: an SMT thread runs its item 1.3–1.4× slower, and the batch waits for
    it.
  - A latency batch should use as many workers as items, on physical cores; throughput work
    should batch across expansions (#3).
- **Dispatch.** A 0-tick item (restore and save) costs 9 µs on one worker, 0.09% of a 100-tick
  item. A batch of 256 such items takes 0.17–0.21 ms at 16 or more workers.
- **One worker is 4–5% slower per item than 2–8.** Efficiency therefore reads 1.04–1.05 at 2–8
  workers, in every case. One worker runs on the calling thread; this was not investigated.

## Self-collision cost (#110)

Since 0.4 the packaged Panda and FR3 collide with themselves, leaving out the pairs Franka
Robotics' MoveIt configuration disables (`docs/api.md`, Contact). This measures what that costs,
and what the exclusions save.
- **Variants** (`bench/self_collision.py`), on the 8 packaged scenes of `bench/second_geom.py`:
  - base: robot geoms 2/1, no robot-robot pairs (0.3.0);
  - self: robot geoms 2/3 with Franka's exclusions (the packaged models);
  - unfiltered: robot geoms 2/3, excluding only link0–link1 and the finger pair.
- 30 rounds in rotated order; CPU 2; mj_franka at 032ee0d. The predictions were declared in the
  job's header before the run.
- Raw data: `results/self_collision_siddh.json`.

| Scene | base µs/step | unfiltered | self | self / base [95% CI] | self / unfiltered |
|---|---|---|---|---|---|
| panda hand floor | 5.54 | 6.27 | 5.63 | 1.017 [1.014, 1.020] | 0.897 [0.896, 0.900] |
| panda hand table | 8.66 | 9.38 | 8.75 | 1.011 [1.009, 1.014] | 0.933 [0.932, 0.935] |
| panda bare floor | 3.16 | 3.84 | 3.19 | 1.011 [1.007, 1.014] | 0.830 [0.828, 0.832] |
| panda bare table | 4.40 | 5.11 | 4.41 | 1.002 [1.001, 1.005] | 0.863 [0.859, 0.866] |
| fr3 hand floor | 6.00 | 6.76 | 6.33 | 1.055 [1.051, 1.057] | 0.936 [0.933, 0.938] |
| fr3 hand table | 9.38 | 10.13 | 9.69 | 1.033 [1.031, 1.035] | 0.957 [0.954, 0.958] |
| fr3 bare floor | 4.44 | 4.97 | 4.48 | 1.008 [1.006, 1.009] | 0.904 [0.899, 0.906] |
| fr3 bare table | 5.47 | 6.01 | 5.51 | 1.006 [1.005, 1.008] | 0.917 [0.915, 0.919] |

- **Every trajectory is bitwise equal** across the three variants: no motion here brings the arm
  into contact with itself. Pass.
- **Self-collision costs 0.2–1.7% on the Panda and 0.6–5.5% on the FR3.** Predicted 1.00–1.03,
  and 1.00–1.06 for the FR3 with the hand. Pass.
- **The cost without the exclusions reproduced the first measurement** (8–22%, within ±0.03 of
  each scene's earlier ratio). Pass.
- **The exclusions remove 4–17% of the step.** Predicted at least 5% everywhere: fails on the FR3
  with the hand on the table, which saves 4.3%. The FR3's hand–link5 pair is not excluded, and its
  link5 collision hull overlaps the hand at poses where the meshes are apart (#114), so that pair
  still reaches the narrow phase every step. It is also why the FR3 with the hand costs the most.
  Since #114 the FR3's link5 is nine convex pieces and no longer overlaps the hand there; the
  cost of that change is below.

## Collision geometry cost (#114)

Since #114 the FR3 collides as Franka's FR3 collision meshes, one convex hull each except link5
(nine pieces), and both arms' fingers as Franka's four boxes each
([design](design/collision_geometry.md)). The cost was measured on siddh as for #110: 30 paired
rounds over the packaged models before the change (A), full steps of `bench/self_collision.py`'s
workloads, `mj_kinematics` + `mj_collision` at A's recorded positions, and `Pool` latency (32
items, 16 workers). Ratios to A, median [95% bootstrap interval]:

| Scene | A µs/step | step | collision at A's positions | Pool latency |
|---|---|---|---|---|
| FR3 hand floor | 6.10 | 0.997 [0.993, 0.999] | 0.992 [0.991, 0.994] | 0.99 [0.89, 1.02] |
| FR3 hand table | 9.37 | 0.835 [0.832, 0.838] | 0.858 [0.856, 0.860] | — |
| FR3 bare floor | 4.33 | 1.029 [1.025, 1.032] | 1.095 [1.092, 1.097] | 0.97 [0.92, 1.07] |
| FR3 bare table | 5.31 | 1.020 [1.018, 1.022] | 1.005 [1.003, 1.007] | — |
| Panda hand floor | 5.41 | 0.995 [0.993, 0.998] | 0.983 [0.982, 0.985] | 0.97 [0.93, 1.05] |
| Panda hand table | 8.41 | 0.827 [0.825, 0.829] | 0.851 [0.849, 0.854] | — |
| Panda bare floor | 3.06 | 1.001 [0.997, 1.005] | 1.000 [0.998, 1.003] | 0.99 [0.91, 1.02] |
| Panda bare table | 4.24 | 0.999 [0.995, 1.000] | 0.983 [0.983, 0.986] | — |

- **With the hand, both arms are as fast or faster**: the finger boxes are cheaper than the finger
  mesh and pads, by 14–17% on the table, where the fingers are near the surface.
- **The bare FR3 is 2–3% slower per step**: link5's nine pieces cost 9.5% more collision time on
  the floor scene, where no robot geom is near the floor.
- In the floor scenes every trajectory equals A's bitwise. On the table the finger boxes and the
  FR3's meshes change the motion, so there the collision column is the like-for-like measure.
- Data: `results/collision_geometry_siddh.json` (`cost`); method: `bench/collision_geometry.py
  cost`.


## 0.4 against 0.3 (#98)

*History: G1 and G3 timed `core_bench` on the frozen reference's corpus. That bench, the driver
`bench/siddh-release-gate.sh` and the G1–G3 jobs were retired with the frozen reference after
3c17027 ([contract.md](contract.md#retiring-the-frozen-reference-2026-12-29)). Check out 3c17027
to rerun them.*

The release's speed check, run once on siddh by `bench/siddh-release-gate.sh`: main at 1400944
against v0.3.0 (8fa1d30). The protocol and predictions were declared on #98 before the run.
- **Gates.** These cover the work whose models did not change, with this document's rule: upper
  bound at most 1.05, outputs equal.
- **Reported, not gated.** The shipped models, with each change's share. Each is a paired
  comparison by `bench/version_compare.py`.
- Raw data:
  - `results/release_0_4_vs_0_3_siddh.json`: every summary, the provenance and the notes;
  - `results/release_0_4_core_gate_siddh.json` (G1) and `results/release_0_4_wheel_gate_siddh.json` (G3).

| Gate | Work | 0.4 / 0.3 [95% CI] | Verdict |
|---|---|---|---|
| G1 | `core_bench`, reference scene, 30 pairs | 0.9989–1.0020; highest upper bound 1.0048 | pass, outputs equal |
| G2 | `motion_bench` on 0.3's Panda, 20 pairs | pose 0.9943 [0.9933, 0.9958], velocity 0.9942 [0.9905, 0.9976] | pass |
| G3 | `core_bench`, release wheel / source build, 30 pairs | 0.9975–1.0008; highest upper bound 1.0080 | pass, outputs equal |
| G4 | E7 at 1400944 (its own gates) | p99 work 286–317 µs; RTF ≥ 0.99981; success 1.0 | pass, 12 of 12 |

G1 also ran ctest `equivalence`, `alloc` and `branching` at 1400944 first; all passed.

**The shipped models** (`profile_bench`: a press into a table, both arms with the hand, cost per
physics step, 10 rounds). The variants:
- 0.3 on 0.3's models (V03);
- 0.4 on 0.3's models (L);
- 0.4 on 0.4's models with self-collision off (S);
- 0.4 as shipped (N).

| Ratio | Panda | FR3 |
|---|---|---|
| N / V03, total | 0.73–0.77 | 0.78–0.81 |
| L / V03, library on 0.3's models | 0.86–0.93 | 0.86–0.94 |
| S / L, the hand and collision geometry (#112, #114) | 0.80–0.84 | 0.81–0.87 |
| N / S, self-collision (#110) | 1.01–1.03 | 1.03–1.04 |

- **0.4 as shipped is faster in contact than 0.3.** Most of the gain is the finger boxes of
  #114, which agrees with that section's 14–17% on the table. Self-collision costs 1–4%, which
  agrees with #110's.
- **L is not the library's cost alone.** Since #112, `grasp_force` is the total over both fingers
  (0.3: per finger). So with the default 60 N, 0.4 presses 0.3's fingers with half 0.3's force,
  and L's outputs differ from V03's. G2 runs with the same difference, its fingers touching
  nothing. G1 is not affected: `assembly_m1()` keeps 60 N per finger, and its outputs are equal.
- **Free motion on each version's own Panda** (`motion_bench`, 20 pairs): pose 1.011, velocity
  0.982, joint position 1.020.
- **E7 at 0.3** also passes its gates. 0.4's server work median is 1.06× 0.3's on every
  workload: about 15 µs of a 1 ms period. Of that, `Arm.step` takes 10–15 µs more on 0.4's
  shipped models. These are two sequential runs, not interleaved pairs.
- **How the run went.** The driver as run looked for the wheel under a name pattern that did not
  match the release wheel, so it was stopped at that wait. G3 then ran from a continuation, with
  `bench/siddh-wheel-job.sh` unchanged. The committed driver has the pattern corrected. #98 has
  the details.

## The command modes' batch kernels (#100)

#100's qualification, on siddh, against the frozen 0.4.0 baseline. Q2 failed twice at 5 pairs
before it passed at 20; both failures are in the record. The protocol, its amendments
1–6 and the full record, every missed prediction included, are in
[bench/RELEASE_0_5.md](../bench/RELEASE_0_5.md), "#100's combined qualification". Each
amendment was declared before the run it governs.
- Raw data: `results/release_0_5_q100.json` (the full run, 666d66b),
  `results/release_0_5_q100_rerun.json` (amendment 5) and `results/release_0_5_q100_a6.json`
  (amendment 6's Q2, `20261224T233206Z`).

| Gate | Work | Result | Verdict |
|---|---|---|---|
| G1 | Pool and ImpedancePool, native, against 0.4.0, 28 units, 40 pairs | median 1.004; outputs equal | pass |
| G2 | Python's overhead against 0.4.0's, 12 units, 40 pairs | 0.879–1.010 (16-worker ImpedancePool faster: #153) | pass |
| G3 | ctest `alloc`, every kernel, with and without trace; memory per worker | ratios 0.99999993–1.0000092 | pass |
| Q2 | the calling thread's cost per candidate-period, c ≤ 1 ns, every new kernel and ImpedancePool, Python and native, with and without trace, 20 pairs | largest c 0.543 ns (Python), 0.312 ns (native); no 95% interval above 1 ns; the float32 controls fail it at 12.0–27.6 ns | pass |

**Identical work with and without trace** (the acceptance criterion's report):
- **Time.** Q3b gives a median of 1.028 at 1 worker and 1.028 at 16 workers, across 40 units, with outputs equal.
- **Allocation.** Neither path allocates after first use (ctest `alloc`).
- **The calling thread.**
  - Python with trace has a per-call cost of about 0.1 ms once a trace exceeds glibc's 32 MiB mmap threshold, at 51 MB (T = 4000, n = 64). It is recorded in #169.
  - Natively, the traced calling thread grows by about 0.17 ns per candidate-period.

**Other figures:**
- **The batch against a standalone loop** (Q3c): median 1.001, with outputs equal.
- **Python against native** (Q3d): the new bindings' overhead is 1.03–1.11, at or below ImpedancePool's 1.10–1.11.
- **Memory per worker** (Q4): 0.9999–1.0005 of ImpedancePool's 14.9 MB.

## 0.5's final measurements (#101, #102)

One job, `bench/siddh-final-0-5.sh`, runs 0.5's feature-completion measurements on siddh, on the
release candidate's CI wheel. Its header lists the stages, the quiet-host rule, the smoke mode,
the outputs and the exit codes. Only the existing gates have verdicts: #105's G1–G3 (with Q0 and
Q1), run by `bench/siddh-qualify-100.sh` unchanged against the frozen baseline, and #76's
real-time thresholds. Everything else is reported. Results belong to the host that measured them.

```sh
cp bench/siddh-final-0-5.sh runs/<TS>-final-0-5.sh
SMOKE=1 bash runs/<TS>-final-0-5.sh <commit> <wheel> <TS>   # every stage at tiny sizes first
bash runs/<TS>-final-0-5.sh <commit> <wheel> <TS2>
```

The instruments it adds, each also runnable on its own:
- **`bench/mpc_timing.cpp`** (built with the tests, and in `bench/wheel` against a wheel) and
  **`bench/mpc_timing.py`**: the task-independent `Mpc` on the wall clock with #38's sphere
  planner, the reported measures of [async_mpc.md](async_mpc.md#qualification). These are
  prediction, planning and submission latency, deadline slack, tick lateness with overruns, and
  missed decisions by kind, all from the native records. The C++ planner runs at 15, 8 and 1
  workers; the Python planner at 15 workers, alone and with a second Python thread holding the
  GIL. Every case runs pinned and unpinned, with 10 repetitions round-robin in one process per
  language. Each case is reported on its own, never pooled with another. Each file's docstring
  defines its measures.
- **`bench/outcome_cost.py`**, beside `bench/trace_cost.py`: #101's remaining figures
  ([outcomes.md](outcomes.md#performance)). These are bytes per batch by part, never-stop
  callbacks per step and per period, a contact stop's physics steps against the horizon,
  `examples/scoring.py` at 32 × 3500 and 4096 × 20 against the rollout's time, and
  `children=False` at 4096.
- **`bench/sanitize.sh`**: the library, `mpc_checks`, `mpc_handoff`, `mpc_sphere` and
  `mpc_controls` built and run under AddressSanitizer, then ThreadSanitizer, as a job separate
  from timing. It runs on any host with a C++ compiler and the pinned `mujoco` wheel.
