# Speed regression gate and the frozen baseline

This document fixes how M1 times the controller extraction (#2, #3), the assembly migration
(#4) and, by the same procedure, Push-T (#5). It also records the pre-extraction baseline.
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

An assembly expansion has 18 candidates, the actions of `planner/rim.json`. Push-T's has 25.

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
- the seven nodes of mj_assembly's committed plan (`+y +rx +y fine -z -z -z -z`);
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
