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

## Speed target

The 1.05 parity gate is a regression floor, not the goal. The extracted core must also meet
these targets on siddh:

| Target | Requirement |
|---|---|
| Controller overhead | Time over the physics floor is **≤ 10%**, on both primary single-worker batches. The pre-extraction code spends about 20% there, mostly in the reflex's load estimate. |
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
