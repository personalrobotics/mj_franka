# 0.5 rollout comparison: protocol (#105)

Fixed on 2026-12-23, before any timing below was run and before #99's refactor. It adds the
rollout work that `docs/benchmark.md`'s gate does not cover: the two batch kernels (`Pool`,
`ImpedancePool`), traces, capture and restore, and the Python path. The existing gates of
`docs/benchmark.md` and #98 still apply as they are.

## Instrument

- `bench/rollout_bench.cpp` (native) and `bench/py_rollout_bench.py` (Python), as committed with
  this file. Both are written against 0.4's public API, which 0.5 keeps (#99's compatibility
  table), so the same source builds against every compared version and the work is identical.
- **Scenes:** the packaged Panda and FR3 with the hand, from `home`.
  - **free:** the robot alone.
  - **contact:** a 5 cm sphere 20 cm ahead of the end effector, which the near candidates hit.
- **A batch:** 32 candidates of 1000 periods of 1 ms. The end effector's target moves 0.30 m along
  +x with a lateral offset from −0.30 to +0.30 m (`bench/impedance_bench.cpp`'s paths).
- **Cases:**
  - `pool-*`: Pool, joint targets per 10 ms tick, taken from each candidate's impedance path;
  - `impedance-*`: ImpedancePool, Cartesian targets per 1 ms period;
  - `-trace`: ImpedancePool with its trace;
  - `capture-*` and `restore-*`: 1000 captures or restores of a Controller checkpoint (`joint`) or
    a CartesianImpedance checkpoint (`torque`), in contact.
- **Recorded per process:**
  - seconds per repetition;
  - physics steps and periods executed;
  - candidates that ended early;
  - setup seconds (separate from timing);
  - peak resident memory;
  - an output digest over each child's world state, each result and the trace.

  The digest leaves out the checkpoint's controller and control blocks, whose layout #99 changes.
  The existing bitwise tests cover those on each build.

## Trials

`bench/rollout_compare.py`:
- **Pairing.** Paired processes alternate AB and BA, and the units rotate within a pair. Each
  process warms up for 3 repetitions and times 10, and its value is its median repetition. The
  host is siddh, quiet, with `taskset -c 0-15`.
- **Intervals.** A percentile bootstrap of the median paired ratio, 10,000 resamples, seed 0.
- **Pair count.** 30 pairs, or more by `docs/benchmark.md`'s A/A rule: N = max(30, ⌈30 (w/0.02)²⌉)
  rounded up to a multiple of 10. Here w is the largest A/A half-width over the gated units.

Units:
- **Native:** every `pool-*` and `impedance-*` case on both robots at 1 and 16 workers, plus the four
  capture and restore cases on the Panda at 1 worker. That is 28 units.
- **Python:** the six `pool-*` and `impedance-*` cases on the Panda at 1 and 16 workers. That is 12
  units, each paired with the same native unit.

## The baseline (now, on v0.4.0)

These run on one host in one job (`bench/siddh-rollout-baseline.sh`), at this commit. Its library
is v0.4.0's.
- **B1, A/A.** The native build against itself. This gives each unit's half-width, the pair count
  for later comparisons, and the reference digests.
- **B2, Python against native.** The released 0.4.0 wheel's Python against `rollout_bench` linked to
  the same wheel's archive (`bench/wheel`), so both sides run the same library objects. The same
  digests are expected.
- **B4, wheel against source (reported).** That wheel-linked native build against the source build,
  on the 28 native units. This is #98's G3 for the rollout kernels.
- **B3, 0.3 against 0.4 (reported).** v0.3.0 against v0.4.0 on the Panda, both on 0.3's packaged
  Panda, where v0.3.0 builds the instrument. Outputs may differ, because #112 changed
  `grasp_force` semantics.
- **Before timing:** ctest `alloc` and `branching` pass on the build.

Predictions for the baseline, declared now:
1. B1: every unit gives one digest in every pair, and A/A half-widths are at most 1%.
2. B2: Python digests equal native on every unit. The Python batch costs at most 1.05× native on
   the 16-worker units and at most 1.02× on the 1-worker units, since one call wraps a whole batch.

## Gates for the 0.5 candidate (later, after #99 and again after #100–#104)

These compare the candidate (B) against this baseline's build (A), with the same instrument and the
same model files.
- **G1, unchanged work.** Every native unit: outputs equal, and the upper bound of the interval at
  most 1.05.
- **G2, Python.** For every Python unit, Python/native on the candidate is at most its value on
  0.4.0 times 1.05. The ratio is formed per build, and the gate is on the paired difference of the
  two ratios.
- **G3, allocation and memory.** ctest `alloc` passes. Memory per worker, (peak at 16 workers −
  peak at 1) / 15, is at most 1.10× 0.4.0's.
- **A failed gate, or any output difference,** is investigated and recorded before tagging. A
  declared intentional change is reported against its own declared tolerance instead (#105's
  "record the disposition of every regression").

## Not covered here

The wall-clock real-time job (#76's protocol, `bench/siddh-mpc-realtime-job.sh`), sanitizers
(#105, run separately from timing), and the #104 consumers, which have their own checks.

## Amendments

1. **2026-12-23, after the smoke run.** The smoke was 1 pair per stage at c6e233d, siddh run
   `20261223T075857Z-smoke`. B2 had paired the wheel's Python against the *source* build's native
   binary. That mixes the binding's cost with any difference between the wheel's library and the
   source build.
   - The smoke's single pair showed Python at 1.05–1.25× native.
   - B2 now pairs against `rollout_bench` linked to the wheel's own archive.
   - The wheel-against-source comparison is reported separately, as B4.
   - The predictions are unchanged.


## Baseline results (2026-12-23)

The baseline is siddh run `20261223T080821Z-i105-baseline`, at instrument commit ae6bb01, on v0.4.0's
library. The log ends `EXIT=0`. Before timing, ctest `alloc` and `branching` passed. The stage
summaries are in `results/release_0_5_baseline.json`. The protocol was not changed after the run.

| Stage | Units | Result |
|---|---|---|
| B1, A/A | 28 | every digest constant; ratios 0.9967–1.0067; largest half-width 2.01% (`capture-joint`), next 0.72% |
| B2, Python/native | 12 | every digest equal to native's; 1.080–1.232 (below) |
| B4, wheel/source (reported) | 28 | outputs equal; every interval within [0.985, 1.015] |
| B3, v0.3.0/0.4 (reported) | 16 | outputs differ (#112's `grasp_force`), as declared; every interval within [0.991, 1.015] |

**Prediction 1 is missed.** The digests are constant, as predicted. One half-width is above 1%:
`capture-joint` at 2.01%, whose interval is [0.961, 1.001]. Every other unit is at or below
0.72%. By the A/A rule, w = 0.0201 gives N = 31, rounded up to **40 pairs** for the gate runs.

**Prediction 2 is missed.** The digests are equal on every unit, as predicted. The cost is not:

| Unit (Panda) | 1 worker | 16 workers |
|---|---|---|
| `pool-free` | 1.088 (+15.0 ms) | 1.080 (+1.0 ms) |
| `pool-contact` | 1.096 (+15.1 ms) | 1.085 (+1.1 ms) |
| `impedance-free` | 1.091 (+15.7 ms) | 1.194 (+2.5 ms) |
| `impedance-contact` | 1.117 (+19.1 ms) | 1.201 (+2.8 ms) |
| `impedance-free-trace` | 1.094 (+17.5 ms) | 1.232 (+3.1 ms) |
| `impedance-contact-trace` | 1.102 (+17.0 ms) | 1.213 (+3.1 ms) |

These are median ratios, with the added time per batch of 32 candidates × 1000 periods in
parentheses. Every interval's half-width is at most 0.5%.
- At 16 workers the added time is 1–3 ms per batch, which is in the range of a per-call cost.
- At 1 worker it is 15–19 ms, about 10% of the physics. A fixed conversion cost does not explain
  that. The work itself runs slower in the Python process, for a reason not yet identified.

Neither miss changes the gates. G2 compares each build's Python/native ratio with 0.4.0's, and
these are 0.4.0's values.

## Gate run for #99 (declared 2026-12-23, before running)

The candidate is PR #151's head, db830e4. The job is `bench/siddh-rollout-candidate.sh`, and
`bench/rollout_gates.py` runs G2 and evaluates G1–G3. The gates and limits above are unchanged.
- **Baseline (A).** The frozen run's own binaries, read and not rebuilt: its native source build,
  its 0.4.0 wheel venv and its wheel-linked native build. Each is checked against the sha256 that
  run logged before it is used.
- **Candidate (B).**
  - Native: db830e4 with the instrument copied in, built with the same flags, MuJoCo and Eigen.
  - Python: #151's CI-built manylinux cp312 wheel, built the same way as the released 0.4.0
    wheel. It is installed with the 0.4.0 venv's other packages pinned to the same versions.
  - G2's native side is the instrument linked to that wheel's archive, as in B2.
- **Pairs.** 40, from the baseline's A/A rule. CPUs 0–15.
- **G2 in practice.** The four arms run in each pair: NA PA NB PB, reversed on odd pairs.
  - The ratios are r_A = PA/NA and r_B = PB/NB.
  - The paired difference is d = r_B − 1.05 r_A, and the gate passes when the upper bound of its
    median's interval is at most 0.
  - r_B / r_A is reported alongside.
- **G3's memory figure in practice.** Memory per worker is formed from each build's median peak
  resident memory over G1's pairs, at 16 and at 1 worker.

**Before running.** The 0.4 instrument builds against db830e4 with only the expected deprecation
warnings. On macOS, the native digests of all 16 cases and the Python digests of two cases equal
v0.4.0's.

Predictions:
1. **G1 passes.** Every output is equal, and every ratio is within about 1%. The kernels' loops
   are unchanged, and the 0.4 forms add one result conversion per candidate.
2. **G2 passes.** r_B / r_A is within [0.98, 1.02] on every unit. The candidate's added Python
   work per call is a few small arrays, a valid mask and the legacy dict. That is microseconds
   against a batch of at least 10 ms.
3. **G3's alloc passes. Its memory figure passes on the 8 ImpedancePool figures.** On the 4 Pool
   figures, the figure (about 170 kB per worker) is at the measurement's resolution. On the frozen
   B1, where both sides were the same binary, it gave A/A ratios of 0.94–1.22, so a Pool unit can
   fail 1.10 without any change. Such a failure is reported as a failure, with that reference,
   and investigated. It is not waived.

## Gate results for #99 (2026-12-23)

The run is siddh `20261223T151808Z-i105-g99`, 40 pairs on CPUs 0–15. Its log ends `EXIT=0`. Every
frozen artifact matched the sha256 the baseline logged. The candidate venv differed from the 0.4.0
venv only in `mj-franka`. `gates.json` and the reported memory analysis are in
`results/release_0_5_g99.json`. The gates and limits were not changed after the run.

| Gate | Units | Result |
|---|---|---|
| G1, unchanged native work | 28 | **passes**: every output equal; ratios 0.972–1.016; largest upper bound 1.019 |
| G2, Python overhead | 12 | **passes**: median r_B / r_A 0.980–1.005; every upper bound of d at most −0.044 |
| G3, alloc | 1 | **passes** (ctest `alloc`, 14.6 s) |
| G3, memory per worker | 12 | **fails** on `pool-free:fr3`, 1.221 against 1.10; the other 11 are 0.914–1.049 |

**G3 fails.** This is the Pool case declared above. The frozen same-binary A/A ratio on this unit
was 1.216. Reported after the run, not as a gate: when the 40 pairs are resampled, the ratio's 95%
interval is [0.90, 1.66]. The other three Pool units' intervals also contain 1.
- A process's peak resident memory ranges over about 2.7 MB from pair to pair. The per-worker
  difference is about 170 kB.
- At 16 workers, the candidate's median peak is 118 kB above the baseline's (0.5%). The ratio comes
  mostly from the candidate's lower 1-worker median (21 292 against 21 728 kB).

The data do not distinguish this failure from noise. The measurement cannot resolve Pool's memory
per worker at the 10% limit. Whether to change the instrument or the gate is a decision for a
later amendment. Nothing here waives this failure.

**Prediction 1 is missed in part.** Every output is equal, and G1 passes. Not every ratio is within
about 1%:
- ImpedancePool at 16 workers is 1.010–1.016 on all 8 units, with intervals above 1.
- Capture is 2.5–2.8% faster on both controls.
- Every other unit is within [0.9981, 1.0055].

**Prediction 2 is missed on one unit, below the range.** The per-pair median of r_B / r_A is within
[0.98, 1.02] on 11 units. On `impedance-contact:panda:16` it is 0.980, with interval [0.974, 0.985]:
the candidate's Python overhead there is lower than 0.4.0's, not higher. The ratio of the two
medians is 0.981.

**Prediction 3 is missed in part.** The alloc check and the 8 ImpedancePool figures pass. One of the
4 Pool figures fails, as allowed for above.
