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

## G3 amended: memory measured in bytes (declared 2026-12-23, before running)

Everything above stays as it is: the original G3 protocol, its limit, and #99's failed result. G3
was measured from peak resident memory. On `pool-free:fr3` that measurement gave a same-binary A/A
ratio of 1.216, so it could not resolve a 10% change. This amendment adds a second measurement,
declared before it runs. It is not a re-run of the original, and it does not replace the original
failure.

**Instrument:** `bench/rollout_memory.cpp`. It runs `bench/rollout_bench.cpp`'s scene, parents,
paths and 32-candidate batches, written against 0.4's API so it builds against both releases. On
Linux it replaces glibc's malloc family, which operator new, MuJoCo and every other library go
through. It counts each allocation by its usable size, in these phases of one process:

| Phase | What it holds |
|---|---|
| setup | scene, parents, paths and the caller's buffers: the fixed process overhead |
| build | constructing the kernel with W workers |
| first | the first batch: children reshaped, storage grown on first use |
| steady | 10 more batches |
| destroy | destroying the kernel |

Per phase it records the allocations and frees, the bytes allocated, the change in live bytes, the
high-water mark of live bytes, and the resident set from `/proc/self/statm`.

**Figures.** R(W) is the bytes retained by the rollout: the live change over build, first and steady.
- **Memory per worker** = (R(16) − R(1)) / 15. This is the gated figure.
- **Per candidate** = first(1) / 32. It is an upper bound, since it includes storage a worker grows
  on first use.
- **Steady-state allocations** are the allocations in steady.
- **The fixed overhead** is the setup's live bytes.
- **The transient** is first's high-water mark above its start.

These four are reported, not gated. ctest `alloc` remains G3's allocation gate. Thread stacks and
other mmaps that are not malloc's are not counted. The resident set is reported as a secondary
diagnostic.

**Protocol.**
- **Units:** the 12 of the original G3 (Pool and ImpedancePool, free and contact, with and without
  trace, panda and fr3), at 1 and 16 workers, on CPUs 0–15.
- **Repeats:** 5 processes per build, unit and worker count.
- **Determinism:** R must be identical across a build's 5 processes. If it is not, the median is
  used and the spread is reported.
- **Gate (limit unchanged):** memory per worker, candidate over 0.4.0, at most 1.10 on every unit.

**Controls,** each through the same gate evaluation:
- **Identical build:** 0.4.0 built twice, from the same commit, in two build directories. Every
  unit must pass, with a ratio of exactly 1.
- **A deliberate regression:** #151 patched so that each `Pool::Worker` retains N extra bytes, with
  N = 15% of the largest per-worker figure #151 gives over the 12 units. The patch is a sed in the
  job, logged, never committed. ImpedancePool's workers are Pool workers, so it raises every unit
  by at least 15%. Every unit must fail.
- **Below the limit:** the same patch with N = 5% of the smallest figure. Every unit must pass.

The controls validate the instrument. If the identical-build control does not pass on every unit,
or a regression control is not failed on every unit, the instrument is not used for the
comparison, and that is recorded here.

**Diagnosis of the original variance,** on identical builds, reported, not gated:
- The frozen `rollout_bench` (0.4.0's source build) on `pool-free:fr3`, at 1 and 16 workers, 40
  processes each: peak RSS's spread, default and with `MALLOC_ARENA_MAX=1`.
- `rollout_memory`'s resident set per phase, 5 processes per worker count, to show which phase the
  spread comes from.

**Predictions** (scored, not gated):
1. The identical-build ratios are exactly 1.000, and R is identical across each build's 5
   processes on every unit.
2. The 15% control gives ratios in [1.15, 1.16] and fails every unit. The 5% control gives
   ratios in [1.04, 1.05] and passes every unit.
3. **#151 against 0.4.0:** memory per worker in [0.99, 1.01] on every unit, so the gate passes.
   #99 adds a control block to each worker's checkpoints, which is a few hundred bytes against
   about 15 MB per worker.
4. **The steady phase:** no allocations on the Pool units, on either build. The ImpedancePool
   units may allocate in steady at 16 workers: a worker's first-use storage, in a batch where it
   first gets a candidate. This was seen on a laptop at 7–10 allocations of 48 bytes, the same on
   both builds.
5. **The diagnosis:** most of peak RSS's spread at 16 workers comes from build and first, whose
   pages are touched lazily and per thread. `MALLOC_ARENA_MAX=1` narrows the spread.

**Runs:** `bench/siddh-g3-memory.sh` and `bench/rollout_memory_eval.py` write
`results/release_0_5_g3_memory.json`. Both results go to #105: the identical-build and regression
controls, and #151 against 0.4.0.

## G3 amended, run 1 results (2026-12-24)

siddh run `20261224T032906Z-g3-memory`: tools 2966a39, B = db830e4, A = A2 = 0.4.0's source
commit, 5 processes per build, unit and worker count. The log ends `EXIT=0`. Evaluated by
`bench/rollout_memory_eval.py` into `results/release_0_5_g3_memory_run1.json`.

**Verdict: the controls are invalid under the declared rule, so this run is not used for the
comparison.** The identical-build control was declared to give a ratio of exactly 1 on every unit.
It gave exactly 1 on 7 units and differed by at most 5×10⁻⁷ on the other 5: per worker, A2 − A is
at most 7.5 bytes in magnitude, against about 14.87 MB. The cause is that R itself differs between
processes of one build by one or a few 16-byte chunks. R's spread over a build's 5 processes is
at most 304 bytes (A), 440 (A2), 264 (B), 224 (B15) and 248 (B05). 12–15 of each build's 24 unit
and worker-count cells are not identical.

| Comparison | Ratios | Pass at 1.10 |
|---|---|---|
| Identical build (A2 over A) | 0.99999996–1.0000005 | 12/12, but not exactly 1 on 5 |
| +15% planted (B15 over B) | 1.1500–1.1501 | 0/12, as required |
| +5% planted (B05 over B) | 1.0500 | 12/12, as required |
| #151 over 0.4.0 (B over A) | 1.000000 on every unit; B − A within ±5.4 bytes per worker | 12/12 (not used) |

- **Memory per worker:** 14.867–14.875 MB on both builds.
- **Per candidate:** 1,248–1,378 bytes, an upper bound. Pool's grows by 16 bytes on #151.
- **Fixed overhead (setup):** about 29.6 MB of live bytes.
- **Steady allocations:** 2 on every Pool unit and every free ImpedancePool unit, on both builds
  (0 in the laptop dry run). Where they come from is not traced. ImpedancePool in contact at 16 workers: 4–13, the same range on both builds.
- **Peak RSS, frozen `rollout_bench` on `pool-free:fr3`, 40 processes:** at 1 worker 20.2–23.3 MB
  (default) and 20.2–22.9 MB (`MALLOC_ARENA_MAX=1`); at 16 workers 22.8–25.9 MB and 22.7–24.9 MB.
  `rollout_memory`'s resident set shows the 16-worker growth in build (about 2.76 MB) and first
  (about 0.25 MB), with steady at 0.

**Predictions:**
1. *Missed.* The identical-build ratios are not exactly 1 on 5 units, and R is not identical across
   processes.
2. Held: 1.1500–1.1501 and 1.0500.
3. Held, but the comparison is not used.
4. *Missed in part.* The Pool units allocate 2 times in steady, not 0, the same on both builds.
   ImpedancePool in contact allocates at 16 workers on both, as predicted.
5. Partly held: the spread is in build and first. `MALLOC_ARENA_MAX=1` narrows it only slightly.

**Disclosed:**
- A laptop dry run, macOS (operator new and MuJoCo's allocator hooks), before this run.
- The smoke run `20261224T020609Z-smoke` found the planted regression elided by the compiler.
  2966a39 fixed it before this run.
- An earlier full run, `20261224T021105Z`, was stopped because it overlapped another job on CPUs
  0–15. Its log ends `EXIT=aborted`; it produced no result.

## G3 amendment 2: an identical-build tolerance (declared 2026-12-24, before run 2)

Run 1 above stays as recorded, its exactness prediction missed. This amendment is declared after
run 1 and before run 2, and is disclosed as such: it relaxes the identical-build control, not the
gate.

- **Identical build:** every unit must pass the 1.10 gate, and A2's memory per worker must be
  within **±64 bytes** of A's on every unit. Run 1 showed differences of up to 7.5 bytes per worker,
  from R varying between processes by whole 16-byte chunks. 64 bytes is 4×10⁻⁶ of the figure, far
  below the 10% the gate resolves.
- **Unchanged:** the 1.10 limit, the units, 5 processes per cell, the median, both planted
  regression controls (+15% of the largest per-worker figure must fail every unit; +5% of the
  smallest must pass every unit), and the diagnosis.
- **Reported, not gated:** R's spread over each cell's 5 processes, and its largest value per build.
  The run-1 exactness rule is still evaluated and reported, as `controls_valid_exact`.
- **The 16-byte variation is not traced** unless this control fails.

**Run 2:** the same job script and instrument, at the commit that adds this section, as a new run
on a quiet siddh. Results go to `results/release_0_5_g3_memory.json` and to #105.

**Predictions** (scored, not gated):
1. Identical build: per-worker difference within ±16 bytes on every unit, so within tolerance.
   The exact rule fails again.
2. +15%: ratios in [1.15, 1.16], every unit failing; +5%: [1.04, 1.05], every unit passing.
3. #151 over 0.4.0: [0.99, 1.01] on every unit, so the gate passes.
4. R's spread per cell is at most 512 bytes on every build.

## G3 amended, run 2 results (2026-12-24)

siddh run `20261224T041535Z-g3-memory`: tools 71d1dc0 (amendment 2), B = db830e4, A = A2 = 0.4.0's
source commit, 5 processes per build, unit and worker count; load 1.0–2.6 while measuring. The log
ends `EXIT=0`. Evaluated into `results/release_0_5_g3_memory.json`.

**Verdict: the controls are valid under amendment 2, and G3 amended passes. #151's memory per
worker is 1.000000 of 0.4.0's on every unit (within −9.6 to +6.9 bytes), against the 1.10 limit.**

| Comparison | Ratios | Result |
|---|---|---|
| Identical build (A2 over A) | per worker −8.0 to +6.4 bytes, tolerance ±64 | within tolerance; 12/12 pass the gate. The exact rule of run 1 fails again |
| +15% planted (B15 over B) | 1.1500–1.1501 | 0/12 pass, as required |
| +5% planted (B05 over B) | 1.0500 | 12/12 pass, as required |
| **#151 over 0.4.0 (B over A)** | **0.9999994–1.0000005** | **12/12 pass** |

**Spreads:**
- R over a cell's 5 processes: largest 208 bytes (A), 232 (A2), 208 (B), 304 (B15), 240 (B05).
- 67 of the 120 cells are not identical across processes.
- Peak RSS, frozen `rollout_bench` `pool-free:fr3`, 40 processes: at 1 worker 20.3–22.8 MB
  (default) and 19.7–22.4 MB (`MALLOC_ARENA_MAX=1`); at 16 workers 22.7–25.3 MB and 22.8–25.9 MB.

**The other figures are as in run 1:**
- memory per worker 14.867–14.875 MB;
- per candidate 1,248–1,378 bytes;
- ImpedancePool in contact at 16 workers allocates 6–12 times in steady on 0.4.0 and 7–12 on #151.

**The steady phase's 2 allocations on Pool:** checked once after the run, with B's binary on
`pool-free:fr3` and `pool-contact:fr3`. At 10 and 40 batches and at 1 and 16 workers, the steady
phase makes 2 allocations with no net live bytes. They do not grow with batches, and so not with
periods simulated, and 0.4.0 makes the same 2. They are not a regression and are not traced
further.

**Predictions (amendment 2):**
1. Held: within ±16 bytes, and the exact rule fails.
2. Held.
3. Held.
4. Held: largest spread 304 bytes.

## #100's combined qualification (declared 2026-12-24, before any instrument or run)

This qualifies the four kernels #100 adds, `TorquePool`, `JointImpedancePool`, `MotionPool`
and `CartesianMotionPool` (laws included), and requalifies `Pool` and `ImpedancePool`. It
runs once, on one candidate, before #100 closes: the mode-switch check, the horizon sweep and
the timing, as docs/rollout.md's "Tests and evidence, per mode" requires. The allocation and
bitwise continuation checks of that table still hold as they are. The gates and limits above
(G1 to G3, 1.05 and 1.10) are unchanged.

**The candidate** is #100's final head, make_pool included, built as the gate run for #99 was:
- native from source, with the same flags, MuJoCo and Eigen;
- Python from the CI-built manylinux cp312 wheel, in the 0.4.0 venv's pinned packages.

If #163 or make_pool change in review after the run, the units their diff touches rerun. The rest
stand.

**The modes.** Ten new modes: docs/rollout.md's mode table less `Pool` and `ImpedancePool`.
- `MotionPool`: joint position, joint velocity, and each under the internal Cartesian
  impedance controller;
- `CartesianMotionPool`: pose and twist, and each under the internal controller;
- `TorquePool`;
- `JointImpedancePool`;
- one `MotionPool` with a `JointImpedanceLaw`, and one `CartesianMotionPool` with a
  `CartesianImpedanceLaw` (external torque, #97).

That is 12 counting the four internal-controller variants. Below, the internal-controller
variants are folded into their kernel's units, except in Q1.

### Q1, mode switch (correctness)

`tests/test_batch_kernels.py` gains the "mode switch" section, with a C++ counterpart where the
C++ consumer is built. Both arms run it.
- **Every ordered pair of distinct layouts,** from the 12 modes plus `tick` (Pool) and `torque`
  (ImpedancePool). Take a child of the first mode's batch from a parent in contact, and switch it
  to the second mode as docs/rollout.md's "Switching modes from a child" does.
  - The new parent equals, bitwise, a standalone control of the second mode started from a fresh
    `mjData` given the child's world state.
  - A batch from it equals that control's standalone continuation.
- **No child is accepted as a parent of another layout.** Each such parent is refused before any
  worker is touched.
- Children that are finished and stopped are switched too, where the source mode can reach them.
- **A planted defect must fail:** a switch that keeps the old control's filter state, or skips
  `start()`.
- The report is run twice, and the two copies are compared with `cmp`.

### Q2, the calling thread (horizon sweep)

The instrument is #153's, `bench/pygap` at 407a6a3, extended to every kernel. MuJoCo's timer
callback is left as the `mujoco` package sets it. The calling thread's on-CPU time per call
(schedstat, `thread_run_s`) is the measured quantity. Above one worker the caller only waits
(`src/pool.cpp`), so that time is the call's own work.
- **Points:** for every kernel and mode above, the Panda, free:
  - n = 64, 16 workers, CPUs 0–15;
  - T in {1000, 2000, 4000} periods (Pool: ticks);
  - with and without trace;
  - Python and native.

  At these sizes every 1 ms mode's checks run on the workers (above 2^14 values per worker).
- **Fit:** per kernel, mode, side and trace setting, t = a + c n T over the three T, giving the
  calling thread's cost c per candidate-period.
- **Pairs:** 10, AB/BA alternated as in `sweep.py`. A is native and B is Python, on the
  candidate.
- **Gate (Q2):** c ≤ 1 ns per candidate-period, in Python and native, on every new mode with and
  without trace, and on ImpedancePool.
  - The reference is ImpedancePool's 36 ns on 0.4.0 (#153).
  - What the rule still allows is Python's `valid` mask, one byte per period, about 0.1 ns.
  - Pool is reported, not gated: it checks 7 values per tick on the calling thread by design
    ("The calling thread").
- **Planted control (must fail Q2):** the same Python points with float32 targets. The binding
  converts these on the calling thread (amendment 4 of #100). Predicted c is at least 4 ns for
  `TorquePool` and at least 8 ns for `CartesianMotionPool` pose. If the control does not fail,
  the sweep cannot see the defect it gates, and Q2 is void, not passed.

### Q3, timing

`bench/rollout_bench.cpp` and `bench/py_rollout_bench.py` gain the new modes, each with #105's
batch: 32 candidates × 1000 periods, the same paths, free and contact. The existing cases are
unchanged and give the same digests. Trials are #105's: paired processes, 3 warm-up and 10 timed
repetitions, the median repetition, and a percentile bootstrap of the median paired ratio (10,000
resamples, seed 0), on CPUs 0–15 of a quiet siddh.
- **Q3a, Pool and ImpedancePool against the frozen baseline.** The gate run for #99, repeated on
  this candidate: G1, G2 and G3, 40 pairs, the same frozen A. The G3 memory figure uses the
  amended byte-count instrument (`bench/rollout_memory.cpp`, amendment 2's tolerance), as it
  passed for #99.
- **Q3b, trace against no trace** (reported). Each new mode, on the Panda, free and contact, at 1
  and 16 workers: 40 units, 20 pairs, B = with trace, A = without.
- **Q3c, batch against a standalone loop** (reported). Each new mode, on the Panda, contact, at 1
  worker. A is the native standalone control run per candidate in a loop: restore the parent,
  step the periods, capture the child. B is the native kernel. The digests must be equal. 10
  units, 20 pairs.
- **Q3d, Python against native** (reported). Each new mode, on the Panda, free and contact, at 1
  and 16 workers, paired as G2 is: NA PA NB PB, with A = ImpedancePool's unit of the same scene
  and workers and B = the new mode's. The ratio of ratios, (PB/NB) / (PA/NA), compares each new
  binding's overhead with ImpedancePool's on the same build. #153's `mjcb_time` hook is on both
  sides and cancels.
- **Allocation:** ctest `alloc` passes on the candidate's build, with every kernel with and
  without trace and the fault paths.

### Predictions (scored, not gates)

1. **Q1:** every pair passes and the planted defect fails, on both arms.
2. **Q2:**
   - c ≤ 0.3 ns on every gated series;
   - Pool's c is 2–6 ns (7 values per tick checked serially);
   - the planted control's c is at least 4 ns.
3. **Q3a:** G1, G2 and G3 pass. Every ratio is within [0.98, 1.02], and every output is equal.
   Since #99's gate run, the only changes to these loops are #161's step accounting in
   ImpedancePool (one time comparison per period) and TorqueControl reserving its reason string
   at construction.
4. **Q3b:** the median ratio is in [1.00, 1.03] at 1 worker and [1.00, 1.05] at 16 workers. A
   trace row is 25 doubles per 1 ms step of about 20 µs.
5. **Q3c:** the median ratio is in [0.97, 1.02]. The kernel adds one read-only validation pass
   and reuses its children; the loop allocates nothing either.
6. **Q3d:** the median ratio of ratios is in [0.98, 1.02] on every unit. Every binding follows the
   calling-thread rule and does the same per-call work.

### Running it

One job script, `bench/siddh-qualify-100.sh`, runs Q1, Q2 and Q3 in that order. Its log
`runs/<TS>-qualify-100.log` starts with:
- the candidate's commit and whether its tree is clean;
- the frozen artifacts' sha256 values, each checked;
- the host's load and the package versions.

It ends with `EXIT=`. Results go in `results/release_0_5_q100.json`.
- **Progress:** one line per pair or test section, with the elapsed time, the completed and
  total units, and the latest summary written. Each summary is written atomically when its
  comparison ends, and a partial run is marked incomplete.
- **Stall threshold:** 20 minutes with no new log line. A watcher checks the process, the log's
  age and `EXIT=`, and reports.
- **Smoke run first:** 1 pair per comparison, Q1 once, and one deliberately killed process, to
  exercise the logging, the failure path and the resume. Only then the full run.
- **Expected counts,** asserted by the job:
  - Q2: 10 modes and ImpedancePool and Pool, × 3 T × 2 trace × 2 sides, plus the control, per pair;
  - Q3a: 28 native and 12 Python units, 40 pairs;
  - Q3b: 40 units, 20 pairs;
  - Q3c: 10 units, 20 pairs;
  - Q3d: 40 units, 20 pairs.

A failed gate is reported as a failure, with its data. It is not waived, or rerun with other
settings, without an amendment here declared before the rerun.

### Amendment 1 to #100's qualification (2026-12-24, before any instrument or run)

The reported comparisons are cut to shorten the run, from about 10–11 hours to about 4.5. Nothing
gated changes: Q1, Q2's gate and planted control, and Q3a (G1 to G3, 40 pairs, the frozen A) stay
as declared.
- **Q2:** 5 pairs, not 10. The gate, 1 ns per candidate-period, is far from the 36 ns defect it
  targets, and the calling thread's on-CPU time is a direct measurement.
- **Q3b:** contact only. That is 20 units, 10 pairs.
- **Q3c:** 10 pairs.
- **Q3d:** contact only, 10 pairs. ImpedancePool's reference is shared: in each pair and each
  worker count, ImpedancePool's native and Python processes run once, and every new mode's ratio
  is formed against them. That is 20 units. The pair order rotates the modes and alternates the
  reference's place, first or last.
- **Intervals:** with 10 pairs, a reported interval is about twice as wide as at 40, about ±2%.
  The predictions keep their ranges.
- **Expected counts,** replacing the declared ones for these stages:
  - Q2: 5 pairs;
  - Q3b: 20 units, 10 pairs;
  - Q3c: 10 units, 10 pairs;
  - Q3d: 20 units plus 2 shared reference cells, 10 pairs.

### Amendment 2 to #100's qualification (2026-12-24, before any instrument or run)

It widens the coverage to #100's acceptance list as stated for its close. Nothing declared is
loosened, and MuJoCo stays 3.14.0 with its timer callback as the `mujoco` package sets it.
- **Q0, the correctness suite, from the candidate's wheel on siddh** (new, gated). It runs
  before any timing.
  - **Scope:** `tests/test_batch_kernels.py`, `tests/test_rollout_contract.py` and the example of
    #100's final PR, on both arms. Together they give every mode free and in contact, batch
    against standalone, uninterrupted against restored, siblings A, B, A, permuted candidates,
    1, 4 and 16 workers, second generation, prefix replay, early exit, the fault, the reflex,
    `finish` and the step accounting, refusals, D4 and make_pool.
  - **Native:** ctest on the candidate's build, `alloc` and `batch_kernels` included.
  - Each report is run twice and compared with `cmp`.
  - **Gate:** everything passes and both copies are identical.
- **Q2, short horizons** (reported). It adds T = 10 and 100 at n = 64 and 16 workers. These
  points are not in the fit: #153 found their intervals as wide as [0.91, 1.22], from the pool's
  hand-off latency.
- **Q3b:** free and contact are restored, at 1 and 16 workers. That is 40 units, 10 pairs.
- **Q3c:** both arms, contact, 1 worker. That is 20 units, 10 pairs.
- **Q4, memory per worker of the new kernels** (reported). This is the byte-count instrument of
  G3 amendment 2 (`bench/rollout_memory.cpp`), extended to the ten new modes on the Panda, in
  contact, at 1 and 16 workers. Memory per worker is (R(16) − R(1)) / 15, against ImpedancePool's
  on the same build.
  - **Prediction:** within [0.9, 1.3] of ImpedancePool's. Every kernel's worker holds one
    `mjData` and its control, and the motion kernels' controls are of the same size.
- **Expected counts,** replacing amendment 1's for these stages:
  - Q2: 5 pairs, with points T in {10, 100, 1000, 2000, 4000};
  - Q3b: 40 units, 10 pairs;
  - Q3c: 20 units, 10 pairs;
  - Q4: 10 modes and ImpedancePool, 2 worker counts, 5 repeats.

### Amendment 3 to #100's qualification (2026-12-24, after the instruments were built, before any run)

Building the instruments showed that six declared points could not be run as written. Each is
resolved below, and no gate or limit changes.
1. **"The same paths" for each mode.** #105's paths are Cartesian impedance targets.
   - **The Cartesian modes cannot take them as commands.** Their sin² profile starts with a step
     in acceleration, and every `CartesianMotion` candidate faults within 8 periods
     (`cartesian_motion_generator_joint_velocity_discontinuity`).
   - **So each mode takes what ImpedancePool did along the same path**
     (`bench/q100_modes.hpp`, `.py`):
     - the joint modes take the joints it tracked, or their per-period velocities;
     - the pose modes take the forward kinematics of those joints;
     - twist takes those poses' per-period differences: the translation, and the rotation from
       the skew part of R_k R_(k−1)^T. With translation only, twist faults on the joint velocity
       limit at period 624;
     - `TorquePool` takes the torques `CartesianImpedance` requested.
   - **Outcome:** in free space every candidate completes. In contact, 10 of 32 end early, as in
     ImpedancePool.
   - **Digests:** native and Python are equal for every mode and scene, with and without trace,
     and so are the loop's and the kernel's.
2. **Pool has no trace** (its trace is #101's). Q2 runs Pool without one, so per pair there are
   11 series × 2 trace settings, plus Pool: 23 series.
3. **The measured quantity is the calling thread's on-CPU time,** which #153's instrument
   records as `self_run_s`. The declared `thread_run_s` is its field for the other threads. Q2
   fits `self_run_s` and records both.
4. **The planted control** runs in Python only, since native code takes no float32:
   - modes: `TorquePool` and `CartesianMotionPool` pose, the two with predictions;
   - with and without trace;
   - T in {1000, 2000, 4000}.

   That is 12 processes per pair.
5. **Pool's horizons in Q2** match the other kernels' simulated time, not their period count:
   T in {1, 10, 100, 200, 400} ticks, that is 10 ms to 4 s, as 10 to 4000 periods are. Pool is
   reported, not gated, and its fit uses 100, 200 and 400. Its cost per candidate-period is
   reported per tick, and per 1 ms period (divided by 10).
6. **Python's Q2 timing window** releases the previous repetition's result, with its trace,
   before the probes start, so freeing it is not timed.

### Amendment 4 to #100's qualification (2026-12-24, after the smoke run, before the full run)

The smoke run (siddh `20261224T132902Z`, 1 pair, a shared host, timings not scored) found two
defects in the instruments. Neither touches a gate, a limit or a prediction.
1. **Q2's native series with trace timed the bench's own trace reset.** `gap_bench.cpp` filled the
   whole `n × T × 25` trace with NaN between the calling thread's probes, about 200 bytes per
   candidate-period. This gave c of 7.5–22.6 ns on every native series with trace, against
   −0.94 to 0.76 ns without. The reset now runs before the probes. The wall-clock window was already
   outside it, and the kernel still writes every row, so outputs and digests are unchanged. The
   Python side allocates through the binding and did no such fill.
2. **G3's process count included CMake's `InstallScripts.json`** from the two patched arms' build
   trees: 130 found against 128 expected. The count now excludes build trees.

The smoke's Python Q2 series were −2.2 to 2.1 ns, on one pair under a load of 3–9 from another
job. Values below zero show that pair's noise. They are not scored, and the full run decides them.
The planted float32 control gave 12.5–26.2 ns, so it fails Q2 as it must.

### Amendment 5 to #100's qualification (2026-12-24, during the full run, before the re-run)

**What the full run found.** The full run (siddh `20261224T140417Z`, candidate 666d66b) failed Q2's gate on two Python series with trace:
- `joint_law-trace` at 1.51 ns;
- `joint_position-trace` at 1.46 ns.

Every traced Python series ran above its untraced twin, by about 0.5–0.8 ns per candidate-period. The native traced series stayed near 0.2 ns. The cause is the binding's `valid` mask: it was zeroed, then filled one row at a time, on the calling thread. Q2 had allowed it about 0.1 ns. That estimate was wrong on siddh, although on macOS the mask costs about that.

The fix is #167. It builds each candidate's rows with two `memset`s and leaves every output unchanged. The full run's results are reported as measured, Q2's failures included.

**The re-run.** It runs after the full run ends.
- **Candidate:** `qualify-100` with #167 merged through main, and its CI wheel.
- **Stages:** `ONLY="setup digests q0 q1 q2 q3a_g2"` in `bench/siddh-qualify-100.sh`. Everything else is as declared: points, pairs (Q2: 5; G2: 40), gates and limits.
- **Stages not re-run:** #167 changes only the Python extension's result conversion with trace, so the rest of the full run stands for the merged candidate:
  - G1, G3 and Q3b–Q4 measure native code, or Python without trace (Q3d).
- **Stages re-run:**
  - Q0 and Q1, because the wheel changes;
  - Q2;
  - G2, whose ImpedancePool units with trace go through the changed path.

**Predictions** (scored):
1. Q0 and Q1 pass.
2. Q2 passes: c ≤ 1 ns on every gated series.
   - The median over the 11 series of the traced minus untraced Python c is at most 0.3 ns.
   - The native series repeat the full run's to within 0.5 ns each.
   - The float32 controls fail as before: at least 4 ns for `TorquePool` and 8 ns for `CartesianMotionPool` pose.
3. G2 passes, and every unit's outputs are equal.

**Rules for the result:**
- A gated series that still fails is a missed prediction and a failed Q2. It is reported as such.
- No pairs are added, and no further run happens without a new amendment.
- The Python side's per-point scatter in the full run was about ±0.1–0.2 ms. That puts a failure from noise within reach of a series near the gate, and it would still count as a failure.

### Amendment 6 to #100's qualification (2026-12-24, after the re-run, before its Q2 run)

**What the re-run found.** The re-run (siddh `20261224T171923Z`, candidate ce079f3) passed Q0, Q1 and G2 and failed Q2 on two Python series with trace:
- `joint_impedance-trace` at 1.01 ns;
- `pose-trace` at 1.07 ns.

The two series that failed the full run passed. Three of amendment 5's predictions missed:
- the gate;
- traced minus untraced Python c, with a median of 0.457 ns against at most 0.3;
- the native repeat, with a largest difference of 0.576 ns against at most 0.5.

Both runs and their predictions stand as reported.

**Why more pairs.** The 95% bootstrap intervals on c from both runs' saved process outputs are wide. With the method declared below, the median width over the gated series is:
- Python: 1.84 ns in the full run and 2.74 ns in the re-run;
- native: 0.62 and 0.53 ns.

At 5 pairs the gate cannot resolve its own 1 ns threshold on the Python side. Which series failed changed between runs, which is what noise of that size predicts.

The traced Python series also carry a systematic cost of about 0.46 ns per candidate-period, left after #167. It is recorded as a follow-up performance issue and is not optimized here.

**The Q2 run.**
- **Candidate unchanged:** ce079f3's library, Python package and CI wheel (sha256 c677de84…).
  - The job runs from the `qualify-100` commit that holds this amendment.
  - Its difference from ce079f3 outside `bench/` is empty. The launcher checks this before starting.
- **Stages:** `ONLY="setup digests q2"` (`setup digests q0 q1 q2` after the second correction), `Q2_PAIRS=20` and `Q2_FIT_ONLY=1` in `bench/siddh-qualify-100.sh` (see the correction below).
- **Unchanged from Q2 as declared:** points, workloads, the estimator, the 1 ns gate, which series are gated, and the planted float32 controls with their bounds.
- **What changes:** the number of pairs, from 5 to 20.
- **Added and reported, not gated:**
  - each series' 95% percentile bootstrap interval on c (`sweep.py`: 10,000 resamples of the pair indices, seed 0; one draw serves a series' three horizons, each refit);
  - the gated series whose interval's upper end is above 1 ns.
- **Acceptance statistic:** unchanged. Q2 passes if the point estimate c ≤ 1 ns on every gated series and every control fails.
- **Timing conditions:**
  - the run starts only on a quiet host, with siddh's 1-minute load below 2 for 10 minutes;
  - a smoke run (`SMOKE=1`, the same stages) goes first and must end `EXIT=0`.

**Predictions** (scored by `bench/q100_score.py`):
1. Q2 passes. This is likely, not certain: given the 0.46 ns systematic cost and the noise at 20 pairs, we estimate about a one-in-five chance that some series crosses 1 ns.
2. The median over the 11 series of traced minus untraced Python c is in [0.2, 0.7] ns. The residual persists.
3. The median interval width over the gated series is at most 1.4 ns for Python and at most 0.4 ns for native, about half of what 5 pairs gave.
4. Every native gated c is at most 0.7 ns.
5. The float32 controls fail as before: at least 4 ns for `TorquePool` and at least 8 ns for `CartesianMotionPool` pose.

**Rules for the result:**
- This is the last Q2 run.
- If it passes, Q2 is satisfied, and #100 closes once its other acceptance criteria are met.
- If any gated series is above 1 ns, Q2 fails. The failure is reported, and the next step is discussed. There are no further runs, pairs or threshold changes without that discussion.
- An interval's upper end above 1 ns is reported. It does not fail the gate, and it does not rescue a failing point estimate.

**Correction to amendment 6 (2026-12-24, 22:55 UTC, before the smoke or the run).** Two changes save time. Nothing had been measured: the launcher was still waiting for a quiet host, and it was stopped by hand, its log ending `EXIT=5`.
- **Only the horizons the fits use are run.** These are T in {1000, 2000, 4000} periods, Pool's {100, 200, 400} ticks, and the controls' as before. The 1 ms kernels' T = 10 and 100, and Pool's T = 1 and 10, are dropped.
  - No c, gate or control reads the dropped points. They were descriptive only.
  - They took 5 of the re-run's 23 minutes of Q2.
  - Q2 becomes 81 points and 150 processes a pair: 3,000 processes at 20 pairs.
- **The wait after the smoke** needs the 1-minute load below 2 for 3 minutes, not 10. The smoke is then the only recent load. The wait before the smoke is unchanged.

Everything else in amendment 6 stands, including its predictions and rules.

**Second correction (2026-12-24, 23:10 UTC, after the smoke, before the run).** The smoke `20261224T230740Z-a6smoke` ended `EXIT=2` after 62 s, with nothing timed. The job refuses any timing stage unless Q0 and Q1 passed in the same run, and amendment 6's stages left both out. The stages become `ONLY="setup digests q0 q1 q2"`. Q0 and Q1 run again on the same wheel and gate as declared. The smoke is repeated with these stages before the run. The run's commit also holds the README's list of batch kernels and the two earlier runs' results. The launcher's check that the library is ce079f3's therefore excludes `bench/`, `results/` and `README.md`. The run uses ce079f3's CI wheel, as declared.

## #100's qualification results (2026-12-24)

There were two complete runs on siddh before amendment 6, and amendment 6's Q2 run decided Q2
(below):
- **The full run,** `20261224T140417Z`, candidate 666d66b.
  - Its log ends `EXIT=0`, with every stage complete and every process count exact.
  - The host was quiet throughout: every process was the run's own, except one 21-day-old single-threaded job of another project. That job was also present for the baseline and the #99 gate run. Load was 1.1–3.3 between stages, and up to 9.4 during the run's own 16-worker stages.
- **Amendment 5's re-run,** `20261224T171923Z`, candidate ce079f3 (#167 merged). It ran Q0, Q1, Q2 and G2.
  - Its log ends `EXIT=0`, with every stage it ran complete and every process count exact.
  - Its final collect failed: the status `not run` was written unquoted into `stages.json` (fixed in 7a4c155). Every stage's `.done` checksum verified. The results were collected again into `release_0_5_q100-recollected.json` beside the original, which was left unchanged.

The collected results are:
- the full run's in `results/release_0_5_q100.json`;
- the re-run's in `results/release_0_5_q100_rerun.json`.

`bench/q100_score.py` scores the predictions below from them. `bench/pygap/refit.py` recomputes each Q2 fit and its bootstrap interval (amendment 6) from a run's per-process outputs, and checks the fit against the stored summary.

### Gates

| Gate | Full run (666d66b) | Re-run (ce079f3) |
|---|---|---|
| Q0: correctness from the wheel, twice, `cmp` | pass | pass |
| Q1: mode switch, 164 ordered pairs per arm, Python and C++ | pass | pass |
| Q2: c ≤ 1 ns on every gated series | **fail**: `joint_law-trace` (Python) 1.505 ns, `joint_position-trace` (Python) 1.455 ns | **fail**: `joint_impedance-trace` (Python) 1.011 ns, `pose-trace` (Python) 1.073 ns |
| Q2's planted control must fail | it fails: 13.5–25.9 ns | it fails: 11.8–27.7 ns |
| G1 | pass (28 units, outputs equal) | not re-run |
| G2 | pass (12 units, outputs equal) | pass (12 units, outputs equal; quotients 0.879–1.010) |
| G3: alloc and amended memory | pass (ratios 0.99999993–1.0000092; controls valid) | not re-run |
| Q3c: outputs equal | pass (20 units) | not re-run |

Both Q2 failures are results and stay in this record. Q2's verdict for the merged candidate is amendment 6's run.

### Predictions, scored

Full run:
1. **Q1** (every pair passes, the planted defects fail): **hit**.
2. **Q2:**
   - **c ≤ 0.3 ns on every gated series: miss.** 13 of the 44 gated series are above 0.3 ns:
     - 9 Python series and one native series with trace;
     - three untraced Python series, at 0.32–0.57 ns.

     The Python side's scatter per point is about ±0.1–0.2 ms over a fit span of 192,000 candidate-periods, which is ±0.5–1 ns of slope. The 0.3 ns bound was tighter than this instrument resolves on Python. With trace, Python also carried the mask's systematic 0.5–0.8 ns.
   - **Pool's c in [2, 6] ns per candidate-tick:** native 2.29 ns, **hit**; Python 6.76 ns, **miss**. Pool is reported, not gated.
   - **The control at least 4 ns** (TorquePool) and 8 ns (pose): 13.5, 13.5, 16.0 and 25.9 ns, **hit**.
3. **Q3a:**
   - **G1, G2 and G3 pass, every output equal: hit.**
   - **Every G1 ratio in [0.98, 1.02]: miss** on the fast side. The two capture units are 0.971 (`capture-joint`) and 0.973 (`capture-torque`). Every other unit is in range, and the median is 1.004.
   - **Every G2 quotient in [0.98, 1.02]: miss** on the fast side. ImpedancePool at 16 workers gives 0.880–0.927, because 0.4.0's Python overhead there (r_A 1.19–1.23) falls to 1.08–1.10. This is #153's calling-thread fix. The other eight units are 0.991–1.007.
4. **Q3b:** median ratio 1.028 at 1 worker, in [1.00, 1.03], **hit**; 1.028 at 16 workers, in [1.00, 1.05], **hit**. Units range from 0.960 to 1.059.
5. **Q3c:** median ratio 1.001, in [0.97, 1.02], **hit**. Units range from 0.998 to 1.008, and every output is equal.
6. **Q3d: every unit in [0.98, 1.02]: miss** on the fast side. 14 of 20 units are below 0.98, at 0.936–0.979, and none is above 1.02. The new bindings' Python overhead (r_B 1.03–1.11) is at or below ImpedancePool's (r_A 1.10–1.11). The highest is `torque` at 16 workers: 1.102 against 1.100, a ratio of ratios of 0.997.
7. **Q4:** memory per worker 0.9999–1.0005 of ImpedancePool's 14,872,939 bytes, in [0.9, 1.3], **hit**.

Amendment 5's re-run:
1. **Q0 and Q1 pass: hit.**
2. **Q2 passes: miss**, as in the table.
   - **Median of traced minus untraced Python c ≤ 0.3 ns: miss**, at 0.457 ns over 11 series. The full run gave 0.663.
   - **Native series repeat the full run's within 0.5 ns: miss.** The largest difference is 0.576 ns, on `pose_law-trace`.
   - **The controls fail as before: hit** (11.8–27.7 ns).
3. **G2 passes with every output equal: hit.**

### What the misses change

No gate was relaxed, and no limit or prediction was moved after measuring.

**The Q2 gate failures** have two parts:
- **A systematic traced Python cost.** #167 reduced it by about 0.2 ns, and about 0.46 ns remains.
  - It appears only at T = 4000, where every traced Python point takes 12,501 page faults per call: the 51.2 MB trace, above glibc's 32 MiB mmap threshold.
  - A linear fit reads that per-call step as slope.
  - It is recorded in #169 and is not optimized here.
- **Noise near the gate.** At 5 pairs, the 95% intervals on c from `bench/pygap/refit.py` have median widths of 1.84 ns (full run) and 2.74 ns (re-run) on Python, and 0.62 and 0.53 ns natively. The gate could not resolve its own threshold, so amendment 6 runs Q2 once at 20 pairs.

**The other misses** are predictions that were too pessimistic about the candidate (G1 capture, G2 at 16 workers, Q3d), or too tight for the instrument (Q2's 0.3 ns and the native repeat, Pool's Python c). None touches a gate.

### Amendment 6's Q2 run (2026-12-25)

**The run.** siddh `20261224T233206Z`, with the stages `setup digests q0 q1 q2`.
- **Candidate:** commit 067bece, whose library and wheel are ce079f3's. The wheel's sha256 is c677de84….
- **Points:** 20 pairs, the fit horizons only, 3,000 of 3,000 processes.
- **The log** ends `EXIT=0`, and the results are complete: `results/release_0_5_q100_a6.json`.
- **The host:** load 0.2 before the run, and at most 9.8 during the run's own 16-worker stage. The other project's job had ended before the quiet wait.
- **Before the run:** the smoke `20261224T232049Z-a6smoke` ended `EXIT=0`. An earlier smoke had ended `EXIT=2` (amendment 6's second correction).

**Gates:**
- **Q0:** pass. Its summary is byte-identical to the re-run's (sha256 501cb2a5…), as expected on the same wheel.
- **Q1:** pass.
- **Q2: pass.**
  - Every gated series has c ≤ 1 ns. The largest is 0.543 ns, `joint_position` in Python. The largest native c is 0.312 ns.
  - No gated series' 95% interval reaches above 1 ns.
  - The float32 controls fail it, as they must, at 12.0–27.6 ns.

Q2 is satisfied for the merged candidate. The two earlier failures stay in this record.

**Predictions, scored:**
1. **Q2 passes: hit.**
2. **Median of traced minus untraced Python c in [0.2, 0.7] ns: miss,** at 0.196 ns over 11 series. The traced excess is smaller at 20 pairs than the 5-pair runs suggested, at 0.663 and 0.457 ns. Natively, traced minus untraced is about 0.2–0.3 ns on every series, which is the native trace's own cost on the calling thread.
3. **Median interval width:** Python 1.10 ns, against at most 1.4, **hit**; native 0.13 ns, against at most 0.4, **hit**.
4. **Every native gated c ≤ 0.7 ns: hit** (at most 0.312 ns).
5. **The controls fail as before: hit.**

**What the miss changes:** nothing about a gate. The prediction assumed the 5-pair runs' traced excess. At 20 pairs that excess is near the floor of what the run resolves. #169 keeps the T = 4000 page-fault step, which is measured directly and does not depend on this fit.

## Re-frozen on MuJoCo 4.2.0 (#158 step 1; declared 2026-12-29, before running)

#158 moves mj_franka to MuJoCo 4.2.0. The baseline above is 0.4.0's library on 3.14.0, so a later
candidate on 4.2.0 compared against it would measure the engine as well as the candidate. This
re-freeze gives the next release's gates a baseline on the same engine. The 3.14.0 baseline and
its results above stay as they are, the record for 0.5.0.

- **What it is.** `bench/siddh-rollout-baseline-42.sh`, on siddh, at the commit that adds it: the
  branch `mujoco-4.2`, 0.5.0's library on MuJoCo 4.2.0. Same instrument, units, scenes, pairing,
  statistics, rounds, pinning (`taskset -c 0-15`), outputs and 30 pairs as the 3.14.0 baseline:
  - **B1, A/A:** the source build against itself, the 28 native units.
  - **B2, Python against native:** the wheel's Python against `rollout_bench` linked to the same
    wheel's archive (`bench/wheel`), the 12 Python units.
  - **B4, wheel against source (reported):** the 28 native units.
- **The wheel.** `mj_franka-0.5.0-cp312-cp312-manylinux_2_27_x86_64.manylinux_2_28_x86_64.whl`,
  built by the release workflow from 5fa7065 (run 52259539659), sha256
  `baad9327b049df11306300121d75f996a9753be2115c5ad01a8181f42646cfaa`, requiring
  `mujoco==4.2.0`. The commit that adds the job changes only `bench/` and this file, so its
  Python sources, headers and models equal the wheel's; the job checks that before timing.
- **Engine and numpy.** The source build takes MuJoCo from a fresh venv with `mujoco==4.2.0` and
  `numpy==2.5.5`, the 3.14.0 baseline's numpy (its `py040-freeze.txt`). The wheel's venv pins the
  same numpy. Both venvs must report mujoco 4.2.0, and both freezes are saved with the run.
- **Dropped stages.**
  - ctest `alloc` and `branching`: they load `reference/`'s assembly scene, exported by 3.14.0,
    which 4.2.0 cannot load. They run again once #158 step 2 re-exports it.
  - B3, v0.3.0 against 0.4: v0.3.0 is pinned to MuJoCo 3.14.0 and does not build on 4.2.0.
- **Not read.** Nothing in the job reads `.cache/mj_assembly` or `reference/`.

### Results (2026-12-29)

The re-freeze is siddh run `20261229T061617Z-i105-baseline-42`, by `bench/siddh-rollout-baseline-42.sh`
at commit 8d8dbfc. The log ends `EXIT=0`. Before timing, the job found the wheel's 168 Python
sources, headers and models equal to the commit's. The wheel's sha256 is
`baad9327b049df11306300121d75f996a9753be2115c5ad01a8181f42646cfaa`. Both venvs' freezes report
`mujoco==4.2.0` and `numpy==2.5.5`. The load average was 0.43 at the start and 1.1–4.0 during the
pairs. The stage summaries are in `results/release_0_5_baseline_mujoco42.json`. The protocol was not
changed after the run.

| Stage | Units | Result |
|---|---|---|
| B1, A/A | 28 | every digest constant; ratios 0.9849–1.0047; largest half-width 1.94% (`restore-joint`), next 1.85% (`pool-contact`, Panda, 16 workers) |
| B2, Python/native | 12 | every digest equal to native's; 1.145–1.199 (below) |
| B4, wheel/source (reported) | 28 | outputs equal; ratios 0.9958–1.0171; every interval within [0.974, 1.029] |

**The pair count.** The largest A/A half-width is w = 0.0194, which gives N = 29 by the A/A rule,
rounded up to **30 pairs** for gate runs against this baseline.

**B2, Python against native, on 4.2.0:**

| Unit (Panda) | 1 worker | 16 workers |
|---|---|---|
| `pool-free` | 1.199 (+24.5 ms) | 1.145 (+1.3 ms) |
| `pool-contact` | 1.186 (+21.1 ms) | 1.154 (+1.6 ms) |
| `impedance-free` | 1.181 (+24.0 ms) | 1.192 (+1.9 ms) |
| `impedance-contact` | 1.163 (+20.3 ms) | 1.198 (+2.1 ms) |
| `impedance-free-trace` | 1.179 (+24.4 ms) | 1.186 (+1.9 ms) |
| `impedance-contact-trace` | 1.164 (+21.3 ms) | 1.190 (+2.0 ms) |

These are median ratios, with the added time per batch of 32 candidates × 1000 periods in
parentheses. The half-widths are at most 0.52% at 1 worker and at most 1.42% at 16 workers.
At 1 worker, the ratios and the added time are higher than on 3.14.0 (1.088–1.117,
+15.0–19.1 ms). This is tracked separately; it does not change this baseline.

**B4.** Four intervals exclude 1, all within the range above: `impedance-contact-trace` on the Panda
and `impedance-free` and `impedance-contact` on the FR3, at 16 workers (upper bounds 1.017–1.028), and
`impedance-free-trace` on the FR3 at 1 worker ([0.9925, 0.9988]).

**Real-time qualification on the same wheel:** passed, siddh run `20261229T060932Z-mpc-realtime`
(`bench/siddh-mpc-realtime-job.sh`, mujoco 4.2.0), 0 failed checks; `report.json` sha256
`8d22eece6202e4224d1a2aaa69b805ea08245c4e83b777d1fcbce59f3bb72d78`.

### Python's added time on 4.2.0 (#210, 2026-12-31)

**Result: an engine cost.** The B2 rise at 1 worker is `mjcb_time`, the hook `import mujoco` sets
(#153), called more often per step by libmujoco 4.2.0. Nothing in mj_franka's Python path grew.

- **Calls per step** (`bench/pygap/i210/hook_count.py`, `hook_callers.py`; exact counts, not
  timings). One `mj_step` on the Panda scene calls the hook 38 times on 4.2.0 and 32 times on
  3.14.0 (`mj_forward`: 34 against 28). The extra calls are in `mj_fwdPosition` and in internal
  stages of `mj_forward` and `mj_step`. In one batch (`hook_count_wrap.py`), the 4.2.0/3.14.0 call
  ratio is 1.187 for every unit: for example `impedance-free`, 1,217,334 against 1,025,072.
- **The hook is the same code.** `mujoco/_callbacks`'s hook is byte-identical at the same offset in
  both packages, a steady-clock read (`hook_where.py`, `objdump`).
- **Paired, one session** (siddh `20261231T005020Z-i210`, `bench/pygap/i210/siddh-i210.sh` at
  6899b61; CPUs 0–15; 20 pairs, or 10 for EM and numpy; every comparison's outputs equal). Arms:
  N is native on the wheel's archive. P is the released Python path. PN is P with the hook cleared
  (#153's `gap_notime.py`). EM is native in a process that has imported numpy and mujoco. These are
  the 1-worker ranges over the 6 Panda units:

  | | 4.2.0 | 3.14.0 |
  |---|---|---|
  | P against N | 1.163–1.199, +20.5–24.2 ms | 1.096–1.109, +15.2–18.2 ms |
  | PN against N | 1.008–1.020, +1.0–2.4 ms | 0.990–1.024, −1.6–+5.2 ms |
  | EM against N | 1.157–1.189, +19.6–23.7 ms | 1.088–1.101, +15.5–17.3 ms |
  | hook, P − PN | 19.3–22.4 ms | 12.8–19.3 ms |
  | hook per call | 9.1–9.2 ns (Pool), 17.9–18.2 ns (ImpedancePool) | 8.3–8.4, 14.2–18.9 ns |

  - P against N reproduces the re-freeze's B2 (1.163–1.199).
  - Without Python in the rollout, EM shows the same rise, so neither nanobind, numpy, `mjData`
    copies nor allocations cause it.
  - With the hook cleared, Python is within 2% of native on both engines.
  - The hook's cost per call is unchanged. It costs more per batch because there are 19% more
    calls, and as a ratio because native is 27% faster on 4.2.0.
- **numpy 2.6.0 against 2.5.5** (P26 against P, 4.2.0): 0.993–1.002 at 1 worker and 0.987–1.004
  at 16 workers. No effect.
- **At 16 workers** with the hook cleared, Pool is 0.977–1.011 of native and ImpedancePool
  1.038–1.058 (+0.36–0.62 ms). The rest is #153's serial preparation, which is smaller than on
  3.14.0 (1.101–1.152).

**Not changed.** The hook stays as the `mujoco` package sets it (`bench/impedance_prep.md`). It is
a process-wide global that other code in the same process may rely on to fill `mjData.timer`.
