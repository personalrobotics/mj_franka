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

