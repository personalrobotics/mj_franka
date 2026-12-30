# ImpedancePool's calling thread (#153)

#153 found that `ImpedancePool.rollout` in Python does per-period work on the calling thread before
the parallel batch starts:
- it copies every target to column-major;
- it zero-fills the trace, then fills it with NaN;
- from #99, the native kernel checks every target value for finiteness.

On 0.4.0 the binding's share was about 36 ns per candidate-period: 0.58 ms for 16 × 1000 and 2.29
ms for 64 × 1000, about 8% of a batch at 16 workers. The change on this branch follows the rule in
[docs/rollout.md](../docs/rollout.md) ("The calling thread"):
- The binding passes NumPy's row-major 4 × 4 targets in place, through an internal entry point
  (`src/impedance_batch.hpp`). Each worker transposes a period's 16 values as it runs it. The
  public C++ form, column-major, is unchanged.
- The finiteness checks run on the workers above a per-worker size, in a read-only pass before any
  worker state is touched. `Pool::each` rethrows the lowest failing candidate's error, so the
  message is the serial loop's.
- The trace is allocated uninitialized. Each worker writes NaN on its candidate's rows past its
  end, as the binding's fill did.

Everything below was declared before the calibration and the comparison ran. Nothing is changed
after a run without an amendment here that says so.

## Calibration: the parallel-check threshold

`bench/impedance_prep.cpp` (`build/tests/impedance_prep`) measures two things on the host:
- one `Pool::each` hand-off of empty items;
- the serial check's cost per value.

Their break-even per worker is `handoff / (check × (workers − 1))`. It is run on siddh at 2, 4, 8, 16
and 32 workers, pinned to CPUs 0–15 (0–31 for 32), before the comparison.

**The rule:** `kParallelCheckValuesPerWorker` is the smallest power of two at or above the largest
of the five per-worker break-evens. The branch starts at 2^14, from a local run on a laptop: 11k at
4 workers, 10k at 8. If siddh's rule gives another value, it is changed in a commit before the
comparison. The comparison runs only at that commit.

### Amendment before the comparison (2026-12-23)

- **The calibration run** (`20261223T232359Z`) gave a largest per-worker break-even of 16,295, at
  2 workers. The rule gives 2^14, the constant as committed, so nothing changed.
- **The one-pair smoke run of the full job** (`20261223T232529Z-smoke`) repeated the calibration
  and gave 16,540, also at 2 workers. By the rule, that would be 2^15.

The break-even therefore sits at the boundary between two powers of two. Either choice moves the
threshold only for batches between 2^14 and 2^15 values per worker, by less than one hand-off: 32
µs at 16 workers.

The constant stays 2^14, as the calibration run set it. The full run's calibration stage is
reported, including its `constant_is_rule`, but nothing is changed from it.

## Correctness checks (pass/fail)

The arms are A = #151 at `db830e4` and B = this branch's head. Both are built on siddh the same
way:
- a native Release build with #105's frozen instrument copied in;
- a wheel built from source into a venv whose other packages are pinned to the frozen 0.4.0 venv's.

| Check | Pass when |
|---|---|
| ctest (equivalence, alloc, branching, hardware) on B, against the frozen reference (retired after 3c17027) | 4 of 4 pass |
| `tests/test_rollout_contract.py`, `examples/branch_again.py`, `tests/test_impedance_native.py` | each passes on A and B; each B report is byte-identical to A's, and to B's own rerun |
| A large batch's refusal (16 × 4096, two nonfinite items, checked on the workers) | names the lower item and its period, then the next valid batch equals a fresh pool's (in the contract test) |
| Every compared unit and sweep point | A's and B's output digests are equal |

`tests/test_rollout_contract.py` with B's large-batch case is run on A too. A passes it with its
serial loop, so the message is unchanged.

## Performance

The instruments are frozen elsewhere, and none is changed here:
- `bench/rollout_compare.py`, `bench/py_rollout_bench.py` and `bench/rollout_bench.cpp` from #105's
  baseline run, sha256-verified against its log. 32 candidates × 1000 periods, paired AB/BA, 3
  warmup and 10 timed reps, median rep, bootstrap of the median ratio, 10,000 resamples, seed 0.
- `bench/pygap/` at `407a6a3` (#153's study): `sweep.py`, `gap_bench.cpp`, `gap_bench.py`, and
  `gap_notime.py`, which clears `mjcb_time`. `gap_notime.py` is a diagnostic control only. Nothing
  in mj_franka clears the callback.

Each comparison is a ratio, B/A, on CPUs 0–15 of a quiet siddh:

| Name | A | B | Units or points | Pairs |
|---|---|---|---|---|
| Python | A's wheel | B's wheel | ImpedancePool's 4 cases × panda, fr3 × 1, 16 workers; Pool free and contact × panda × 1, 16 | 40 |
| Native | A's build | B's build | the same 20 | 40 |
| Residual | B's build | B's wheel, hook cleared | ImpedancePool's 4 cases × panda × 1, 16 | 20 |
| Residual, before | A's build | A's wheel, hook cleared | the same 8 | 20 |
| Sweep | A's wheel | B's wheel | `impedance:free:n:T:w` for (n, T) in (1, 10), (16, 10), (16, 100), (64, 100), (16, 1000), (64, 1000), at w = 16; (16, 10) and (64, 1000) at w = 1 | 20 |

### Gates (pass/fail)

- **No regression.** In Python and native, every unit's upper bound is at most 1.01. The sweep is
  not gated: its small points last tens of µs, and in #153's study their intervals were as wide as
  [0.91, 1.22].
- **The improvement.** In Python, every ImpedancePool unit at 16 workers has an upper bound below
  0.97.
- **The residual removed.** With the hook cleared, every ImpedancePool unit at 16 workers has B's
  Python over B's native, upper bound, at most 1.03. On 0.4.0 it was 1.104–1.162.

A failed gate is reported as a failure, with its data. It is not waived or re-run with other
settings.

### Predictions (scored, not gates)

1. **Python, ImpedancePool, 16 workers:** median B/A in [0.90, 0.95] without trace, and in
   [0.86, 0.93] with trace.
2. **Python, ImpedancePool at 1 worker, and Pool:** in [0.99, 1.005].
3. **Native, ImpedancePool, 16 workers:** median B/A in [0.980, 1.000]. #151's serial check,
   +1.0–1.6% on G1, moves to the workers. **Native at 1 worker, and Pool:** in [0.995, 1.005].
4. **Residual, B, hook cleared:** Python/native in [0.98, 1.03] at 16 workers, and in [0.98, 1.02]
   at 1 worker. **Before, A:** in [1.08, 1.18] at 16 workers.
5. **Sweep:** at (64, 1000, 16), A − B is at least 1.5 ms. At (1, 10), (16, 10) and (16, 100) at 16
   workers, the median B/A is in [0.98, 1.02].

## Reproduce

On siddh, in tmux:

```
bash runs/<TS>-impedance-prep.sh <B commit> <TS>
```

Its log is `runs/<TS>-impedance-prep.log` and ends `EXIT=`. Its outputs are under
`runs/<TS>-impedance-prep/`, with one `summary.json` per comparison and `checks.json` with the gates.
The job was `bench/siddh-impedance-prep.sh`, removed with the frozen reference's jobs; it is last
in 3c17027.

## Results (2026-12-23)

The run is siddh `20261223T233212Z-impedance-prep`, with B at `9d271e3` and A at `db830e4`. Its log
ends `EXIT=0`. `results/impedance_prep_siddh.json` holds `checks.json`, the calibration and every
summary. Nothing was changed after the run.

**Correctness passes:**
- ctest passes 4 of 4.
- The contract, branch-again and native impedance reports are byte-identical on A, on B and on B's
  rerun.
- The large batch's refusal names item 3 at period 4095 on both arms.
- Every unit's and sweep point's output digests are equal.

| Gate | Result |
|---|---|
| No regression (Python and native, 40 units) | **passes**: worst upper bound 1.0053 |
| The improvement (Python, ImpedancePool at 16 workers, 8 units) | **passes**: worst upper bound 0.9610 |
| The residual removed (B, hook cleared, 16 workers, 4 units) | **passes**: worst upper bound 1.0187 |
| Outputs equal | **passes** |

| Comparison | Median B/A |
|---|---|
| Python, ImpedancePool, 16 workers, no trace | 0.900–0.955 |
| Python, ImpedancePool, 16 workers, trace | 0.889–0.921 |
| Python, ImpedancePool at 1 worker, and Pool | 0.995–1.004 |
| Native, ImpedancePool, 16 workers | 0.991–0.997 |
| Native, 1 worker, and Pool | 0.997–1.002 |
| Residual, B, hook cleared: Python/native at 16 workers, and at 1 | 0.996–1.013; 0.995–1.014 |
| Residual, A (#151), hook cleared, 16 workers | 1.103–1.144 |
| Sweep, 64 × 1000 at 16 workers | 0.934, A − B = 2.05 ms |
| Sweep, 64 × 1000 at 1 worker | 0.996, A − B = 1.40 ms |

**Predictions:**
1. **Missed in part.** With trace, 0.889–0.921, inside [0.86, 0.93]. Without trace, 0.900–0.955:
   both ends fall just outside [0.90, 0.95], at 0.8999 (panda free) and 0.9549 (fr3 contact).
2. **Held:** 0.995–1.004.
3. **Held:** 0.991–0.997 at 16 workers; 0.997–1.002 at 1 worker and for Pool.
4. **Held,** on all three ranges.
5. **Missed in part.**
   - At 64 × 1000, A − B is 2.05 ms (at least 1.5 was predicted).
   - Of the small points at 16 workers, (16, 10) is 0.984 and (16, 100) is 1.011. (1, 10) is 1.72
     [1.34, 3.89], +233 µs, outside [0.98, 1.02].

   Every repetition at (1, 10) is in one of three modes, about 110, 550 or 960 µs, on both arms.
   - The fast mode is the same: median 110.7 µs on A, 110.1 on B.
   - The slow fraction is 0.45 on A and 0.575 on B. At (16, 10) it goes the other way, 0.31 and
     0.175.

   A batch this small takes the serial checks on both arms (160 values). The miss is the pool's
   hand-off latency between batches, present on both arms, not the change. That latency is outside
   #153 and is reported here, not investigated.

**The calibration,** repeated in this run, gave 16,562 at 2 workers. By the rule that would be
2^15. Per the amendment above, it is reported, and the constant stays 2^14.

| Workers | One hand-off | Break-even per worker, values |
|---|---|---|
| 2 | 6.9 µs | 16,562 |
| 4 | 11.9 µs | 9,483 |
| 8 | 14.2 µs | 4,870 |
| 16 | 32.8 µs | 5,232 |
| 32 | 68.0 µs | 5,250 |

The check costs 0.42 ns per value.

**What remains of #153's gap** is the `mjcb_time` hook. It is left as the `mujoco` package sets it.
On B, with the hook cleared, Python is within 1.4% of native on every ImpedancePool unit.
