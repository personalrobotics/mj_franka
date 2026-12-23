# The Python/native rollout gap on 0.4.0

#105's baseline found the 0.4.0 wheel's Python rollouts at 1.08–1.12× native with 1 worker,
which is 15–19 ms per batch, and at 1.08–1.23× native with 16 workers, which is 1–3 ms. Both
sides ran the wheel's own library objects, and the outputs were equal (`bench/RELEASE_0_5.md`).
This folder is the diagnostic study of that gap. It is not a gate and changes no library code.

| Piece | What it isolates |
|---|---|
| `gap_bench.cpp`, `gap_bench.py` | The frozen instrument's work, with the candidate count n and the horizon T as arguments. Per repetition it records the on-CPU and run-queue time (schedstat) of the calling thread and of the other threads, minor faults, context switches, and the threads' CPUs and average frequency. Per process it records affinity, thread count, MXCSR, whether `mjcb_time` is set, and the mapped libraries. |
| `patch_binding.py` | Timers inside v0.4.0's `Pool.rollout` and `ImpedancePool.rollout`: argument conversion and dispatch, the body's checks and conversions, the native rollout, the result's construction, and the return. |
| `embed_bench` | `bench/rollout_bench.cpp` unchanged, in an executable that first starts an interpreter and imports numpy, mujoco and mj_franka, in steps. |
| `libgap_frozen.so`, `dl_bench`, `py_dl.py` | The same instrument as a shared object, run by a C program or from a Python process. This is shared-object linkage with and without Python. |
| `gap_notime.py` | A diagnostic control, not a fix. It clears libmujoco's global `mjcb_time` hook after `import mujoco`, then runs a script or, embedded, leaves the hook clear for the instrument. |
| `sweep.py` | Paired native and Python runs over n × T, fit to t = a + b n + c n T, so the extra time divides into fixed, per-candidate and per-period terms. |
| `siddh-pygap.sh` | The whole study on siddh, after #105's frozen baseline run, whose artifacts it reads and never writes. |

Reproduce on siddh (logs end `EXIT=`):

```
cp bench/pygap/siddh-pygap.sh runs/<TS>-pygap.sh
bash runs/<TS>-pygap.sh <this commit> <v0.4.0 commit> 20261223T080821Z <TS>
```

Each comparison writes `summary.json` under `runs/<TS>-pygap/`. Every process's JSON line is kept
beside it.

## Declared before the full run (2026-12-23)

A 1-pair smoke run of this study (siddh `20261223T165244Z-smoke-pygap`) and single-trial probes
(`20261223T170244Z-pygap-probe`) pointed to one cause.
- The unchanged native instrument is about 10% slower in a process that has imported `mujoco`.
  This holds when that process is an embedded interpreter, and when it is a Python process that
  loads the instrument with ctypes. With the interpreter started but nothing imported, it is
  within 1%.
- It is not the libraries that the import maps. Preloading MuJoCo's plugins, GLFW or OpenBLAS
  into the native instrument changes nothing. Fixing glibc's mmap threshold doesn't either.
- Importing any one of mujoco's extension modules is enough. All of them load `_callbacks`, which
  sets libmujoco's global `mjcb_time` hook. Every `mj_step` then times its stages through the
  hook. `mujoco.get_mjcb_time()` returns `None`, and `mujoco.set_mjcb_time(None)` leaves the hook
  set.
- Clearing the C global after the import brings the embedded instrument back to native speed.
  The outputs are unchanged.
- In the binding, nearly all the extra time is inside the native rollout. Result construction is
  a few µs.
- `mj_franka/__init__.py` imports `mujoco`, so every 0.4.0 Python process has the hook set.

Predictions for this run:
1. **Factorial.**
   - `embed-mujoco`, `embed-all` and `pydl-all` are 1.08–1.12 against native on all 4 units.
   - `py040` is 1.08–1.12 too, except ImpedancePool at 16 workers, which is higher (1.19–1.23 in
     #105).
   - `embed-init`, `pydl-bare`, `dl` and `embed-mujoco-notime` are within 1.02.
2. **Released Python path with the hook cleared (`py040-notime`).**
   - At 1 worker, all 6 units are within 1.02 of native.
   - Against the released path (`py040`), it is 0.88–0.93 on every unit. The workers step the
     physics too, so the hook costs them the same share.
   - At 16 workers it stays above 1.02 of native on the ImpedancePool units. What is left is a
     fixed and per-candidate cost of about 1 ms per batch, so it is not predicted to vanish.
3. **Sweep.** With the hook cleared, the per-period coefficient c is within 2% of native's for
   both kernels. With the hook set, c is 8–12% above native's.

## Results (2026-12-23)

The run is siddh `20261223T172108Z-pygap`, at commit 62a60fa on v0.4.0's library. It uses 10 pairs
for the factorial and the control, and 5 for the sweeps, on CPUs 0–15. The log ends `EXIT=0`, and
every comparison's outputs are equal. The summaries are in `results/pygap_siddh.json`.

**There are two separate costs.**

**1. `mjcb_time` set by `import mujoco`: about 9% of every physics step, at any worker count.**

| Process (factorial, against native) | 1 worker | 16 workers |
|---|---|---|
| interpreter started, or C loader, or bare Python | 0.997–1.015 | 0.987–1.009 |
| `import numpy` | 1.007–1.009 | 0.994–1.003 |
| `import mujoco` (embedded, or from Python with ctypes) | 1.092–1.100 | 1.081–1.093 |
| the same, with the hook cleared | 1.005–1.007 | 0.997–1.006 |
| the released Python path (`py040`) | 1.101–1.108 | 1.085 (Pool), 1.183 (ImpedancePool) |
| the timed source build against the same build untimed | 1.005–1.010 | 1.002–1.003 |

- **On #105's 12 Python units,** clearing the hook in the released Python path (`py040-notime`)
  brings it to 0.991–1.014 of native at 1 worker, and to 1.001–1.004 for Pool at 16 workers.
- **Against the released path,** clearing it saves 15–17 ms of the 157–181 ms batch at 1 worker
  (0.906–0.926), and about 1.1 ms of the 12.7–13.5 ms batch for Pool at 16 workers.
- **In the sweep,** the per-period coefficient c (µs per candidate-period) is:

  | Kernel | native | hook set | hook cleared |
  |---|---|---|---|
  | Pool | 4.82 | 5.28 (1.094) | 4.80 (0.994) |
  | ImpedancePool | 5.55 | 6.06 (1.092) | 5.58 (1.000) |

- **The probes find no other difference.**
  - At 1 worker the calling thread runs the work. Its CPU time rises by the same share, at the
    same average frequency (about 5.14 GHz).
  - At 16 workers the workers' CPU time rises, again at the same frequency (about 4.77 GHz).
  - Neither side shows run-queue waiting.
  - The affinity and MXCSR are the same on both sides.

**2. ImpedancePool's serial preparation in the binding: 1.4–2.3 ms per batch at 16 workers.**
- With the hook cleared, ImpedancePool at 16 workers is still 1.104–1.162 of native: +1.4 ms per
  batch without the trace and +2.1–2.3 ms with it. At 1 worker the same cost is 0.3–2.4 ms
  against batches of 165–183 ms.
- The binding's timers put it in the body's checks and conversions, before the GIL-free rollout.
  That step is 0.58 ms for 16 × 1000 and 2.29 ms for 64 × 1000, about 36 ns per candidate-period,
  and it runs on the calling thread.
  - The binding copies the targets to column-major order, and allocates and NaN-fills the trace.
  - Pool's step is 1–2 µs.
- Parallel physics does not hide a serial cost, so at 16 workers it is about 8% of a batch, and at
  1 worker about 0.2%.

**Smaller items.**
- **Fixed cost.** A call costs about 18–20 µs from Python against 2–4 µs natively (the sweep's a),
  for both kernels. That is 1.2–1.4× a 1 × 10 batch and immaterial at #105's sizes.
- **Per-candidate cost.** The per-candidate term b fits lower on the Python side once the hook is
  cleared (10.8 against 12.8 µs for Pool). The 1-worker fit's largest residual is 14% for Pool, so
  b is not resolved well enough to read a difference.
- **Linkage.**
  - The wheel's extension and archive were built by the same compiler (GCC 14.2.1, manylinux).
  - The extension built from source on siddh (GCC 13.3) has the same gap (`pysrc` 1.094–1.175).
  - The shared-object controls (`dl`, `pydl-bare`) are within 1.015.
  - So compiler and linkage don't contribute. The report's symbol-size comparison found no
    symbols, because the wheel's extension is stripped, and its PLT counts are not usable.
- **Not measured.** Hardware counters, because perf is not available to unprivileged users on
  siddh.

**Predictions.**
1. **Holds.** The import arms are 1.081–1.100. `py040` is 1.085–1.108 except ImpedancePool at
   16 workers, at 1.183. The control arms are 0.987–1.015.
2. **Holds in part.**
   - At 1 worker, all 6 units are within 1.02 of native (at most 1.014).
   - ImpedancePool at 16 workers stays above 1.02.
   - Against `py040`, 9 of 12 units are in [0.88, 0.93], and 3 are not: the ImpedancePool units
     at 16 workers, at 0.934–0.948, where the serial preparation is a larger share.
   - The remaining cost is 1.4–2.3 ms per batch, more than the predicted "about 1 ms".
3. **Holds.** With the hook cleared, c is within 0.6% of native's. With it set, c is 9.2–9.4% above.
