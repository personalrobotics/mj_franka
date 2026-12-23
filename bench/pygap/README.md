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
