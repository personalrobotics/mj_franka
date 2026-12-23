# The Python/native rollout gap on 0.4.0

#105's baseline found the 0.4.0 wheel's Python rollouts at 1.08–1.12× native with 1 worker,
which is 15–19 ms per batch, and at 1.08–1.23× native with 16 workers, which is 1–3 ms. Both
sides ran the wheel's own library objects, and the outputs were equal (`bench/RELEASE_0_5.md`).
This folder is the diagnostic study of that gap. It is not a gate and changes no library code.

| Piece | What it isolates |
|---|---|
| `gap_bench.cpp`, `gap_bench.py` | The frozen instrument's work, with the candidate count n and the horizon T as arguments. Per repetition it records the other threads' on-CPU and run-queue time (schedstat), minor faults, context switches, the threads' CPUs and their average frequency. Per process it records affinity, thread count, MXCSR and the mapped libraries. |
| `patch_binding.py` | Timers inside v0.4.0's `Pool.rollout` and `ImpedancePool.rollout`: argument conversion and dispatch, the body's checks and conversions, the native rollout, the result's construction, and the return. |
| `embed_bench` | `bench/rollout_bench.cpp` unchanged, in an executable that first starts an interpreter and imports numpy, mujoco and mj_franka, in steps. |
| `libgap_frozen.so`, `dl_bench`, `py_dl.py` | The same instrument as a shared object, run by a C program or from a Python process. This is shared-object linkage with and without Python. |
| `sweep.py` | Paired native and Python runs over n × T, fit to t = a + b n + c n T, so the extra time divides into fixed, per-candidate and per-period terms. |
| `siddh-pygap.sh` | The whole study on siddh, after #105's frozen baseline run, whose artifacts it reads and never writes. |

Reproduce on siddh (logs end `EXIT=`):

```
cp bench/pygap/siddh-pygap.sh runs/<TS>-pygap.sh
bash runs/<TS>-pygap.sh <this commit> <v0.4.0 commit> 20261223T080821Z <TS>
```

Each comparison writes `summary.json` under `runs/<TS>-pygap/`. Every process's JSON line is kept
beside it.
