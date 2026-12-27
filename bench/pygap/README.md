# The calling thread's cost per call (#100's Q2)

#153's study of the Python/native rollout gap on 0.4.0 found ImpedancePool's binding preparing
its arguments on the calling thread, about 36 ns per candidate-period. The study is on branch
`py-native-gap` at 407a6a3, with its results and its other instruments. This folder holds the
part of it that #100's qualification reuses (`bench/RELEASE_0_5.md`, "#100's combined
qualification" and its amendments), extended to every kernel and mode.

| Piece | What it does |
|---|---|
| `gap_bench.cpp`, `gap_bench.py` | One rollout call per repetition, native or through the Python API, with the candidate count n and the horizon T as arguments. Series: `pool`, `impedance`, or one of #100's ten modes (`bench/q100_modes.hpp`, `.py`), each with `-trace` but Pool; in Python also `-f32` (e.g. `torque-f32-trace`), the planted control's float32 commands. Pool's T counts ticks. Per repetition: the calling thread's on-CPU and run-queue time (schedstat, `self_run_s`, `self_wait_s`), the other threads' (`thread_run_s`, `thread_wait_s`), minor faults, context switches and the threads' CPUs and frequency. The output digest is the same on both sides. |
| `probe.hpp` | The schedstat and `/proc` probes. They read 0 where `/proc` has no schedstat (macOS). |
| `sweep.py` | Paired native (A) and Python (B) processes over the points, AB/BA alternated, the modes rotated, and Q2's fit and gate: t = a + c n T on `self_run_s` at the fit horizons, per series and side. |
| `CMakeLists.txt` | Builds `gap_bench` against an installed or wheel-provided mj_franka. |

Build and run a point (the wheel's CMake package, as `bench/siddh-qualify-100.sh` does):

```
cmake -S bench/pygap -B build-gap -DCMAKE_BUILD_TYPE=Release -DEIGEN3_INCLUDE_DIR=<eigen> \
  -DCMAKE_PREFIX_PATH="$(python -c 'import mj_franka; print(mj_franka.get_cmake_dir())')"
cmake --build build-gap
build-gap/gap_bench torque-trace free <robot.xml> panda 64 1000 16 10 3
python bench/pygap/gap_bench.py torque-f32-trace free <robot.xml> panda 64 1000 16 10 3
```

The whole sweep runs in `bench/siddh-qualify-100.sh`'s Q2 stage, which writes
`runs/<TS>-qualify-100/q2/summary.json`.
