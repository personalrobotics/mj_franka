"""bench/core_bench's judge-free cases through the Python package (docs/benchmark.md).

    python bench/py_bench.py bench <scene_dir> <ref_dir> raw-<case> <workers> <reps> <warmup>
    cases: raw-edge-free raw-edge-contact raw-batch-free raw-batch-contact

A repetition is one mj_franka.Pool.rollout call from Python on the case's edges: the same work as
core_bench's raw- cases (restore, run with the reflex and limits, return the children), plus what
the Python call costs (argument checks, output arrays, the GIL). It prints core_bench's JSON line
with the same output digest, so reference/bench.py pairs the two: --baseline core_bench
--candidate <a launcher for this script>.
"""

import sys
import time

import numpy as np


def fnv1a(chunks):
    h = 1469598103934665603
    for c in chunks:
        for byte in c:
            h = ((h ^ byte) * 1099511628211) & 0xFFFFFFFFFFFFFFFF
    return h


def bench(scene, ref, name, workers, reps, warmup):
    if not name.startswith("raw-"):
        sys.exit(f"py_bench runs the judge-free cases only (raw-...), not {name}")
    kase = name[4:]
    c0 = time.perf_counter()
    import mujoco

    import mj_franka

    model = mujoco.MjModel.from_binary_path(f"{scene}/assembly.mjb")
    panda = mj_franka.Panda(model, mj_franka.Config.assembly_m1())
    pool = mj_franka.Pool(panda, workers)
    cold = time.perf_counter() - c0

    cases = {}
    for line in open(f"{ref}/bench_cases.txt"):
        key, *vals = line.split()
        cases[key] = [float(v) for v in vals]
    parents = np.load(f"{ref}/parents.npy")
    targets = np.load(f"{ref}/targets.npy")
    A, T = targets.shape[1], targets.shape[2]
    nint = pool.state_size
    if parents.shape[1] != nint + 48:
        sys.exit("corpus does not match scene")
    if kase in ("edge-free", "edge-contact"):
        e = int(cases["free_edge" if kase == "edge-free" else "contact_edge"][0])
        parent, first, n = e // A, e % A, 1
    elif kase in ("batch-free", "batch-contact"):
        parent = int(cases["free_parent" if kase == "batch-free" else "contact_parent"][0])
        first, n = 0, A
    else:
        sys.exit(f"unknown case {kase}")
    node = parents[parent]
    world = np.ascontiguousarray(node[:nint])
    block = np.concatenate([node[nint:nint + 7], node[nint + 19:]])  # docs/contract.md
    q = np.ascontiguousarray(targets[parent, first:first + n])
    ticks = (~np.isnan(q[:, :, 0])).sum(axis=1).astype(np.int32)

    for _ in range(warmup):
        out = pool.rollout(world, block, q, ticks)
    seconds = []
    for _ in range(reps):
        t0 = time.perf_counter()
        out = pool.rollout(world, block, q, ticks)
        seconds.append(time.perf_counter() - t0)

    # core_bench's digest: verdict (as mj_assembly codes: ok 0, reflex 2, limit 7), integration
    # state, command_q, the parent's commanded TCP pose, last_tau, reflex, previous targets.
    verdict = {int(mj_franka.Stop.NONE): 0, int(mj_franka.Stop.REFLEX): 2,
               int(mj_franka.Stop.LIMIT): 7}
    chunks = []
    for i in range(n):
        cb = out["controller"][i]
        chunks += [np.int32(verdict[int(out["stop"][i])]).tobytes(), out["world"][i].tobytes(),
                   cb[:7].tobytes(), node[nint + 7:nint + 19].tobytes(), cb[7:].tobytes()]
    print(f'{{"case": "{name}", "workers": {workers}, "edges": {n}, "cold_init_s": {cold:.9g}, '
          f'"output_fnv1a": "{fnv1a(chunks):016x}", "seconds": ['
          + ", ".join(f"{s:.9g}" for s in seconds) + "]}")


if __name__ == "__main__":
    if len(sys.argv) != 8 or sys.argv[1] != "bench":
        sys.exit("usage: py_bench.py bench <scene_dir> <ref_dir> <case> <workers> <reps> <warmup>")
    bench(sys.argv[2], sys.argv[3], sys.argv[4], *map(int, sys.argv[5:8]))
