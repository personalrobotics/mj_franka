"""Paired sweep of candidate count and horizon for the Python/native gap (bench/pygap/README.md).

  sweep.py OUT PAIRS CPUS MODEL ROBOT A=<launcher> B=<launcher> POINT [POINT ...]

A launcher takes gap_bench's arguments (bench/pygap/gap_bench.cpp, or a wrapper running
gap_bench.py). A POINT is kernel:scene:n:T:workers, e.g. impedance:free:32:1000:1. Pairs alternate
AB and BA; points rotate within a pair; each process warms up 3 repetitions and times 10, and its
value is its median repetition, as bench/rollout_compare.py does. Per point: the median B/A ratio
with a percentile bootstrap interval over pairs (10,000 resamples, seed 0), the added seconds
B - A, and the medians of the probes. Per kernel and side, the 1-worker points are fit by weighted
least squares (weights 1/t^2) to t = a + b n + c n T: a fixed cost, b per candidate, c per
candidate-period. Each side must give one digest per point, and the summary says whether A's and
B's are equal. Every process's output is kept in OUT, which must not exist. Writes
OUT/summary.json; exit 1 on an operational failure.
"""

import json
import random
import statistics
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

REPS, WARMUP = 10, 3
PROBES = ("thread_run_s", "thread_wait_s", "minflt", "nvcsw", "nivcsw", "avg_freq_khz",
          "self_run_s", "self_wait_s", "self_freq_khz")


def boot(r):
    rng = random.Random(0)
    b = sorted(statistics.median(rng.choices(r, k=len(r))) for _ in range(10000))
    return statistics.median(r), [b[249], b[9749]]


def run(launcher, cpus, point, model, robot, out):
    kernel, scene, n, T, workers = point.split(":")
    cmd = [launcher, kernel, scene, model, robot, n, T, workers, str(REPS), str(WARMUP)]
    if cpus != "-":
        cmd = ["taskset", "-c", cpus, *cmd]
    with open(out, "w") as o, open(out.with_suffix(".err"), "w") as e:
        if subprocess.run(cmd, check=False, stdout=o, stderr=e).returncode:
            print("FAILED", " ".join(cmd), out.with_suffix(".err").read_text(), flush=True)
            sys.exit(1)
    return json.loads(out.read_text().strip().splitlines()[-1])


def fit(rows):
    """Weighted least squares t = a + b n + c n T over (n, T, t) rows."""
    X = np.array([[1.0, n, n * T] for n, T, _ in rows])
    t = np.array([x for _, _, x in rows])
    w = 1.0 / t
    coef, *_ = np.linalg.lstsq(X * w[:, None], t * w, rcond=None)
    resid = (X @ coef - t) / t
    return {"a_s": coef[0], "b_s": coef[1], "c_s": coef[2],
            "max_rel_residual": float(np.max(np.abs(resid)))}


def main(out, pairs, cpus, model, robot, a, b, points):
    out = Path(out)
    out.mkdir(parents=True)
    sides = {"A": a.split("=", 1)[1], "B": b.split("=", 1)[1]}
    rows = {p: {"A": [], "B": []} for p in points}
    t0 = time.time()
    for i in range(int(pairs)):
        k = i % len(points)
        for p in points[k:] + points[:k]:
            for x in ("AB" if i % 2 == 0 else "BA"):
                rows[p][x].append(run(sides[x], cpus, p, model, robot,
                                      out / f"{i:02d}-{p.replace(':', '_')}-{x}.json"))
        print(f"pair {i} {time.strftime('%T')} elapsed {time.time() - t0:.0f} s", flush=True)
    res = {"pairs": int(pairs), "sides": sides, "model": model, "robot": robot, "cpus": cpus,
           "reps": REPS, "warmup": WARMUP, "points": {}, "fits": {}}
    for p in points:
        r = rows[p]
        dig = {x: sorted({j["output_fnv1a"] for j in r[x]}) for x in "AB"}
        for x in "AB":
            if len(dig[x]) != 1:
                print(f"FAILED {p}: {x}'s outputs differ between pairs: {dig[x]}", flush=True)
                sys.exit(1)
        med = {x: [statistics.median(j["seconds"]) for j in r[x]] for x in "AB"}
        ratio = [bb / aa for aa, bb in zip(med["A"], med["B"], strict=True)]
        m, ci = boot(ratio)
        v = {"median_ratio_B_over_A": m, "ci95": ci, "outputs_equal": dig["A"] == dig["B"],
             "median_s": {x: statistics.median(med[x]) for x in "AB"},
             "added_s": statistics.median(bb - aa for aa, bb in zip(med["A"], med["B"])),
             "probes": {x: {q: statistics.median(statistics.median(j[q]) for j in r[x])
                            for q in PROBES} for x in "AB"},
             "cpus": {x: sorted({c for j in r[x] for c in j["cpus"]}) for x in "AB"},
             "threads": {x: sorted({j["threads"] for j in r[x]}) for x in "AB"},
             "mxcsr": {x: sorted({j["mxcsr"] for j in r[x]}) for x in "AB"},
             "mjcb_time_set": {x: sorted({j["mjcb_time_set"] for j in r[x]}) for x in "AB"},
             "affinity": {x: sorted({j["affinity"] for j in r[x]}) for x in "AB"}}
        phases = [ph for j in r["B"] for ph in j.get("phase_s", [])]
        if phases:
            v["phase_median_s"] = [statistics.median(ph[q] for ph in phases) for q in range(5)]
            v["phase_names"] = ["before body", "checks and conversion", "native rollout",
                                "result construction", "after body"]
        res["points"][p] = v
        print(f"{p}: B/A {m:.4f} [{ci[0]:.4f}, {ci[1]:.4f}] added {v['added_s'] * 1e3:+.2f} ms "
              f"run_s {v['probes']['A']['thread_run_s']:.4f}/{v['probes']['B']['thread_run_s']:.4f} "
              f"outputs_equal {v['outputs_equal']}", flush=True)
    for kernel in sorted({p.split(":")[0] for p in points}):
        one = [p for p in points if p.startswith(kernel + ":") and p.endswith(":1")]
        if len(one) < 4:
            continue
        for x in "AB":
            res["fits"][f"{kernel}:{x}"] = fit(
                [(int(p.split(":")[2]), int(p.split(":")[3]), res["points"][p]["median_s"][x])
                 for p in one])
        fa, fb = res["fits"][f"{kernel}:A"], res["fits"][f"{kernel}:B"]
        print(f"fit {kernel}: a {fa['a_s'] * 1e3:.3f} -> {fb['a_s'] * 1e3:.3f} ms, "
              f"b {fa['b_s'] * 1e6:.1f} -> {fb['b_s'] * 1e6:.1f} us/candidate, "
              f"c {fa['c_s'] * 1e9:.1f} -> {fb['c_s'] * 1e9:.1f} ns/period "
              f"(x{fb['c_s'] / fa['c_s']:.4f}); max residual {fa['max_rel_residual']:.3f}/"
              f"{fb['max_rel_residual']:.3f}", flush=True)
    tmp = out / "summary.json.tmp"
    tmp.write_text(json.dumps(res, indent=1) + "\n")
    tmp.rename(out / "summary.json")


if __name__ == "__main__":
    if len(sys.argv) < 9:
        sys.exit(__doc__)
    main(*sys.argv[1:8], sys.argv[8:])
