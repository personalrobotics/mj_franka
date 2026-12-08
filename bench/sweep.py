"""Throughput against worker count for the library's pool (issue #3, docs/benchmark.md).

    python3 bench/sweep.py --binary core_bench --scene S --ref R --cpus 0-31 --rounds 10 --out J

A trial is one core_bench process (`bench <scene> <ref> <case> <workers> <reps> <warmup>`), and
its value is its median repetition. Two sweeps run:
  batch-contact  one expansion (18 siblings in contact) on 1..18 workers: the planner's step
  corpus         all corpus edges (180, ten parents) on 1..max workers: throughput when there is
                 more work than workers
Each round runs every (case, workers) trial once, in an order shuffled per round (seed 0), so
drift on the host spreads over all worker counts. Every trial of a case must give the same
output digest. Reported per point: the median over rounds of edges/s, the speedup over one
worker and the parallel efficiency (speedup / workers).

The JSON is rewritten atomically after every round, "complete": false until the last.
"""

import argparse
import json
import os
import platform
import random
import shutil
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "reference"))
from bench import ROOT, run, sha256, trial, write  # noqa: E402


def cpu_count(cpus):
    n = 0
    for part in cpus.split(","):
        lo, _, hi = part.partition("-")
        n += int(hi or lo) - int(lo) + 1
    return n


def summarize(samples):
    out = {}
    for key, trials in samples.items():
        case, w = key.rsplit("/w", 1)
        times = [statistics.median(t["seconds"]) for t in trials]
        edges = trials[0]["edges"]
        out[key] = {
            "case": case,
            "workers": int(w),
            "rounds": len(trials),
            "edges": edges,
            "median_s": statistics.median(times),
            "min_s": min(times),
            "max_s": max(times),
            "edges_per_s": edges / statistics.median(times),
            "outputs_equal": len({t["output_fnv1a"] for t in trials}) == 1,
        }
    for key, s in out.items():
        one = out.get(f"{s['case']}/w1")
        if one:
            s["speedup"] = s["edges_per_s"] / one["edges_per_s"]
            s["efficiency"] = s["speedup"] / s["workers"]
    for case in {s["case"] for s in out.values()}:
        digests = {t["output_fnv1a"] for k, ts in samples.items() if k.startswith(case + "/")
                   for t in ts}
        for s in out.values():
            if s["case"] == case:
                s["outputs_equal_across_workers"] = len(digests) == 1
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--binary", required=True)
    ap.add_argument("--scene", required=True)
    ap.add_argument("--ref", required=True)
    ap.add_argument("--cpus", required=True, help="taskset CPU list, one per physical core")
    ap.add_argument("--rounds", type=int, default=10)
    ap.add_argument("--reps", type=int, default=3)
    ap.add_argument("--warmup", type=int, default=1)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    out = Path(args.out)
    if out.exists():
        sys.exit(f"{out} exists; runs are never overwritten")
    cores = cpu_count(args.cpus)
    points = [("batch-contact", w) for w in range(1, min(18, cores) + 1)]
    points += [("corpus", w) for w in range(1, cores + 1)]
    doc = {
        "complete": False,
        "command": sys.argv,
        "mj_franka_commit": run("git", "-C", str(ROOT), "rev-parse", "HEAD"),
        "mj_franka_dirty": bool(run("git", "-C", str(ROOT), "status", "--porcelain")),
        "host": platform.node().split(".")[0],
        "platform": platform.platform(),
        "cpu_count": os.cpu_count(),
        "loadavg_start": os.getloadavg(),
        "binary_sha256": sha256(args.binary),
        "cpus": args.cpus,
        "reps": args.reps,
        "warmup": args.warmup,
        "samples": {f"{c}/w{w}": [] for c, w in points},
    }
    taskset = args.cpus if shutil.which("taskset") else ""  # macOS: no pinning (smoke only)
    rng = random.Random(0)
    t0 = time.time()
    print(f"sweep: {len(points)} points x {args.rounds} rounds, host {doc['host']}, commit "
          f"{doc['mj_franka_commit'][:7]}{' (dirty)' if doc['mj_franka_dirty'] else ''}",
          flush=True)
    for r in range(args.rounds):
        order = points[:]
        rng.shuffle(order)
        for c, w in order:
            doc["samples"][f"{c}/w{w}"].append(trial(args.binary, args, c, w, taskset))
        doc["summary"] = summarize(doc["samples"])
        doc["loadavg_now"] = os.getloadavg()
        write(out, doc)
        print(f"{time.strftime('%H:%M:%S')} round {r + 1}/{args.rounds} done, "
              f"{time.time() - t0:.0f} s elapsed, load {os.getloadavg()[0]:.2f}", flush=True)
    doc["complete"] = True
    write(out, doc)
    for key, s in doc["summary"].items():
        print(f"{key:20s} {s['edges_per_s']:8.1f} edges/s  speedup {s.get('speedup', 0):5.2f}  "
              f"efficiency {s.get('efficiency', 0):4.2f}  outputs equal "
              f"{s['outputs_equal_across_workers']}", flush=True)
    if not all(s["outputs_equal_across_workers"] for s in doc["summary"].values()):
        print("FAIL: outputs differ across worker counts", flush=True)
        sys.exit(1)
    print("EXIT=0", flush=True)


if __name__ == "__main__":
    main()
