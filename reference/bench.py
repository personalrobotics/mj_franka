"""Interleaved paired timing of two edge implementations on the frozen corpus (issue #1).

    python3 reference/bench.py --baseline A --candidate B --scene S --ref R --pairs N --out J

A trial is one process of an implementation (`<binary> bench <scene> <ref> <case> <workers>
<reps> <warmup>`, the interface of reference/baseline.cpp). The process warms up, then times
`reps` repetitions of the case. The trial's value is the median repetition. Pair i runs both
implementations back to back, in the order AB on even pairs and BA on odd ones. Every case is
run in every pair, so drift on the host affects all of them alike.

For each case the statistic is the median of the per-pair ratios candidate / baseline. Its
two-sided 95% interval comes from a percentile bootstrap over pairs (10000 resamples, seed 0,
so the output is deterministic for given samples). The verdict against the threshold T
(docs/benchmark.md) is:
  pass          the upper bound <= T
  fail          the lower bound > T
  inconclusive  otherwise: measure more pairs
Both implementations must produce the same output digest (verdicts and child states) on every
case, or the comparison is invalid.

With --floor, each primary case's physics floor (the baseline binary's floor-<case>: the same
physics steps without the controller's checks) is timed once per pair, and each implementation's
time over it is reported as a median paired ratio with its interval (docs/benchmark.md, speed
target).

With --raw, the cases are the primary ones without task judgement (raw-<case>), which only the
library's harnesses run: --baseline core_bench --candidate <a launcher of bench/py_bench.py>
times the Python batch against native (the speed target's Python row).

With --candidate equal to --baseline this is the A/A noise pilot that fixes the pair count.
The JSON is rewritten atomically after every pair, with "complete": false until the last one.
Progress goes to stdout, one flushed line per pair.
"""

import argparse
import hashlib
import json
import os
import platform
import statistics
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
PRIMARY = [
    ("edge-free", 1),
    ("edge-contact", 1),
    ("batch-free", 1),
    ("batch-contact", 1),
    ("batch-free", 18),
    ("batch-contact", 18),
]
SECONDARY = [(f"ik-{c}", w) for c, w in PRIMARY]


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def run(*args):
    return subprocess.run(args, capture_output=True, text=True).stdout.strip()


def trial(binary, args, case, workers, cpus):
    cmd = [str(binary), "bench", args.scene, args.ref, case, str(workers), str(args.reps),
           str(args.warmup)]
    if cpus:
        cmd = ["taskset", "-c", cpus, *cmd]
    env = dict(os.environ, OMP_PROC_BIND="true", OMP_PLACES="cores")
    p = subprocess.run(cmd, capture_output=True, text=True, env=env)
    if p.returncode:
        raise RuntimeError(f"{' '.join(cmd)} failed: {p.stderr.strip()}")
    return json.loads(p.stdout.strip().splitlines()[-1])


def bootstrap(ratios, resamples=10000, seed=0):
    r = np.asarray(ratios)
    rng = np.random.default_rng(seed)
    meds = np.median(r[rng.integers(0, len(r), size=(resamples, len(r)))], axis=1)
    return float(np.percentile(meds, 2.5)), float(np.percentile(meds, 97.5))


def summarize(samples, threshold):
    out = {}
    for key, s in samples.items():
        a, b = s["baseline"], s["candidate"]
        n = min(len(a), len(b))
        if n == 0:
            continue
        ta = [statistics.median(x["seconds"]) for x in a[:n]]
        tb = [statistics.median(x["seconds"]) for x in b[:n]]
        ratios = [y / x for x, y in zip(ta, tb, strict=True)]
        lo, hi = bootstrap(ratios) if n > 1 else (ratios[0], ratios[0])
        floor = {}
        f = s.get("floor", [])[:n]
        if len(f) == n:
            tf = [statistics.median(x["seconds"]) for x in f]
            for which, tt in (("baseline", ta), ("candidate", tb)):
                over = [x / y for x, y in zip(tt, tf, strict=True)]
                floor[f"{which}_over_floor"] = statistics.median(over)
                floor[f"{which}_over_floor_ci95"] = list(bootstrap(over)) if n > 1 else [over[0]] * 2
            floor["floor_median_s"] = statistics.median(tf)
            floor["floor_outputs_consistent"] = len({x["output_fnv1a"] for x in f}) == 1
        edges = a[0]["edges"]
        reps_a = [t for x in a[:n] for t in x["seconds"]]
        digests = {x["output_fnv1a"] for x in a[:n] + b[:n]}
        out[key] = {
            "pairs": n,
            "edges": edges,
            "baseline_median_s": statistics.median(ta),
            "candidate_median_s": statistics.median(tb),
            "baseline_us_per_edge": 1e6 * statistics.median(ta) / edges,
            "baseline_edges_per_s": edges / statistics.median(ta),
            "baseline_p95_s": float(np.percentile(reps_a, 95)),
            "baseline_trial_cv": float(np.std(ta) / np.mean(ta)),
            "baseline_cold_init_s": statistics.median(x["cold_init_s"] for x in a[:n]),
            "candidate_us_per_edge": 1e6 * statistics.median(tb) / edges,
            "candidate_edges_per_s": edges / statistics.median(tb),
            "candidate_p95_s": float(np.percentile([t for x in b[:n] for t in x["seconds"]], 95)),
            "candidate_cold_init_s": statistics.median(x["cold_init_s"] for x in b[:n]),
            "median_ratio": statistics.median(ratios),
            "ratio_ci95": [lo, hi],
            "verdict": "pass" if hi <= threshold else "fail" if lo > threshold else
                       "inconclusive",
            "outputs_equal": len(digests) == 1,
            **floor,
        }
    return out


def write(path, doc):
    tmp = Path(str(path) + ".part")
    tmp.write_text(json.dumps(doc, indent=2) + "\n")
    tmp.replace(path)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--baseline", required=True)
    ap.add_argument("--candidate", required=True)
    ap.add_argument("--scene", required=True)
    ap.add_argument("--ref", required=True)
    ap.add_argument("--pairs", type=int, required=True)
    ap.add_argument("--reps", type=int, default=10)
    ap.add_argument("--warmup", type=int, default=3)
    ap.add_argument("--threshold", type=float, default=1.05)
    ap.add_argument("--secondary", action="store_true", help="also time the IK edge cases")
    ap.add_argument("--floor", action="store_true",
                    help="also time each primary case's physics floor (the baseline binary's "
                         "floor-<case>) once per pair, and report both implementations over it")
    ap.add_argument("--raw", action="store_true",
                    help="time the primary cases without task judgement (raw-<case>): "
                         "core_bench against bench/py_bench.py, the Python batch against native")
    ap.add_argument("--cpus", default="", help="taskset CPU list, e.g. 0-17 (Linux)")
    ap.add_argument("--max-workers", type=int, default=0,
                    help="skip cases with more workers (e.g. 1 where OpenMP is absent)")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    out = Path(args.out)
    if out.exists():
        sys.exit(f"{out} exists; runs are never overwritten")
    cases = PRIMARY + (SECONDARY if args.secondary else [])
    if args.raw:
        if args.floor or args.secondary:
            sys.exit("--raw times the raw- cases only")
        cases = [(f"raw-{c}", w) for c, w in PRIMARY]
    if args.max_workers:
        cases = [c for c in cases if c[1] <= args.max_workers]
    doc = {
        "complete": False,
        "command": sys.argv,
        "mj_franka_commit": run("git", "-C", str(ROOT), "rev-parse", "HEAD"),
        "mj_franka_dirty": bool(run("git", "-C", str(ROOT), "status", "--porcelain")),
        "host": platform.node().split(".")[0],
        "platform": platform.platform(),
        "cpu_count": os.cpu_count(),
        "loadavg_start": os.getloadavg(),
        "baseline_sha256": sha256(args.baseline),
        "candidate_sha256": sha256(args.candidate),
        "reps": args.reps,
        "warmup": args.warmup,
        "cpus": args.cpus,
        "threshold": args.threshold,
        "samples": {},
    }
    samples = doc["samples"]
    for c, w in cases:
        samples[f"{c}/w{w}"] = {"baseline": [], "candidate": [], "floor": []}
    t0 = time.time()
    print(f"bench: {len(cases)} cases x {args.pairs} pairs, host {doc['host']}, commit "
          f"{doc['mj_franka_commit'][:7]}{' (dirty)' if doc['mj_franka_dirty'] else ''}",
          flush=True)
    for i in range(args.pairs):
        order = ("baseline", "candidate") if i % 2 == 0 else ("candidate", "baseline")
        for c, w in cases:
            if args.floor and (c, w) in PRIMARY:
                samples[f"{c}/w{w}"]["floor"].append(
                    trial(args.baseline, args, f"floor-{c}", w, args.cpus))
            for which in order:
                binary = args.baseline if which == "baseline" else args.candidate
                samples[f"{c}/w{w}"][which].append(trial(binary, args, c, w, args.cpus))
        doc["summary"] = summarize(samples, args.threshold)
        doc["loadavg_now"] = os.getloadavg()
        write(out, doc)
        print(f"{time.strftime('%H:%M:%S')} pair {i + 1}/{args.pairs} done, "
              f"{time.time() - t0:.0f} s elapsed, load {os.getloadavg()[0]:.2f}", flush=True)
    doc["complete"] = True
    write(out, doc)
    for key, s in doc["summary"].items():
        print(f"{key:24s} {s['baseline_us_per_edge']:10.0f} us/edge  ratio {s['median_ratio']:.4f} "
              f"CI [{s['ratio_ci95'][0]:.4f}, {s['ratio_ci95'][1]:.4f}]  {s['verdict']}"
              f"{'' if s['outputs_equal'] else '  OUTPUTS DIFFER'}"
              + (f"  over floor: baseline {s['baseline_over_floor']:.3f}, candidate "
                 f"{s['candidate_over_floor']:.3f}" if "baseline_over_floor" in s else ""),
              flush=True)
    print("EXIT=0", flush=True)


if __name__ == "__main__":
    main()
