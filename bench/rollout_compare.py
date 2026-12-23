"""#105's paired comparison of two rollout instruments (bench/RELEASE_0_5.md).

  rollout_compare.py OUT PAIRS CPUS MODELS A=<launcher> B=<launcher> UNIT [UNIT ...]

A launcher is an executable taking rollout_bench's arguments: a build's tests/rollout_bench, or a
wrapper that runs bench/py_rollout_bench.py with an environment's Python. MODELS is a directory
holding panda/panda.xml and fr3/fr3.xml, the same files for both builds, so that both do
identical work. A UNIT is case:robot:workers, for example impedance-contact:fr3:16.

Pairs alternate the builds, AB on even pairs and BA on odd ones; within a pair the units run in a
rotating order. Each process warms up for 3 repetitions and times 10; its value is its median
repetition. Per unit: the ratio B/A of each pair, and its median with a percentile bootstrap
interval over pairs (10,000 resamples, seed 0; docs/benchmark.md). Each build must give one
output digest per unit in every pair, and the summary says whether A's and B's are equal.
Every process's output is kept in OUT, which must not exist. Progress: one line per pair, with
the load. Writes OUT/summary.json. Exit 1 on an operational failure, including a build whose
outputs differ between pairs.
"""

import json
import math
import random
import statistics
import subprocess
import sys
import time
from pathlib import Path

REPS, WARMUP = 10, 3


def load():
    try:
        return Path("/proc/loadavg").read_text().split()[0]
    except OSError:
        return "n/a"


def boot(r):
    rng = random.Random(0)
    b = sorted(statistics.median(rng.choices(r, k=len(r))) for _ in range(10000))
    return statistics.median(r), [b[249], b[9749]]


def run(launcher, cpus, unit, models, out):
    case, robot, workers = unit.split(":")
    xml = str(Path(models) / robot / f"{robot}.xml")
    cmd = [launcher, case, xml, robot, workers, str(REPS), str(WARMUP)]
    if cpus != "-":
        cmd = ["taskset", "-c", cpus, *cmd]
    with open(out, "w") as o, open(out.with_suffix(".err"), "w") as e:
        if subprocess.run(cmd, check=False, stdout=o, stderr=e).returncode:
            print("FAILED", " ".join(cmd), out.with_suffix(".err").read_text(), flush=True)
            sys.exit(1)
    return json.loads(out.read_text())


def main(out, pairs, cpus, models, a, b, units):
    out = Path(out)
    out.mkdir(parents=True)
    builds = {"A": a.split("=", 1)[1], "B": b.split("=", 1)[1]}
    rows = {u: {"A": [], "B": []} for u in units}
    t0 = time.time()
    for i in range(int(pairs)):
        k = i % len(units)
        for u in units[k:] + units[:k]:
            for x in ("AB" if i % 2 == 0 else "BA"):
                rows[u][x].append(run(builds[x], cpus, u, models,
                                      out / f"{i:02d}-{u.replace(':', '_')}-{x}.json"))
        print(f"pair {i} {time.strftime('%T')} elapsed {time.time() - t0:.0f} s load {load()}",
              flush=True)
    res = {"pairs": int(pairs), "builds": builds, "models": models, "cpus": cpus, "reps": REPS,
           "warmup": WARMUP, "units": {}}
    for u in units:
        r = rows[u]
        dig = {x: sorted({j["output_fnv1a"] for j in r[x]}) for x in "AB"}
        for x in "AB":
            if len(dig[x]) != 1:
                print(f"FAILED {u}: build {x}'s outputs differ between pairs: {dig[x]}", flush=True)
                sys.exit(1)
        med = {x: [statistics.median(j["seconds"]) for j in r[x]] for x in "AB"}
        ratio = [bb / aa for aa, bb in zip(med["A"], med["B"], strict=True)]
        m, ci = boot(ratio)
        res["units"][u] = {
            "median_ratio_B_over_A": m, "ci95": ci, "half_width": (ci[1] - ci[0]) / 2,
            "outputs_equal": dig["A"] == dig["B"], "digest": dig,
            "median_s": {x: statistics.median(med[x]) for x in "AB"},
            "p95_s": {x: statistics.median(sorted(j["seconds"])[math.ceil(0.95 * REPS) - 1]
                                           for j in r[x]) for x in "AB"},
            "steps": {x: r[x][0]["steps"] for x in "AB"},
            "periods": {x: r[x][0]["periods"] for x in "AB"},
            "early": {x: r[x][0]["early"] for x in "AB"},
            "peak_rss_kb": {x: statistics.median(j["peak_rss_kb"] for j in r[x]) for x in "AB"},
            "setup_s": {x: statistics.median(j["setup_s"] for j in r[x]) for x in "AB"},
            "ratios": ratio,
        }
        v = res["units"][u]
        print(f"{u}: B/A {m:.4f} [{ci[0]:.4f}, {ci[1]:.4f}] outputs_equal {v['outputs_equal']} "
              f"steps {v['steps']['A']}/{v['steps']['B']} early {v['early']['A']}/{v['early']['B']}",
              flush=True)
    w = max(v["half_width"] for v in res["units"].values())
    res["max_half_width"] = w
    res["pairs_rule"] = max(30, math.ceil(math.ceil(30 * (w / 0.02) ** 2) / 10) * 10)
    tmp = out / "summary.json.tmp"
    tmp.write_text(json.dumps(res, indent=1) + "\n")
    tmp.rename(out / "summary.json")
    print(f"max half-width {w:.4f}; docs/benchmark.md's rule asks for {res['pairs_rule']} pairs",
          flush=True)


if __name__ == "__main__":
    if len(sys.argv) < 8:
        sys.exit(__doc__)
    main(*sys.argv[1:7], sys.argv[7:])
