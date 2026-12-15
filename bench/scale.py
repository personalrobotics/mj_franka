"""Batched rollouts against worker count (issue #106 stage 2, docs/benchmark.md).

    python bench/scale.py run --binary B --corpus DIR --rounds N --out J
                              [--workers 1,2,4,8,16,24,32,48,64] [--warmup 1] [--reps 5]
    python bench/scale.py analyze J [--out SUMMARY]

A trial is one bench/scale_bench process for one (case, workers) point; its value is its median
repetition. Cases:
  replay-free-25, replay-contact-25   physics only: the corpus's batch-free and batch-contact
                                      parents' 25 candidates (DIR, build P), one batch
  replay-contact-256                  the contact candidates cycled to 256 items
  pool-<robot>-<workload>-<items>     Pool::rollout on the packaged model, robot panda or fr3:
                                      free-bare (no hand), free, contact and mixed (the hand on
                                      press.cpp's table) with 256 items; panda contact with 32 (an
                                      MPC-sized batch); panda zero and one (0 and 1 ticks: the
                                      cost of dispatch, restore and save, and of one tick)
Each worker count's process is pinned to that many CPUs, one per physical core first (in core
order, from /sys/devices/system/cpu/*/topology), then their SMT siblings; the pool pins its
threads one per CPU. Each round runs every point once, in an order shuffled per round (seed:
the round). In every round, each pool case also runs once alone at one worker with "solo": each
item's uncontended time.

analyze reports per point the median over rounds of the trial's wall time, its 95th percentile
over rounds (batch latency), items/s and simulated steps/s, the speedup over one worker and the
efficiency (speedup / workers). It splits the loss of efficiency in two:
  imbalance   the pool's dynamic schedule (items claimed in index order by the first free worker)
              simulated on the uncontended item times (each item's median over rounds), against
              a perfect split of their sum: makespan / (sum / workers)
  slowdown    the measured wall time against that simulated makespan: what running together
              costs each item (shared caches and memory, SMT, dispatch)
For replay, whose item times are taken inside the workers, it reports instead the busy fraction
(the items' sum / (workers x wall)) and the items' sum against one worker's. Every trial of a
case must give the same output digest.

The JSON is rewritten atomically after every round, "complete": false until the last.
"""

import argparse
import json
import os
import platform
import random
import statistics
import subprocess
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from step_profile import log, selection, write


def physical_first():
    """CPUs this process may use, one per physical core (core order) first, then the rest."""
    allowed = sorted(os.sched_getaffinity(0)) if hasattr(os, "sched_getaffinity") else None
    if allowed is None or not Path("/sys/devices/system/cpu/cpu0/topology").exists():
        return list(range(os.cpu_count()))
    first, rest, seen = [], [], set()
    for c in allowed:
        sib = Path(f"/sys/devices/system/cpu/cpu{c}/topology/thread_siblings_list").read_text()
        core = min(_cpus(sib.strip()))
        (rest if core in seen else first).append(c)
        seen.add(core)
    return first + rest


def _cpus(text):
    out = []
    for part in text.split(","):
        lo, _, hi = part.partition("-")
        out += range(int(lo), int(hi or lo) + 1)
    return out


def cases(corpus):
    import mj_franka

    export = json.loads((Path(corpus) / "P-export.json").read_text())
    sel = selection(export)
    out = {}
    for label in ("free", "contact"):
        k, idx = sel[f"batch-{label}"]
        mjb, phys = Path(corpus) / f"P-b{k}.mjb", Path(corpus) / f"P-b{k}.phys"
        out[f"replay-{label}-25"] = ["replay", str(mjb), str(phys), ",".join(map(str, idx)), "25"]
        if label == "contact":
            out["replay-contact-256"] = ["replay", str(mjb), str(phys), ",".join(map(str, idx)),
                                         "256"]
    for robot in ("panda", "fr3"):
        hand = str(mj_franka.models.path(robot))
        bare = str(mj_franka.models.path(robot, hand=False))
        out[f"pool-{robot}-free-bare-256"] = ["pool", bare, robot, "free", "256"]
        for w in ("free", "contact", "mixed"):
            out[f"pool-{robot}-{w}-256"] = ["pool", hand, robot, w, "256"]
    hand = str(mj_franka.models.path("panda"))
    out["pool-panda-contact-32"] = ["pool", hand, "panda", "contact", "32"]
    out["pool-panda-zero-256"] = ["pool", hand, "panda", "zero", "256"]
    out["pool-panda-one-256"] = ["pool", hand, "panda", "one", "256"]
    return out


def run(a):
    out = Path(a.out)
    if out.exists():
        sys.exit(f"{out} exists; runs are never overwritten")
    order = physical_first()
    workers = [w for w in map(int, a.workers.split(",")) if w <= len(order)]
    cs = cases(a.corpus)
    data = {"complete": False, "host": platform.node(), "binary": str(Path(a.binary).resolve()),
            "cpu_order": order, "workers": workers, "warmup": a.warmup, "reps": a.reps,
            "cases": cs, "rounds": []}
    write(out, data)
    linux = sys.platform == "linux"

    def trial(case, w, solo=False):
        args = [*cs[case], str(w), str(a.warmup), str(a.reps), *(["solo"] if solo else [])]
        cmd = [a.binary, *args]
        if linux:
            cmd = ["taskset", "-c", ",".join(map(str, order[:w])), *cmd]
        load = os.getloadavg()[0]
        p = subprocess.run(cmd, check=False, capture_output=True, text=True,
                           env={**os.environ, "OMP_NUM_THREADS": "1"})
        if p.returncode:
            write(out, {**data, "failure": {"cmd": cmd, "stderr": p.stderr}})
            sys.exit(f"{case} w{w}: {p.stderr.strip()}")
        return {**json.loads(p.stdout), "case": case, "solo": solo, "load": load}

    points = [(c, w) for c in cs for w in workers]
    solos = [(c, 1, True) for c in cs if cs[c][0] == "pool"]
    for r in range(a.rounds):
        todo = [(c, w, False) for c, w in points] + solos
        random.Random(r).shuffle(todo)
        data["rounds"].append([trial(*t) for t in todo])
        write(out, data)
        log(f"round {r + 1}/{a.rounds} done, load {os.getloadavg()[0]:.2f}")
    data["complete"] = True
    write(out, data)
    log(f"complete: {out}")


def makespan(times, workers):
    """The pool's dynamic schedule: items in index order, each to the first free worker."""
    free = [0.0] * workers
    for t in times:
        i = min(range(workers), key=free.__getitem__)
        free[i] += t
    return max(free)


def analyze(a):
    d = json.loads(Path(a.json).read_text())
    rounds = d["rounds"]
    out = {"complete": d["complete"], "rounds": len(rounds), "host": d["host"], "cases": {}}
    for case, spec in d["cases"].items():
        trials = [t for r in rounds for t in r if t["case"] == case and not t["solo"]]
        solos = [t for r in rounds for t in r if t["case"] == case and t["solo"]]
        c = out["cases"][case] = {
            "digests_equal": len({t["digest"] for t in trials + solos}) == 1,
            "items": trials[0]["items"], "steps": trials[0]["steps"], "points": {}}
        if spec[0] == "pool":
            c["stops"] = trials[0]["stops"]
            item = np.median(np.array([t["item_s"] for t in solos]), axis=0)
            c["solo_item_s"] = {"sum": float(item.sum()), "min": float(item.min()),
                                "max": float(item.max())}
        one = None
        for w in d["workers"]:
            ts = [t for t in trials if t["workers"] == w]
            walls = [statistics.median(t["wall_s"]) for t in ts]
            med = statistics.median(walls)
            one = med if w == 1 else one
            p = {"rounds": len(ts), "wall_s": med, "wall_p95_s": float(np.percentile(walls, 95)),
                 "items_per_s": c["items"] / med, "steps_per_s": c["steps"] / med,
                 "speedup": one / med, "efficiency": one / med / w,
                 "load_median": statistics.median(t["load"] for t in ts)}
            if spec[0] == "replay":
                busy = statistics.median(statistics.median(t["busy_s"]) for t in ts)
                p["busy_fraction"] = busy / (w * med)
                p["busy_over_one_worker"] = busy / statistics.median(
                    statistics.median(t["busy_s"]) for t in trials if t["workers"] == 1)
            else:
                ms = makespan(item, w)
                p["imbalance"] = ms / (item.sum() / w)
                p["slowdown"] = med / ms
            c["points"][str(w)] = p
    text = json.dumps(out, indent=1, sort_keys=True) + "\n"
    if a.out:
        Path(a.out).write_text(text)
    print(text)


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("--binary", required=True)
    r.add_argument("--corpus", required=True)
    r.add_argument("--rounds", type=int, required=True)
    r.add_argument("--out", required=True)
    r.add_argument("--workers", default="1,2,4,8,16,24,32,48,64")
    r.add_argument("--warmup", type=int, default=1)
    r.add_argument("--reps", type=int, default=5)
    z = sub.add_parser("analyze")
    z.add_argument("json")
    z.add_argument("--out")
    a = ap.parse_args()
    run(a) if a.cmd == "run" else analyze(a)


if __name__ == "__main__":
    main()
