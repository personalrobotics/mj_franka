"""Rounds of bench/step_profile on a frozen physics corpus, and their analysis (issue #106,
docs/benchmark.md "Where a 1 ms step goes").

    python bench/step_profile.py run --binary B --corpus DIR --rounds N --out J [--cpu C]
                                     [--warmup 3] [--reps 10] [--reference P]
    python bench/step_profile.py analyze J [--out SUMMARY]

DIR holds each build's export (<build>-export.json, <build>-b<k>.mjb and .phys). The cases follow
the protocol, from the export's strata:
  edge-free      the free parent's first free candidate (accepted, no T moving on any tick)
  edge-contact   the contact parent's first contact candidate (accepted, a T moving every tick)
  batch-free     all candidates of the free parent
  batch-contact  all candidates of the contact parent
Variants per build: plain, timed, and for the first build a second plain process (plain2: the
A/A pair). An export that lists "cases" (bench/collision_classes.py corpus) runs those
instead. --reference names the build the others are compared with (default P). A round runs every (variant, case) process once, the variants in an order rotated
per round; each process is pinned to --cpu (Linux). The JSON is rewritten atomically after every
round, "complete": false until the last.

analyze reports per case and build: the median over rounds of each process's median repetition,
per step; each stage's share (timed); counters per step; and, as percentile bootstrap intervals
of the median paired ratio over rounds (10,000 resamples, seed 0): timed / plain (the timers'
overhead), plain2 / plain (A/A) and each other build against the first, per step.
"""

import argparse
import json
import os
import platform
import statistics
import subprocess
import sys
import time
from pathlib import Path

CASES = ("edge-free", "edge-contact", "batch-free", "batch-contact")


def selection(export):
    out = {}
    for label in ("free", "contact"):
        p = export["parents"][label]
        moving, acc, ticks = p["moving_ticks_P"], p["accepted_P"], p["ticks"]
        want = 0 if label == "free" else ticks
        first = next(i for i, (a, m) in enumerate(zip(acc, moving)) if a and m == want)
        out[f"edge-{label}"] = (p["boundary"], [first])
        out[f"batch-{label}"] = (p["boundary"], list(range(len(moving))))
    return out


def log(msg):
    print(f"{time.strftime('%H:%M:%S', time.gmtime())} {msg}", flush=True)


def write(path, data):
    tmp = Path(f"{path}.tmp")
    tmp.write_text(json.dumps(data) + "\n")
    os.replace(tmp, path)


def run(a):
    corpus = Path(a.corpus)
    builds = sorted(p.name.split("-")[0] for p in corpus.glob("*-export.json"))
    if a.reference not in builds:
        sys.exit(f"no build {a.reference} in {corpus}")
    builds.sort(key=lambda b: b != a.reference)  # the reference build first
    exports = {b: json.loads((corpus / f"{b}-export.json").read_text()) for b in builds}
    sel = {b: exports[b]["cases"] if "cases" in exports[b] else selection(exports[b])
           for b in builds}
    cases = list(sel[builds[0]])
    variants = [(b, m) for b in builds for m in ("plain", "timed")] + [(builds[0], "plain2")]
    out = Path(a.out)
    if out.exists():
        sys.exit(f"{out} exists; runs are never overwritten")
    data = {"complete": False, "host": platform.node(), "cpu": a.cpu, "builds": builds,
            "binary": str(Path(a.binary).resolve()), "warmup": a.warmup, "reps": a.reps,
            "selection": {b: sel[b] for b in builds}, "cases": cases,
            "exports": {b: {k: exports[b][k] for k in ("corpus_sha256", "arm_model_sha256",
                                                        "parents", "provenance")
                            if k in exports[b]}
                        for b in builds},
            "rounds": []}
    write(out, data)
    pin = ["taskset", "-c", str(a.cpu)] if sys.platform == "linux" else []
    for r in range(a.rounds):
        order = variants[r % len(variants):] + variants[: r % len(variants)]
        trials = []
        for build, mode in order:
            for case in cases:
                k, idx = sel[build][case]
                cmd = [*pin, a.binary, str(corpus / f"{build}-b{k}.mjb"),
                       str(corpus / f"{build}-b{k}.phys"), ",".join(map(str, idx)),
                       "timed" if mode == "timed" else "plain", str(a.warmup), str(a.reps)]
                load = os.getloadavg()[0]
                p = subprocess.run(cmd, check=False, capture_output=True, text=True,
                                   env={**os.environ, "OMP_NUM_THREADS": "1"})
                if p.returncode:
                    write(out, {**data, "failure": {"round": r, "cmd": cmd, "stderr": p.stderr}})
                    sys.exit(f"round {r} {build} {mode} {case}: {p.stderr.strip()}")
                trials.append({**json.loads(p.stdout), "build": build, "mode": mode,
                               "case": case, "load": load})
        data["rounds"].append(trials)
        write(out, data)
        log(f"round {r + 1}/{a.rounds} done, load {os.getloadavg()[0]:.2f}")
    data["complete"] = True
    write(out, data)
    log(f"complete: {out}")


def bootstrap(ratios, n=10000, seed=0):
    import numpy as np

    x = np.asarray(ratios, float)
    rng = np.random.default_rng(seed)
    meds = np.median(x[rng.integers(0, len(x), (n, len(x)))], axis=1)
    return float(np.median(x)), float(np.percentile(meds, 2.5)), float(np.percentile(meds, 97.5))


def analyze(a):
    d = json.loads(Path(a.json).read_text())
    rounds, builds = d["rounds"], d["builds"]
    ref = builds[0]
    out = {"complete": d["complete"], "rounds": len(rounds), "cases": {}}

    def per_step(t):
        return statistics.median(t["wall_s"]) / t["steps"]

    for case in d.get("cases", CASES):
        c = out["cases"][case] = {}
        trial = {(t["build"], t["mode"]): [] for r in rounds for t in r if t["case"] == case}
        for r in rounds:
            for t in r:
                if t["case"] == case:
                    trial[(t["build"], t["mode"])].append(t)
        for b in builds:
            plain, timed = trial[(b, "plain")], trial[(b, "timed")]
            first = plain[0]
            digests = {t["digest"] for t in plain + timed + trial.get((b, "plain2"), [])}
            names = timed[0]["stage_names"]
            stage = [statistics.median(statistics.median(rep[i] for rep in t["stages_s"])
                                       / t["steps"] for t in timed) for i in range(len(names))]
            wall_timed = statistics.median(per_step(t) for t in timed)
            c[b] = {
                "steps": first["steps"], "candidates": first["candidates"],
                "digest_consistent": len(digests) == 1,
                "us_per_step": statistics.median(per_step(t) for t in plain) * 1e6,
                "us_per_step_timed": wall_timed * 1e6,
                "per_step": {k: first[k] / first["steps"]
                             for k in ("contacts", "rows", "iterations")},
                "stages_us_per_step": dict(zip(names, (s * 1e6 for s in stage))),
                "outside_us_per_step": (wall_timed - sum(stage)) * 1e6,
                "stage_share_of_timed": dict(zip(names, (s / wall_timed for s in stage))),
                "timed_over_plain": bootstrap([per_step(t) / per_step(p)
                                               for t, p in zip(timed, plain)]),
            }
            if (b, "plain2") in trial:
                c[b]["aa_plain2_over_plain"] = bootstrap(
                    [per_step(q) / per_step(p) for q, p in zip(trial[(b, "plain2")], plain)])
        for b in builds[1:]:
            c[f"{b}_over_{ref}_per_step"] = bootstrap(
                [per_step(x) / per_step(p)
                 for x, p in zip(trial[(b, "plain")], trial[(ref, "plain")])])
    w = max((c[ref]["aa_plain2_over_plain"][2] - c[ref]["aa_plain2_over_plain"][1]) / 2
            for c in out["cases"].values())
    n = max(30, -(-30 * (w / 0.02) ** 2 // 1))
    out["aa_halfwidth"] = w
    out["rounds_needed"] = int(-(-n // 10) * 10)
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
    r.add_argument("--cpu", type=int, default=2)
    r.add_argument("--warmup", type=int, default=3)
    r.add_argument("--reps", type=int, default=10)
    r.add_argument("--reference", default="P")
    z = sub.add_parser("analyze")
    z.add_argument("json")
    z.add_argument("--out")
    a = ap.parse_args()
    run(a) if a.cmd == "run" else analyze(a)


if __name__ == "__main__":
    main()
