"""Paired sweep of candidate count and horizon for the Python/native gap (bench/pygap/README.md).

  sweep.py OUT PAIRS CPUS MODEL ROBOT A=<launcher> B=<launcher> POINT [POINT ...]

A launcher takes gap_bench's arguments (bench/pygap/gap_bench.cpp, or a wrapper running
gap_bench.py). A POINT is series:scene:n:T:workers, e.g. impedance-trace:free:64:1000:16, with
":B" appended for a point only side B runs (the Python side's planted control). Pairs alternate
AB and BA; points rotate within a pair; each process warms up 3 repetitions and times 10, and its
value is its median repetition, as bench/rollout_compare.py does. Per point: the median B/A ratio
with a percentile bootstrap interval over pairs (10,000 resamples, seed 0), the added seconds
B - A, and the medians of the probes. Each side must give one digest per point, and the summary
says whether A's and B's are equal. Every process's output is kept in OUT, which must not exist.
Progress: one line per pair, with the elapsed time and the completed and total processes.

#100's Q2 (bench/RELEASE_0_5.md, its amendments 2 and 3): per series and side, the calling
thread's on-CPU seconds per call (self_run_s, schedstat; #153's thread_run_s is the other
threads') at the fit horizons (1000, 2000 and 4000 periods; Pool: 100, 200 and 400 ticks), each
the median over pairs of a process's median repetition, are fit by least squares to t = a + c n T.
c is per candidate-period (Pool: per candidate-tick, and per 1 ms period as c / 10). Gate: c <= 1
ns on every series but Pool's and the control's, on both sides; the control (series with -f32)
must exceed 1 ns on every series, or Q2 is void. Beside each c, its 95% percentile bootstrap
interval over pairs (amendment 6): 10,000 resamples of the pair indices, seed 0, one draw shared by
a series' three horizons, each refit. The interval is reported, not gated. Writes OUT/summary.json
atomically; exit 1 on an operational failure (a failed gate is a result).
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


GATE_S = 1e-9
FIT_T = {"pool": (100, 200, 400)}
FIT_T_DEFAULT = (1000, 2000, 4000)


def fit(rows):
    """Least squares t = a + c n T over (n, T, t) rows."""
    X = np.array([[1.0, n * T] for n, T, _ in rows])
    t = np.array([x for _, _, x in rows])
    coef, *_ = np.linalg.lstsq(X, t, rcond=None)
    return {"a_s": float(coef[0]), "c_s": float(coef[1]),
            "max_abs_residual_s": float(np.max(np.abs(X @ coef - t)))}


def c_ci(cols, nT):
    """95% percentile bootstrap interval of the fit's c: cols[k] holds horizon k's per-pair values
    (pair order), nT[k] its n T. One resample of the pair indices serves every horizon."""
    X = np.array([[1.0, x] for x in nT])
    w = np.linalg.pinv(X)[1]
    rng, P = random.Random(0), len(cols[0])
    b = sorted(float(w @ [statistics.median(col[i] for i in idx) for col in cols])
               for idx in (rng.choices(range(P), k=P) for _ in range(10000)))
    return [b[249], b[9749]]


def q2(res, points):
    """#100's Q2 fits and gate from the summary's points."""
    out = {"field": "self_run_s", "gate_s": GATE_S, "fits": {}}
    series = sorted({p.split(":")[0] for p in points})
    for x in "AB":
        for name in series:
            kernel = name.replace("-trace", "").replace("-f32", "")
            want = FIT_T.get(kernel, FIT_T_DEFAULT)
            rows, cols = [], []
            for p in points:
                f = p.split(":")
                if f[0] != name or int(f[3]) not in want or x not in res["points"][p]["sides"]:
                    continue
                rows.append((int(f[2]), int(f[3]), res["points"][p]["self_run_s"][x]))
                cols.append(res["points"][p].get("self_run_s_pairs", {}).get(x))
            if len(rows) != len(want):
                continue
            v = fit(rows)
            if all(cols):
                v["c_ci95_s"] = c_ci(cols, [n * T for n, T, _ in rows])
            v["T"] = list(want)
            if kernel == "pool":
                v["c_per_tick_s"], v["c_per_period_s"] = v["c_s"], v["c_s"] / 10
                v["role"] = "reported"
            elif "-f32" in name:
                v["role"], v["pass"] = "control", v["c_s"] > GATE_S
            else:
                v["role"], v["pass"] = "gated", v["c_s"] <= GATE_S
            out["fits"][f"{name}:{x}"] = v
    gated = [v for v in out["fits"].values() if v["role"] == "gated"]
    control = [v for v in out["fits"].values() if v["role"] == "control"]
    out["gated_pass"] = bool(gated) and all(v["pass"] for v in gated)
    out["gated_ci_upper_above_gate"] = sorted(  # reported, not gated (amendment 6)
        k for k, v in out["fits"].items() if v["role"] == "gated" and "c_ci95_s" in v
        and v["c_ci95_s"][1] > GATE_S)
    out["control_fails_q2"] = bool(control) and all(v["pass"] for v in control)
    out["verdict"] = ("void" if not out["control_fails_q2"]
                      else "pass" if out["gated_pass"] else "fail")
    return out


def main(out, pairs, cpus, model, robot, a, b, points):
    out = Path(out)
    out.mkdir(parents=True)
    sides = {"A": a.split("=", 1)[1], "B": b.split("=", 1)[1]}
    only = {p: ("B" if p.endswith(":B") else "AB") for p in points}
    points = [p[:-2] if p.endswith(":B") else p for p in points]
    only = {(p[:-2] if p.endswith(":B") else p): v for p, v in only.items()}
    rows = {p: {"A": [], "B": []} for p in points}
    total = int(pairs) * sum(len(v) for v in only.values())
    done = 0
    t0 = time.time()
    for i in range(int(pairs)):
        k = i % len(points)
        for p in points[k:] + points[:k]:
            for x in ("AB" if i % 2 == 0 else "BA"):
                if x not in only[p]:
                    continue
                rows[p][x].append(run(sides[x], cpus, p, model, robot,
                                      out / f"{i:02d}-{p.replace(':', '_')}-{x}.json"))
                done += 1
        print(f"pair {i} {time.strftime('%T')} elapsed {time.time() - t0:.0f} s, "
              f"{done} of {total} processes", flush=True)
    res = {"pairs": int(pairs), "sides": sides, "model": model, "robot": robot, "cpus": cpus,
           "reps": REPS, "warmup": WARMUP, "points": {}, "fits": {}}
    for p in points:
        r = rows[p]
        if only[p] == "B":
            dig = sorted({j["output_fnv1a"] for j in r["B"]})
            if len(dig) != 1:
                print(f"FAILED {p}: B's outputs differ between pairs: {dig}", flush=True)
                sys.exit(1)
            res["points"][p] = {
                "sides": "B", "digest": {"B": dig},
                "median_s": {"B": statistics.median(statistics.median(j["seconds"])
                                                    for j in r["B"])},
                "self_run_s": {"B": statistics.median(statistics.median(j["self_run_s"])
                                                      for j in r["B"])},
                "self_run_s_pairs": {"B": [statistics.median(j["self_run_s"]) for j in r["B"]]},
                "probes": {"B": {q: statistics.median(statistics.median(j[q]) for j in r["B"])
                                 for q in PROBES}}}
            print(f"{p} (B only): self_run_s {res['points'][p]['self_run_s']['B']:.6f}",
                  flush=True)
            continue
        dig = {x: sorted({j["output_fnv1a"] for j in r[x]}) for x in "AB"}
        for x in "AB":
            if len(dig[x]) != 1:
                print(f"FAILED {p}: {x}'s outputs differ between pairs: {dig[x]}", flush=True)
                sys.exit(1)
        med = {x: [statistics.median(j["seconds"]) for j in r[x]] for x in "AB"}
        ratio = [bb / aa for aa, bb in zip(med["A"], med["B"], strict=True)]
        m, ci = boot(ratio)
        v = {"sides": "AB", "digest": dig,
             "self_run_s": {x: statistics.median(statistics.median(j["self_run_s"]) for j in r[x])
                            for x in "AB"},
             "self_run_s_pairs": {x: [statistics.median(j["self_run_s"]) for j in r[x]]
                                  for x in "AB"},
             "median_ratio_B_over_A": m, "ci95": ci, "outputs_equal": dig["A"] == dig["B"],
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
    res["q2"] = q2(res, points)
    for key, v in sorted(res["q2"]["fits"].items()):
        extra = (f" ({v['c_per_period_s'] * 1e9:.3f} ns per 1 ms period)"
                 if "c_per_period_s" in v else "")
        if "c_ci95_s" in v:
            extra += f" [{v['c_ci95_s'][0] * 1e9:.3f}, {v['c_ci95_s'][1] * 1e9:.3f}]"
        print(f"fit {key}: c {v['c_s'] * 1e9:.3f} ns{extra}, a {v['a_s'] * 1e3:.3f} ms, "
              f"{v['role']}{'' if 'pass' not in v else ' pass' if v['pass'] else ' FAIL'}",
              flush=True)
    print(f"Q2 {res['q2']['verdict']}: gated pass {res['q2']['gated_pass']}, "
          f"control fails Q2 {res['q2']['control_fails_q2']}", flush=True)
    tmp = out / "summary.json.tmp"
    tmp.write_text(json.dumps(res, indent=1) + "\n")
    tmp.rename(out / "summary.json")


if __name__ == "__main__":
    if len(sys.argv) < 9:
        sys.exit(__doc__)
    main(*sys.argv[1:8], sys.argv[8:])
