"""#105's gates for a 0.5 candidate against the frozen baseline (bench/RELEASE_0_5.md).

  rollout_gates.py python OUT PAIRS CPUS MODELS NA=<l> PA=<l> NB=<l> PB=<l> UNIT [UNIT ...]
  rollout_gates.py evaluate OUT G1_DIR G2_DIR CTEST_LOG BASELINE_JSON

`python` runs G2's paired rounds. It has four launchers: native and Python on the baseline (NA, PA)
and on the candidate (NB, PB), each as in bench/rollout_compare.py, whose process runner, settings
(3 warmup, 10 timed repetitions, the median repetition) and bootstrap it reuses. Within a pair the
units rotate as there, and the four arms run in the order NA PA NB PB on even pairs and PB NB PA NA
on odd ones. Per pair and unit, r_A = PA/NA and r_B = PB/NB, and the gate statistic is the paired
difference d = r_B - 1.05 r_A, with the median and its bootstrap interval. The quotient
r_B / r_A is reported alongside. All four arms must give one digest per unit in every pair, and
all four the same digest. Every process's output is kept in OUT, which must not exist. Writes
OUT/summary.json; exit 1 on an operational failure.

`evaluate` applies G1-G3 to rollout_compare.py's summary for G1 (A the baseline, B the candidate),
this script's G2 summary and the candidate's ctest log, and writes OUT (JSON). The frozen baseline
JSON gives the A/A reference for the memory figure. A failed gate is a result, not an operational
failure: the exit status is 0 whenever the evaluation itself completes.
"""

import json
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from rollout_compare import REPS, WARMUP, boot, load, run  # noqa: E402

ARMS = ("NA", "PA", "NB", "PB")
CASES = ("pool-free", "pool-contact", "impedance-free", "impedance-contact",
         "impedance-free-trace", "impedance-contact-trace")


def python_gate(out, pairs, cpus, models, launchers, units):
    out = Path(out)
    out.mkdir(parents=True)
    arms = dict(x.split("=", 1) for x in launchers)
    if sorted(arms) != sorted(ARMS):
        sys.exit(f"launchers must be {ARMS}: {sorted(arms)}")
    rows = {u: {x: [] for x in ARMS} for u in units}
    t0 = time.time()
    for i in range(int(pairs)):
        k = i % len(units)
        order = ARMS if i % 2 == 0 else ARMS[::-1]
        for u in units[k:] + units[:k]:
            for x in order:
                rows[u][x].append(run(arms[x], cpus, u, models,
                                      out / f"{i:02d}-{u.replace(':', '_')}-{x}.json"))
        print(f"pair {i} {time.strftime('%T')} elapsed {time.time() - t0:.0f} s load {load()}",
              flush=True)
    res = {"pairs": int(pairs), "launchers": arms, "models": models, "cpus": cpus, "reps": REPS,
           "warmup": WARMUP, "statistic": "d = r_B - 1.05 r_A, r = Python/native per build",
           "units": {}}
    for u in units:
        r = rows[u]
        dig = {x: sorted({j["output_fnv1a"] for j in r[x]}) for x in ARMS}
        for x in ARMS:
            if len(dig[x]) != 1:
                print(f"FAILED {u}: {x}'s outputs differ between pairs: {dig[x]}", flush=True)
                sys.exit(1)
        med = {x: [statistics.median(j["seconds"]) for j in r[x]] for x in ARMS}
        ra = [p / n for n, p in zip(med["NA"], med["PA"], strict=True)]
        rb = [p / n for n, p in zip(med["NB"], med["PB"], strict=True)]
        d = [b - 1.05 * a for a, b in zip(ra, rb, strict=True)]
        q = [b / a for a, b in zip(ra, rb, strict=True)]
        dm, dci = boot(d)
        qm, qci = boot(q)
        am, aci = boot(ra)
        bm, bci = boot(rb)
        res["units"][u] = {
            "d_median": dm, "d_ci95": dci, "pass": dci[1] <= 0,
            "quotient_median": qm, "quotient_ci95": qci,
            "r_A_median": am, "r_A_ci95": aci, "r_B_median": bm, "r_B_ci95": bci,
            "outputs_equal": len({dig[x][0] for x in ARMS}) == 1, "digest": dig,
            "median_s": {x: statistics.median(med[x]) for x in ARMS},
            "peak_rss_kb": {x: statistics.median(j["peak_rss_kb"] for j in r[x]) for x in ARMS},
            "r_A": ra, "r_B": rb,
        }
        v = res["units"][u]
        print(f"{u}: r_A {am:.4f} r_B {bm:.4f} r_B/r_A {qm:.4f} [{qci[0]:.4f}, {qci[1]:.4f}] "
              f"d {dm:+.4f} [{dci[0]:+.4f}, {dci[1]:+.4f}] pass {v['pass']} "
              f"outputs_equal {v['outputs_equal']}", flush=True)
    tmp = out / "summary.json.tmp"
    tmp.write_text(json.dumps(res, indent=1) + "\n")
    tmp.rename(out / "summary.json")


def per_worker(units, case, robot, x):
    """(peak at 16 workers - peak at 1) / 15, in kB, from medians over pairs."""
    one, many = units[f"{case}:{robot}:1"], units[f"{case}:{robot}:16"]
    return (many["peak_rss_kb"][x] - one["peak_rss_kb"][x]) / 15


def evaluate(out, g1_dir, g2_dir, ctest_log, baseline_json):
    g1 = json.loads((Path(g1_dir) / "summary.json").read_text())
    g2 = json.loads((Path(g2_dir) / "summary.json").read_text())
    base = json.loads(Path(baseline_json).read_text())["stages"]["B1"]["units"]
    log = Path(ctest_log).read_text()
    res = {"g1": {}, "g2": {}, "g3": {"memory": {}}}
    for u, v in g1["units"].items():
        res["g1"][u] = {"outputs_equal": v["outputs_equal"], "ratio": v["median_ratio_B_over_A"],
                        "ci95": v["ci95"], "pass": v["outputs_equal"] and v["ci95"][1] <= 1.05}
    for u, v in g2["units"].items():
        res["g2"][u] = {k: v[k] for k in ("d_median", "d_ci95", "pass", "quotient_median",
                                          "quotient_ci95", "r_A_median", "r_B_median",
                                          "outputs_equal")}
        res["g2"][u]["pass"] = v["pass"] and v["outputs_equal"]
    for c in CASES:
        for r in ("panda", "fr3"):
            a, b = per_worker(g1["units"], c, r, "A"), per_worker(g1["units"], c, r, "B")
            aa = per_worker(base, c, r, "B") / per_worker(base, c, r, "A")
            res["g3"]["memory"][f"{c}:{r}"] = {"per_worker_kb": {"A": a, "B": b}, "ratio": b / a,
                                               "pass": b <= 1.10 * a, "frozen_b1_aa_ratio": aa}
    alloc = [ln for ln in log.splitlines() if " alloc " in ln and "Test" in ln and "#" in ln]
    res["g3"]["alloc"] = {"lines": alloc,
                          "pass": len(alloc) == 1 and "Passed" in alloc[0]}
    res["g3"]["pass"] = res["g3"]["alloc"]["pass"] and all(
        v["pass"] for v in res["g3"]["memory"].values())
    for g in ("g1", "g2"):
        res[f"{g}_pass"] = all(v["pass"] for v in res[g].values())
    res["g3_pass"] = res["g3"]["pass"]
    for u, v in res["g1"].items():
        print(f"G1 {u}: {v['ratio']:.4f} [{v['ci95'][0]:.4f}, {v['ci95'][1]:.4f}] "
              f"outputs_equal {v['outputs_equal']} pass {v['pass']}")
    for u, v in res["g2"].items():
        print(f"G2 {u}: r_A {v['r_A_median']:.4f} r_B {v['r_B_median']:.4f} "
              f"d {v['d_median']:+.4f} [{v['d_ci95'][0]:+.4f}, {v['d_ci95'][1]:+.4f}] "
              f"pass {v['pass']}")
    for u, v in res["g3"]["memory"].items():
        print(f"G3 {u}: {v['per_worker_kb']['A']:.1f} -> {v['per_worker_kb']['B']:.1f} kB/worker, "
              f"ratio {v['ratio']:.3f} (frozen B1 A/A {v['frozen_b1_aa_ratio']:.3f}) "
              f"pass {v['pass']}")
    print(f"G3 alloc: {res['g3']['alloc']['lines']} pass {res['g3']['alloc']['pass']}")
    print(f"G1 {res['g1_pass']}  G2 {res['g2_pass']}  G3 {res['g3_pass']}")
    tmp = Path(str(out) + ".tmp")
    tmp.write_text(json.dumps(res, indent=1) + "\n")
    tmp.rename(out)


if __name__ == "__main__":
    if len(sys.argv) >= 11 and sys.argv[1] == "python":
        python_gate(*sys.argv[2:6], sys.argv[6:10], sys.argv[10:])
    elif len(sys.argv) == 7 and sys.argv[1] == "evaluate":
        evaluate(*sys.argv[2:])
    else:
        sys.exit(__doc__)
