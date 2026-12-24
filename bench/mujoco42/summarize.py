"""#154: summarize a study run (bench/mujoco42/PROTOCOL.md).

    python -I summarize.py <run dir>

Reads T1's and T2's summary.json (bench/rollout_compare.py), the fidelity and audit reports, and
writes <run dir>/summary.json and summary.md: per unit, the absolute medians and p95 per batch,
throughput, steps and early exits, and the speedup time(3.14) / time(4.2) with the reciprocal of
B/A's 95% interval; whether the unit is fixed work (equal steps) or end-to-end; the speedup per
physics step where they differ; each Python unit against its native counterpart; the primary
workloads' guidance band; the fidelity tolerances' verdicts.
"""

import json
import statistics
import sys
from pathlib import Path

PRIMARY = ("pool-contact", "impedance-contact", "sphere-mpc", "pusht-free", "pusht-contact")
BANDS = ((1.10, "defer"), (1.20, "schedule after 0.5"), (1.40, "consider for 0.5"),
         (float("inf"), "prioritize migration review"))


def band(x):
    return next(name for lim, name in BANDS if x < lim)


def items_of(stage_dir, unit):
    f = next(stage_dir.glob(f"00-{unit.replace(':', '_')}-A.json"))
    return json.loads(f.read_text())["items"]


def stage(run, name):
    d = run / name
    s = json.loads((d / "summary.json").read_text())
    rows = {}
    for u, v in s["units"].items():
        lo, hi = v["ci95"]
        a, b = v["median_s"]["A"], v["median_s"]["B"]
        fixed = v["steps"]["A"] == v["steps"]["B"]
        n = items_of(d, u)
        rows[u] = {
            "median_s": v["median_s"], "p95_s": v["p95_s"], "speedup": 1 / v["median_ratio_B_over_A"],
            "ci95": [1 / hi, 1 / lo], "outputs_equal": v["outputs_equal"], "fixed_work": fixed,
            "steps": v["steps"], "early": v["early"], "periods": v["periods"],
            "per_step_speedup": (a / v["steps"]["A"]) / (b / v["steps"]["B"]) if v["steps"]["A"] and v["steps"]["B"] else None,
            "steps_per_s": {x: v["steps"][x] / v["median_s"][x] for x in "AB"},
            "candidates_per_s": {x: n / v["median_s"][x] for x in "AB"},
            "items": n, "peak_rss_kb": v["peak_rss_kb"],
        }
    return s, rows


def main(run):
    run = Path(run)
    t1s, t1 = stage(run, "t1-native")
    t2s, t2 = stage(run, "t2-python")
    prim = {u: r for u, r in t1.items() if u.split(":")[0] in PRIMARY}
    med = statistics.median(r["speedup"] for r in prim.values())
    py = {u: {"python": r["speedup"], "native": t1[u]["speedup"], "python_over_native": r["speedup"] / t1[u]["speedup"]}
          for u, r in t2.items()}
    fid = json.loads((run / "fidelity.json").read_text())
    out = {"run": run.name, "pairs": t1s["pairs"], "t1": t1, "t2": t2, "python_vs_native": py,
           "primary": {"units": sorted(prim), "median_speedup": med, "band": band(med),
                       "min": min(r["speedup"] for r in prim.values()),
                       "max": max(r["speedup"] for r in prim.values()),
                       "bands": {u: band(r["speedup"]) for u, r in prim.items()}},
           "within_engine": fid["within_engine_pass"]}
    (run / "summary.json").write_text(json.dumps(out, indent=1) + "\n")
    lines = ["| Unit | 3.14 median (ms) | 4.2 median (ms) | Speedup [95% CI] | Steps A/B | Early A/B | Fixed work |",
             "|---|---|---|---|---|---|---|"]
    for u, r in sorted(t1.items()):
        lines.append(f"| `{u}` | {r['median_s']['A'] * 1e3:.2f} | {r['median_s']['B'] * 1e3:.2f} | "
                     f"{r['speedup']:.3f} [{r['ci95'][0]:.3f}, {r['ci95'][1]:.3f}] | {r['steps']['A']}/{r['steps']['B']} | "
                     f"{r['early']['A']}/{r['early']['B']} | {'yes' if r['fixed_work'] else 'no'} |")
    lines += ["", "| Python unit | Python speedup | Native speedup | Python/native |", "|---|---|---|---|"]
    for u, r in sorted(py.items()):
        lines.append(f"| `{u}` | {r['python']:.3f} | {r['native']:.3f} | {r['python_over_native']:.3f} |")
    lines += ["", f"Primary median speedup {med:.3f} ({band(med)}), range {out['primary']['min']:.3f}-{out['primary']['max']:.3f}"]
    (run / "summary.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main(sys.argv[1])
