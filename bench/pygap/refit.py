"""Refit #100's Q2 from a sweep's per-process outputs, with each c's bootstrap interval.

  refit.py SWEEP_DIR OUT.json

SWEEP_DIR is a sweep.py OUT directory (its summary.json and per-process outputs). For each point
and side, the per-pair values are each process's median repetition of self_run_s, in pair order,
and their median must equal the summary's. Every fit's c must equal the summary's to 1e-18 s.
Then the intervals are those of sweep.py's q2() (amendment 6). Writes OUT.json; prints each fit.
"""

import json
import statistics
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sweep  # noqa: E402


def main(d, out):
    d = Path(d)
    summ = json.loads((d / "summary.json").read_text())
    res = {"points": {}}
    for p, v in summ["points"].items():
        pairs = {}
        for x in v["sides"]:
            fs = sorted(d.glob(f"*-{p.replace(':', '_')}-{x}.json"), key=lambda f: int(f.name[:2]))
            if len(fs) != summ["pairs"]:
                sys.exit(f"{p} {x}: {len(fs)} process outputs, expected {summ['pairs']}")
            js = [json.loads(f.read_text().strip().splitlines()[-1]) for f in fs]
            pairs[x] = [statistics.median(j["self_run_s"]) for j in js]
            if statistics.median(pairs[x]) != v["self_run_s"][x]:
                sys.exit(f"{p} {x}: per-pair values do not give the summary's median")
        res["points"][p] = {"sides": v["sides"], "self_run_s": v["self_run_s"],
                            "self_run_s_pairs": pairs}
    q = sweep.q2(res, list(summ["points"]))
    for k, v in q["fits"].items():
        if abs(v["c_s"] - summ["q2"]["fits"][k]["c_s"]) > 1e-18:
            sys.exit(f"{k}: refit c {v['c_s']} differs from the summary's")
    if q["verdict"] != summ["q2"]["verdict"]:
        sys.exit("the refit verdict differs from the summary's")
    fits = {k: {"role": v["role"], "c_ns": v["c_s"] * 1e9,
                "ci95_ns": [x * 1e9 for x in v["c_ci95_s"]]} for k, v in sorted(q["fits"].items())}
    for k, v in fits.items():
        print(f"{k:28s} {v['role']:9s} c {v['c_ns']:8.3f} ns  95% [{v['ci95_ns'][0]:8.3f}, "
              f"{v['ci95_ns'][1]:8.3f}]")
    print("verdict", q["verdict"])
    Path(out).write_text(json.dumps({"pairs": summ["pairs"], "verdict": q["verdict"],
                                     "fits": fits}, indent=1) + "\n")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(*sys.argv[1:])
