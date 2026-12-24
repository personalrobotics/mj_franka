"""The gates and predictions of bench/impedance_prep.md, from a run's summaries (#153).

    python impedance_prep_eval.py <run dir> <checks.json> [<B worktree>]

Reads c-python, c-native, c-residual-B, c-residual-A and s-python (each with summary.json), and
calibration.jsonl. With the B worktree, it also compares the calibration rule's threshold with
the constant in src/impedance.cpp. Writes checks.json and prints one line per check. Exits 1 only
when an input is missing or malformed. A failed gate is a result, written down.
"""

import json
import math
import re
import sys
from pathlib import Path


def load(run, name):
    return json.loads((run / name / "summary.json").read_text())


def units(summary, pred=lambda u: True):
    return {u: v for u, v in summary["units"].items() if pred(u)}


def kind(u):
    return u.split(":")[0]


def workers(u):
    return int(u.split(":")[-1])


def impedance(u):
    return kind(u).startswith("impedance")


def traced(u):
    return kind(u).endswith("-trace")


def within(x, lo, hi):
    return lo <= x <= hi


def main(run, out, wtb=None):
    run = Path(run)
    py, nat = load(run, "c-python"), load(run, "c-native")
    rb, ra = load(run, "c-residual-B"), load(run, "c-residual-A")
    sw = json.loads((run / "s-python" / "summary.json").read_text())
    cal = [json.loads(line) for line in (run / "calibration.jsonl").read_text().splitlines()]
    res = {"run": str(run), "gates": {}, "predictions": {}, "outputs_equal": {}}

    for name, s in [("python", py), ("native", nat), ("residual-B", rb), ("residual-A", ra)]:
        res["outputs_equal"][name] = all(v["outputs_equal"] for v in s["units"].values())
    res["outputs_equal"]["sweep"] = all(v["outputs_equal"] for v in sw["points"].values())

    def summary_of(s, pred):
        return {u: {"median": v["median_ratio_B_over_A"], "ci95": v["ci95"]}
                for u, v in units(s, pred).items()}

    # gates
    worst = max(v["ci95"][1] for s in (py, nat) for v in s["units"].values())
    res["gates"]["no_regression"] = {"limit": 1.01, "worst_upper": worst, "pass": worst <= 1.01}
    imp16 = summary_of(py, lambda u: impedance(u) and workers(u) == 16)
    up = max(v["ci95"][1] for v in imp16.values())
    res["gates"]["improvement"] = {"limit": 0.97, "worst_upper": up, "pass": up < 0.97,
                                   "units": imp16}
    r16 = summary_of(rb, lambda u: workers(u) == 16)
    up = max(v["ci95"][1] for v in r16.values())
    res["gates"]["residual_removed"] = {"limit": 1.03, "worst_upper": up, "pass": up <= 1.03,
                                        "units": r16}
    res["gates"]["outputs_equal"] = {"pass": all(res["outputs_equal"].values())}

    # predictions: (name, units, low, high)
    P = res["predictions"]

    def score(name, s, pred, lo, hi):
        m = summary_of(s, pred)
        P[name] = {"range": [lo, hi], "held": all(within(v["median"], lo, hi) for v in m.values()),
                   "medians": [min(v["median"] for v in m.values()),
                               max(v["median"] for v in m.values())], "units": m}

    score("1 python impedance 16 no trace", py,
          lambda u: impedance(u) and workers(u) == 16 and not traced(u), 0.90, 0.95)
    score("1 python impedance 16 trace", py,
          lambda u: impedance(u) and workers(u) == 16 and traced(u), 0.86, 0.93)
    score("2 python impedance 1 and pool", py,
          lambda u: not impedance(u) or workers(u) == 1, 0.99, 1.005)
    score("3 native impedance 16", nat, lambda u: impedance(u) and workers(u) == 16, 0.980, 1.000)
    score("3 native impedance 1 and pool", nat,
          lambda u: not impedance(u) or workers(u) == 1, 0.995, 1.005)
    score("4 residual B 16", rb, lambda u: workers(u) == 16, 0.98, 1.03)
    score("4 residual B 1", rb, lambda u: workers(u) == 1, 0.98, 1.02)
    score("4 residual A 16", ra, lambda u: workers(u) == 16, 1.08, 1.18)
    big = sw["points"]["impedance:free:64:1000:16"]
    small = {p: sw["points"][p]["median_ratio_B_over_A"]
             for p in ("impedance:free:1:10:16", "impedance:free:16:10:16",
                       "impedance:free:16:100:16")}
    P["5 sweep 64x1000 at 16, A - B >= 1.5 ms"] = {
        "A_minus_B_s": -big["added_s"], "held": -big["added_s"] >= 1.5e-3}
    P["5 sweep small points at 16 in [0.98, 1.02]"] = {
        "medians": small, "held": all(within(v, 0.98, 1.02) for v in small.values())}
    res["sweep"] = {p: {"median": v["median_ratio_B_over_A"], "ci95": v["ci95"],
                        "added_s": v["added_s"]} for p, v in sw["points"].items()}

    # calibration
    per = max(c["break_even_values_per_worker"] for c in cal)
    rule = 1 << math.ceil(math.log2(per))
    res["calibration"] = {"runs": cal, "largest_per_worker": per, "rule_threshold": rule}
    if wtb:
        src = (Path(wtb) / "src" / "impedance.cpp").read_text()
        k = int(re.search(r"kParallelCheckValuesPerWorker = size_t\(1\) << (\d+);", src).group(1))
        res["calibration"]["constant"] = 1 << k
        res["calibration"]["constant_is_rule"] = (1 << k) == rule

    tmp = Path(out).with_suffix(".tmp")
    tmp.write_text(json.dumps(res, indent=1) + "\n")
    tmp.rename(out)
    for g, v in res["gates"].items():
        print(f"gate {g}: {'PASS' if v['pass'] else 'FAIL'}"
              + (f" (worst upper {v['worst_upper']:.4f}, limit {v['limit']})" if "limit" in v else ""))
    for p, v in P.items():
        extra = f" medians {v['medians'][0]:.4f}-{v['medians'][1]:.4f}" if "range" in v else ""
        print(f"prediction {p}: {'held' if v['held'] else 'missed'}{extra}")
    print(f"calibration: largest per-worker break-even {per:.0f}, rule {rule}",
          f"constant {res['calibration'].get('constant')}")


if __name__ == "__main__":
    if len(sys.argv) not in (3, 4):
        sys.exit(__doc__)
    main(*sys.argv[1:])
