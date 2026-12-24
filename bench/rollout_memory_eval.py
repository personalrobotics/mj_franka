"""G3 amended (bench/RELEASE_0_5.md): the gate, the controls and the diagnosis from a run's files.

    python rollout_memory_eval.py <run dir> <out.json>

The run dir holds m/<arm>/<case>:<robot>:<workers>/<k>.json, one rollout_memory line per process,
for the arms A, A2 (0.4.0 twice), B (#151), B15 and B05 (#151 with 15% and 5% retained per
worker), and diag/<env>/<workers>/<k>.json, one frozen rollout_bench line per process. Writes
out.json and prints one line per comparison. Exits 1 only when an input is missing or malformed.
"""

import json
import statistics
import sys
from pathlib import Path

LIMIT = 1.10
TOL_BYTES = 64  # amendment 2: identical-build per-worker tolerance, bytes
CASES = ["pool-free", "pool-contact", "impedance-free", "impedance-contact",
         "impedance-free-trace", "impedance-contact-trace"]
UNITS = [f"{c}:{r}" for r in ("panda", "fr3") for c in CASES]


def lines(d):
    files = sorted(d.glob("*.json"))
    if not files:
        raise SystemExit(f"no processes in {d}")
    return [json.loads(f.read_text()) for f in files]


def retained(j):
    p = j["phases"]
    return sum(p[k]["live_change_bytes"] for k in ("build", "first", "steady"))


def arm(run, name):
    out = {}
    for u in UNITS:
        per_w = {}
        for w in (1, 16):
            js = lines(run / "m" / name / f"{u}:{w}")
            rs = [retained(j) for j in js]
            p = [j["phases"] for j in js]
            per_w[w] = {
                "R": statistics.median(rs), "R_all": rs, "deterministic": len(set(rs)) == 1,
                "R_spread": max(rs) - min(rs),
                "setup_live": statistics.median(x["setup"]["live_change_bytes"] for x in p),
                "first": statistics.median(x["first"]["live_change_bytes"] for x in p),
                "steady_allocs": [x["steady"]["allocs"] for x in p],
                "transient": [x["first"]["high_above_start_bytes"] for x in p],
                "peak_rss_kb": [x["destroy"]["peak_rss_kb"] for x in p],
                "rss_change_kb": {k: [x[k]["rss_change_kb"] for x in p]
                                  for k in ("setup", "build", "first", "steady")},
            }
        out[u] = {"per_worker": (per_w[16]["R"] - per_w[1]["R"]) / 15,
                  "per_candidate": per_w[1]["first"] / 32,
                  "deterministic": per_w[1]["deterministic"] and per_w[16]["deterministic"],
                  "workers": per_w}
    return out


def compare(base, cand):
    units = {u: cand[u]["per_worker"] / base[u]["per_worker"] for u in UNITS}
    return {"ratios": units, "passes": {u: r <= LIMIT for u, r in units.items()},
            "all_pass": all(r <= LIMIT for r in units.values()),
            "all_fail": all(r > LIMIT for r in units.values()),
            "range": [min(units.values()), max(units.values())]}


def spread(js, key="peak_rss_kb"):
    v = [j[key] for j in js]
    return {"median": statistics.median(v), "min": min(v), "max": max(v), "n": len(v)}


def main(run, out):
    run = Path(run)
    arms = {a: arm(run, a) for a in ("A", "A2", "B", "B15", "B05")}
    res = {"limit": LIMIT, "arms": arms,
           "identical_build": compare(arms["A"], arms["A2"]),
           "regression_15": compare(arms["B"], arms["B15"]),
           "regression_05": compare(arms["B"], arms["B05"]),
           "g3_amended": compare(arms["A"], arms["B"]),
           "deterministic": {a: all(v["deterministic"] for v in x.values())
                             for a, x in arms.items()}}
    c = res
    regressions = c["regression_15"]["all_fail"] and c["regression_05"]["all_pass"]
    # Run 1's rule, kept and reported: identical-build ratios exactly 1.
    res["controls_valid_exact"] = (c["identical_build"]["all_pass"] and regressions
                                   and all(r == 1.0 for r in c["identical_build"]["ratios"].values()))
    # Amendment 2: |A2 - A| <= TOL_BYTES per worker on every unit.
    d = {u: arms["A2"][u]["per_worker"] - arms["A"][u]["per_worker"] for u in UNITS}
    res["identical_build"]["per_worker_diff_bytes"] = d
    res["identical_build"]["within_tolerance"] = all(abs(v) <= TOL_BYTES for v in d.values())
    res["tolerance_bytes"] = TOL_BYTES
    res["controls_valid"] = (c["identical_build"]["all_pass"] and regressions
                             and res["identical_build"]["within_tolerance"])
    res["R_spread_max"] = {a: max(y["R_spread"] for x in v.values() for y in x["workers"].values())
                           for a, v in arms.items()}
    diag = {}
    for env in sorted(p.name for p in (run / "diag").iterdir()):
        diag[env] = {}
        for w in (1, 16):
            js = lines(run / "diag" / env / str(w))
            diag[env][w] = spread(js)
        one, many = diag[env][1]["median"], diag[env][16]["median"]
        diag[env]["per_worker_kb_from_medians"] = (many - one) / 15
    res["diagnosis"] = diag
    tmp = Path(out).with_suffix(".tmp")
    tmp.write_text(json.dumps(res, indent=1) + "\n")
    tmp.rename(out)
    for k in ("identical_build", "regression_15", "regression_05", "g3_amended"):
        v = res[k]
        print(f"{k}: ratios {v['range'][0]:.4f}-{v['range'][1]:.4f}; "
              f"pass {sum(v['passes'].values())}/12")
    print(f"identical build, per worker A2 - A: {min(d.values()):.2f} to {max(d.values()):.2f} "
          f"bytes (tolerance {TOL_BYTES})")
    print(f"R spread over processes, largest per build: {res['R_spread_max']}")
    print(f"deterministic: {res['deterministic']}; controls valid: {res['controls_valid']} "
          f"(exact rule of run 1: {res['controls_valid_exact']})")
    for u in UNITS:
        a, b = arms["A"][u], arms["B"][u]
        print(f"  {u}: per worker A {a['per_worker']:.0f} B {b['per_worker']:.0f} B; per candidate "
              f"A {a['per_candidate']:.0f} B {b['per_candidate']:.0f}; steady allocs at 16 "
              f"A {a['workers'][16]['steady_allocs']} B {b['workers'][16]['steady_allocs']}")
    for env, d in diag.items():
        print(f"diagnosis {env}: peak RSS kB at 1 {d[1]}, at 16 {d[16]}")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(*sys.argv[1:])
