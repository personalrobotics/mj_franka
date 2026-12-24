"""Scores #100's qualification predictions (bench/RELEASE_0_5.md, "Predictions" and amendments 5
and 6) from the collected results.

  q100_score.py FULL.json [RERUN.json [A6.json]]

FULL is the full run's release_0_5_q100.json, RERUN the amendment 5 re-run's, A6 amendment 6's
Q2 run's. Prints one line per
prediction, with its declared bound, the measured values and hit or miss, then the gate verdicts.
Exit 0 whatever is scored (a missed prediction is a result); 1 if a stage a prediction needs is
missing.
"""

import json
import statistics
import sys

NS = 1e9


def stage(r, name):
    d = r["stages"].get(name, {}).get("data")
    if d is None:
        sys.exit(f"stage {name} has no data")
    return d


def fits(r):
    return stage(r, "q2")["q2"]["fits"]


def line(name, bound, value, hit):
    print(f"{'hit ' if hit else 'MISS'}  {name}: {bound}; {value}")
    return hit


def q2_predictions(f, label):
    gated = {k: v["c_s"] * NS for k, v in f.items() if v["role"] == "gated"}
    worst = max(gated, key=gated.get)
    line(f"{label} c on every gated series", "<= 0.3 ns",
         f"max {gated[worst]:.3f} ns ({worst}); above 0.3 ns: "
         f"{sorted(k for k, c in gated.items() if c > 0.3) or 'none'}",
         all(c <= 0.3 for c in gated.values()))
    for k in sorted(k for k in f if k.startswith("pool:")):
        c = f[k]["c_s"] * NS
        line(f"{label} {k} c per candidate-tick", "in [2, 6] ns", f"{c:.3f} ns", 2 <= c <= 6)
    for k in sorted(k for k, v in f.items() if v["role"] == "control"):
        lo = 4 if k.startswith("torque") else 8  # Q2: TorquePool 4 ns, CartesianMotionPool pose 8
        c = f[k]["c_s"] * NS
        line(f"{label} control {k}", f">= {lo} ns", f"{c:.3f} ns", c >= lo)


def full(r):
    print("== full run predictions")
    line("1. Q1: every pair passes, the planted defect fails", "pass", stage(r, "q1")["pass"],
         stage(r, "q1")["pass"] is True)
    q2_predictions(fits(r), "2. Q2")
    ev = stage(r, "q3a_eval")
    # G3 is the amended one: q3a_eval's alloc check and q3a_g3's byte-count memory figure (G3
    # amendment 2). q3a_eval's own g3 memory entry is the superseded kB figure and is not scored.
    g = {"G1": ev["g1_pass"], "G2": ev["g2_pass"],
         "G3": ev["g3"]["alloc"]["pass"] and stage(r, "q3a_g3")["g3_amended"]["all_pass"]}
    line("3. Q3a: G1, G2 and G3 pass", "all pass", g, all(g.values()))
    g1 = {u: v["ratio"] for u, v in ev["g1"].items()}
    out = [u for u, v in ev["g1"].items() if not v["outputs_equal"]]
    out += [u for u, v in ev["g2"].items() if not v["outputs_equal"]]
    line("3. Q3a: every G1 ratio", "in [0.98, 1.02]",
         f"{min(g1.values()):.4f} to {max(g1.values()):.4f}",
         all(0.98 <= x <= 1.02 for x in g1.values()))
    g2 = {u: v["quotient_median"] for u, v in ev["g2"].items()}
    line("3. Q3a: every G2 quotient", "in [0.98, 1.02]",
         f"{min(g2.values()):.4f} to {max(g2.values()):.4f}",
         all(0.98 <= x <= 1.02 for x in g2.values()))
    line("3. Q3a: every output equal", "equal", f"unequal: {out or 'none'}", not out)
    for w, hi in ((1, 1.03), (16, 1.05)):
        u = {k: v["median_ratio_B_over_A"] for k, v in stage(r, "q3b")["units"].items()
             if k.endswith(f":{w}")}
        line(f"4. Q3b: median ratio at {w} worker{'s' if w > 1 else ''}", f"in [1.00, {hi}]",
             f"{statistics.median(u.values()):.4f} (units {min(u.values()):.4f} to "
             f"{max(u.values()):.4f})", 1.00 <= statistics.median(u.values()) <= hi)
    u = {k: v["median_ratio_B_over_A"] for k, v in stage(r, "q3c")["units"].items()}
    line("5. Q3c: median ratio", "in [0.97, 1.02]",
         f"{statistics.median(u.values()):.4f} (units {min(u.values()):.4f} to "
         f"{max(u.values()):.4f})", 0.97 <= statistics.median(u.values()) <= 1.02)
    u = {k: v["ratio_of_ratios_median"] for k, v in stage(r, "q3d")["units"].items()}
    bad = sorted(k for k, x in u.items() if not 0.98 <= x <= 1.02)
    line("6. Q3d: every unit's ratio of ratios", "in [0.98, 1.02]",
         f"{min(u.values()):.4f} to {max(u.values()):.4f}; outside: {bad or 'none'}", not bad)
    m = stage(r, "q4")["modes"]
    bad = sorted(k for k, v in m.items() if not v["in_predicted_range"])
    line("Q4: memory per worker against ImpedancePool's", "in [0.9, 1.3]",
         f"{min(v['ratio_to_impedance'] for v in m.values()):.4f} to "
         f"{max(v['ratio_to_impedance'] for v in m.values()):.4f}; outside: {bad or 'none'}",
         not bad)


def rerun(r, f_full):
    print("== amendment 5 re-run predictions")
    q0, q1 = stage(r, "q0")["pass"], stage(r, "q1")["pass"]
    line("1. Q0 and Q1 pass", "pass", f"Q0 {q0}, Q1 {q1}", q0 is True and q1 is True)
    f = fits(r)
    gated = {k: v["c_s"] * NS for k, v in f.items() if v["role"] == "gated"}
    over = sorted(k for k, c in gated.items() if c > 1)
    line("2. Q2: c on every gated series", "<= 1 ns",
         f"max {max(gated.values()):.3f} ns; above 1 ns: {over or 'none'}", not over)
    d = [f[f"{s}-trace:B"]["c_s"] * NS - f[f"{s}:B"]["c_s"] * NS
         for s in sorted({k[:-len("-trace:B")] for k in f
                          if k.endswith("-trace:B") and "-f32" not in k})]
    line("2. Q2: median over the series of traced minus untraced Python c", "<= 0.3 ns",
         f"{statistics.median(d):.3f} ns over {len(d)} series", statistics.median(d) <= 0.3)
    nat = {k: abs(f[k]["c_s"] - f_full[k]["c_s"]) * NS for k in f
           if k.endswith(":A") and f[k]["role"] == "gated"}
    worst = max(nat, key=nat.get)
    line("2. Q2: native series repeat the full run's", "within 0.5 ns each",
         f"max difference {nat[worst]:.3f} ns ({worst})", all(x <= 0.5 for x in nat.values()))
    for k in sorted(k for k, v in f.items() if v["role"] == "control"):
        lo = 4 if k.startswith("torque") else 8
        c = f[k]["c_s"] * NS
        line(f"2. Q2: control {k}", f">= {lo} ns", f"{c:.3f} ns", c >= lo)
    g2 = stage(r, "q3a_g2")["units"]
    bad = sorted(u for u, v in g2.items() if not (v["pass"] and v["outputs_equal"]))
    line("3. G2 passes, every unit's outputs equal", "all", f"failing: {bad or 'none'}", not bad)


def a6(r):
    print("== amendment 6 Q2 predictions (20 pairs)")
    q = stage(r, "q2")["q2"]
    f = q["fits"]
    gated = {k: v for k, v in f.items() if v["role"] == "gated"}
    over = sorted(k for k, v in gated.items() if v["c_s"] > 1e-9)
    line("1. Q2 passes: c on every gated series", "<= 1 ns",
         f"max {max(v['c_s'] for v in gated.values()) * NS:.3f} ns; above 1 ns: {over or 'none'}",
         not over and q["verdict"] == "pass")
    d = [f[f"{s}-trace:B"]["c_s"] * NS - f[f"{s}:B"]["c_s"] * NS
         for s in sorted({k[:-len("-trace:B")] for k in f
                          if k.endswith("-trace:B") and "-f32" not in k})]
    m = statistics.median(d)
    line("2. median over the series of traced minus untraced Python c", "in [0.2, 0.7] ns",
         f"{m:.3f} ns over {len(d)} series", 0.2 <= m <= 0.7)
    for side, hi in (("B", 1.4), ("A", 0.4)):
        w = [(v["c_ci95_s"][1] - v["c_ci95_s"][0]) * NS for k, v in gated.items()
             if k.endswith(":" + side)]
        line(f"3. median 95% interval width, side {side}", f"<= {hi} ns",
             f"{statistics.median(w):.3f} ns (max {max(w):.3f})", statistics.median(w) <= hi)
    nat = {k: v["c_s"] * NS for k, v in gated.items() if k.endswith(":A")}
    line("4. every native gated c", "<= 0.7 ns", f"max {max(nat.values()):.3f} ns",
         all(c <= 0.7 for c in nat.values()))
    for k in sorted(k for k, v in f.items() if v["role"] == "control"):
        lo = 4 if k.startswith("torque") else 8
        c = f[k]["c_s"] * NS
        line(f"5. control {k}", f">= {lo} ns", f"{c:.3f} ns", c >= lo)
    print("reported: gated series whose interval's upper end is above 1 ns:",
          q.get("gated_ci_upper_above_gate"))
    for k, v in sorted(gated.items()):
        print(f"  {k:28s} c {v['c_s'] * NS:7.3f} ns  95% [{v['c_ci95_s'][0] * NS:7.3f}, "
              f"{v['c_ci95_s'][1] * NS:7.3f}]")


def main(argv):
    if len(argv) not in (2, 3, 4):
        sys.exit(__doc__)
    r = json.load(open(argv[1]))
    full(r)
    print("gates:", r["verdicts"], "complete", r["complete"])
    if len(argv) >= 3:
        rr = json.load(open(argv[2]))
        rerun(rr, fits(r))
        print("gates:", rr["verdicts"], "complete", rr["complete"])
    if len(argv) == 4:
        r6 = json.load(open(argv[3]))
        a6(r6)
        print("gates:", r6["verdicts"], "complete", r6["complete"])


if __name__ == "__main__":
    main(sys.argv)
