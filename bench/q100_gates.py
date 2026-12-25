"""#100's combined qualification (bench/RELEASE_0_5.md, its amendments 1-3): Q3d's paired rounds,
Q4's memory figures and the collected results.

  q100_gates.py q0 OUT.json DIR RUNS NAME [NAME ...]
  q100_gates.py q1 OUT.json PY_REPORT CPP_REPORT
  q100_gates.py q3d OUT PAIRS CPUS MODELS ROBOT NA=<l> PA=<l> NB=<l> PB=<l> WORKERS MODE [MODE ...]
  q100_gates.py q4 OUT.json RUN_DIR MODE [MODE ...]
  q100_gates.py collect OUT.json STAGES.json

q0: the correctness suite's gate from bench/siddh-qualify-100.sh's records: per NAME, DIR/NAME-<k>.exit
holds run k's exit status and DIR/NAME.cmp cmp's status on the two runs' reports. Pass: every run
exits 0 and, with RUNS = 2, every pair of reports is identical (a smoke run's single run is not a
gate).

q1: the mode switch's sections of tests/test_batch_kernels.py's report and of tests/batch_kernels's
(ctest), both arms: every check passes, 164 ordered pairs per arm and side, and the planted
switches (old state kept, start() skipped) present and failing every switch.

q3d: Python against native for each new mode, against ImpedancePool's on the same build. The
launchers are bench/rollout_compare.py's (NA and NB the same native build, PA and PB the same
Python one; A runs ImpedancePool's case, B the mode's). WORKERS is a comma-separated list. In each
pair and worker count, ImpedancePool's reference cell (impedance-contact, native and Python) runs
once and every mode's ratio is formed against it; the modes rotate within a pair, and the
reference runs first on even pairs and last on odd ones. Within a cell the arms run native then
Python on even pairs, Python then native on odd ones. Each process warms up 3 repetitions and
times 10 (its value the median repetition), as rollout_compare.py does. Per mode and worker count:
r_A = PA/NA, r_B = PB/NB and the ratio of ratios r_B / r_A, with the median and the percentile
bootstrap (10,000 resamples, seed 0). Each side must give one digest per case in every pair, and
native and Python the same. Progress: one line per pair. Writes OUT/summary.json atomically; exit 1
on an operational failure.

q4: memory per worker, (R(16) - R(1)) / 15, of each mode's <mode>-contact and of
impedance-contact, from RUN_DIR/<case>:<workers>/<k>.json (bench/rollout_memory.cpp's lines, R the
live change over build, first and steady, the median over the repeats), and each mode's ratio to
ImpedancePool's. Reported, not gated (prediction: [0.9, 1.3]).

collect: STAGES.json maps each stage to its summary file and status; writes OUT.json with every
summary inlined, "complete" true only if every stage is present and complete, and the verdicts
read from the summaries present.
"""

import hashlib
import json
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from rollout_compare import REPS, WARMUP, boot, load, run  # noqa: E402


def write(path, obj):
    path = Path(path)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(obj, indent=1) + "\n")
    tmp.rename(path)


def q0(out, d, runs, names):
    d, runs = Path(d), int(runs)
    res = {"runs": runs, "exits": {}, "cmp": {}}
    for n in names:
        res["exits"][n] = [int((d / f"{n}-{k}.exit").read_text()) for k in range(1, runs + 1)]
        if runs == 2:
            res["cmp"][n] = int((d / f"{n}.cmp").read_text())
    res["pass"] = (runs == 2 and all(x == [0, 0] for x in res["exits"].values())
                   and all(c == 0 for c in res["cmp"].values()))
    for n in names:
        print(f"Q0 {n}: exits {res['exits'][n]}, cmp {res['cmp'].get(n, 'n/a')}", flush=True)
    print(f"Q0 pass {res['pass']}", flush=True)
    write(out, res)


def q1(out, py_report, cpp_report):
    p = json.loads(Path(py_report).read_text())
    c = json.loads(Path(cpp_report).read_text())["mode switch"]
    res = {"python": {}, "cpp": {}, "pairs": {}, "planted": {}}
    for sec in ("mode switch: new parent", "mode switch: continuation", "mode switch: planted"):
        v = p.get(sec, {})
        res["python"][sec] = {"checks": len(v), "failed": [k for k, x in v.items() if not x["ok"]]}
    for r in ("panda", "fr3"):
        v = c.get(r, {})
        res["cpp"][r] = {"checks": len(v), "failed": [k for k, x in v.items() if not x]}
        new = p.get("mode switch: new parent", {})
        res["pairs"][r] = {
            "python": sum(k.startswith(f"{r}: ") and " -> " in k for k in new),
            "cpp": sum(k.startswith("mode switch: new parent: ") and " -> " in k for k in v)}
        planted = p.get("mode switch: planted", {})
        res["planted"][r] = {
            "python": sorted(k for k in planted if k.startswith(f"{r}: ") and planted[k]["ok"]),
            "cpp": sorted(k for k in v if k.startswith("mode switch: planted: ") and v[k])}
    res["pass"] = (all(not x["failed"] and x["checks"] for x in res["python"].values())
                   and all(not x["failed"] and x["checks"] for x in res["cpp"].values())
                   and all(x == {"python": 164, "cpp": 164} for x in res["pairs"].values())
                   and all(len(x["python"]) == 2 and len(x["cpp"]) == 2
                           for x in res["planted"].values()))
    for r in ("panda", "fr3"):
        print(f"Q1 {r}: pairs {res['pairs'][r]}, planted failing python {len(res['planted'][r]['python'])}"
              f" cpp {len(res['planted'][r]['cpp'])}, failed checks cpp {len(res['cpp'][r]['failed'])}",
              flush=True)
    print(f"Q1 pass {res['pass']}", flush=True)
    write(out, res)


def q3d(out, pairs, cpus, models, robot, launchers, workers, modes):
    out = Path(out)
    out.mkdir(parents=True)
    arms = dict(x.split("=", 1) for x in launchers)
    if sorted(arms) != ["NA", "NB", "PA", "PB"]:
        sys.exit("launchers must be NA PA NB PB")
    ws = [int(w) for w in workers.split(",")]
    ref = "impedance-contact"
    rows = {(c, w): {"N": [], "P": []} for w in ws for c in [ref] + [f"{m}-contact" for m in modes]}
    total, done, t0 = int(pairs) * len(rows) * 2, 0, time.time()
    for i in range(int(pairs)):
        k = i % len(modes)
        order = modes[k:] + modes[:k]
        sides = ("N", "P") if i % 2 == 0 else ("P", "N")
        for w in ws:
            cells = [f"{m}-contact" for m in order]
            cells = [ref] + cells if i % 2 == 0 else cells + [ref]
            for c in cells:
                for x in sides:
                    launcher = arms[x + ("A" if c == ref else "B")]
                    unit = f"{c}:{robot}:{w}"
                    rows[(c, w)][x].append(run(launcher, cpus, unit, models,
                                               out / f"{i:02d}-{unit.replace(':', '_')}-{x}.json"))
                    done += 1
        print(f"pair {i} {time.strftime('%T')} elapsed {time.time() - t0:.0f} s, {done} of "
              f"{total} processes, load {load()}", flush=True)
    res = {"pairs": int(pairs), "launchers": arms, "models": models, "robot": robot, "cpus": cpus,
           "reps": REPS, "warmup": WARMUP, "workers": ws, "reference": ref,
           "statistic": "(PB/NB) / (PA/NA), A ImpedancePool's cell of the same pair and workers",
           "cells": {}, "units": {}}
    med = {}
    for (c, w), r in rows.items():
        dig = {x: sorted({j["output_fnv1a"] for j in r[x]}) for x in "NP"}
        for x in "NP":
            if len(dig[x]) != 1:
                print(f"FAILED {c}:{w}: {x}'s outputs differ between pairs: {dig[x]}", flush=True)
                sys.exit(1)
        med[(c, w)] = {x: [statistics.median(j["seconds"]) for j in r[x]] for x in "NP"}
        res["cells"][f"{c}:{robot}:{w}"] = {
            "digest": dig, "outputs_equal": dig["N"] == dig["P"],
            "median_s": {x: statistics.median(med[(c, w)][x]) for x in "NP"},
            "early": {x: r[x][0]["early"] for x in "NP"}}
    for w in ws:
        a = med[(ref, w)]
        ra = [p / n for n, p in zip(a["N"], a["P"], strict=True)]
        for m in modes:
            b = med[(f"{m}-contact", w)]
            rb = [p / n for n, p in zip(b["N"], b["P"], strict=True)]
            q = [y / x for x, y in zip(ra, rb, strict=True)]
            qm, qci = boot(q)
            u = f"{m}-contact:{robot}:{w}"
            res["units"][u] = {
                "ratio_of_ratios_median": qm, "ci95": qci, "r_A_median": boot(ra)[0],
                "r_B_median": boot(rb)[0], "ratios": q,
                "outputs_equal": res["cells"][u]["outputs_equal"]
                and res["cells"][f"{ref}:{robot}:{w}"]["outputs_equal"]}
            print(f"{u}: (PB/NB)/(PA/NA) {qm:.4f} [{qci[0]:.4f}, {qci[1]:.4f}] "
                  f"outputs_equal {res['units'][u]['outputs_equal']}", flush=True)
    write(out / "summary.json", res)


def q4(out, run_dir, modes):
    run_dir = Path(run_dir)

    def R(case, w):
        files = sorted((run_dir / f"{case}:{w}").glob("*.json"))
        if not files:
            raise SystemExit(f"no processes in {run_dir / f'{case}:{w}'}")
        js = [json.loads(f.read_text()) for f in files]
        return statistics.median(sum(j["phases"][k]["live_change_bytes"]
                                     for k in ("build", "first", "steady")) for j in js), len(js)

    def per_worker(case):
        (r1, n1), (r16, n16) = R(case, 1), R(case, 16)
        return (r16 - r1) / 15, n1, n16

    ref, _, _ = per_worker("impedance-contact")
    res = {"figure": "(R(16) - R(1)) / 15, bytes, R the median over repeats",
           "reference": {"impedance-contact": ref}, "modes": {}}
    for m in modes:
        pw, n1, n16 = per_worker(f"{m}-contact")
        res["modes"][m] = {"per_worker_bytes": pw, "ratio_to_impedance": pw / ref,
                           "repeats": [n1, n16], "predicted_range": [0.9, 1.3],
                           "in_predicted_range": 0.9 <= pw / ref <= 1.3}
        print(f"Q4 {m}: {pw:.0f} bytes per worker, {pw / ref:.4f} of ImpedancePool's "
              f"({ref:.0f})", flush=True)
    write(out, res)


def collect(out, stages_json):
    stages = json.loads(Path(stages_json).read_text())
    res = {"complete": True, "stages": {}}
    for name, v in stages.items():
        entry = dict(v)
        f = v.get("summary")
        if f and Path(f).exists():
            if f.endswith(".json"):
                entry["data"] = json.loads(Path(f).read_text())
            else:  # a stage whose summary is not JSON (setup's binaries.txt): its identity only
                entry["summary_sha256"] = hashlib.sha256(Path(f).read_bytes()).hexdigest()
        elif v.get("status") != "not run":  # a stage ONLY left out is neither (amendment 5)
            entry["complete"] = False
        res["complete"] = res["complete"] and (bool(entry.get("complete"))
                                               or v.get("status") == "not run")
        res["stages"][name] = entry
    d = {k: v.get("data") for k, v in res["stages"].items()}
    verdicts = {}
    if d.get("q0"):
        verdicts["Q0"] = d["q0"]["pass"]
    if d.get("q1"):
        verdicts["Q1"] = d["q1"]["pass"]
    if d.get("q2"):
        verdicts["Q2"] = d["q2"]["q2"]["verdict"]
    if d.get("q3a_eval"):
        verdicts["Q3a G1"] = d["q3a_eval"]["g1_pass"]
        verdicts["Q3a G2"] = d["q3a_eval"]["g2_pass"]
        verdicts["Q3a G3 alloc"] = d["q3a_eval"]["g3"]["alloc"]["pass"]
    elif d.get("q3a_g2"):  # G2 alone, without q3a_eval (amendment 5): its units' pass and outputs
        verdicts["Q3a G2"] = all(u["pass"] and u["outputs_equal"]
                                 for u in d["q3a_g2"]["units"].values())
    if d.get("q3a_g3"):
        verdicts["Q3a G3 memory controls valid"] = d["q3a_g3"]["controls_valid"]
        verdicts["Q3a G3 memory"] = d["q3a_g3"]["g3_amended"]["all_pass"]
    if d.get("q3c"):
        verdicts["Q3c outputs equal"] = all(v["outputs_equal"] for v in d["q3c"]["units"].values())
    res["verdicts"] = verdicts
    write(out, res)


if __name__ == "__main__":
    a = sys.argv
    if len(a) >= 6 and a[1] == "q0":
        q0(a[2], a[3], a[4], a[5:])
    elif len(a) == 5 and a[1] == "q1":
        q1(a[2], a[3], a[4])
    elif len(a) >= 13 and a[1] == "q3d":
        q3d(a[2], a[3], a[4], a[5], a[6], a[7:11], a[11], a[12:])
    elif len(a) >= 5 and a[1] == "q4":
        q4(a[2], a[3], a[4:])
    elif len(a) == 4 and a[1] == "collect":
        collect(a[2], a[3])
    else:
        sys.exit(__doc__)
