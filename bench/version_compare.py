"""#98's reported (not gated) comparisons of 0.4 against 0.3 on each version's own models.

  version_compare.py motion <out> <pairs> <cpu> <binA> <xmlA> <binB> <xmlB>
      motion_bench A and B, AB on even pairs and BA on odd, 30 reps after 3 warmup each. Per mode
      the paired ratio B/A of the median ns per period.
  version_compare.py profile <out> <rounds> <cpus> <name>=<bin>,<panda.xml>,<fr3.xml> ...
      profile_bench per variant, 10 reps after 3 warmup each, the variant order rotated per round.
      Per case and robot, the time per physics step (median_s / steps); the ratios named in
      RATIOS, paired by round. Each variant's output digests must be the same in every round.

Intervals: percentile bootstrap of the median ratio over pairs or rounds, 10,000 resamples,
seed 0 (docs/benchmark.md). Writes <out>/summary.json. Exit 1 on an operational failure.
"""

import json
import random
import statistics
import subprocess
import sys
import time
from pathlib import Path

RATIOS = [("library", "L", "V03"), ("hand_and_meshes", "S", "L"), ("self_collision", "N", "S"),
          ("total", "N", "V03")]


def load():
    return Path("/proc/loadavg").read_text().split()[0]


def boot(r):
    rng = random.Random(0)
    b = sorted(statistics.median(rng.choices(r, k=len(r))) for _ in range(10000))
    return statistics.median(r), [b[249], b[9749]]


def run(cmd, out, err):
    with open(out, "w") as o, open(err, "w") as e:
        if subprocess.run(cmd, stdout=o, stderr=e).returncode:
            print("FAILED", " ".join(cmd), Path(err).read_text(), flush=True)
            sys.exit(1)


def motion(out, pairs, cpu, a, xa, b, xb):
    out.mkdir()
    for i in range(int(pairs)):
        for x in ("ab" if i % 2 == 0 else "ba"):
            binary, xml = (a, xa) if x == "a" else (b, xb)
            run(["taskset", "-c", cpu, binary, xml, "30", "3"], out / f"{i}-{x}.json",
                out / f"{i}-{x}.err")
        print(f"pair {i} {time.strftime('%T')} load {load()}", flush=True)
    res = {}
    for m in ("cartesian-pose", "cartesian-velocity", "joint-position"):
        r = [json.loads((out / f"{i}-b.json").read_text())["ns_per_period"][m]["median"]
             / json.loads((out / f"{i}-a.json").read_text())["ns_per_period"][m]["median"]
             for i in range(int(pairs))]
        med, ci = boot(r)
        res[m] = {"median_ratio": med, "ci95": ci, "ratios": r}
        print(f"{m}: B/A {med:.4f} [{ci[0]:.4f}, {ci[1]:.4f}]", flush=True)
    (out / "summary.json").write_text(json.dumps(res, indent=1) + "\n")


def profile(out, rounds, cpus, specs):
    out.mkdir()
    v = dict(s.split("=", 1) for s in specs)
    names = list(v)
    per = {n: [] for n in names}  # per round: {(case, robot): s/step}
    digests = {n: set() for n in names}
    for r in range(int(rounds)):
        k = r % len(names)
        for n in names[k:] + names[:k]:
            binary, panda, fr3 = v[n].split(",")
            f = out / f"{r}-{n}.json"
            run(["taskset", "-c", cpus, binary, "--reps", "10", "--warmup", "3", "--out", str(f),
                 panda, fr3], out / f"{r}-{n}.txt", out / f"{r}-{n}.err")
            d = json.loads(f.read_text())
            row = {}
            for c in d["cases"]:
                for rb in c["robots"]:
                    row[f"{c['case']}/{rb['robot']}"] = rb["median_s"] / rb["steps"]
                    digests[n].add((c["case"], rb["robot"], rb["steps"], rb["output_fnv1a"]))
            per[n].append(row)
        print(f"round {r} {time.strftime('%T')} load {load()}", flush=True)
    res = {"us_per_step": {}, "ratios": {}, "digests": {n: sorted(digests[n]) for n in names}}
    for n in names:
        if len({(c, rb) for c, rb, _, _ in digests[n]}) != len(digests[n]):
            print(f"FAILED {n}: its outputs differ between rounds", flush=True)
            sys.exit(1)
        res["us_per_step"][n] = {key: 1e6 * statistics.median(x[key] for x in per[n])
                                 for key in per[n][0]}
    for label, num, den in RATIOS:
        res["ratios"][label] = {}
        for key in per[num][0]:
            med, ci = boot([per[num][i][key] / per[den][i][key] for i in range(int(rounds))])
            res["ratios"][label][key] = {"median_ratio": med, "ci95": ci}
            print(f"{label} {num}/{den} {key}: {med:.4f} [{ci[0]:.4f}, {ci[1]:.4f}]", flush=True)
    same = {(c, rb, s, h) for c, rb, s, h in digests["L"]} == digests["V03"]
    res["library_outputs_equal_on_0_3_models"] = same
    print("library outputs equal on 0.3's models (L vs V03):", same, flush=True)
    (out / "summary.json").write_text(json.dumps(res, indent=1) + "\n")


if __name__ == "__main__":
    cmd, out = sys.argv[1], Path(sys.argv[2])
    if cmd == "motion":
        motion(out, *sys.argv[3:])
    else:
        profile(out, sys.argv[3], sys.argv[4], sys.argv[5:])
