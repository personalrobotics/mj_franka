#!/usr/bin/env bash
# The speed gate for a change to CartesianMotion or Motion, which core_bench does not run (#58
# PR 7: #82's src/ change). motion_bench from two builds of bench/siddh-fr3-job.sh
# (runs/<builds TS>-fr3/build-<sha7>): 20 pairs AB/BA, 30 repetitions after 3 warmup, CPU 2, on
# the packaged Panda. Per mode, the paired ratio candidate/base of the median ns per period; 95%
# percentile bootstrap of the median ratio (10,000 resamples, seed 0). Gate: cartesian-pose and
# cartesian-velocity each have an upper bound <= 1.05; joint-position is reported.
# Usage: siddh-motion-gate.sh <candidate> <base> <builds TS> <TS>.
# Completion marker: EXIT= in runs/<TS>-motion.log.
set -uo pipefail
C=$1 BASE=$2 BTS=$3 TS=$4
M=$HOME/code/mj_franka R=$M/runs
XML=$HOME/code/mj_franka-wt-${C:0:7}/python/mj_franka/models/panda/panda.xml
L=$R/$TS-motion.log O=$R/$BTS-fr3 MO=$R/$TS-motion
{
  echo "start $(date -u +%FT%TZ) load $(cut -d' ' -f1-3 /proc/loadavg); model $XML"; sha256sum $XML
  A=$O/build-${BASE:0:7}/tests/motion_bench B=$O/build-${C:0:7}/tests/motion_bench
  sha256sum $A $B
  [ -e $MO ] && { echo "$MO exists"; exit 1; }; mkdir -p $MO
  for i in $(seq 0 19); do
    if [ $((i % 2)) -eq 0 ]; then order="a b"; else order="b a"; fi
    for x in $order; do
      if [ $x = a ]; then bin=$A; else bin=$B; fi
      taskset -c 2 $bin $XML 30 3 > $MO/$i-$x.json 2> $MO/$i-$x.err || { echo "FAILED $i $x"; cat $MO/$i-$x.err; echo EXIT=1; exit 1; }
    done
    echo "pair $i $(date -u +%T) load $(cut -d' ' -f1 /proc/loadavg)"
  done
  python3 -I - $MO <<'PY'
import json, random, statistics, sys
from pathlib import Path
d = Path(sys.argv[1])
modes = ("cartesian-pose", "cartesian-velocity", "joint-position")
out, bad = {}, []
for m in modes:
    r = []
    for i in range(20):
        a = json.loads((d / f"{i}-a.json").read_text())["ns_per_period"][m]["median"]
        b = json.loads((d / f"{i}-b.json").read_text())["ns_per_period"][m]["median"]
        r.append(b / a)
    rng = random.Random(0)
    boots = sorted(statistics.median(rng.choices(r, k=len(r))) for _ in range(10000))
    lo, hi = boots[249], boots[9749]
    out[m] = {"median_ratio": statistics.median(r), "ci95": [lo, hi], "ratios": r}
    print(f"{m}: median ratio {statistics.median(r):.4f}, 95% CI [{lo:.4f}, {hi:.4f}]")
    if m != "joint-position" and hi > 1.05:
        bad.append(m)
(d / "summary.json").write_text(json.dumps(out, indent=1) + "\n")
print("motion gate:", "PASS" if not bad else "NOT PASSED: " + ", ".join(bad))
sys.exit(2 if bad else 0)
PY
  echo EXIT=$?
} > $L 2>&1
