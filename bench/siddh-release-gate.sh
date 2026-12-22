#!/usr/bin/env bash
# #98: the speed gates of 0.4 (<C>) against 0.3 (<BASE>, v0.3.0) on siddh, one stage at a time on
# a quiet host. Gates (declared on #98 before the run):
#   G1 core_bench on the frozen reference scene, 30 pairs (bench/siddh-fr3-job.sh as is; it also
#      runs ctest equivalence, alloc and branching at <C>, and profile_bench at <C>)
#   G2 motion_bench Cartesian pose and velocity on 0.3's packaged Panda, both binaries
#      (bench/siddh-motion-gate.sh with only its model path changed to <BASE>'s panda.xml)
#   G3 core_bench from the release wheel of <C> against the source build (bench/siddh-wheel-job.sh)
#   G4 E7 at <C> (bench/siddh-fci-perf-job.sh, its own gates)
# Reported, not gated: motion_bench on each version's own Panda; profile_bench (both arms, press)
# on 0.3's models (V03 = 0.3, L = 0.4), 0.4's models with self-collision off (S) and 0.4's (N);
# E7 at <BASE>.
# Usage (copies in runs/, since the job checks out other commits):
#   cp bench/siddh-release-gate.sh runs/<TS>-i98-perf.sh
#   cp bench/version_compare.py runs/<TS>-version_compare.py
#   bash runs/<TS>-i98-perf.sh <C> <BASE> <TS>
# The wheel stage waits up to 4 h for runs/<TS>-i98-perf/wheel/*cp312*manylinux*x86_64.whl: the
# release workflow's manylinux cp312 wheel of <C>, copied there by hand.
# Progress: each stage and every pair or round logs a line; stall threshold 25 minutes on the
# newest runs/<TS>-* file. Completion marker: EXIT= (0 every gate passed, 2 a gate did not, 1 an
# operational failure).
set -uo pipefail
C=$1 BASE=$2 TS=$3
export PATH=$HOME/.local/bin:$PATH
M=$HOME/code/mj_franka R=$M/runs P=$M/runs/$TS-i98-perf LOG=$R/$TS-i98-perf.log
WC=$HOME/code/mj_franka-wt-${C:0:7} WB=$HOME/code/mj_franka-wt-${BASE:0:7}
stage() { echo "== $(date -u +%T) $*; load $(cut -d' ' -f1-3 /proc/loadavg)"; }
die() { echo "FAILED: $*"; echo EXIT=1; exit 1; }
[ -e "$P" ] && { echo "$P exists; runs are never overwritten"; exit 1; }
mkdir -p "$P/wheel"
{
  stage "start: commit $C, base $BASE, host $(hostname)"; date -u +%FT%TZ
  sha256sum "$0" $R/$TS-version_compare.py
  echo "c++ $(c++ --version | head -1); python3 $(python3 --version); kernel $(uname -r)"
  lscpu | grep -E "Model name|^CPU\(s\)|Thread"; tmux ls
  BAD=0

  stage "G1: siddh-fr3-job.sh $C $BASE (log $R/$TS-fr3.log)"
  git -C $M show $C:bench/siddh-fr3-job.sh > $R/$TS-fr3.sh || die "script"
  bash $R/$TS-fr3.sh $C $BASE $TS
  tail -25 $R/$TS-fr3.log; G1=$(grep ^EXIT= $R/$TS-fr3.log | tail -1)
  echo "G1 $G1"
  [ "$G1" = EXIT=0 ] || BAD=1
  [ -x $R/$TS-fr3/build-${C:0:7}/tests/motion_bench ] && [ -x $R/$TS-fr3/build-${BASE:0:7}/tests/motion_bench ] \
    || die "the G1 builds are missing"
  for W in $WC $WB; do echo "$W: $(git -C $W rev-parse HEAD), dirty $(git -C $W status --porcelain | wc -l)"; done

  stage "G2: motion gate on 0.3's Panda (log $R/$TS-motion.log)"
  git -C $M show $C:bench/siddh-motion-gate.sh \
    | sed 's#^XML=.*#XML=$HOME/code/mj_franka-wt-${BASE:0:7}/python/mj_franka/models/panda/panda.xml#' \
    > $R/$TS-motion.sh || die script
  diff <(git -C $M show $C:bench/siddh-motion-gate.sh) $R/$TS-motion.sh
  bash $R/$TS-motion.sh $C $BASE $TS $TS
  tail -6 $R/$TS-motion.log; G2=$(grep ^EXIT= $R/$TS-motion.log | tail -1)
  echo "G2 $G2"
  [ "$G2" = EXIT=0 ] || BAD=1

  B3=$R/$TS-fr3/build-${BASE:0:7}/tests B4=$R/$TS-fr3/build-${C:0:7}/tests
  stage "reported: motion_bench, 0.3 on its Panda (A) against 0.4 on its Panda (B), 20 pairs, CPU 2"
  sha256sum $WB/python/mj_franka/models/panda/panda.xml $WC/python/mj_franka/models/panda/panda.xml
  python3 -I $R/$TS-version_compare.py motion $P/motion-own 20 2 \
    $B3/motion_bench $WB/python/mj_franka/models/panda/panda.xml \
    $B4/motion_bench $WC/python/mj_franka/models/panda/panda.xml || die "motion-own"

  stage "reported: profile_bench V03, L, S, N, 10 rounds, CPUs 0-24"
  mkdir -p $P/m1 && cp -r $WC/python/mj_franka/models/panda $WC/python/mj_franka/models/fr3 $P/m1/ || die m1
  for f in $P/m1/panda/panda.xml $P/m1/fr3/fr3.xml; do
    [ "$(grep -c 'conaffinity="3"' $f)" = 1 ] || die "$f: not one self-collision class"
    sed -i 's/conaffinity="3"/conaffinity="1"/' $f; grep -c 'conaffinity="3"' $f
  done
  diff -r $WC/python/mj_franka/models/panda $P/m1/panda; diff -r $WC/python/mj_franka/models/fr3 $P/m1/fr3
  O3=$WB/python/mj_franka/models O4=$WC/python/mj_franka/models
  python3 -I $R/$TS-version_compare.py profile $P/profile 10 0-24 \
    V03=$B3/profile_bench,$O3/panda/panda.xml,$O3/fr3/fr3.xml \
    L=$B4/profile_bench,$O3/panda/panda.xml,$O3/fr3/fr3.xml \
    S=$B4/profile_bench,$P/m1/panda/panda.xml,$P/m1/fr3/fr3.xml \
    N=$B4/profile_bench,$O4/panda/panda.xml,$O4/fr3/fr3.xml || die profile

  git -C $M show $C:bench/siddh-fci-perf-job.sh > $R/$TS-e7.sh || die script
  stage "G4: E7 at ${C:0:7} (log $P/e7-main.log)"
  bash $R/$TS-e7.sh $P/e7-main $WC > $P/e7-main.log 2>&1; G4=$?
  tail -15 $P/e7-main.log; echo "G4 exit $G4"
  [ $G4 = 0 ] || BAD=1
  stage "reported: E7 at ${BASE:0:7} (log $P/e7-base.log)"
  bash $R/$TS-e7.sh $P/e7-base $WB > $P/e7-base.log 2>&1; echo "E7 base exit $?"
  tail -15 $P/e7-base.log

  stage "G3: waiting for the release wheel in $P/wheel"
  for i in $(seq 1 480); do
    ls $P/wheel/*cp312*manylinux*x86_64.whl > /dev/null 2>&1 && break
    [ $((i % 20)) = 0 ] && echo "$(date -u +%T) still waiting for the wheel"; sleep 30
  done
  WHL=$(ls $P/wheel/*cp312*manylinux*x86_64.whl 2>/dev/null | head -1)
  [ -n "$WHL" ] || die "no wheel after 4 h"
  stage "G3: siddh-wheel-job.sh $C $(basename $WHL) (log $R/$TS-wheel.log)"
  git -C $M show $C:bench/siddh-wheel-job.sh > $R/$TS-wheel.sh || die script
  bash $R/$TS-wheel.sh $C $WHL $TS
  tail -25 $R/$TS-wheel.log; G3=$(grep ^EXIT= $R/$TS-wheel.log | tail -1)
  echo "G3 $G3"
  [ "$G3" = EXIT=0 ] || BAD=1

  stage done; sha256sum $R/$TS-*.json $P/*/summary.json 2>/dev/null
  echo "gates: G1 $G1, G2 $G2, G3 $G3, G4 exit $G4"
  [ $BAD = 0 ] && echo EXIT=0 || echo EXIT=2
} > "$LOG" 2>&1
