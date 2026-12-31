#!/usr/bin/env bash
# #105's gates G1-G3 for a 0.5 candidate against the frozen baseline (bench/RELEASE_0_5.md), on
# siddh, for a tmux session:
#
#   cp bench/siddh-rollout-candidate.sh runs/<TS>-i105-<name>.sh
#   bash runs/<TS>-i105-<name>.sh <candidate commit> <baseline TS> <candidate wheel> <name> <TS> \
#     <tools commit>
#
# <tools commit> holds this script, bench/rollout_gates.py and results/release_0_5_baseline.json;
# its bench/rollout_compare.py must equal the baseline's.
# The baseline is read, never rebuilt or written: the frozen run runs/<baseline TS>-i105-baseline
# gives the native source build (A), the 0.4.0 wheel's venv and its wheel-linked native build, each
# checked against the sha256 that run logged. The candidate is built from <candidate commit> with
# the instrument of the baseline's commit copied in (the diff is logged), with the baseline's
# flags; its Python is <candidate wheel>, the CI-built manylinux wheel, installed with the 0.4.0
# venv's other packages pinned to the same versions. Stages, stopping at the first operational
# failure:
#   1. frozen artifacts verified; tools; candidate source build; candidate wheel venv and its
#      wheel-linked native build
#   2. ctest alloc and branching on the candidate build (G3's alloc)
#   3. G1: baseline native (A) against candidate native (B), the 28 native units, 40 pairs
#   4. G2: four arms (baseline native and Python, candidate native and Python), the 12 Python
#      units, 40 pairs
#   5. G1-G3 evaluated into gates.json
# Progress: one line per pair (G1 about 70 s, G2 about 75 s); stall threshold 20 minutes on the
# log. Completion marker: EXIT= at the log's end (0 done, whatever the gates say; 1 an operational
# failure). Outputs: runs/<TS>-i105-<name>/.
set -uo pipefail
C=$1 BTS=$2 WHL=$3 NAME=$4 TS=$5 T=$6 NP=${PAIRS:-40}  # PAIRS=1 for a smoke run
export PATH=$HOME/.local/bin:$PATH
M=$HOME/code/mj_franka R=$M/runs O=$M/runs/$TS-i105-$NAME E=$M/.cache/eigen-3.4.0
BO=$R/$BTS-i105-baseline BLOG=$R/$BTS-i105-baseline.log RO=$M/reference/out/siddh
LOG=$R/$TS-i105-$NAME.log
[ -e "$O" ] && { echo "$O exists; runs are never overwritten"; exit 1; }
mkdir -p "$O"
stage() { echo "== $(date -u +%T) $*; load $(cut -d' ' -f1-3 /proc/loadavg)"; }
die() { echo "FAILED: $*"; echo EXIT=1; exit 1; }
{
  stage "start: candidate $C, baseline run $BTS, wheel $WHL, host $(hostname)"; date -u +%FT%TZ
  sha256sum "$0" "$WHL"
  # MuJoCo for the builds (MJF_PYTHON_EXECUTABLE): 3.14.0, the engine of the 0.5 records this job
  # reproduces (not the repository's 4.2.0 pin), with the numpy and Python of mj_assembly's
  # environment, which those records' builds took it from (2.5.3, 3.14). The records' wheel venvs
  # had numpy 2.5.5 (runs/20261223T080821Z-i105-baseline/py040-freeze.txt).
  [ -x $O/mujoco-py/bin/python ] || { uv venv -q --python 3.14 --python-preference only-managed \
    $O/mujoco-py && VIRTUAL_ENV=$O/mujoco-py uv pip install -q mujoco==3.14.0 numpy==2.5.3; } \
    || die "mujoco venv"
  MJPY=$O/mujoco-py/bin/python
  echo "c++ $(c++ --version | head -1); uv $(uv --version); kernel $(uname -r)"
  $MJPY -c 'import mujoco,numpy;print("mujoco",mujoco.__version__,"numpy",numpy.__version__)'
  lscpu | grep -E "Model name|^CPU\(s\)|Thread"; tmux ls

  stage "frozen baseline: $BO, checked against $BLOG"
  grep -q '^EXIT=0$' $BLOG || die "the baseline log does not end EXIT=0"
  WA=$(sed -n 's/.*exec .* -I \(.*\)\/bench\/py_rollout_bench.py.*/\1/p' $BLOG)
  BC=$(sed -n '1s/.*start: commit \([0-9a-f]*\),.*/\1/p' $BLOG)
  [ -n "$WA" ] && [ -n "$BC" ] || die "cannot read the baseline worktree or commit from $BLOG"
  [ "$(git -C $WA rev-parse HEAD)" = "$BC" ] || die "$WA is not at the baseline's $BC"
  [ "$(git -C $WA status --porcelain | wc -l)" = 0 ] || die "$WA is dirty"
  NA=$BO/build-$(basename $WA)/tests/rollout_bench NWA=$BO/build-wheel/rollout_bench
  for f in $NA $NWA $WA/bench/rollout_bench.cpp $WA/bench/py_rollout_bench.py \
      $WA/bench/rollout_compare.py; do
    h=$(sha256sum $f | cut -d' ' -f1)
    grep -q "^$h  $f$" $BLOG || die "$f does not match the sha256 the baseline logged"
    echo "verified $h  $f"
  done
  VIRTUAL_ENV=$BO/py040 uv pip freeze > $O/py040-freeze-now.txt
  cmp $BO/py040-freeze.txt $O/py040-freeze-now.txt || die "the 0.4.0 venv changed since the baseline"
  PA=$BO/py040.sh; cat $PA
  WT=$HOME/code/mj_franka-wt-${T:0:7}-gates
  [ -d $WT ] || git -C $M worktree add -q --detach $WT $T || die "worktree $T"
  [ "$(git -C $WT rev-parse HEAD)" = "$(git -C $M rev-parse $T)" ] || die "$WT is not at $T"
  [ "$(git -C $WT status --porcelain | wc -l)" = 0 ] || die "$WT is dirty"
  cmp $WA/bench/rollout_compare.py $WT/bench/rollout_compare.py || die "rollout_compare.py differs"
  cmp "$0" $WT/bench/siddh-rollout-candidate.sh || die "this script is not $T's"
  sha256sum $WT/bench/rollout_gates.py $WT/results/release_0_5_baseline.json

  uv venv -q --python 3.12 --python-preference only-managed $O/tools \
    && VIRTUAL_ENV=$O/tools uv pip install -q cmake==4.5.1 ninja || die tools
  CMAKE=$O/tools/bin/cmake CTEST=$O/tools/bin/ctest
  export PATH=$O/tools/bin:$PATH

  WB=$HOME/code/mj_franka-wt-${C:0:7}-i105
  [ -d $WB ] || git -C $M worktree add -q --detach $WB $C || die "worktree $C"
  [ "$(git -C $WB rev-parse HEAD)" = "$(git -C $M rev-parse $C)" ] || die "$WB is not at $C"
  if [ "$(git -C $WB status --porcelain | wc -l)" = 0 ]; then
    cp $WA/bench/rollout_bench.cpp $WB/bench/
    sed -n '/^# #105.s frozen rollout instrument/,/^mjf_link_mujoco(rollout_bench)/p' \
      $WA/tests/CMakeLists.txt >> $WB/tests/CMakeLists.txt
  fi
  echo "candidate worktree diff (the instrument only):"; git -C $WB status --porcelain
  git -C $WB diff
  cmp $WA/bench/rollout_bench.cpp $WB/bench/rollout_bench.cpp || die "instrument differs"
  B=$O/build-$(basename $WB)
  stage "build $WB"
  $CMAKE -S $WB -B $B -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DMJF_PYTHON_EXECUTABLE=$MJPY -DEIGEN3_INCLUDE_DIR=$E -DMJF_SCENE_DIR=$RO/scene \
    -DMJF_REFERENCE_DATA=$WB/reference/data/siddh > $B.log 2>&1 \
    && $CMAKE --build $B >> $B.log 2>&1 || { tail -30 $B.log; die "build $WB"; }
  echo "warnings: $(grep -c warning: $B.log)"; grep warning: $B.log | sort | uniq -c
  NB=$B/tests/rollout_bench; sha256sum $NB; ldd $NB | grep -E "mujoco|mj_franka"

  stage "candidate wheel venv, the 0.4.0 venv's other packages pinned"
  grep -v '^mj-franka==' $BO/py040-freeze.txt > $O/pins.txt
  uv venv -q --python 3.12 --python-preference only-managed $O/pycand \
    && VIRTUAL_ENV=$O/pycand uv pip install -q "$WHL" -c $O/pins.txt || die "candidate venv"
  VIRTUAL_ENV=$O/pycand uv pip freeze > $O/pycand-freeze.txt
  diff $BO/py040-freeze.txt $O/pycand-freeze.txt
  [ "$(diff $BO/py040-freeze.txt $O/pycand-freeze.txt | grep -c '^[<>]')" = 2 ] \
    || die "the venvs differ in more than mj-franka"
  $O/pycand/bin/python -I -c 'import mj_franka,mujoco,numpy;print("candidate wheel",mj_franka.__file__,"RolloutBatch",hasattr(mj_franka,"RolloutBatch"),"mujoco",mujoco.__version__,"numpy",numpy.__version__)'
  $O/pycand/bin/python -I -c 'import mj_franka; assert hasattr(mj_franka, "RolloutBatch")' \
    || die "the candidate wheel is not a 0.5 build"
  CD="$($O/pycand/bin/python -I -c 'import mj_franka; print(mj_franka.get_cmake_dir())')"
  sha256sum "$($O/pycand/bin/python -I -c 'import mj_franka; print(mj_franka.get_library())')"
  $CMAKE -S $WA/bench/wheel -B $O/build-wheel -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_PREFIX_PATH="$CD" -DEIGEN3_INCLUDE_DIR=$E > $O/build-wheel.log 2>&1 \
    && $CMAKE --build $O/build-wheel --target rollout_bench >> $O/build-wheel.log 2>&1 \
    || { tail -30 $O/build-wheel.log; die "candidate wheel build"; }
  NWB=$O/build-wheel/rollout_bench
  for x in $NA $NWA $NB $NWB; do sha256sum $x; ldd $x | grep -E "mujoco|mj_franka"; done
  printf '#!/bin/sh\nexec %s -I %s/bench/py_rollout_bench.py "$@"\n' $O/pycand/bin/python $WA \
    > $O/pycand.sh
  chmod +x $O/pycand.sh; cat $O/pycand.sh; PB=$O/pycand.sh

  stage "ctest alloc and branching at ${C:0:7}"
  (cd $B && $CTEST --output-on-failure -V -R 'alloc|branching') > $O/ctest.log 2>&1 \
    || { tail -30 $O/ctest.log; die ctest; }
  grep -E "tests passed|FAIL|Test +#" $O/ctest.log

  NATIVE="" PYU=""
  for r in panda fr3; do for w in 1 16; do
    for c in pool-free pool-contact impedance-free impedance-contact impedance-free-trace impedance-contact-trace; do
      NATIVE="$NATIVE $c:$r:$w"; [ $r = panda ] && PYU="$PYU $c:$r:$w"
    done
  done; done
  CAP="capture-joint:panda:1 restore-joint:panda:1 capture-torque:panda:1 restore-torque:panda:1"
  PY="$O/tools/bin/python -I"

  stage "G1: baseline native against candidate native ${C:0:7}, 28 units, $NP pairs, CPUs 0-15"
  $PY $WA/bench/rollout_compare.py $O/g1 $NP 0-15 $WA/python/mj_franka/models A=$NA B=$NB \
    $NATIVE $CAP || die G1
  stage "G2: four arms, baseline and candidate native and Python, 12 units, $NP pairs, CPUs 0-15"
  $PY $WT/bench/rollout_gates.py python $O/g2 $NP 0-15 $WA/python/mj_franka/models \
    NA=$NWA PA=$PA NB=$NWB PB=$PB $PYU || die G2
  stage "G1-G3"
  $PY $WT/bench/rollout_gates.py evaluate $O/gates.json $O/g1 $O/g2 $O/ctest.log \
    $WT/results/release_0_5_baseline.json || die evaluate

  stage done; sha256sum $O/g1/summary.json $O/g2/summary.json $O/gates.json
  echo EXIT=0
} > "$LOG" 2>&1
