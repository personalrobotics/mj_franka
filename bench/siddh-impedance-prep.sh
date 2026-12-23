#!/usr/bin/env bash
# #153's ImpedancePool calling-thread change against #151 (bench/impedance_prep.md), on siddh, for a
# tmux session:
#
#   cp bench/siddh-impedance-prep.sh runs/<TS>-impedance-prep.sh
#   bash runs/<TS>-impedance-prep.sh <B commit> <TS> [calibrate]
#
# A is #151 (db830e4), B the given commit. The frozen #105 baseline run gives the instrument (its
# worktree, sha256-verified against its log) and the 0.4.0 venv's pins; bench/pygap at 62a60fa
# gives the sweep and the hook-cleared control. Both arms are built here the same way: a native
# Release build with the frozen instrument copied in, and a wheel built from source into a venv
# pinned to the 0.4.0 venv's other packages. Stages, stopping at the first operational failure:
#   1. frozen artifacts verified; tools; A and B built (native and wheel)
#   2. the calibration: impedance_prep at 2, 4, 8, 16, 32 workers (with "calibrate", only this)
#   3. correctness: ctest on B; the contract test, branch_again and the native impedance test on
#      A and B (B twice), reports compared byte for byte
#   4. Python and native B/A, 20 units, 40 pairs; the hook-cleared residuals, 8 units, 20 pairs,
#      for B and A; the sweep, 8 points, 20 pairs; CPUs 0-15
#   5. the gates and predictions evaluated into checks.json
# Progress: one line per pair (about 25-60 s each); stall threshold 20 minutes on the log.
# Completion marker: EXIT= at the log's end (0 done, whatever the gates say; 1 an operational
# failure). Outputs: runs/<TS>-impedance-prep/.
set -uo pipefail
C=$1 TS=$2 MODE=${3:-full} NP=${PAIRS:-40} NR=${RPAIRS:-20}  # PAIRS=1 RPAIRS=1 for a smoke run
A=db830e4 G=62a60fa BTS=20261223T080821Z
export PATH=$HOME/.local/bin:$PATH
M=$HOME/code/mj_franka R=$M/runs O=$M/runs/$TS-impedance-prep E=$M/.cache/eigen-3.4.0
BO=$R/$BTS-i105-baseline BLOG=$R/$BTS-i105-baseline.log RO=$M/reference/out/siddh
LOG=$R/$TS-impedance-prep.log
[ -e "$O" ] && { echo "$O exists; runs are never overwritten"; exit 1; }
mkdir -p "$O/launch"
stage() { echo "== $(date -u +%T) $*; load $(cut -d' ' -f1-3 /proc/loadavg)"; }
die() { echo "FAILED: $*"; echo EXIT=1; exit 1; }
{
  stage "start: B $C, A $A, mode $MODE, pairs $NP/$NR, host $(hostname)"; date -u +%FT%TZ
  sha256sum "$0"
  ASMPY=$(cd $M/.cache/mj_assembly && uv run --frozen python -c 'import sys;print(sys.executable)')
  echo "c++ $(c++ --version | head -1); uv $(uv --version); kernel $(uname -r)"
  lscpu | grep -E "Model name|^CPU\(s\)|Thread"; tmux ls

  stage "frozen baseline: $BO"
  grep -q '^EXIT=0$' $BLOG || die "the baseline log does not end EXIT=0"
  WA=$(sed -n 's/.*exec .* -I \(.*\)\/bench\/py_rollout_bench.py.*/\1/p' $BLOG)
  for f in $WA/bench/rollout_bench.cpp $WA/bench/py_rollout_bench.py $WA/bench/rollout_compare.py; do
    h=$(sha256sum $f | cut -d' ' -f1)
    grep -q "^$h  $f$" $BLOG || die "$f does not match the sha256 the baseline logged"
    echo "verified $h  $f"
  done
  VIRTUAL_ENV=$BO/py040 uv pip freeze > $O/py040-freeze-now.txt
  cmp $BO/py040-freeze.txt $O/py040-freeze-now.txt || die "the 0.4.0 venv changed"
  grep -v '^mj-franka==' $BO/py040-freeze.txt > $O/pins.txt
  WG=$HOME/code/mj_franka-wt-$G-pygap PG=$WG/bench/pygap
  [ "$(git -C $WG rev-parse --short=7 HEAD)" = $G ] || die "$WG is not at $G"
  [ "$(git -C $WG status --porcelain | wc -l)" = 0 ] || die "$WG is dirty"
  sha256sum $PG/sweep.py $PG/gap_bench.py $PG/gap_bench.cpp $PG/gap_notime.py

  uv venv -q --python 3.12 --python-preference only-managed $O/tools \
    && VIRTUAL_ENV=$O/tools uv pip install -q cmake==4.5.1 ninja || die tools
  CMAKE=$O/tools/bin/cmake CTEST=$O/tools/bin/ctest PY="$O/tools/bin/python -I"
  export PATH=$O/tools/bin:$PATH
  BP=$($BO/py040/bin/python -I -c 'import sys; print(sys.base_prefix)')

  for arm in A:$A B:$C; do
    IFS=: read tag commit <<< "$arm"
    W=$HOME/code/mj_franka-wt-${commit:0:7}-prep-$tag-$TS
    git -C $M worktree add -q --detach $W $commit || die "worktree $commit"
    [ "$(git -C $W status --porcelain | wc -l)" = 0 ] || die "$W is dirty"
    stage "$tag: wheel from $W ($(git -C $W rev-parse HEAD)), clean"
    uv venv -q --python 3.12 --python-preference only-managed $O/py$tag \
      && VIRTUAL_ENV=$O/py$tag uv pip install -q "$W" -c $O/pins.txt \
        -C cmake.define.EIGEN3_INCLUDE_DIR=$E -C build-dir=$O/wheel-$tag > $O/wheel-$tag.log 2>&1 \
      || { tail -30 $O/wheel-$tag.log; die "wheel $tag"; }
    VIRTUAL_ENV=$O/py$tag uv pip freeze > $O/py$tag-freeze.txt
    [ "$(diff $BO/py040-freeze.txt $O/py$tag-freeze.txt | grep -c '^[<>]')" = 2 ] \
      || { diff $BO/py040-freeze.txt $O/py$tag-freeze.txt; die "$tag's venv differs in more than mj-franka"; }
    sha256sum $O/py$tag/lib/python3.12/site-packages/mj_franka/_core*.so
    # the native build, with the frozen instrument copied in (the tree is dirty from here on)
    cp $WA/bench/rollout_bench.cpp $W/bench/
    sed -n '/^# #105.s frozen rollout instrument/,/^mjf_link_mujoco(rollout_bench)/p' \
      $WA/tests/CMakeLists.txt >> $W/tests/CMakeLists.txt
    git -C $W status --porcelain
    stage "$tag: native build"
    $CMAKE -S $W -B $O/build-$tag -G Ninja -DCMAKE_BUILD_TYPE=Release \
      -DMJF_PYTHON_EXECUTABLE=$ASMPY -DEIGEN3_INCLUDE_DIR=$E -DMJF_SCENE_DIR=$RO/scene \
      -DMJF_REFERENCE_DATA=$W/reference/data/siddh > $O/build-$tag.log 2>&1 \
      && $CMAKE --build $O/build-$tag >> $O/build-$tag.log 2>&1 \
      || { tail -30 $O/build-$tag.log; die "build $tag"; }
    echo "warnings: $(grep -c warning: $O/build-$tag.log)"
    sha256sum $O/build-$tag/tests/rollout_bench
    CD=$($O/py$tag/bin/python -I -c 'import mj_franka; print(mj_franka.get_cmake_dir())')
    $CMAKE -S $PG -B $O/bpg-$tag -G Ninja -DCMAKE_BUILD_TYPE=Release -DEIGEN3_INCLUDE_DIR=$E \
      -DCMAKE_PREFIX_PATH="$CD" -DPython_ROOT_DIR=$BP > $O/bpg-$tag.log 2>&1 \
      && $CMAKE --build $O/bpg-$tag --target gap_bench >> $O/bpg-$tag.log 2>&1 \
      || { tail -30 $O/bpg-$tag.log; die "bench/pygap $tag"; }
    eval "WT$tag=$W"
  done
  wrap() {  # wrap <name> -- <command ...>
    local f=$O/launch/$1.sh; shift 2
    { echo '#!/bin/sh'; printf 'exec'; printf " '%s'" "$@"; echo ' "$@"'; } > $f
    chmod +x $f; echo "$f: $(tail -1 $f)"
  }
  for tag in A B; do
    wrap native-$tag -- $O/build-$tag/tests/rollout_bench
    wrap py-$tag -- $O/py$tag/bin/python -I $WA/bench/py_rollout_bench.py
    wrap py-$tag-notime -- $O/py$tag/bin/python -I $PG/gap_notime.py $WA/bench/py_rollout_bench.py
    wrap gap-$tag -- $O/py$tag/bin/python -I $PG/gap_bench.py
  done

  stage "calibration: impedance_prep at 2, 4, 8, 16, 32 workers"
  for w in 2 4 8 16 32; do
    cpus=0-15; [ $w = 32 ] && cpus=0-31
    taskset -c $cpus $O/build-B/tests/impedance_prep "" $w 2000 | tee -a $O/calibration.jsonl \
      || die "impedance_prep $w"
  done
  grep -n "kParallelCheckValuesPerWorker =" $WTB/src/impedance.cpp
  [ $MODE = calibrate ] && { stage done; echo EXIT=0; exit 0; }

  stage "correctness: ctest on B"
  (cd $O/build-B && $CTEST --output-on-failure) > $O/ctest-B.log 2>&1 || { tail -30 $O/ctest-B.log; die ctest; }
  grep -E "tests passed|Test +#" $O/ctest-B.log
  mkdir -p $O/reports && cd $O/reports
  for run in A B B2; do
    tag=${run:0:1}
    $O/py$tag/bin/python -I $WTB/tests/test_rollout_contract.py contract-$run.json > contract-$run.txt 2>&1 \
      || { tail contract-$run.txt; die "contract $run"; }
    $O/py$tag/bin/python -I -W error::DeprecationWarning $WTB/examples/branch_again.py branch-$run.json \
      > branch-$run.txt 2>&1 || { tail branch-$run.txt; die "branch_again $run"; }
    $O/py$tag/bin/python -I $WTB/tests/test_impedance_native.py native-$run.json > native-$run.txt 2>&1 \
      || { tail native-$run.txt; die "impedance native $run"; }
  done
  for f in contract branch native; do
    cmp $f-A.json $f-B.json && cmp $f-B.json $f-B2.json || die "$f reports differ"
    echo "$f: A, B and B's rerun byte-identical: $(sha256sum $f-B.json)"
  done
  grep "checked on the workers" contract-A.txt contract-B.txt
  cd $M

  U=""
  for r in panda fr3; do for w in 1 16; do
    for c in impedance-free impedance-contact impedance-free-trace impedance-contact-trace; do
      U="$U $c:$r:$w"; done; done; done
  U="$U pool-free:panda:1 pool-contact:panda:1 pool-free:panda:16 pool-contact:panda:16"
  UR=""
  for w in 1 16; do for c in impedance-free impedance-contact impedance-free-trace impedance-contact-trace; do
    UR="$UR $c:panda:$w"; done; done
  MD=$WA/python/mj_franka/models L=$O/launch
  stage "Python B/A, 20 units, $NP pairs"
  $PY $WA/bench/rollout_compare.py $O/c-python $NP 0-15 $MD A=$L/py-A.sh B=$L/py-B.sh $U || die python
  stage "native B/A, 20 units, $NP pairs"
  $PY $WA/bench/rollout_compare.py $O/c-native $NP 0-15 $MD A=$L/native-A.sh B=$L/native-B.sh $U || die native
  stage "residual B: B's Python with the hook cleared over B's native, 8 units, $NR pairs"
  $PY $WA/bench/rollout_compare.py $O/c-residual-B $NR 0-15 $MD A=$L/native-B.sh B=$L/py-B-notime.sh $UR \
    || die residual-B
  stage "residual A: A's Python with the hook cleared over A's native, 8 units, $NR pairs"
  $PY $WA/bench/rollout_compare.py $O/c-residual-A $NR 0-15 $MD A=$L/native-A.sh B=$L/py-A-notime.sh $UR \
    || die residual-A
  PTS="impedance:free:1:10:16 impedance:free:16:10:16 impedance:free:16:100:16 impedance:free:64:100:16"
  PTS="$PTS impedance:free:16:1000:16 impedance:free:64:1000:16 impedance:free:16:10:1 impedance:free:64:1000:1"
  stage "sweep, A's and B's Python, 8 points, $NR pairs"
  $BO/py040/bin/python -I $PG/sweep.py $O/s-python $NR 0-15 $MD/panda/panda.xml panda \
    A=$L/gap-A.sh B=$L/gap-B.sh $PTS || die sweep

  stage "evaluate"
  $PY $WTB/bench/impedance_prep_eval.py $O $O/checks.json $WTB || die evaluate
  stage done
  sha256sum $O/c-*/summary.json $O/s-python/summary.json $O/checks.json $O/calibration.jsonl
  echo EXIT=0
} > "$LOG" 2>&1
