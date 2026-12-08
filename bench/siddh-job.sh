#!/usr/bin/env bash
# The full check and measurement of one commit on siddh (docs/benchmark.md), for a tmux session:
#
#   cp bench/siddh-job.sh runs/<timestamp>-job.sh && bash runs/<timestamp>-job.sh <commit> <timestamp> [<git source>]
#
# (Run a copy: the job checks out <commit>, which may change this file under a running bash.)
# Run from the mj_franka checkout that holds the regenerated reference (reference/out/siddh) and
# the pinned caches (.cache/mj_assembly, .cache/eigen-3.4.0); see reference/regenerate.sh. It checks
# out <commit> (fetched from <git source>, default origin), then, stopping at the first failure:
#   1. builds the baseline harness (reference/build.sh) and the library with its tests and benches
#   2. ctest against the committed reference/data/siddh: equivalence, alloc, branching; runs
#      branching a second time and requires a byte-identical artifact
#   3. builds the wheel into a fresh venv and runs tests/test_python.py
#   4. profiles one expansion (free and contact) by phase
#   5. parity and floor: baseline vs core_bench, 30 pairs, CPUs 0-17
#   6. Python vs native: core_bench vs bench/py_bench.py, 30 pairs, CPUs 0-17
#   7. the worker sweep: bench/sweep.py, CPUs 0-31, 10 rounds
# Everything goes to runs/<timestamp>-*.{log,json}; the log ends with EXIT=<status>.
set -uo pipefail
C=$1 TS=$2 SRC=${3:-origin}
export PATH=$HOME/.local/bin:$PATH
M=$(cd "$(dirname "$0")/.." && pwd)  # the copy sits in runs/, one level below the checkout
R=$M/runs
LOG=$R/$TS-job.log
O=$M/reference/out/siddh
B=$M/../mj_franka-build-${C:0:7}
CM="uvx --from cmake==4.1.2"
stage() { echo "== $(date +%H:%M:%S) $*"; }
die() { echo "FAILED: $*"; echo EXIT=1; exit 1; }
mkdir -p "$R"
[ -e "$LOG" ] && { echo "$LOG exists; runs are never overwritten"; exit 1; }
cd "$M"
{
  stage "start: commit $C, host $(hostname)"; uptime; date -u +%FT%TZ
  if [ "$SRC" = origin ]; then git fetch -q origin; else git fetch -q "$SRC" "+refs/heads/*:refs/remotes/job/*"; fi \
    && git checkout -q --detach "$C" || die checkout
  echo "commit $(git rev-parse HEAD), dirty $(git status --porcelain | wc -l)"
  ASMPY=$(cd .cache/mj_assembly && uv run --frozen python -c 'import sys;print(sys.executable)')
  echo "c++ $(c++ --version | head -1); $($CM cmake --version | head -1); uv $(uv --version)"
  $ASMPY -c 'import mujoco,numpy;print("mujoco",mujoco.__version__,"numpy",numpy.__version__)'
  nproc; lscpu | grep -E "Model name|L3"

  stage "build: baseline, library, tests and benches"
  BASE=$(reference/build.sh $O/build-${C:0:7}) || die baseline
  sha256sum $BASE
  rm -rf $B
  $CM cmake -S . -B $B -DCMAKE_BUILD_TYPE=Release -DMJF_PYTHON_EXECUTABLE=$ASMPY \
    -DEIGEN3_INCLUDE_DIR=$PWD/.cache/eigen-3.4.0 -DMJF_SCENE_DIR=$O/scene \
    -DMJF_REFERENCE_DATA=$PWD/reference/data/siddh > $B.configure.log 2>&1 \
    || { tail -30 $B.configure.log; die configure; }
  $CM cmake --build $B -j16 > $B.build.log 2>&1 || { tail -30 $B.build.log; die build; }
  sha256sum $B/tests/core_bench

  stage "ctest: equivalence, alloc, branching against reference/data/siddh"
  (cd $B && $CM ctest --output-on-failure -V) > $B.ctest.log 2>&1
  CT=$?
  grep -E "^[0-9]+: |tests passed|FAIL" $B.ctest.log
  [ $CT -eq 0 ] || die ctest
  cp $B/tests/branching.json $R/$TS-branching.json
  $B/tests/branching $O/scene $PWD/reference/data/siddh $B/branching-2.json > /dev/null \
    && cmp $R/$TS-branching.json $B/branching-2.json || die "branching artifact not reproducible"
  echo "branching artifact reproduced byte for byte: $(sha256sum $R/$TS-branching.json)"

  stage "wheel in a fresh venv, then tests/test_python.py"
  W=$B-wheel V=$B-venv
  rm -rf $W $V
  uv build -q --wheel --out-dir $W . || die wheel
  uv venv -q --python 3.14 --python-preference only-managed $V \
    && VIRTUAL_ENV=$V uv pip install -q $W/*.whl || die install
  VIRTUAL_ENV=$V uv pip freeze | grep -iE "mujoco|numpy|mj.franka"
  (cd $V && $V/bin/python -I $M/tests/test_python.py $O/scene $M/reference/data/siddh) \
    || die test_python
  printf '#!/bin/sh\nexec %s/bin/python -I %s/bench/py_bench.py "$@"\n' $V $M > $B-py_bench
  chmod +x $B-py_bench

  stage "profile by phase, one worker, CPU 0"; uptime
  for k in batch-contact batch-free; do
    echo "-- $k"; taskset -c 0 $B/tests/profile $O/scene $O/reference $k 5 || die profile
  done

  BENCH="uv run --project .cache/mj_assembly --frozen python"
  stage "parity and floor: baseline vs core_bench, 30 pairs"; uptime
  $BENCH reference/bench.py --baseline $BASE --candidate $B/tests/core_bench --scene $O/scene \
    --ref $O/reference --pairs 30 --reps 10 --warmup 3 --floor --cpus 0-17 \
    --out $R/$TS-parity.json || die parity
  stage "python vs native: core_bench vs py_bench, raw cases, 30 pairs"; uptime
  $BENCH reference/bench.py --baseline $B/tests/core_bench --candidate $B-py_bench --scene $O/scene \
    --ref $O/reference --pairs 30 --reps 10 --warmup 3 --raw --cpus 0-17 \
    --out $R/$TS-python.json || die python
  stage "worker sweep: 1..18 (one expansion), 1..32 (corpus), CPUs 0-31"; uptime
  $BENCH bench/sweep.py --binary $B/tests/core_bench --scene $O/scene --ref $O/reference \
    --cpus 0-31 --rounds 10 --out $R/$TS-sweep.json || die sweep
  stage done; sha256sum $R/$TS-*.json
  echo EXIT=0
} > "$LOG" 2>&1
