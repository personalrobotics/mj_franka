#!/usr/bin/env bash
# #17 part 3 on siddh: the FR3 against the Panda on one workload (bench/profile_bench.cpp), and the
# Panda's speed gate against the pre-#17 library (docs/benchmark.md: 1.05 on the upper bound of the
# 95% interval of the median paired ratio, outputs equal), for a tmux session:
#
#   cp bench/siddh-fr3-job.sh runs/<TS>-fr3.sh && bash runs/<TS>-fr3.sh <commit> <base commit> <TS>
#
# Stages, stopping at the first failure:
#   1. builds <commit> and <base commit> (pre-#17) the same way: Release, mj_assembly's Python
#      for MuJoCo, the pinned Eigen; worktrees ~/code/mj_franka-wt-<sha7>
#   2. ctest at <commit>: equivalence, alloc, branching against reference/data/siddh
#   3. profile_bench, 30 repetitions after 3 warmup, CPUs 0-24 (one thread per physical core)
#   4. reference/bench.py, core_bench at <base commit> against core_bench at <commit>: the primary
#      cases, 30 pairs (the A/A pilot's count), 10 timed repetitions after 3 warmup, CPUs 0-17
# Declared before the run (gates): the outputs agree on every case, and every primary case's
# upper bound is at most 1.05. profile_bench declares its own predictions (reported, not gates).
# Progress: bench.py writes one line per pair (about a minute each); stall threshold 15 minutes.
# Completion marker: EXIT= at the log's end. Outputs: runs/<TS>-fr3/.
set -uo pipefail
C=$1 BASE=$2 TS=$3
export PATH=$HOME/.local/bin:$PATH
M=$HOME/code/mj_franka R=$M/runs O=$M/runs/$TS-fr3 E=$M/.cache/eigen-3.4.0 RO=$M/reference/out/siddh
LOG=$R/$TS-fr3.log
[ -e "$O" ] && { echo "$O exists; runs are never overwritten"; exit 1; }
mkdir -p "$O"
stage() { echo "== $(date -u +%T) $*"; uptime; }
die() { echo "FAILED: $*"; echo EXIT=1; exit 1; }
{
  stage "start: commit $C, base $BASE, host $(hostname)"; date -u +%FT%TZ
  ASMPY=$(cd $M/.cache/mj_assembly && uv run --frozen python -c 'import sys;print(sys.executable)')
  echo "c++ $(c++ --version | head -1); uv $(uv --version); kernel $(uname -r)"
  $ASMPY -c 'import mujoco,numpy;print("mujoco",mujoco.__version__,"numpy",numpy.__version__)'
  lscpu | grep -E "Model name|^CPU\(s\)|Thread"
  uv venv -q --python 3.12 --python-preference only-managed $O/tools \
    && VIRTUAL_ENV=$O/tools uv pip install -q cmake==4.5.1 ninja || die tools
  CMAKE=$O/tools/bin/cmake CTEST=$O/tools/bin/ctest
  export PATH=$O/tools/bin:$PATH

  for S in $C $BASE; do
    W=$HOME/code/mj_franka-wt-${S:0:7}
    [ -d $W ] || git -C $M worktree add -q --detach $W $S || die "worktree $S"
    [ "$(git -C $W rev-parse HEAD)" = "$(git -C $M rev-parse $S)" ] || die "worktree $W is not at $S"
    echo "worktree $W: commit $(git -C $W rev-parse HEAD), dirty $(git -C $W status --porcelain | wc -l)"
    stage "build ${S:0:7}"
    $CMAKE -S $W -B $O/build-${S:0:7} -G Ninja -DCMAKE_BUILD_TYPE=Release \
      -DMJF_PYTHON_EXECUTABLE=$ASMPY -DEIGEN3_INCLUDE_DIR=$E -DMJF_SCENE_DIR=$RO/scene \
      -DMJF_REFERENCE_DATA=$W/reference/data/siddh > $O/build-${S:0:7}.log 2>&1 \
      && $CMAKE --build $O/build-${S:0:7} >> $O/build-${S:0:7}.log 2>&1 \
      || { tail -30 $O/build-${S:0:7}.log; die "build $S"; }
    echo "warnings: $(grep -c warning: $O/build-${S:0:7}.log)"
    sha256sum $O/build-${S:0:7}/tests/core_bench
  done
  N=$O/build-${C:0:7}

  stage "ctest ${C:0:7}: equivalence, alloc, branching against reference/data/siddh"
  (cd $N && $CTEST --output-on-failure -V) > $O/ctest.log 2>&1; CT=$?
  grep -E "^[0-9]+: |tests passed|FAIL" $O/ctest.log | tail -20
  [ $CT -eq 0 ] || die ctest

  stage "profile_bench: 30 repetitions, CPUs 0-24"
  sha256sum $N/tests/profile_bench
  taskset -c 0-24 $N/tests/profile_bench --reps 30 --warmup 3 --out $O/profile.json \
    || die profile_bench

  stage "gate: core_bench ${BASE:0:7} against ${C:0:7}, 30 pairs, CPUs 0-17"
  (cd $M && uv run --project .cache/mj_assembly --frozen python \
    $HOME/code/mj_franka-wt-${C:0:7}/reference/bench.py \
    --baseline $O/build-${BASE:0:7}/tests/core_bench --candidate $N/tests/core_bench \
    --scene $RO/scene --ref $RO/reference --pairs 30 --reps 10 --warmup 3 --cpus 0-17 \
    --out $O/gate.json) 2>&1 | sed -u 's/^EXIT=/bench.py exit /' || die gate
  stage done; sha256sum $O/*.json
  # The gate's verdict: exit 2 if an output differs or a primary case does not pass.
  $ASMPY -I -c 'import json,sys
s=json.load(open(sys.argv[1]))["summary"]
bad=[k for k,v in s.items() if v["verdict"]!="pass" or not v["outputs_equal"]]
print("gate:", "PASS" if not bad else "NOT PASSED: "+", ".join(bad)); sys.exit(2 if bad else 0)' \
    $O/gate.json
  echo EXIT=$?
} > "$LOG" 2>&1
