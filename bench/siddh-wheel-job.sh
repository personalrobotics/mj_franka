#!/usr/bin/env bash
# #61 on siddh: core_bench linked against a release wheel's libmj_franka.a against core_bench from
# the source build at the same commit (docs/benchmark.md's gate: 1.05 on the upper bound of the
# 95% interval of the median paired ratio, outputs equal), for a tmux session:
#
#   cp bench/siddh-wheel-job.sh runs/<TS>-wheel.sh && bash runs/<TS>-wheel.sh <commit> <wheel> <TS>
#
# <wheel> is a manylinux cp312 wheel built by the release workflow from <commit>: the archive users
# install (manylinux_2_28's compiler), not one built here. Stages, stopping at the first failure:
#   1. a venv with the wheel (and its mujoco==3.14.0); both builds link that venv's libmujoco
#   2. the source build of <commit>: Release, this host's compiler, the pinned Eigen
#   3. bench/wheel: the same core_bench.cpp, same compiler, linked against the wheel's archive
#   4. reference/bench.py, source build (baseline) against wheel (candidate): the primary cases,
#      30 pairs, 10 timed repetitions after 3 warmup, CPUs 0-17
# Declared before the run (gates): the outputs agree on every case, and every primary case's upper
# bound is at most 1.05. Progress: bench.py writes one line per pair (about a minute each); stall
# threshold 15 minutes. Completion marker: EXIT= at the log's end. Outputs: runs/<TS>-wheel/.
set -uo pipefail
C=$1 WHEEL=$2 TS=$3
export PATH=$HOME/.local/bin:$PATH
M=$HOME/code/mj_franka R=$M/runs O=$M/runs/$TS-wheel E=$M/.cache/eigen-3.4.0 RO=$M/reference/out/siddh
LOG=$R/$TS-wheel.log
[ -e "$O" ] && { echo "$O exists; runs are never overwritten"; exit 1; }
mkdir -p "$O"
stage() { echo "== $(date -u +%T) $*"; uptime; }
die() { echo "FAILED: $*"; echo EXIT=1; exit 1; }
{
  stage "start: commit $C, wheel $(basename $WHEEL), host $(hostname)"; date -u +%FT%TZ
  echo "c++ $(c++ --version | head -1); uv $(uv --version); kernel $(uname -r)"
  sha256sum "$WHEEL"
  lscpu | grep -E "Model name|^CPU\(s\)|Thread"
  uv venv -q --python 3.12 --python-preference only-managed $O/tools \
    && VIRTUAL_ENV=$O/tools uv pip install -q cmake==4.5.1 ninja || die tools
  CMAKE=$O/tools/bin/cmake
  export PATH=$O/tools/bin:$PATH

  stage "venv with the wheel"
  uv venv -q --python 3.12 --python-preference only-managed $O/venv \
    && VIRTUAL_ENV=$O/venv uv pip install -q "$WHEEL" || die venv
  VIRTUAL_ENV=$O/venv uv pip freeze
  PY=$O/venv/bin/python
  $PY -I -c 'import mj_franka as m; print(m.get_cmake_dir()); print(m.get_library())'
  cat "$($PY -I -c 'import mj_franka; print(mj_franka.get_include())')/mj_franka/build_config.hpp"
  sha256sum "$($PY -I -c 'import mj_franka; print(mj_franka.get_library())')"

  W=$HOME/code/mj_franka-wt-${C:0:7}
  [ -d $W ] || git -C $M worktree add -q --detach $W $C || die "worktree $C"
  [ "$(git -C $W rev-parse HEAD)" = "$(git -C $M rev-parse $C)" ] || die "worktree $W is not at $C"
  echo "worktree $W: commit $(git -C $W rev-parse HEAD), dirty $(git -C $W status --porcelain | wc -l)"

  stage "source build ${C:0:7}"
  $CMAKE -S $W -B $O/build-src -G Ninja -DCMAKE_BUILD_TYPE=Release -DMJF_PYTHON_EXECUTABLE=$PY \
    -DEIGEN3_INCLUDE_DIR=$E > $O/build-src.log 2>&1 \
    && $CMAKE --build $O/build-src --target core_bench >> $O/build-src.log 2>&1 \
    || { tail -30 $O/build-src.log; die "source build"; }
  stage "wheel build: bench/wheel against the wheel's archive"
  $CMAKE -S $W/bench/wheel -B $O/build-wheel -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_PREFIX_PATH="$($PY -I -c 'import mj_franka; print(mj_franka.get_cmake_dir())')" \
    -DEIGEN3_INCLUDE_DIR=$E > $O/build-wheel.log 2>&1 \
    && $CMAKE --build $O/build-wheel >> $O/build-wheel.log 2>&1 \
    || { tail -30 $O/build-wheel.log; die "wheel build"; }
  for B in $O/build-src/tests/core_bench $O/build-wheel/core_bench; do
    sha256sum $B; ldd $B | grep mujoco
  done
  [ "$(ldd $O/build-src/tests/core_bench | grep mujoco | awk '{print $3}' | xargs realpath)" = \
    "$(ldd $O/build-wheel/core_bench | grep mujoco | awk '{print $3}' | xargs realpath)" ] \
    || die "the two builds load different MuJoCo libraries"

  stage "gate: core_bench source against wheel, 30 pairs, CPUs 0-17"
  (cd $M && uv run --project .cache/mj_assembly --frozen python $W/reference/bench.py \
    --baseline $O/build-src/tests/core_bench --candidate $O/build-wheel/core_bench \
    --scene $RO/scene --ref $RO/reference --pairs 30 --reps 10 --warmup 3 --cpus 0-17 \
    --out $O/gate.json) 2>&1 | sed -u 's/^EXIT=/bench.py exit /' || die gate
  stage done; sha256sum $O/*.json
  # The gate's verdict: exit 2 if an output differs or a primary case does not pass.
  $PY -I -c 'import json,sys
s=json.load(open(sys.argv[1]))["summary"]
bad=[k for k,v in s.items() if v["verdict"]!="pass" or not v["outputs_equal"]]
print("gate:", "PASS" if not bad else "NOT PASSED: "+", ".join(bad)); sys.exit(2 if bad else 0)' \
    $O/gate.json
  echo EXIT=$?
} > "$LOG" 2>&1
