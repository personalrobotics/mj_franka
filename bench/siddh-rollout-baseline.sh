#!/usr/bin/env bash
# #105's frozen baseline on siddh (bench/RELEASE_0_5.md), for a tmux session:
#
#   cp bench/siddh-rollout-baseline.sh runs/<TS>-i105-baseline.sh
#   bash runs/<TS>-i105-baseline.sh <commit> <v0.3.0 commit> <TS>
#
# <commit> is the protocol's commit (v0.4.0's library with the instrument). Stages, stopping at
# the first operational failure:
#   1. tools (cmake, ninja), builds of <commit> and of v0.3.0 with the instrument copied in (the
#      v0.3.0 worktree's diff is logged); a venv with the released mj-franka 0.4.0 wheel
#   2. ctest alloc and branching at <commit>
#   3. B1: <commit> against itself, the 28 native units, 30 pairs
#   4. B2: the 0.4.0 wheel's Python against native rollout_bench linked to the same wheel's
#      archive (bench/wheel), the 12 Python units, 30 pairs
#   5. B4 (reported): that wheel-linked native against the source build, the 28 units, 30 pairs
#   6. B3 (reported): v0.3.0 against <commit> on 0.3's Panda, the Panda native units, 30 pairs
# Progress: one line per pair (B1 about 3 minutes each); stall threshold 20 minutes on the log.
# Completion marker: EXIT= at the log's end (0 done, 1 an operational failure). Outputs:
# runs/<TS>-i105-baseline/.
set -uo pipefail
C=$1 BASE=$2 TS=$3 NP=${PAIRS:-30}  # PAIRS=1 for a smoke run
export PATH=$HOME/.local/bin:$PATH
M=$HOME/code/mj_franka R=$M/runs O=$M/runs/$TS-i105-baseline E=$M/.cache/eigen-3.4.0
RO=$M/reference/out/siddh LOG=$R/$TS-i105-baseline.log
[ -e "$O" ] && { echo "$O exists; runs are never overwritten"; exit 1; }
mkdir -p "$O"
stage() { echo "== $(date -u +%T) $*; load $(cut -d' ' -f1-3 /proc/loadavg)"; }
die() { echo "FAILED: $*"; echo EXIT=1; exit 1; }
{
  stage "start: commit $C, v0.3.0 $BASE, host $(hostname)"; date -u +%FT%TZ
  sha256sum "$0"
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
  uv venv -q --python 3.12 --python-preference only-managed $O/tools \
    && VIRTUAL_ENV=$O/tools uv pip install -q cmake==4.5.1 ninja || die tools
  CMAKE=$O/tools/bin/cmake CTEST=$O/tools/bin/ctest
  export PATH=$O/tools/bin:$PATH
  uv venv -q --python 3.12 --python-preference only-managed $O/py040 \
    && VIRTUAL_ENV=$O/py040 uv pip install -q mj-franka==0.4.0 numpy==2.5.5 || die "0.4.0 wheel venv"
  $O/py040/bin/python -c 'import mj_franka,mujoco,numpy;print("wheel mj_franka",mj_franka.__version__,"mujoco",mujoco.__version__,"numpy",numpy.__version__)'
  VIRTUAL_ENV=$O/py040 uv pip freeze > $O/py040-freeze.txt

  WC=$HOME/code/mj_franka-wt-${C:0:7} WB=$HOME/code/mj_franka-wt-${BASE:0:7}-i105
  [ -d $WC ] || git -C $M worktree add -q --detach $WC $C || die "worktree $C"
  [ -d $WB ] || git -C $M worktree add -q --detach $WB $BASE || die "worktree $BASE"
  [ "$(git -C $WC rev-parse HEAD)" = "$(git -C $M rev-parse $C)" ] || die "$WC is not at $C"
  [ "$(git -C $WB rev-parse HEAD)" = "$(git -C $M rev-parse $BASE)" ] || die "$WB is not at $BASE"
  [ "$(git -C $WC status --porcelain | wc -l)" = 0 ] || die "$WC is dirty"
  if ! grep -q rollout_bench $WB/tests/CMakeLists.txt; then
    cp $WC/bench/rollout_bench.cpp $WB/bench/
    sed -n '/^# #105.s frozen rollout instrument/,/^mjf_link_mujoco(rollout_bench)/p' \
      $WC/tests/CMakeLists.txt >> $WB/tests/CMakeLists.txt
  fi
  echo "v0.3.0 worktree diff (the instrument only):"; git -C $WB status --porcelain; git -C $WB diff --stat
  for W in $WC $WB; do
    B=$O/build-$(basename $W)
    stage "build $W"
    $CMAKE -S $W -B $B -G Ninja -DCMAKE_BUILD_TYPE=Release \
      -DMJF_PYTHON_EXECUTABLE=$MJPY -DEIGEN3_INCLUDE_DIR=$E -DMJF_SCENE_DIR=$RO/scene \
      -DMJF_REFERENCE_DATA=$W/reference/data/siddh > $B.log 2>&1 \
      && $CMAKE --build $B >> $B.log 2>&1 || { tail -30 $B.log; die "build $W"; }
    echo "warnings: $(grep -c warning: $B.log)"; sha256sum $B/tests/rollout_bench
  done
  N=$O/build-$(basename $WC)/tests/rollout_bench N3=$O/build-$(basename $WB)/tests/rollout_bench
  stage "wheel build: bench/wheel's rollout_bench against the 0.4.0 wheel's archive"
  $O/py040/bin/python -I -c 'import mj_franka as m; print(m.get_cmake_dir()); print(m.get_library())'
  sha256sum "$($O/py040/bin/python -I -c 'import mj_franka; print(mj_franka.get_library())')"
  $CMAKE -S $WC/bench/wheel -B $O/build-wheel -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_PREFIX_PATH="$($O/py040/bin/python -I -c 'import mj_franka; print(mj_franka.get_cmake_dir())')" \
    -DEIGEN3_INCLUDE_DIR=$E > $O/build-wheel.log 2>&1 \
    && $CMAKE --build $O/build-wheel --target rollout_bench >> $O/build-wheel.log 2>&1 \
    || { tail -30 $O/build-wheel.log; die "wheel build"; }
  NW=$O/build-wheel/rollout_bench
  for B in $N $NW; do sha256sum $B; ldd $B | grep -E "mujoco|mj_franka"; done
  printf '#!/bin/sh\nexec %s -I %s/bench/py_rollout_bench.py "$@"\n' $O/py040/bin/python $WC > $O/py040.sh
  chmod +x $O/py040.sh; cat $O/py040.sh
  sha256sum $WC/bench/rollout_bench.cpp $WC/bench/py_rollout_bench.py $WC/bench/rollout_compare.py
  sha256sum $WC/python/mj_franka/models/panda/panda.xml $WC/python/mj_franka/models/fr3/fr3.xml \
    $WB/python/mj_franka/models/panda/panda.xml

  stage "ctest alloc and branching at ${C:0:7}"
  (cd $O/build-$(basename $WC) && $CTEST --output-on-failure -V -R 'alloc|branching') > $O/ctest.log 2>&1 \
    || { tail -30 $O/ctest.log; die ctest; }
  grep -E "tests passed|FAIL" $O/ctest.log

  NATIVE="" PYU=""
  for r in panda fr3; do for w in 1 16; do
    for c in pool-free pool-contact impedance-free impedance-contact impedance-free-trace impedance-contact-trace; do
      NATIVE="$NATIVE $c:$r:$w"; [ $r = panda ] && PYU="$PYU $c:$r:$w"
    done
  done; done
  CAP="capture-joint:panda:1 restore-joint:panda:1 capture-torque:panda:1 restore-torque:panda:1"
  CMP="$O/tools/bin/python -I $WC/bench/rollout_compare.py"

  stage "B1: A/A, native ${C:0:7} against itself, 28 units, 30 pairs, CPUs 0-15"
  $CMP $O/b1-aa $NP 0-15 $WC/python/mj_franka/models A=$N B=$N $NATIVE $CAP || die B1
  stage "B2: Python (0.4.0 wheel) against native on the same wheel's archive, 12 units, $NP pairs, CPUs 0-15"
  $CMP $O/b2-python $NP 0-15 $WC/python/mj_franka/models A=$NW B=$O/py040.sh $PYU || die B2
  stage "B4 (reported): native on the 0.4.0 wheel's archive against the source build ${C:0:7}, 28 units, $NP pairs, CPUs 0-15"
  $CMP $O/b4-wheel $NP 0-15 $WC/python/mj_franka/models A=$N B=$NW $NATIVE $CAP || die B4
  PANDA=$(echo $NATIVE | tr ' ' '\n' | grep ':panda:' | tr '\n' ' ')
  stage "B3 (reported): v0.3.0 against ${C:0:7} on 0.3's Panda, 16 units, 30 pairs, CPUs 0-15"
  $CMP $O/b3-v03 $NP 0-15 $WB/python/mj_franka/models A=$N3 B=$N $PANDA $CAP || die B3

  stage done; sha256sum $O/*/summary.json
  echo EXIT=0
} > "$LOG" 2>&1
