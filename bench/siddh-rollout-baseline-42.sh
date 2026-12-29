#!/usr/bin/env bash
# #105's baseline re-frozen on MuJoCo 4.2.0 (#158 step 1; bench/RELEASE_0_5.md, "Re-frozen on
# MuJoCo 4.2.0"), on siddh, for a tmux session:
#
#   cp bench/siddh-rollout-baseline-42.sh runs/<TS>-i105-baseline-42.sh
#   bash runs/<TS>-i105-baseline-42.sh <commit> <wheel> <TS>
#
# bench/siddh-rollout-baseline.sh (0.4.0 on 3.14.0) with the smallest changes. <commit> holds this
# script; <wheel> is the CI-built manylinux cp312 wheel whose Python sources, headers and models
# equal the commit's. Stages, stopping at the first operational failure:
#   1. tools (cmake, ninja); a venv with mujoco==4.2.0 and numpy==$NUMPY (the frozen baseline's)
#      that the source build of <commit> takes MuJoCo from; a venv with the wheel (and the same
#      numpy); both checked for mujoco 4.2.0, their freezes saved; the wheel checked against the
#      commit; bench/wheel's rollout_bench linked to the wheel's archive
#   2. B1: <commit> against itself, the 28 native units, 30 pairs
#   3. B2: the wheel's Python against native rollout_bench linked to the same wheel's archive
#      (bench/wheel), the 12 Python units, 30 pairs
#   4. B4 (reported): that wheel-linked native against the source build, the 28 units, 30 pairs
# Dropped from the 3.14.0 job:
#   - ctest alloc and branching: they load reference/'s assembly scene, exported by 3.14.0, which
#     4.2.0 cannot load; they run again once #158 step 2 re-exports it.
#   - B3 (v0.3.0 against 0.4): v0.3.0 is pinned to MuJoCo 3.14.0 and cannot build on 4.2.0.
# Nothing here reads .cache/mj_assembly or reference/.
# Progress: one line per pair (B1 about 3 minutes each); stall threshold 20 minutes on the log.
# Completion marker: EXIT= at the log's end (0 done, 1 an operational failure). Outputs:
# runs/<TS>-i105-baseline-42/.
set -uo pipefail
C=$1 WHEEL=$2 TS=$3 NP=${PAIRS:-30}  # PAIRS=1 for a smoke run
MUJOCO=4.2.0 NUMPY=2.5.5  # numpy: runs/20261223T080821Z-i105-baseline/py040-freeze.txt
export PATH=$HOME/.local/bin:$PATH
M=$HOME/code/mj_franka R=$M/runs O=$M/runs/$TS-i105-baseline-42 E=$M/.cache/eigen-3.4.0
LOG=$R/$TS-i105-baseline-42.log
[ -e "$O" ] && { echo "$O exists; runs are never overwritten"; exit 1; }
mkdir -p "$O"
WHEEL=$(cd "$(dirname "$WHEEL")" && pwd)/$(basename "$WHEEL")
stage() { echo "== $(date -u +%T) $*; load $(cut -d' ' -f1-3 /proc/loadavg)"; }
die() { echo "FAILED: $*"; echo EXIT=1; exit 1; }
{
  stage "start: commit $C, wheel $(basename $WHEEL), pairs $NP, host $(hostname)"; date -u +%FT%TZ
  sha256sum "$0" "$WHEEL"
  echo "c++ $(c++ --version | head -1); uv $(uv --version); kernel $(uname -r)"
  lscpu | grep -E "Model name|^CPU\(s\)|Thread"; tmux ls
  WC=$HOME/code/mj_franka-wt-${C:0:7}
  [ -d $WC ] || git -C $M worktree add -q --detach $WC $C || die "worktree $C"
  [ "$(git -C $WC rev-parse HEAD)" = "$(git -C $M rev-parse $C)" ] || die "$WC is not at $C"
  [ "$(git -C $WC status --porcelain | wc -l)" = 0 ] || die "$WC is dirty"
  echo "worktree $WC: commit $(git -C $WC rev-parse HEAD), clean"
  cmp "$0" $WC/bench/siddh-rollout-baseline-42.sh || die "this script is not ${C:0:7}'s"
  uv venv -q --python 3.12 --python-preference only-managed $O/tools \
    && VIRTUAL_ENV=$O/tools uv pip install -q cmake==4.5.1 ninja || die tools
  CMAKE=$O/tools/bin/cmake
  export PATH=$O/tools/bin:$PATH
  uv venv -q --python 3.12 --python-preference only-managed $O/py42 \
    && VIRTUAL_ENV=$O/py42 uv pip install -q mujoco==$MUJOCO numpy==$NUMPY || die "mujoco venv"
  VIRTUAL_ENV=$O/py42 uv pip freeze > $O/py42-freeze.txt
  uv venv -q --python 3.12 --python-preference only-managed $O/pywheel \
    && VIRTUAL_ENV=$O/pywheel uv pip install -q "$WHEEL" numpy==$NUMPY || die "wheel venv"
  VIRTUAL_ENV=$O/pywheel uv pip freeze > $O/pywheel-freeze.txt
  for V in py42 pywheel; do
    echo "$V freeze:"; cat $O/$V-freeze.txt
    $O/$V/bin/python -I -c 'import mujoco,numpy,sys;print(sys.argv[1],"mujoco",mujoco.__version__,"numpy",numpy.__version__);sys.exit(mujoco.__version__!=sys.argv[2] or numpy.__version__!=sys.argv[3])' \
      $V $MUJOCO $NUMPY || die "$V does not have mujoco $MUJOCO and numpy $NUMPY"
  done
  $O/pywheel/bin/python -I -c 'import mj_franka;print("wheel mj_franka",mj_franka.__version__,mj_franka.__file__)'
  $O/pywheel/bin/python -I - "$WHEEL" "$WC" <<'EOF' || die "the wheel is not ${C:0:7}'s"
import sys, zipfile
from pathlib import Path
whl, src = zipfile.ZipFile(sys.argv[1]), Path(sys.argv[2])
checked, differ = 0, []
for n in whl.namelist():
    if not n.startswith("mj_franka/") or n.endswith("/"):
        continue
    rel = n[len("mj_franka/"):]
    if rel.startswith("cpp/include/"):
        f = src / "include" / rel[len("cpp/include/"):]
    elif rel.endswith(".py") or rel.startswith("models/"):
        f = src / "python" / "mj_franka" / rel
    else:
        continue
    if not f.exists():
        continue  # generated at build time (build_config.hpp)
    checked += 1
    if whl.read(n) != f.read_bytes():
        differ.append(n)
print(f"wheel against the commit: {checked} files compared, {len(differ)} differ {differ[:5]}")
sys.exit(1 if differ or checked < 50 else 0)
EOF

  B=$O/build-$(basename $WC)
  stage "build $WC"
  $CMAKE -S $WC -B $B -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DMJF_PYTHON_EXECUTABLE=$O/py42/bin/python -DEIGEN3_INCLUDE_DIR=$E > $B.log 2>&1 \
    && $CMAKE --build $B >> $B.log 2>&1 || { tail -30 $B.log; die "build $WC"; }
  echo "warnings: $(grep -c warning: $B.log)"; sha256sum $B/tests/rollout_bench
  N=$B/tests/rollout_bench
  stage "wheel build: bench/wheel's rollout_bench against the wheel's archive"
  $O/pywheel/bin/python -I -c 'import mj_franka as m; print(m.get_cmake_dir()); print(m.get_library())'
  sha256sum "$($O/pywheel/bin/python -I -c 'import mj_franka; print(mj_franka.get_library())')"
  $CMAKE -S $WC/bench/wheel -B $O/build-wheel -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_PREFIX_PATH="$($O/pywheel/bin/python -I -c 'import mj_franka; print(mj_franka.get_cmake_dir())')" \
    -DEIGEN3_INCLUDE_DIR=$E > $O/build-wheel.log 2>&1 \
    && $CMAKE --build $O/build-wheel --target rollout_bench >> $O/build-wheel.log 2>&1 \
    || { tail -30 $O/build-wheel.log; die "wheel build"; }
  NW=$O/build-wheel/rollout_bench
  for X in $N $NW; do sha256sum $X; ldd $X | grep -E "mujoco|mj_franka"; done
  printf '#!/bin/sh\nexec %s -I %s/bench/py_rollout_bench.py "$@"\n' $O/pywheel/bin/python $WC > $O/pywheel.sh
  chmod +x $O/pywheel.sh; cat $O/pywheel.sh
  sha256sum $WC/bench/rollout_bench.cpp $WC/bench/py_rollout_bench.py $WC/bench/rollout_compare.py
  sha256sum $WC/python/mj_franka/models/panda/panda.xml $WC/python/mj_franka/models/fr3/fr3.xml

  NATIVE="" PYU=""
  for r in panda fr3; do for w in 1 16; do
    for c in pool-free pool-contact impedance-free impedance-contact impedance-free-trace impedance-contact-trace; do
      NATIVE="$NATIVE $c:$r:$w"; [ $r = panda ] && PYU="$PYU $c:$r:$w"
    done
  done; done
  CAP="capture-joint:panda:1 restore-joint:panda:1 capture-torque:panda:1 restore-torque:panda:1"
  CMP="$O/tools/bin/python -I $WC/bench/rollout_compare.py"

  stage "B1: A/A, native ${C:0:7} against itself, 28 units, $NP pairs, CPUs 0-15"
  $CMP $O/b1-aa $NP 0-15 $WC/python/mj_franka/models A=$N B=$N $NATIVE $CAP || die B1
  stage "B2: Python (the wheel) against native on the same wheel's archive, 12 units, $NP pairs, CPUs 0-15"
  $CMP $O/b2-python $NP 0-15 $WC/python/mj_franka/models A=$NW B=$O/pywheel.sh $PYU || die B2
  stage "B4 (reported): native on the wheel's archive against the source build ${C:0:7}, 28 units, $NP pairs, CPUs 0-15"
  $CMP $O/b4-wheel $NP 0-15 $WC/python/mj_franka/models A=$N B=$NW $NATIVE $CAP || die B4

  stage done; sha256sum $O/*/summary.json
  echo EXIT=0
} > "$LOG" 2>&1
