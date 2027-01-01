#!/usr/bin/env bash
# LOCAL ADAPTATION, never committed: bench/siddh-rollout-candidate.sh (at 88a5ff8) pointed at the
# MuJoCo 4.2.0 baseline (bench/RELEASE_0_5.md, "Re-frozen on MuJoCo 4.2.0") for 0.6.0rc1:
#
#   bash runs/<TS>-i105-<name>.sh <candidate commit> <baseline TS> <candidate wheel> <name> <TS>
#
# Changes against the committed script, each forced by the 4.2.0 baseline or by 0.6:
#   - baseline run runs/<BTS>-i105-baseline-42 (its log, its py42/pywheel venvs, pywheel.sh), not
#     the 3.14.0 run's py040 venv and py040.sh
#   - MuJoCo for the source build: a fresh Python 3.12 venv with mujoco==4.2.0 numpy==2.5.5, as the
#     4.2.0 baseline's py42 (its freeze is compared), not 3.14.0; build flags as the 4.2.0 baseline
#     (no MJF_SCENE_DIR/MJF_REFERENCE_DATA: the reference is retired)
#   - 30 pairs (the 4.2.0 baseline's A/A rule), not 40
#   - the instrument on the candidate side (B native, NB, PB) is the candidate's own (50eedb9's port
#     off the 0.4 result forms, which 0.6 removed); the frozen baseline instrument cannot build
#     against 0.6. A stays the frozen baseline binaries and launcher, unrebuilt. The frozen
#     instrument's build against the candidate is attempted and logged, not gated.
#   - bench/wheel from the candidate (find_package 0.6); the frozen one asks for 0.5
#   - G3's memory reference: results/release_0_5_baseline_mujoco42.json
#   - the "this script is the tools commit's" cmp is replaced by logging this script's diff
#   - the candidate venv pins the baseline pywheel freeze minus its mj-franka line, which there is
#     "mj-franka @ file://...0.5.0...whl" (the committed filter only drops "mj-franka=="); uv refused
#     two URLs for mj-franka in smoke 20261231T191617Z. Every other pin is kept.
#   - the frozen-instrument probe adds -I$WB/bench (q100_modes.hpp); it is a syntax-only compile
#     into its own directory, read by no gated stage
set -uo pipefail
C=$1 BTS=$2 WHL=$3 NAME=$4 TS=$5 NP=${PAIRS:-30}
export PATH=$HOME/.local/bin:$PATH
M=$HOME/code/mj_franka R=$M/runs O=$M/runs/$TS-i105-$NAME E=$M/.cache/eigen-3.4.0
BO=$R/$BTS-i105-baseline-42 BLOG=$R/$BTS-i105-baseline-42.log
LOG=$R/$TS-i105-$NAME.log
[ -e "$O" ] && { echo "$O exists; runs are never overwritten"; exit 1; }
mkdir -p "$O"
WHL=$(cd "$(dirname "$WHL")" && pwd)/$(basename "$WHL")
stage() { echo "== $(date -u +%T) $*; load $(cut -d' ' -f1-3 /proc/loadavg)"; }
die() { echo "FAILED: $*"; echo EXIT=1; exit 1; }
{
  echo "DECLARATION (adapted for 0.6.0rc1 before timing; gates, limits and controls unchanged):"
  sed -n "2,/^set -uo/p" "$0" | grep "^#"
  cp "$0" "$O/" && echo "script saved: $O/$(basename "$0")"
  stage "start: candidate $C, baseline run $BTS, wheel $WHL, pairs $NP, host $(hostname)"; date -u +%FT%TZ
  sha256sum "$0" "$WHL"
  uv venv -q --python 3.12 --python-preference only-managed $O/py42 \
    && VIRTUAL_ENV=$O/py42 uv pip install -q mujoco==4.2.0 numpy==2.5.5 || die "mujoco venv"
  VIRTUAL_ENV=$O/py42 uv pip freeze > $O/py42-freeze.txt
  cmp $BO/py42-freeze.txt $O/py42-freeze.txt || die "the build venv differs from the baseline's py42"
  MJPY=$O/py42/bin/python
  echo "c++ $(c++ --version | head -1); uv $(uv --version); kernel $(uname -r)"
  $MJPY -c 'import mujoco,numpy;print("mujoco",mujoco.__version__,"numpy",numpy.__version__)'
  lscpu | grep -E "Model name|^CPU\(s\)|Thread"; tmux ls

  stage "frozen baseline: $BO, checked against $BLOG"
  grep -q '^EXIT=0$' $BLOG || die "the baseline log does not end EXIT=0"
  WA=$(sed -n 's/.*exec .* -I \(.*\)\/bench\/py_rollout_bench.py.*/\1/p' $BLOG | head -1)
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
  VIRTUAL_ENV=$BO/pywheel uv pip freeze > $O/pywheel-freeze-now.txt
  cmp $BO/pywheel-freeze.txt $O/pywheel-freeze-now.txt || die "the baseline wheel venv changed"
  PA=$BO/pywheel.sh; cat $PA

  WB=$HOME/code/mj_franka-wt-${C:0:7}-i105
  [ -d $WB ] || git -C $M worktree add -q --detach $WB $C || die "worktree $C"
  [ "$(git -C $WB rev-parse HEAD)" = "$(git -C $M rev-parse $C)" ] || die "$WB is not at $C"
  [ "$(git -C $WB status --porcelain | wc -l)" = 0 ] || die "$WB is dirty"
  echo "candidate tree clean: $WB at $(git -C $WB rev-parse HEAD)"
  WT=$WB
  cmp $WA/bench/rollout_compare.py $WT/bench/rollout_compare.py || die "rollout_compare.py differs"
  echo "this script against the committed bench/siddh-rollout-candidate.sh:"
  diff $WT/bench/siddh-rollout-candidate.sh "$0"
  sha256sum $WT/bench/rollout_gates.py $WT/results/release_0_5_baseline_mujoco42.json
  diff -r $WA/python/mj_franka/models $WB/python/mj_franka/models > /dev/null \
    && echo "models: the candidate's equal the baseline's" || die "the models differ"
  echo "instrument diff, baseline -> candidate (the port off the 0.4 forms):"
  diff $WA/bench/rollout_bench.cpp $WB/bench/rollout_bench.cpp
  diff $WA/bench/py_rollout_bench.py $WB/bench/py_rollout_bench.py

  uv venv -q --python 3.12 --python-preference only-managed $O/tools \
    && VIRTUAL_ENV=$O/tools uv pip install -q cmake==4.5.1 ninja || die tools
  CMAKE=$O/tools/bin/cmake CTEST=$O/tools/bin/ctest
  export PATH=$O/tools/bin:$PATH

  B=$O/build-$(basename $WB)
  stage "build $WB"
  $CMAKE -S $WB -B $B -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DMJF_PYTHON_EXECUTABLE=$MJPY -DEIGEN3_INCLUDE_DIR=$E > $B.log 2>&1 \
    && $CMAKE --build $B >> $B.log 2>&1 || { tail -30 $B.log; die "build $WB"; }
  echo "warnings: $(grep -c warning: $B.log)"; grep warning: $B.log | sort | uniq -c
  NB=$B/tests/rollout_bench; sha256sum $NB; ldd $NB | grep -E "mujoco|mj_franka"

  stage "probe (not gated): the frozen instrument against the candidate's library"
  mkdir -p $O/frozen-probe && cp $WA/bench/rollout_bench.cpp $O/frozen-probe/
  c++ -std=c++20 -fsyntax-only -I$WB/include -I$WB/bench -I$E -I$B -I$B/include \
    -I"$($MJPY -c 'import mujoco,os;print(os.path.join(os.path.dirname(mujoco.__file__),"include"))')" \
    $(find $B/_deps -maxdepth 4 -type d -name include 2>/dev/null | sed 's/^/-I/') \
    $O/frozen-probe/rollout_bench.cpp > $O/frozen-probe/compile.log 2>&1
  echo "frozen instrument compiles against $C: exit $? (errors $(grep -c 'error:' $O/frozen-probe/compile.log))"
  grep 'error:' $O/frozen-probe/compile.log | head -8

  stage "candidate wheel venv, the baseline wheel venv's other packages pinned"
  grep -v '^mj-franka[ =]' $BO/pywheel-freeze.txt > $O/pins.txt
  uv venv -q --python 3.12 --python-preference only-managed $O/pycand \
    && VIRTUAL_ENV=$O/pycand uv pip install -q "$WHL" -c $O/pins.txt || die "candidate venv"
  VIRTUAL_ENV=$O/pycand uv pip freeze > $O/pycand-freeze.txt
  diff $BO/pywheel-freeze.txt $O/pycand-freeze.txt
  [ "$(diff $BO/pywheel-freeze.txt $O/pycand-freeze.txt | grep -c '^[<>]')" = 2 ] \
    || die "the venvs differ in more than mj-franka"
  $O/pycand/bin/python -I - "$WHL" "$WB" <<'EOF' || die "the wheel is not the candidate's"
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
  $O/pycand/bin/python -I -c 'import mj_franka,mujoco,numpy;print("candidate wheel",mj_franka.__version__,mj_franka.__file__,"mujoco",mujoco.__version__,"numpy",numpy.__version__)'
  CD="$($O/pycand/bin/python -I -c 'import mj_franka; print(mj_franka.get_cmake_dir())')"
  sha256sum "$($O/pycand/bin/python -I -c 'import mj_franka; print(mj_franka.get_library())')"
  $CMAKE -S $WB/bench/wheel -B $O/build-wheel -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_PREFIX_PATH="$CD" -DEIGEN3_INCLUDE_DIR=$E > $O/build-wheel.log 2>&1 \
    && $CMAKE --build $O/build-wheel --target rollout_bench >> $O/build-wheel.log 2>&1 \
    || { tail -30 $O/build-wheel.log; die "candidate wheel build"; }
  NWB=$O/build-wheel/rollout_bench
  for x in $NA $NWA $NB $NWB; do sha256sum $x; ldd $x | grep -E "mujoco|mj_franka"; done
  printf '#!/bin/sh\nexec %s -I %s/bench/py_rollout_bench.py "$@"\n' $O/pycand/bin/python $WB \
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
    $WT/results/release_0_5_baseline_mujoco42.json || die evaluate

  stage done; sha256sum $O/g1/summary.json $O/g2/summary.json $O/gates.json
  echo EXIT=0
} > "$LOG" 2>&1
