#!/usr/bin/env bash
# #100's combined qualification (bench/RELEASE_0_5.md, "#100's combined qualification" and its
# amendments 1-3), on siddh, for a tmux session:
#
#   cp bench/siddh-qualify-100.sh runs/<TS>-qualify-100.sh
#   bash runs/<TS>-qualify-100.sh <candidate commit> <candidate wheel> <TS>
#
# SMOKE=1 runs the smoke: 1 pair per comparison, Q0 (and so Q1) once, 1 repeat for the memory
# figures, and one deliberately killed process (Q3c's first loop process, SIGKILL). That run stops
# at Q3c with a failure artifact and EXIT=1. RESUME=1 with the same arguments then resumes it.
# ONLY="<stage> ..." runs only the stages named and records the rest as not run (amendment 5's
# re-run: setup digests q0 q1 q2 q3a_g2). Q2_PAIRS=<k> sets Q2's pairs (default 5; amendment 6: 20).
# Q2_FIT_ONLY=1 runs only the horizons Q2's fits use (amendment 6): 1000, 2000 and 4000 periods,
# Pool's 100, 200 and 400 ticks, and the controls'.
#
# The candidate commit holds this script and every instrument; its wheel is the CI-built
# manylinux cp312 wheel, whose Python sources, headers and models must equal the commit's. The
# frozen baseline (runs/20261223T080821Z-i105-baseline) and G3 run 2's instrument
# (20261224T041535Z-g3-memory, tools 71d1dc0) are read, sha256-checked against their logs, and
# never written. Stages, in order; each writes its summary atomically and a marker
# stages/<stage>.done with the summary's sha256:
#   setup     verify the frozen artifacts; tools; the candidate's source build (B) and wheel venv
#             (pycand, the 0.4.0 venv's other packages pinned); the candidate with the frozen
#             instruments (BF); the wheel-linked native builds; gap_bench; the G3 arms
#   digests   the extended instruments' existing cases against the frozen ones on the candidate
#   q0        tests/test_batch_kernels.py, tests/test_rollout_contract.py and make_pool's example
#             from the wheel, and ctest on B, each twice and compared with cmp (gated)
#   q1        the mode switch, from q0's reports (gated)
#   q2        bench/pygap/sweep.py: 23 series x 5 T x 2 sides + 12 control processes, Q2_PAIRS pairs
#   q3a_g1    G1: frozen native A against BF, 28 units, 40 pairs
#   q3a_g2    G2: NA PA NB PB, 12 units, 40 pairs
#   q3a_g3    G3 amended: arms A, A2, B, B15, B05, 12 units x 2 workers x 5 repeats, diagnosis
#   q3a_eval  G1-G3 by bench/rollout_gates.py evaluate (G3's alloc from q0's first ctest)
#   q3b       trace against no trace, B's rollout_bench, 40 units, 10 pairs
#   q3c       standalone loop (A) against the kernel (B), 20 units, 10 pairs
#   q3d       Python against native against ImpedancePool's, 20 units + 2 references, 10 pairs
#   q4        memory per worker of the 10 modes and ImpedancePool, 2 worker counts, 5 repeats
# Each stage's process count is asserted exactly. A failed Q0 or Q1 gate stops the job before any
# timing (EXIT=2); any other failed gate is a result. An operational failure writes
# stages/<stage>.failed (the message and the log's tail) and ends EXIT=1; the stage's directory is
# kept, moved aside to <stage>.attempt<k> on resume, and only verified complete stages are skipped.
# Progress: one line per pair or section; stall threshold 20 minutes on the log. Completion
# marker: EXIT= at the log's end (0 done; 1 operational failure; 2 stopped at Q0/Q1). Outputs:
# runs/<TS>-qualify-100/, results in its release_0_5_q100.json (results/release_0_5_q100.json).
set -uo pipefail
C=$1 WHL=$2 TS=$3 SMOKE=${SMOKE:-0} RESUME=${RESUME:-0} ONLY=${ONLY:-} FITONLY=${Q2_FIT_ONLY:-0}
# make_pool's example (#165), run by Q0:
EXAMPLE=examples/make_pool_branching.py
BTS=20261223T080821Z G3TS=20261224T041535Z G3T=71d1dc0
if [ "$SMOKE" = 1 ]; then NP2=1 NP3A=1 NP3=1 NK=1 ND=2 RUNS=1; else NP2=${Q2_PAIRS:-5} NP3A=40 NP3=10 NK=5 ND=40 RUNS=2; fi
export PATH=$HOME/.local/bin:$PATH
M=$HOME/code/mj_franka R=$M/runs O=$M/runs/$TS-qualify-100 E=$M/.cache/eigen-3.4.0
BO=$R/$BTS-i105-baseline BLOG=$R/$BTS-i105-baseline.log G3LOG=$R/$G3TS-g3-memory.log
RO=$M/reference/out/siddh S=$O/setup
if [ "$RESUME" = 1 ]; then
  [ -d "$O" ] || { echo "$O does not exist; nothing to resume"; exit 1; }
  k=1; while [ -e $R/$TS-qualify-100-resume$k.log ]; do k=$((k + 1)); done
  LOG=$R/$TS-qualify-100-resume$k.log
else
  [ -e "$O" ] && { echo "$O exists; runs are never overwritten"; exit 1; }
  mkdir -p "$O/stages"; LOG=$R/$TS-qualify-100.log
fi
T0=$(date +%s) CUR=none
stage() { echo "== $(date -u +%T) +$(( $(date +%s) - T0 )) s $*; load $(cut -d' ' -f1-3 /proc/loadavg)"; }
collect() {
  local f=$O/stages.json
  { echo "{"; local first=1
    for s in setup digests q0 q1 q2 q3a_g1 q3a_g2 q3a_g3 q3a_eval q3b q3c q3d q4; do
      local st=absent sum="" sha=""
      [ -e $O/stages/$s.status ] && st=$(cat $O/stages/$s.status)
      [ -e $O/stages/$s.done ] && read -r sha sum < $O/stages/$s.done
      [ $first = 1 ] || echo ","; first=0
      printf '"%s": {"status": "%s", "complete": %s, "summary": "%s", "sha256": "%s"}' \
        "$s" "$st" "$([ "$st" = complete ] && echo true || echo false)" "$sum" "$sha"
    done; echo; echo "}"; } > $f.tmp && mv $f.tmp $f
  [ -x $S/tools/bin/python ] && $S/tools/bin/python -I $WB/bench/q100_gates.py collect \
    $O/release_0_5_q100.json $f > /dev/null && echo "results: $O/release_0_5_q100.json, complete $(
    $S/tools/bin/python -I -c 'import json,sys;print(json.load(open(sys.argv[1]))["complete"])' \
    $O/release_0_5_q100.json)"
}
die() {
  echo "FAILED: $*"
  local n=start; [ "$CUR" != none ] && { n=$CUR; echo failed > $O/stages/$n.status; }
  { date -u +%FT%TZ; echo "FAILED: $*"; tail -40 "$LOG"; } > $O/stages/$n.failed
  echo "failure artifact: $O/stages/$n.failed; $O/$n is kept"
  collect; echo EXIT=1; exit 1
}
begin() {  # begin <stage>: 1 if already complete and verified, else start it (0)
  CUR=$1
  if [ -n "$ONLY" ] && ! grep -qw -- "$1" <<< "$ONLY"; then
    echo "not run" > $O/stages/$1.status; stage "not run $1: ONLY=$ONLY"; CUR=none; return 1
  fi
  if [ -e $O/stages/$1.done ]; then
    local h f; read -r h f < $O/stages/$1.done
    [ "$(sha256sum "$f" | cut -d' ' -f1)" = "$h" ] || die "$1's summary $f changed after it completed"
    stage "skip $1: complete, $h $f"; CUR=none; return 1
  fi
  if [ -e $O/$1 ]; then
    local k=1; while [ -e $O/$1.attempt$k ]; do k=$((k + 1)); done
    mv $O/$1 $O/$1.attempt$k; echo "incomplete $O/$1 kept as $O/$1.attempt$k"
    [ -e $O/stages/$1.failed ] && mv $O/stages/$1.failed $O/stages/$1.attempt$k.failed
  fi
  echo incomplete > $O/stages/$1.status; mkdir -p $O/$1
  stage "begin $1"; return 0
}
count() { find "$1" -name '*.json' ! -name 'summary.json' ! -name '*.tmp' ! -path '*/build-*' | wc -l | tr -d ' '; }
finish() {  # finish <stage> <summary> <process outputs found> <expected>
  [ -s "$2" ] || die "$1: no summary $2"
  [ "$3" = "$4" ] || die "$1: $3 process outputs, expected exactly $4"
  local h; h=$(sha256sum "$2" | cut -d' ' -f1)
  echo "$h $2" > $O/stages/$1.done.tmp && mv $O/stages/$1.done.tmp $O/stages/$1.done
  echo complete > $O/stages/$1.status
  stage "complete $1: $3 of $4 process outputs; summary $h $2"; CUR=none; collect
}
{
  stage "start: candidate $C, wheel $WHL, TS $TS, smoke $SMOKE, resume $RESUME, only ${ONLY:-all}, Q2 pairs $NP2, Q2 fit horizons only $FITONLY, host $(hostname)"
  date -u +%FT%TZ; sha256sum "$0" "$WHL"
  # MuJoCo for the builds (MJF_PYTHON_EXECUTABLE): 3.14.0, the engine of the 0.5 records this job
  # reproduces (not the repository's 4.2.0 pin), with the numpy and Python of mj_assembly's
  # environment, which those records' builds took it from (2.5.3, 3.14). The records' wheel venvs
  # had numpy 2.5.5 (runs/20261223T080821Z-i105-baseline/py040-freeze.txt).
  [ -x $O/mujoco-py/bin/python ] || { uv venv -q --python 3.14 --python-preference only-managed \
    $O/mujoco-py && VIRTUAL_ENV=$O/mujoco-py uv pip install -q mujoco==3.14.0 numpy==2.5.3; } \
    || die "mujoco venv"
  MJPY=$O/mujoco-py/bin/python
  echo "c++ $(c++ --version | head -1); uv $(uv --version); kernel $(uname -r); glibc $(ldd --version | head -1)"
  $MJPY -c 'import mujoco,numpy;print("mujoco",mujoco.__version__,"numpy",numpy.__version__)'
  lscpu | grep -E "Model name|^CPU\(s\)|Thread"; free -g | head -2; tmux ls

  stage "candidate $C and the frozen artifacts"
  WB=$HOME/code/mj_franka-wt-${C:0:7}-q100
  [ -d $WB ] || git -C $M worktree add -q --detach $WB $C || die "worktree $C"
  [ "$(git -C $WB rev-parse HEAD)" = "$(git -C $M rev-parse $C)" ] || die "$WB is not at $C"
  [ "$(git -C $WB status --porcelain | wc -l)" = 0 ] || die "$WB is dirty"
  echo "candidate tree clean: $WB at $(git -C $WB rev-parse HEAD)"
  cmp "$0" $WB/bench/siddh-qualify-100.sh || die "this script is not $C's"
  [ -e $WB/$EXAMPLE ] || die "$EXAMPLE is not in $C"
  grep -q '^EXIT=0$' $BLOG || die "the baseline log does not end EXIT=0"
  WA=$(sed -n 's/.*exec .* -I \(.*\)\/bench\/py_rollout_bench.py.*/\1/p' $BLOG)
  BC=$(sed -n '1s/.*start: commit \([0-9a-f]*\),.*/\1/p' $BLOG)
  [ -n "$WA" ] && [ -n "$BC" ] || die "cannot read the baseline worktree or commit from $BLOG"
  [ "$(git -C $WA rev-parse HEAD)" = "$BC" ] || die "$WA is not at the baseline's $BC"
  [ "$(git -C $WA status --porcelain | wc -l)" = 0 ] || die "$WA is dirty"
  NA=$BO/build-$(basename $WA)/tests/rollout_bench NWA=$BO/build-wheel/rollout_bench PA=$BO/py040.sh
  for f in $NA $NWA $WA/bench/rollout_bench.cpp $WA/bench/py_rollout_bench.py \
      $WA/bench/rollout_compare.py; do
    h=$(sha256sum $f | cut -d' ' -f1)
    grep -q "^$h  $f$" $BLOG || die "$f does not match the sha256 the baseline logged"
    echo "verified $h  $f"
  done
  cmp $WA/bench/rollout_compare.py $WB/bench/rollout_compare.py || die "rollout_compare.py differs"
  grep -q '^EXIT=0$' $G3LOG || die "G3 run 2's log does not end EXIT=0"
  mkdir -p $O/frozen
  for f in bench/rollout_memory.cpp bench/rollout_memory_eval.py; do
    b=$O/frozen/${f#bench/}
    git -C $M show $G3T:$f > $b.tmp && mv $b.tmp $b
    h=$(sha256sum $b | cut -d' ' -f1)
    grep -q "^$h  .*-g3tools/$f$" $G3LOG || die "$G3T:$f does not match the sha256 G3 run 2 logged"
    echo "verified $h  $G3T:$f (G3 run 2)"
  done
  git -C $M show $G3T:tests/CMakeLists.txt \
    | sed -n '/^# #105.s amended G3 instrument/,/^mjf_link_mujoco(rollout_memory)/p' > $O/frozen/g3-cmake.txt
  [ -s $O/frozen/g3-cmake.txt ] || die "no rollout_memory target at $G3T"
  VIRTUAL_ENV=$BO/py040 uv pip freeze > $O/frozen/py040-freeze-now.txt
  cmp $BO/py040-freeze.txt $O/frozen/py040-freeze-now.txt || die "the 0.4.0 venv changed since the baseline"
  sha256sum $WB/bench/rollout_gates.py $WB/results/release_0_5_baseline.json $WB/bench/q100_gates.py \
    $WB/bench/pygap/sweep.py
  MD=$WA/python/mj_franka/models MX=$WB/python/mj_franka/models
  diff -r $MD $MX > /dev/null && echo "models: the candidate's equal the baseline's" \
    || echo "models: the candidate's differ from the baseline's (candidate stages use $MX)"
  CMAKE=$S/tools/bin/cmake CTEST=$S/tools/bin/ctest PY="$S/tools/bin/python -I" PYC=$S/pycand/bin/python
  B=$S/build BF=$S/build-frozen WF=$HOME/code/mj_franka-wt-${C:0:7}-q100-frozen
  NB=$BF/tests/rollout_bench NWB=$S/build-wheel-frozen/rollout_bench PB=$S/pycand-frozen.sh
  NX=$B/tests/rollout_bench NWX=$S/build-wheel/rollout_bench PX=$S/pycand.sh
  GN=$S/build-gap/gap_bench GP=$S/gap.sh MEMX=$B/tests/rollout_memory
  export PATH=$S/tools/bin:$PATH
  cmake_build() {  # cmake_build <source> <build> <log> [targets...]
    local src=$1 dir=$2 log=$3; shift 3
    $CMAKE -S $src -B $dir -G Ninja -DCMAKE_BUILD_TYPE=Release \
      -DMJF_PYTHON_EXECUTABLE=$MJPY -DEIGEN3_INCLUDE_DIR=$E -DMJF_SCENE_DIR=$RO/scene \
      -DMJF_REFERENCE_DATA=$src/reference/data/siddh > $log 2>&1 \
      && $CMAKE --build $dir ${1:+--target "$@"} >> $log 2>&1 || { tail -30 $log; die "build $dir"; }
    echo "built $dir: warnings $(grep -c warning: $log)"
  }
  worktree() {  # worktree <name> <commit>: WTR, a detached worktree with the frozen G3 instrument
    WTR=$HOME/code/mj_franka-wt-${2:0:7}-q100-$1
    [ -d $WTR ] || git -C $M worktree add -q --detach $WTR $2 || die "worktree $1"
    [ "$(git -C $WTR rev-parse HEAD)" = "$(git -C $M rev-parse $2)" ] || die "$WTR is not at $2"
    cp $O/frozen/rollout_memory.cpp $WTR/bench/
    grep -q '^add_executable(rollout_memory' $WTR/tests/CMakeLists.txt \
      || cat $O/frozen/g3-cmake.txt >> $WTR/tests/CMakeLists.txt
  }

  if begin setup; then
    uv venv -q --python 3.12 --python-preference only-managed $S/tools \
      && VIRTUAL_ENV=$S/tools uv pip install -q cmake==4.5.1 ninja || die tools
    stage "build $WB (B)"; cmake_build $WB $B $S/build.log
    stage "the candidate with the frozen instruments ($WF, BF)"
    worktree frozen $C; [ "$WTR" = "$WF" ] || die "$WTR is not $WF"
    cp $WA/bench/rollout_bench.cpp $WF/bench/
    echo "BF's diff (the frozen instruments only):"; git -C $WF status --porcelain; git -C $WF diff --stat
    cmp $WA/bench/rollout_bench.cpp $WF/bench/rollout_bench.cpp || die "rollout_bench.cpp differs"
    cmake_build $WF $BF $S/build-frozen.log rollout_bench rollout_memory
    stage "candidate wheel venv, the 0.4.0 venv's other packages pinned"
    grep -v '^mj-franka==' $BO/py040-freeze.txt > $S/pins.txt
    uv venv -q --python 3.12 --python-preference only-managed $S/pycand \
      && VIRTUAL_ENV=$S/pycand uv pip install -q "$WHL" -c $S/pins.txt || die "candidate venv"
    VIRTUAL_ENV=$S/pycand uv pip freeze > $S/pycand-freeze.txt
    diff $BO/py040-freeze.txt $S/pycand-freeze.txt
    [ "$(diff $BO/py040-freeze.txt $S/pycand-freeze.txt | grep -c '^[<>]')" = 2 ] \
      || die "the venvs differ in more than mj-franka"
    $PYC -I - "$WHL" $WB <<'EOF' || die "the wheel is not $C's"
import sys, zipfile
from pathlib import Path
whl, src = zipfile.ZipFile(sys.argv[1]), Path(sys.argv[2])
checked, differ = 0, []
for n in whl.namelist():
    if not n.startswith("mj_franka/") or n.endswith("/"):  # a directory entry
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
    $PYC -I -c 'import mj_franka,mujoco,numpy;print("candidate wheel",mj_franka.__file__,"make_pool",hasattr(mj_franka,"make_pool"),"mujoco",mujoco.__version__,"numpy",numpy.__version__)'
    CD="$($PYC -I -c 'import mj_franka; print(mj_franka.get_cmake_dir())')"
    sha256sum "$($PYC -I -c 'import mj_franka; print(mj_franka.get_library())')"
    for x in frozen:$WA new:$WB; do
      IFS=: read -r k w <<< "$x"; d=$S/build-wheel; [ $k = frozen ] && d=$S/build-wheel-frozen
      $CMAKE -S $w/bench/wheel -B $d -G Ninja -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_PREFIX_PATH="$CD" -DEIGEN3_INCLUDE_DIR=$E > $d.log 2>&1 \
        && $CMAKE --build $d --target rollout_bench >> $d.log 2>&1 || { tail -30 $d.log; die "wheel build $k"; }
    done
    $CMAKE -S $WB/bench/pygap -B $S/build-gap -G Ninja -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_PREFIX_PATH="$CD" -DEIGEN3_INCLUDE_DIR=$E > $S/build-gap.log 2>&1 \
      && $CMAKE --build $S/build-gap >> $S/build-gap.log 2>&1 || { tail -30 $S/build-gap.log; die "gap_bench build"; }
    # tests/test_batch_kernels.py's application stops (#101): examples/downstream's
    # terminate_example module, built against the wheel with the candidate venv's Python.
    $CMAKE -S $WB/examples/downstream -B $S/build-terminate -G Ninja -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_PREFIX_PATH="$CD" -DEIGEN3_INCLUDE_DIR=$E -DMJF_PYTHON_EXECUTABLE=$S/pycand/bin/python \
      > $S/build-terminate.log 2>&1 && $CMAKE --build $S/build-terminate --target terminate_example \
      >> $S/build-terminate.log 2>&1 || { tail -30 $S/build-terminate.log; die "terminate_example build"; }
    printf '#!/bin/sh\nexec %s -I %s/bench/py_rollout_bench.py "$@"\n' $PYC $WA > $PB
    printf '#!/bin/sh\nexec %s -I %s/bench/py_rollout_bench.py "$@"\n' $PYC $WB > $PX
    printf '#!/bin/sh\nexec %s -I %s/bench/pygap/gap_bench.py "$@"\n' $PYC $WB > $GP
    printf '#!/bin/sh\nc=$1; shift; exec %s "$c-trace" "$@"\n' $NX > $S/trace.sh
    printf '#!/bin/sh\n%sc=$1; shift; exec %s "$c-loop" "$@"\n' \
      "$([ "$SMOKE" = 1 ] && echo "[ -e $S/killed ] || { touch $S/killed; echo 'smoke: killing this process'; kill -KILL \$\$; }; ")" \
      $NX > $S/loop.sh
    chmod +x $PB $PX $GP $S/trace.sh $S/loop.sh; head -n 20 $PB $PX $GP $S/trace.sh $S/loop.sh
    stage "the G3 arms: A and A2 (baseline $BC), B15 and B05 (candidate), the frozen instrument"
    worktree g3A $BC; cmake_build $WTR $S/build-A $S/build-A.log rollout_memory
    cmake_build $WTR $S/build-A2 $S/build-A2.log rollout_memory
    git -C $WTR status --porcelain
    for x in $NA $NWA $NB $NWB $NX $NWX $GN $MEMX $BF/tests/rollout_memory \
        $S/build-A/tests/rollout_memory $S/build-A2/tests/rollout_memory; do
      sha256sum $x; ldd $x | grep -E "mujoco|mj_franka"
    done | tee $S/binaries.txt
    finish setup $S/binaries.txt 0 0
  fi

  NATIVE="" PYU=""
  for r in panda fr3; do for w in 1 16; do
    for c in pool-free pool-contact impedance-free impedance-contact impedance-free-trace impedance-contact-trace; do
      NATIVE="$NATIVE $c:$r:$w"; [ $r = panda ] && PYU="$PYU $c:$r:$w"
    done
  done; done
  CAP="capture-joint:panda:1 restore-joint:panda:1 capture-torque:panda:1 restore-torque:panda:1"
  MODES="torque joint_impedance joint_position joint_velocity joint_cartesian pose twist pose_cartesian joint_law pose_law"
  [ "$(wc -w <<< "$NATIVE $CAP")" = 28 ] && [ "$(wc -w <<< "$PYU")" = 12 ] \
    && [ "$(wc -w <<< "$MODES")" = 10 ] || die "unit lists"

  if begin digests; then
    for u in $NATIVE $CAP; do
      IFS=: read -r c r w <<< "$u"
      for x in frozen:$NB new:$NX; do
        IFS=: read -r k l <<< "$x"
        $l $c $MD/$r/$r.xml $r $w 1 0 > $O/digests/$u-native-$k.json 2> $O/digests/$u-native-$k.err \
          || die "digest $u $k"
      done
    done
    for u in $PYU; do
      IFS=: read -r c r w <<< "$u"
      for x in frozen:$PB new:$PX; do
        IFS=: read -r k l <<< "$x"
        $l $c $MD/$r/$r.xml $r $w 1 0 > $O/digests/$u-python-$k.json 2> $O/digests/$u-python-$k.err \
          || die "digest $u $k"
      done
    done
    $PY - $O/digests <<'EOF' || die "the extended instruments' existing cases changed"
import json, sys
from pathlib import Path
d = Path(sys.argv[1])
res = {}
for f in sorted(d.glob("*-frozen.json")):
    a, b = json.loads(f.read_text()), json.loads(f.with_name(f.name.replace("-frozen", "-new")).read_text())
    res[f.name[:-len("-frozen.json")]] = {"frozen": a["output_fnv1a"], "new": b["output_fnv1a"],
                                         "equal": a["output_fnv1a"] == b["output_fnv1a"]}
ok = all(v["equal"] for v in res.values())
(d / "summary.json.tmp").write_text(json.dumps({"units": res, "all_equal": ok}, indent=1) + "\n")
(d / "summary.json.tmp").rename(d / "summary.json")
print(f"existing cases: {sum(v['equal'] for v in res.values())} of {len(res)} digests equal")
sys.exit(0 if ok else 1)
EOF
    finish digests $O/digests/summary.json "$(count $O/digests)" $(( (28 + 12) * 2 ))
  fi

  if begin q0; then
    Q=$O/q0
    for k in $(seq 1 $RUNS); do
      stage "q0 run $k of $RUNS: tests/test_batch_kernels.py"
      (cd $Q && $PYC -I $WB/tests/test_batch_kernels.py $Q/batch-kernels-$k.json \
        --terminate-module $S/build-terminate > $Q/batch-kernels-$k.txt 2>&1)
      echo $? > $Q/batch-kernels-$k.exit; tail -1 $Q/batch-kernels-$k.txt
      stage "q0 run $k of $RUNS: tests/test_rollout_contract.py"
      (cd $Q && $PYC -I $WB/tests/test_rollout_contract.py $Q/contract-$k.json > $Q/contract-$k.txt 2>&1)
      echo $? > $Q/contract-$k.exit; tail -1 $Q/contract-$k.txt
      stage "q0 run $k of $RUNS: $EXAMPLE"
      (cd $Q && $PYC -I $WB/$EXAMPLE $Q/make-pool-$k.json > $Q/make-pool-$k.txt 2>&1)
      echo $? > $Q/make-pool-$k.exit; tail -1 $Q/make-pool-$k.txt
      stage "q0 run $k of $RUNS: ctest on $B"
      rm -f $B/tests/batch_kernels.json $B/tests/branching.json $B/tests/hardware.json
      (cd $B && $CTEST --output-on-failure -V) > $Q/ctest-$k.log 2>&1
      echo $? > $Q/ctest-$k.exit; grep -E "tests passed|FAIL|Test +#" $Q/ctest-$k.log
      mkdir -p $Q/ctest-$k
      for f in batch_kernels branching hardware; do
        cp $B/tests/$f.json $Q/ctest-$k/$f.json || echo "no $f.json from ctest run $k"
      done
    done
    NAMES="batch-kernels contract make-pool ctest"
    if [ $RUNS = 2 ]; then
      for n in batch-kernels contract make-pool; do cmp $Q/$n-1.json $Q/$n-2.json; echo $? > $Q/$n.cmp; done
      c=0; for f in batch_kernels branching hardware; do cmp $Q/ctest-1/$f.json $Q/ctest-2/$f.json || c=1; done
      echo $c > $Q/ctest.cmp
    fi
    $PY $WB/bench/q100_gates.py q0 $Q/summary.json $Q $RUNS $NAMES || die "q0 summary"
    finish q0 $Q/summary.json "$(count $Q)" $(( RUNS * 6 ))
  fi
  Q0PASS=$($PY -c 'import json,sys;print(json.load(open(sys.argv[1]))["pass"])' $O/q0/summary.json)

  if begin q1; then
    $PY $WB/bench/q100_gates.py q1 $O/q1/summary.json $O/q0/batch-kernels-1.json \
      $O/q0/ctest-1/batch_kernels.json || die "q1 summary"
    finish q1 $O/q1/summary.json 0 0
  fi
  Q1PASS=$($PY -c 'import json,sys;print(json.load(open(sys.argv[1]))["pass"])' $O/q1/summary.json)
  if [ "$Q1PASS" != True ] || { [ "$Q0PASS" != True ] && [ "$SMOKE" != 1 ]; }; then
    stage "stopped: Q0 pass $Q0PASS, Q1 pass $Q1PASS; no timing runs on a candidate that fails them"
    collect; echo EXIT=2; exit 2
  fi

  if begin q2; then
    P="" TS1="10 100 1000 2000 4000" TSP="1 10 100 200 400" NT=5
    [ "$FITONLY" = 1 ] && TS1="1000 2000 4000" TSP="100 200 400" NT=3
    for s in impedance impedance-trace $(for m in $MODES; do echo $m $m-trace; done); do
      for t in $TS1; do P="$P $s:free:64:$t:16"; done
    done
    for t in $TSP; do P="$P pool:free:64:$t:16"; done
    for s in torque-f32 torque-f32-trace pose-f32 pose-f32-trace; do
      for t in 1000 2000 4000; do P="$P $s:free:64:$t:16:B"; done
    done
    [ "$(wc -w <<< "$P")" = $((23 * NT + 12)) ] || die "q2 points"
    rmdir $O/q2
    $PYC -I $WB/bench/pygap/sweep.py $O/q2 $NP2 0-15 $MX/panda/panda.xml panda A=$GN B=$GP $P || die q2
    finish q2 $O/q2/summary.json "$(count $O/q2)" $(( NP2 * (23 * NT * 2 + 12) ))
  fi

  if begin q3a_g1; then
    rmdir $O/q3a_g1
    $PY $WA/bench/rollout_compare.py $O/q3a_g1 $NP3A 0-15 $MD A=$NA B=$NB $NATIVE $CAP || die G1
    finish q3a_g1 $O/q3a_g1/summary.json "$(count $O/q3a_g1)" $(( NP3A * 28 * 2 ))
  fi
  if begin q3a_g2; then
    rmdir $O/q3a_g2
    $PY $WB/bench/rollout_gates.py python $O/q3a_g2 $NP3A 0-15 $MD NA=$NWA PA=$PA NB=$NWB PB=$PB \
      $PYU || die G2
    finish q3a_g2 $O/q3a_g2/summary.json "$(count $O/q3a_g2)" $(( NP3A * 12 * 4 ))
  fi

  if begin q3a_g3; then
    G=$O/q3a_g3
    measure() {  # measure <arm> <binary>
      for r in panda fr3; do
        for c in pool-free pool-contact impedance-free impedance-contact impedance-free-trace impedance-contact-trace; do
          for w in 1 16; do
            local d=$G/m/$1/$c:$r:$w; mkdir -p $d
            for k in $(seq 1 $NK); do
              taskset -c 0-15 $2 $c $MD/$r/$r.xml $r $w 10 > $d/$k.json 2> $d/$k.err || die "$1 $c:$r:$w"
            done
          done
          echo "$1 $c:$r: retained at 1 and 16: $(for w in 1 16; do $PY -c "
import json,sys; js=[json.load(open(f)) for f in sys.argv[1:]]
print(sorted({sum(j['phases'][k]['live_change_bytes'] for k in ('build','first','steady')) for j in js}), end=' ')" $G/m/$1/$c:$r:$w/*.json; done)"
        done
      done
    }
    stage "q3a_g3: measure B (the candidate)"; measure B $BF/tests/rollout_memory
    N=$($PY -c "
import json,glob,statistics as s
def R(u,w): return s.median(sum(json.load(open(f))['phases'][k]['live_change_bytes'] for k in ('build','first','steady')) for f in glob.glob('$G/m/B/'+u+':'+str(w)+'/*.json'))
us=sorted({p.split('/')[-1].rsplit(':',1)[0] for p in glob.glob('$G/m/B/*')})
pw=[(R(u,16)-R(u,1))/15 for u in us]
print(int(0.15*max(pw))+1, int(0.05*min(pw)), max(pw), min(pw))")
    read -r N15 N05 PWMAX PWMIN <<< "$N"
    echo "B's memory per worker: largest $PWMAX, smallest $PWMIN; N15 $N15, N05 $N05 bytes"
    for x in B15:$N15 B05:$N05; do
      IFS=: read -r arm n <<< "$x"
      worktree g3$arm-$TS $C; W=$WTR
      git -C $W checkout -q -- src/pool.cpp
      sed -i 's|^  if (!data) throw std::runtime_error("mj_makeData failed");$|&\n  { char *g3 = new char['$n']();  // G3 control: a deliberate per-worker regression, kept\n    __asm__ __volatile__("" : : "r"(g3) : "memory"); }|' \
        $W/src/pool.cpp
      grep -q "new char\[$n\]()" $W/src/pool.cpp || die "the $arm patch did not apply"
      stage "build $arm from $W"; git -C $W status --porcelain; git -C $W diff
      cmake_build $W $G/build-$arm $G/build-$arm.log rollout_memory
      sha256sum $G/build-$arm/tests/rollout_memory
    done
    for x in A:$S/build-A A2:$S/build-A2 B15:$G/build-B15 B05:$G/build-B05; do
      IFS=: read -r a d <<< "$x"; stage "q3a_g3: measure $a"; measure $a $d/tests/rollout_memory
    done
    stage "q3a_g3: diagnosis, frozen rollout_bench pool-free:fr3, $ND processes at 1 and 16, default and MALLOC_ARENA_MAX=1"
    for env in default arena1; do
      for w in 1 16; do
        d=$G/diag/$env/$w; mkdir -p $d
        for k in $(seq 1 $ND); do
          if [ $env = arena1 ]; then
            MALLOC_ARENA_MAX=1 taskset -c 0-15 $NA pool-free $MD/fr3/fr3.xml fr3 $w 10 3 > $d/$k.json 2> $d/$k.err
          else
            taskset -c 0-15 $NA pool-free $MD/fr3/fr3.xml fr3 $w 10 3 > $d/$k.json 2> $d/$k.err
          fi || die "diagnosis $env $w"
        done
      done
    done
    $PY $O/frozen/rollout_memory_eval.py $G $G/summary.json || die "G3 evaluate"
    finish q3a_g3 $G/summary.json "$(count $G)" $(( 5 * 12 * 2 * NK + 4 * ND ))
  fi

  if begin q3a_eval; then
    $PY $WB/bench/rollout_gates.py evaluate $O/q3a_eval/summary.json $O/q3a_g1 $O/q3a_g2 \
      $O/q0/ctest-1.log $WB/results/release_0_5_baseline.json || die "G1-G3 evaluate"
    finish q3a_eval $O/q3a_eval/summary.json 0 0
  fi

  Q3B="" Q3C=""
  for m in $MODES; do
    for s in free contact; do for w in 1 16; do Q3B="$Q3B $m-$s:panda:$w"; done; done
    for r in panda fr3; do Q3C="$Q3C $m-contact:$r:1"; done
  done
  [ "$(wc -w <<< "$Q3B")" = 40 ] && [ "$(wc -w <<< "$Q3C")" = 20 ] || die "q3 unit lists"
  if begin q3b; then
    rmdir $O/q3b
    $PY $WB/bench/rollout_compare.py $O/q3b $NP3 0-15 $MX A=$NX B=$S/trace.sh $Q3B || die Q3b
    finish q3b $O/q3b/summary.json "$(count $O/q3b)" $(( NP3 * 40 * 2 ))
  fi
  if begin q3c; then
    rmdir $O/q3c
    $PY $WB/bench/rollout_compare.py $O/q3c $NP3 0-15 $MX A=$S/loop.sh B=$NX $Q3C || die Q3c
    finish q3c $O/q3c/summary.json "$(count $O/q3c)" $(( NP3 * 20 * 2 ))
  fi
  if begin q3d; then
    rmdir $O/q3d
    $PY $WB/bench/q100_gates.py q3d $O/q3d $NP3 0-15 $MX panda NA=$NWX PA=$PX NB=$NWX PB=$PX 1,16 \
      $MODES || die Q3d
    finish q3d $O/q3d/summary.json "$(count $O/q3d)" $(( NP3 * 22 * 2 ))
  fi

  if begin q4; then
    for c in impedance $MODES; do
      for w in 1 16; do
        d=$O/q4/m/$c-contact:$w; mkdir -p $d
        for k in $(seq 1 $NK); do
          taskset -c 0-15 $MEMX $c-contact $MX/panda/panda.xml panda $w 10 > $d/$k.json 2> $d/$k.err \
            || die "q4 $c-contact:$w"
        done
      done
      echo "q4 $c-contact: $(( 2 * NK )) processes"
    done
    $PY $WB/bench/q100_gates.py q4 $O/q4/summary.json $O/q4/m $MODES || die "q4 summary"
    finish q4 $O/q4/summary.json "$(count $O/q4)" $(( 11 * 2 * NK ))
  fi

  stage "done"; collect; sha256sum $O/release_0_5_q100.json $O/stages.json
  echo EXIT=0
} >> "$LOG" 2>&1
