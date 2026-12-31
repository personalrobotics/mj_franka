#!/usr/bin/env bash
# #105's G3 amended (bench/RELEASE_0_5.md): memory per worker in bytes, its controls, and the
# diagnosis of the original measurement's variance, on siddh, for a tmux session:
#
#   cp bench/siddh-g3-memory.sh runs/<TS>-g3-memory.sh
#   bash runs/<TS>-g3-memory.sh <tools commit> <TS>
#
# <tools commit> holds this script, bench/rollout_memory.cpp, bench/rollout_memory_eval.py and
# tests/CMakeLists.txt's rollout_memory target. The frozen baseline run gives the 0.4.0 commit and
# its frozen rollout_bench build, sha256-verified against its log, and is never written. Arms,
# each a fresh detached worktree with the instrument copied in and a Release build with the
# baseline's flags:
#   A, A2   the 0.4.0 commit, built twice in two build directories (the identical-build control)
#   B       #151 (db830e4)
#   B15 B05 #151 with each Pool::Worker retaining N extra bytes, N = 15% of B's largest and 5% of
#           B's smallest memory per worker (sed, logged, never committed)
# Stages, stopping at the first operational failure: verify and build; B measured; the controls
# built; every arm measured (12 units x 1 and 16 workers x 5 processes, CPUs 0-15); the diagnosis
# (frozen rollout_bench pool-free:fr3 at 1 and 16, 40 processes, default and MALLOC_ARENA_MAX=1);
# evaluated into g3_memory.json.
# Progress: one line per arm and unit; stall threshold 20 minutes on the log. Completion marker:
# EXIT= at the log's end (0 done, whatever the gate says; 1 an operational failure). Outputs:
# runs/<TS>-g3-memory/.
set -uo pipefail
T=$1 TS=$2 NK=${REPEATS:-5} ND=${DIAG:-40}  # REPEATS=1 DIAG=2 for a smoke run
BTS=20261223T080821Z B=db830e4
export PATH=$HOME/.local/bin:$PATH
M=$HOME/code/mj_franka R=$M/runs O=$M/runs/$TS-g3-memory E=$M/.cache/eigen-3.4.0
BO=$R/$BTS-i105-baseline BLOG=$R/$BTS-i105-baseline.log RO=$M/reference/out/siddh
LOG=$R/$TS-g3-memory.log
[ -e "$O" ] && { echo "$O exists; runs are never overwritten"; exit 1; }
mkdir -p "$O"
stage() { echo "== $(date -u +%T) $*; load $(cut -d' ' -f1-3 /proc/loadavg)"; }
die() { echo "FAILED: $*"; echo EXIT=1; exit 1; }
{
  stage "start: tools $T, B $B, baseline run $BTS, repeats $NK, diagnosis $ND, host $(hostname)"
  date -u +%FT%TZ; sha256sum "$0"
  # MuJoCo for the builds (MJF_PYTHON_EXECUTABLE): 3.14.0, the engine of the 0.5 records this job
  # reproduces (not the repository's 4.2.0 pin), with the numpy and Python of mj_assembly's
  # environment, which those records' builds took it from (2.5.3, 3.14).
  [ -x $O/mujoco-py/bin/python ] || { uv venv -q --python 3.14 --python-preference only-managed \
    $O/mujoco-py && VIRTUAL_ENV=$O/mujoco-py uv pip install -q mujoco==3.14.0 numpy==2.5.3; } \
    || die "mujoco venv"
  MJPY=$O/mujoco-py/bin/python
  echo "c++ $(c++ --version | head -1); uv $(uv --version); kernel $(uname -r); glibc $(ldd --version | head -1)"
  lscpu | grep -E "Model name|^CPU\(s\)"; free -g | head -2; tmux ls

  stage "frozen baseline: $BO"
  grep -q '^EXIT=0$' $BLOG || die "the baseline log does not end EXIT=0"
  WA=$(sed -n 's/.*exec .* -I \(.*\)\/bench\/py_rollout_bench.py.*/\1/p' $BLOG)
  BC=$(sed -n '1s/.*start: commit \([0-9a-f]*\),.*/\1/p' $BLOG)
  NA=$BO/build-$(basename $WA)/tests/rollout_bench
  for f in $NA $WA/bench/rollout_bench.cpp; do
    h=$(sha256sum $f | cut -d' ' -f1)
    grep -q "^$h  $f$" $BLOG || die "$f does not match the sha256 the baseline logged"
    echo "verified $h  $f"
  done
  WT=$HOME/code/mj_franka-wt-${T:0:7}-g3tools
  [ -d $WT ] || git -C $M worktree add -q --detach $WT $T || die "worktree $T"
  [ "$(git -C $WT rev-parse HEAD)" = "$(git -C $M rev-parse $T)" ] || die "$WT is not at $T"
  [ "$(git -C $WT status --porcelain | wc -l)" = 0 ] || die "$WT is dirty"
  cmp "$0" $WT/bench/siddh-g3-memory.sh || die "this script is not $T's"
  sha256sum $WT/bench/rollout_memory.cpp $WT/bench/rollout_memory_eval.py

  uv venv -q --python 3.12 --python-preference only-managed $O/tools \
    && VIRTUAL_ENV=$O/tools uv pip install -q cmake==4.5.1 ninja || die tools
  CMAKE=$O/tools/bin/cmake PY="$O/tools/bin/python -I"
  export PATH=$O/tools/bin:$PATH

  worktree() {  # worktree <arm> <commit>: a fresh detached worktree, the instrument copied in, in WTR
    local W=$HOME/code/mj_franka-wt-${2:0:7}-g3-$1-$TS
    git -C $M worktree add -q --detach $W $2 || die "worktree $1"
    cp $WT/bench/rollout_memory.cpp $W/bench/
    sed -n '/^# #105.s amended G3 instrument/,/^mjf_link_mujoco(rollout_memory)/p' \
      $WT/tests/CMakeLists.txt >> $W/tests/CMakeLists.txt
    WTR=$W
  }
  build() {  # build <arm> <worktree>
    stage "build $1 from $2 ($(git -C $2 rev-parse HEAD))"; git -C $2 status --porcelain; git -C $2 diff
    $CMAKE -S $2 -B $O/build-$1 -G Ninja -DCMAKE_BUILD_TYPE=Release \
      -DMJF_PYTHON_EXECUTABLE=$MJPY -DEIGEN3_INCLUDE_DIR=$E -DMJF_SCENE_DIR=$RO/scene \
      -DMJF_REFERENCE_DATA=$2/reference/data/siddh > $O/build-$1.log 2>&1 \
      && $CMAKE --build $O/build-$1 --target rollout_memory >> $O/build-$1.log 2>&1 \
      || { tail -30 $O/build-$1.log; die "build $1"; }
    sha256sum $O/build-$1/tests/rollout_memory
  }
  MD=$WA/python/mj_franka/models
  measure() {  # measure <arm>
    local bin=$O/build-$1/tests/rollout_memory
    for r in panda fr3; do
      for c in pool-free pool-contact impedance-free impedance-contact impedance-free-trace impedance-contact-trace; do
        for w in 1 16; do
          local d=$O/m/$1/$c:$r:$w; mkdir -p $d
          for k in $(seq 1 $NK); do
            taskset -c 0-15 $bin $c $MD/$r/$r.xml $r $w 10 > $d/$k.json 2> $d/$k.err || die "$1 $c:$r:$w"
          done
        done
        echo "$1 $c:$r: retained at 1 and 16: $(for w in 1 16; do $PY -c "
import json,sys; js=[json.load(open(f)) for f in sys.argv[1:]]
print(sorted({sum(j['phases'][k]['live_change_bytes'] for k in ('build','first','steady')) for j in js}), end=' ')" $O/m/$1/$c:$r:$w/*.json; done)"
      done
    done
  }

  worktree A $BC; build A $WTR; build A2 $WTR
  worktree B $B; build B $WTR
  stage "measure B"; measure B
  N=$($PY -c "
import json,glob,statistics as s
def R(u,w): return s.median(sum(json.load(open(f))['phases'][k]['live_change_bytes'] for k in ('build','first','steady')) for f in glob.glob('$O/m/B/'+u+':'+str(w)+'/*.json'))
us=sorted({p.split('/')[-1].rsplit(':',1)[0] for p in glob.glob('$O/m/B/*')})
pw=[(R(u,16)-R(u,1))/15 for u in us]
print(int(0.15*max(pw))+1, int(0.05*min(pw)), max(pw), min(pw))")
  read N15 N05 PWMAX PWMIN <<< "$N"
  echo "B's memory per worker: largest $PWMAX, smallest $PWMIN; N15 $N15, N05 $N05 bytes"
  for x in B15:$N15 B05:$N05; do
    IFS=: read arm n <<< "$x"
    worktree $arm $B; W=$WTR
    sed -i 's|^  if (!data) throw std::runtime_error("mj_makeData failed");$|&\n  { char *g3 = new char['$n']();  // G3 control: a deliberate per-worker regression, kept\n    __asm__ __volatile__("" : : "r"(g3) : "memory"); }|' \
      $W/src/pool.cpp
    grep -q "G3 control" $W/src/pool.cpp || die "the $arm patch did not apply"
    build $arm $W
  done
  for a in A A2 B15 B05; do stage "measure $a"; measure $a; done

  stage "diagnosis: frozen rollout_bench pool-free:fr3, $ND processes at 1 and 16, default and MALLOC_ARENA_MAX=1"
  for env in default arena1; do
    for w in 1 16; do
      d=$O/diag/$env/$w; mkdir -p $d
      for k in $(seq 1 $ND); do
        if [ $env = arena1 ]; then
          MALLOC_ARENA_MAX=1 taskset -c 0-15 $NA pool-free $MD/fr3/fr3.xml fr3 $w 10 3 > $d/$k.json 2> $d/$k.err
        else
          taskset -c 0-15 $NA pool-free $MD/fr3/fr3.xml fr3 $w 10 3 > $d/$k.json 2> $d/$k.err
        fi || die "diagnosis $env $w"
      done
      echo "$env $w: peak RSS kB $($PY -c "
import json,sys; v=sorted(json.load(open(f))['peak_rss_kb'] for f in sys.argv[1:]); print(v[0], v[len(v)//2], v[-1])" $d/*.json)"
    done
  done

  stage "evaluate"
  $PY $WT/bench/rollout_memory_eval.py $O $O/g3_memory.json || die evaluate
  stage done; sha256sum $O/g3_memory.json
  echo EXIT=0
} > "$LOG" 2>&1
