#!/usr/bin/env bash
# #154's study on siddh (bench/mujoco42/PROTOCOL.md), for a tmux session:
#
#   bash runs/<TS>-i154.sh <TS>        (a copy of this file; the worktrees below must exist)
#
# Worktrees (detached): ~/code/mj_franka-wt-154-a at ae6bb01 (A), -b at 5fe4eb5 (B), -study at the
# protocol's commit; mj_pusht at ~/code/mj_pusht-i154 (a9f2d91). Stages, stopping at the first
# operational failure: tools; venvs and wheels; native builds; the Push-T export; the audit; the
# screens and sphere runs; fidelity; T1 (native, 36 units, 40 pairs); T2 (Python, 12 units, 40
# pairs); the summary. PAIRS=1 makes a smoke run. Progress: one line per pair (T1 about 6 minutes);
# stall threshold 20 minutes on the log. Completion marker: EXIT= at the log's end. Outputs:
# runs/<TS>-i154/.
set -uo pipefail
TS=$1 NP=${PAIRS:-40}
# Amendment 1 (PROTOCOL.md): the non-timing stages run on SETUP_CPUS, one CCD that shares no core
# with the timing CPUs; T1 and T2 wait (GATE=1) until no other benchmark process runs. A smoke run
# (PAIRS=1) sets GATE=0 and TIME_CPUS=24-31 so that it touches no other study's cores.
SETUP_CPUS=${SETUP_CPUS:-24-31,56-63} TIME_CPUS=${TIME_CPUS:-0-15} GATE=${GATE:-1}
taskset -cp "$SETUP_CPUS" $$ > /dev/null
export PATH=$HOME/.local/bin:$PATH
M=$HOME/code/mj_franka R=$M/runs O=$M/runs/$TS-i154 LOG=$M/runs/$TS-i154.log
WA=$HOME/code/mj_franka-wt-154-a WB=$HOME/code/mj_franka-wt-154-b WS=$HOME/code/mj_franka-wt-154-study
P=$HOME/code/mj_pusht-i154 E=$M/.cache/eigen-3.4.0 X=$WS/bench/mujoco42
[ -e "$O" ] && { echo "$O exists; runs are never overwritten"; exit 1; }
mkdir -p "$O" && cd "$O"  # MuJoCo writes MUJOCO_LOG.TXT into the working directory
stage() { echo "== $(date -u +%T) $*; load $(cut -d' ' -f1-3 /proc/loadavg)"; }
die() { echo "FAILED: $*"; echo EXIT=1; exit 1; }
# Wait until no other benchmark process runs (ours are not running at a gate). Bounded: 6 hours.
quiet() {
  [ "$GATE" = 1 ] || { echo "gate off (smoke)"; return; }
  local t0=$(date +%s) n=0
  while pgrep -u "$USER" -f 'rollout_bench|py_rollout_bench|core_bench|step_profile|impedance_bench|study_bench' > /dev/null; do
    [ $(( $(date +%s) - t0 )) -gt 21600 ] && die "the host did not become quiet within 6 hours"
    [ $((n % 10)) = 0 ] && { stage "waiting for a quiet host"; pgrep -u "$USER" -af 'rollout_bench|py_rollout_bench|core_bench|step_profile|impedance_bench|study_bench' | cut -c1-160 | head -3; tmux ls; }
    n=$((n + 1)); sleep 60
  done
  stage "quiet: no other benchmark process"; tmux ls; ps -eo pid,user,pcpu,etime,comm --sort=-pcpu | head -6
}
{
  stage "start: host $(hostname), pairs $NP, setup CPUs $(taskset -cp $$ | cut -d: -f2), timing CPUs $TIME_CPUS, gate $GATE"
  date -u +%FT%TZ; sha256sum "$0"
  for w in $WA:ae6bb01 $WB:5fe4eb5 $P:a9f2d91; do
    d=${w%%:*} c=${w##*:}
    [ "$(git -C $d rev-parse --short=7 HEAD)" = "$c" ] || die "$d is not at $c"
    [ "$(git -C $d status --porcelain | wc -l)" = 0 ] || die "$d is dirty"
  done
  echo "study $(git -C $WS rev-parse HEAD) dirty=$(git -C $WS status --porcelain | wc -l)"
  [ "$(git -C $WS status --porcelain | wc -l)" = 0 ] || die "$WS is dirty"
  git -C $WB diff ae6bb01 HEAD | sha256sum; sha256sum $X/port.patch
  cmp <(git -C $WB diff ae6bb01 HEAD) $X/port.patch || die "port.patch is not B's diff"
  echo "c++ $(c++ --version | head -1); uv $(uv --version); kernel $(uname -r)"
  lscpu | grep -E "Model name|^CPU\(s\)|Thread|NUMA node0"; cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor
  tmux ls; ps -eo pid,user,pcpu,etime,comm --sort=-pcpu | head -8
  for f in panda/panda.xml fr3/fr3.xml; do
    cmp $WA/python/mj_franka/models/$f $WB/python/mj_franka/models/$f || die "models differ: $f"
  done
  MODELS=$WA/python/mj_franka/models

  stage tools
  uv venv -q --python 3.12 --python-preference only-managed $O/tools \
    && VIRTUAL_ENV=$O/tools uv pip install -q cmake==4.5.1 ninja==1.13.0 numpy || die tools
  export PATH=$O/tools/bin:$PATH

  for V in A B; do
    W=$WA; [ $V = B ] && W=$WB
    stage "venv and wheel $V from $W"
    uv venv -q --python 3.12 --python-preference only-managed $O/py$V || die "venv $V"
    VIRTUAL_ENV=$O/py$V uv pip install --no-cache $W > $O/wheel$V.log 2>&1 || { tail -30 $O/wheel$V.log; die "wheel $V"; }
    $O/py$V/bin/python -I -c 'import mj_franka,mujoco,numpy,sys;print("py",sys.version.split()[0],"mj_franka",mj_franka.__version__,"mujoco",mujoco.__version__,"numpy",numpy.__version__)'
    VIRTUAL_ENV=$O/py$V uv pip freeze > $O/py$V-freeze.txt
    CORE=$(ls $O/py$V/lib/python3.12/site-packages/mj_franka/_core*.so); sha256sum $CORE; ldd $CORE | grep -i mujoco
    sha256sum "$($O/py$V/bin/python -I -c 'import mj_franka; print(mj_franka.get_library())')"
    stage "native $V"
    cmake -S $X -B $O/nat$V -G Ninja -DCMAKE_BUILD_TYPE=Release -DEIGEN3_INCLUDE_DIR=$E \
      -DCMAKE_PREFIX_PATH="$($O/py$V/bin/python -I -c 'import mj_franka; print(mj_franka.get_cmake_dir())')" \
      > $O/nat$V.log 2>&1 && cmake --build $O/nat$V >> $O/nat$V.log 2>&1 || { tail -30 $O/nat$V.log; die "native $V"; }
    echo "warnings: $(grep -c warning: $O/nat$V.log)"
    for b in rollout_bench study_bench; do sha256sum $O/nat$V/$b; ldd $O/nat$V/$b | grep -i mujoco; done
    printf '#!/bin/sh\nexport MJF_STUDY_PUSHT=%s\ncase "$1" in sphere-*|pusht-*) exec %s "$@";; *) exec %s "$@";; esac\n' \
      $O/pusht $O/nat$V/study_bench $O/nat$V/rollout_bench > $O/native$V.sh
    printf '#!/bin/sh\nexec %s -I %s/bench/py_rollout_bench.py "$@"\n' $O/py$V/bin/python $WS > $O/python$V.sh
    chmod +x $O/native$V.sh $O/python$V.sh
  done
  diff <(grep -v -i "mj-franka\|mujoco\|glfw\|pyopengl\|websockets" $O/pyA-freeze.txt) \
       <(grep -v -i "mj-franka\|mujoco\|glfw\|pyopengl\|websockets" $O/pyB-freeze.txt) && echo "venvs differ only in mj-franka and MuJoCo's packages"
  diff $O/pyA-freeze.txt $O/pyB-freeze.txt
  sha256sum $WS/bench/rollout_bench.cpp $WS/bench/py_rollout_bench.py $WS/bench/rollout_compare.py $X/*.py $X/*.cpp

  stage "Push-T corpus from mj_pusht a9f2d91 (its own environment)"
  (cd $P && uv run --frozen python $X/export_pusht.py examples/plans/linux-x86_64/swap_three.npz $O/pusht) \
    > $O/pusht-export.log 2>&1 || { tail -20 $O/pusht-export.log; die "Push-T export"; }
  tail -1 $O/pusht-export.log; head -1 $O/pusht/items.txt
  for V in A B; do $O/py$V/bin/python -I $X/build_pusht.py $O/pusht 2>&1 | tail -1 || die "build_pusht $V"; done
  grep -o '"kinds": {[^}]*}' $O/pusht/corpus.json

  stage audit
  for V in A B; do $O/py$V/bin/python -I $X/audit_models.py dump $MODELS $O/pusht $O/audit$V.npz 2>&1 | tail -1; done
  $O/tools/bin/python -I $X/audit_models.py compare $O/auditA.npz $O/auditB.npz $O/audit.json | cut -c1-300

  stage "screens (standalone CI checks and the sphere MPC runs), both engines"
  bash $X/screen.sh $O/pyA $WA $O/screenA & bash $X/screen.sh $O/pyB $WB $O/screenB & wait
  paste $O/screenA/rc.txt $O/screenB/rc.txt

  stage fidelity
  $O/pyA/bin/python -I $X/fidelity.py inputs $MODELS $O/fid-inputs || die "fidelity inputs"
  for V in A B; do
    $O/py$V/bin/python -I $X/fidelity.py record $MODELS $O/fid-inputs $O/pusht $O/fid$V > $O/fid$V.log 2>&1
    echo "fidelity $V rc=$?"; tail -1 $O/fid$V.log | cut -c1-400
  done
  $O/pyA/bin/python -I $X/fidelity_compare.py $O/fidA $O/fidB $O/pusht $O/fidelity.json --sphere \
    $O/screenA/mpc-sphere-panda.json $O/screenB/mpc-sphere-panda.json \
    $O/screenA/mpc-sphere-fr3.json $O/screenB/mpc-sphere-fr3.json || die "fidelity compare"

  NATIVE="" PYU=""
  for r in panda fr3; do for w in 1 16; do
    for c in pool-free pool-contact impedance-free impedance-contact impedance-free-trace impedance-contact-trace; do
      NATIVE="$NATIVE $c:$r:$w"; [ $r = panda ] && PYU="$PYU $c:$r:$w"
    done
    NATIVE="$NATIVE sphere-mpc:$r:$w"
  done; done
  NATIVE="$NATIVE capture-joint:panda:1 restore-joint:panda:1 capture-torque:panda:1 restore-torque:panda:1"
  for c in pusht-free pusht-contact; do
    grep -q "^${c#pusht-} " $O/pusht/items.txt && NATIVE="$NATIVE $c:panda:1 $c:panda:16" \
      || echo "MISSING COVERAGE: no ${c#pusht-} items in the corpus"
  done
  CMP="$O/tools/bin/python -I $WS/bench/rollout_compare.py"
  quiet
  stage "T1: native A against B, $(echo $NATIVE | wc -w) units, $NP pairs, CPUs $TIME_CPUS"; tmux ls
  $CMP $O/t1-native $NP $TIME_CPUS $MODELS A=$O/nativeA.sh B=$O/nativeB.sh $NATIVE || die T1
  quiet
  stage "T2: Python A against B, 12 units, $NP pairs, CPUs $TIME_CPUS"; tmux ls
  $CMP $O/t2-python $NP $TIME_CPUS $MODELS A=$O/pythonA.sh B=$O/pythonB.sh $PYU || die T2

  stage summary
  $O/tools/bin/python -I $X/summarize.py $O || die summary
  stage done; sha256sum $O/*/summary.json $O/fidelity.json $O/audit.json $O/summary.json
  echo EXIT=0
} > "$LOG" 2>&1
