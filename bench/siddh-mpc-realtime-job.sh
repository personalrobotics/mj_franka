#!/usr/bin/env bash
# #76 on siddh: the MPC tests with their real-time thresholds gating (tests/test_mpc.py --timing
# mandatory), on a quiet dedicated host, for release qualification (docs/releasing.md). For a tmux
# session:
#
#   cp bench/siddh-mpc-realtime-job.sh runs/<TS>-mpc-realtime.sh &&
#     bash runs/<TS>-mpc-realtime.sh <commit> <wheel> <TS>
#
# <wheel> is a manylinux cp312 wheel built by the release workflow from <commit>: the wheel users
# install, not one built here. Stages, stopping at the first failure:
#   1. quiet: the 1-minute load average is at most 4 (of 64 CPUs), and this user runs no other tmux
#      session than the job's own, named <anything>-mpc-realtime-<TS>. Otherwise the job stops
#      before running anything, with EXIT=3: not run, not a result.
#   2. a venv with the wheel, the mujoco it requires (4.2.0 since #158) and numpy==2.5.5: the 4.2.0
#      rollout baseline's (runs/20261229T061617Z-i105-baseline-42) and the 0.5 qualifications'.
#      Unpinned, the first 4.2.0 run (20261229T060932Z-mpc-realtime) got numpy 2.6.0.
#   3. examples/downstream's mpc_handoff, built against the wheel alone (get_cmake_dir()), and its
#      deterministic log (--out), as CI runs it
#   4. tests/test_mpc.py --cpp <that log> --timing mandatory: every check gates, the timing
#      thresholds included; the report keeps each threshold's measured value
# Declared before the run: exit 0 means every check held, deterministic, functional and timing.
# The thresholds are tests/test_mpc.py's, never changed here. The load is logged before and after.
# Progress: a stage line per stage (the whole job takes a few minutes); stall threshold 15 minutes.
# Completion marker: EXIT= at the log's end. Outputs: runs/<TS>-mpc-realtime/ (report.json).
set -uo pipefail
C=$1 WHEEL=$2 TS=$3
export PATH=$HOME/.local/bin:$PATH
M=$HOME/code/mj_franka R=$M/runs O=$M/runs/$TS-mpc-realtime
LOG=$R/$TS-mpc-realtime.log
[ -e "$O" ] && { echo "$O exists; runs are never overwritten"; exit 1; }
mkdir -p "$O"
stage() { echo "== $(date -u +%T) $*"; uptime; }
die() { echo "FAILED: $*"; echo EXIT=1; exit 1; }
{
  stage "start: commit $C, wheel $(basename $WHEEL), host $(hostname)"; date -u +%FT%TZ
  echo "c++ $(c++ --version | head -1); uv $(uv --version); kernel $(uname -r)"
  sha256sum "$WHEEL"
  lscpu | grep -E "Model name|^CPU\(s\)|Thread"

  stage "quiet: load average at most 4, no other tmux session"
  L=$(cut -d' ' -f1 /proc/loadavg)
  OTHERS=$(tmux ls -F '#S' 2>/dev/null | grep -v -- "-mpc-realtime-$TS\$")
  echo "load $L; other sessions: ${OTHERS:-none}"
  if awk -v l="$L" 'BEGIN{exit !(l > 4)}' || [ -n "$OTHERS" ]; then
    echo "NOT RUN: the host is not quiet"; echo EXIT=3; exit 3
  fi
  uv venv -q --python 3.12 --python-preference only-managed $O/tools \
    && VIRTUAL_ENV=$O/tools uv pip install -q cmake==4.5.1 ninja || die tools
  CMAKE=$O/tools/bin/cmake
  export PATH=$O/tools/bin:$PATH

  stage "venv with the wheel"
  uv venv -q --python 3.12 --python-preference only-managed $O/venv \
    && VIRTUAL_ENV=$O/venv uv pip install -q "$WHEEL" numpy==2.5.5 || die venv
  VIRTUAL_ENV=$O/venv uv pip freeze
  PY=$O/venv/bin/python

  W=$HOME/code/mj_franka-wt-${C:0:7}
  [ -d $W ] || git -C $M worktree add -q --detach $W $C || die "worktree $C"
  [ "$(git -C $W rev-parse HEAD)" = "$(git -C $M rev-parse $C)" ] || die "worktree $W is not at $C"
  echo "worktree $W: commit $(git -C $W rev-parse HEAD), dirty $(git -C $W status --porcelain | wc -l)"

  stage "mpc_handoff against the wheel alone, deterministic clock"
  $CMAKE -S $W/examples/downstream -B $O/build-downstream -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_PREFIX_PATH="$($PY -I -c 'import mj_franka; print(mj_franka.get_cmake_dir())')" \
    > $O/build-downstream.log 2>&1 \
    && $CMAKE --build $O/build-downstream --target mpc_handoff >> $O/build-downstream.log 2>&1 \
    || { tail -30 $O/build-downstream.log; die "downstream build"; }
  $O/build-downstream/mpc_handoff --out $O/mpc-handoff.json > $O/mpc-handoff.txt 2>&1 \
    || { tail -30 $O/mpc-handoff.txt; die mpc_handoff; }
  tail -3 $O/mpc-handoff.txt

  stage "tests/test_mpc.py --timing mandatory"
  (cd $O && $PY -I $W/tests/test_mpc.py $O/report.json --cpp $O/mpc-handoff.json \
    --timing mandatory)
  RC=$?
  stage done; sha256sum $O/*.json
  echo EXIT=$RC
} > "$LOG" 2>&1
