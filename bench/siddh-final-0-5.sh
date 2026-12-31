#!/usr/bin/env bash
# 0.5's consolidated feature-completion measurements, on siddh, for a tmux session:
#
#   cp bench/siddh-final-0-5.sh runs/<TS>-final-0-5.sh
#   bash runs/<TS>-final-0-5.sh <candidate commit> <release wheel> <TS>
#
# The candidate commit holds this script and every instrument; <release wheel> is the CI-built
# manylinux cp312 wheel of that commit (its Python sources, headers and models must equal the
# commit's). Stages, in order; each writes runs/<TS>-final-0-5/<stage>/, with its own stage.log
# (timestamped, ending EXIT=<status>) and a status file:
#   setup       the candidate's clean worktree, tools (cmake 4.5.1, ninja), a venv with the wheel,
#               the wheel checked against the commit, and against the wheel's own library
#               (get_cmake_dir()): bench/wheel's mpc_timing and examples/downstream's mpc_handoff
#   g123        #105's G1-G3 (and the Q0 and Q1 they rest on) by bench/siddh-qualify-100.sh,
#               unchanged, against the frozen baseline runs/20261223T080821Z-i105-baseline:
#               ONLY="setup q0 q1 q3a_g1 q3a_g2 q3a_g3 q3a_eval", in runs/<TS>-final-qualify-100/
#   i101        #101's report (docs/outcomes.md, "Performance"), on the wheel, 16 workers:
#               bench/trace_cost.py (times) and bench/outcome_cost.py (memory per batch, the
#               never-stop callback per step and per period, a contact stop's steps against the
#               horizon, examples/scoring.py at 32 x 3500 and 4096 x 20, children=False at 4096)
#   mpc_timing  #102's reported measures (docs/async_mpc.md, "Qualification"): bench/mpc_timing
#               (the C++ planner at 15, 8 and 1 workers) and bench/mpc_timing.py (the Python
#               planner at 15 workers, alone and with a second Python thread holding the GIL),
#               each pinned and unpinned, 10 repetitions round-robin in one process each
#   realtime    #76's real-time thresholds, unchanged (docs/releasing.md): tests/test_mpc.py
#               --cpp <mpc_handoff's log> --timing mandatory, as bench/siddh-mpc-realtime-job.sh
#   sanitizers  bench/sanitize.sh all: the library and the Mpc programs under ASan, then TSan
# Timing (g123, i101, mpc_timing, realtime) runs one process at a time, never beside another of
# this job's, on a quiet host: before each timing stage the 1-minute load must be at most LOAD_MAX
# (default 2) on QUIET_CHECKS consecutive checks 30 s apart (default 6: 3 minutes), within
# QUIET_WAIT_S (default 1800), and this user may run no tmux session other than one whose name
# ends -final-0-5-<TS>. Otherwise the stage is refused (status "refused"), nothing later runs, and
# the job ends EXIT=3: not run, not a result. Pinned per the protocol: the Python and #101 stages
# run under taskset -c 0-15 with 16 workers, as #105's; the Mpc cases pin as mpc_timing declares.
#
# SMOKE=1 runs every stage at tiny sizes, in minutes: qualify-100's own SMOKE (1 pair), the #101
# instruments' --smoke and 1 round, 1 repetition of each Mpc case of at most 4000 ticks, and the
# sanitizers as in a full run. The quiet check is logged, not enforced. Its numbers are not
# results. ONLY="<stage> ..." runs only the stages named (setup always runs). On a host without
# the frozen baseline (not siddh), g123 is recorded "not run". MJF_HOME (default ~/code/mj_franka)
# is the clone that holds the commit, runs/ and .cache/.
#
# Completion marker: EXIT= at the end of runs/<TS>-final-0-5.log, and of each stage.log (a
# stage's own exit; EXIT=not-run for a stage not run). The job's: 0 every stage that ran
# completed; 1 an operational failure, with <stage>/failed holding the message; 3 refused on a
# busy host). A failed gate is a result, not an operational failure. Progress: a line per stage
# here, and in the stage's log a line per run, pair or program. Stall threshold: 20 minutes with
# no file under runs/<TS>-final-0-5/ or runs/<TS>-final-qualify-100/ changing (a sanitized
# program writes only its own log, under sanitizers/out/).
# Outputs: runs/<TS>-final-0-5/summary.json, written atomically after every stage: each stage's
# status, exit and wall time, and verdicts for the existing gates only (Q0, Q1, G1, G2, G3, #76's
# thresholds); the Mpc timing, #101's measures and the sanitizers are reported, not gated.
set -uo pipefail
C=$1 WHL=$2 TS=$3 SMOKE=${SMOKE:-0} ONLY=${ONLY:-}
LOAD_MAX=${LOAD_MAX:-2} QUIET_CHECKS=${QUIET_CHECKS:-6} QUIET_WAIT_S=${QUIET_WAIT_S:-1800}
export PATH=$HOME/.local/bin:$PATH
M=${MJF_HOME:-$HOME/code/mj_franka} BTS=20261223T080821Z
R=$M/runs O=$M/runs/$TS-final-0-5 LOG=$M/runs/$TS-final-0-5.log E=$M/.cache/eigen-3.4.0
S=$O/setup STAGES="setup g123 i101 mpc_timing realtime sanitizers"
if [ "$SMOKE" = 1 ]; then REPS=1 TICKS=4000 ROUNDS=1 SMK=--smoke; else REPS=10 TICKS=20000 ROUNDS=20 SMK=""; fi
[ -e "$O" ] && { echo "$O exists; runs are never overwritten"; exit 1; }
mkdir -p "$O"
WHL=$(cd "$(dirname "$WHL")" && pwd)/$(basename "$WHL")
T0=$(date +%s)
load3() { if [ -r /proc/loadavg ]; then cut -d' ' -f1-3 /proc/loadavg; else sysctl -n vm.loadavg | tr -d '{}' | awk '{print $1, $2, $3}'; fi; }
sha() { if command -v sha256sum > /dev/null; then sha256sum "$@"; else shasum -a 256 "$@"; fi; }
PIN=""; command -v taskset > /dev/null && PIN="taskset -c 0-15"
NCPU=$(getconf _NPROCESSORS_ONLN)
say() { echo "== $(date -u +%FT%TZ) +$(( $(date +%s) - T0 )) s $*; load $(load3)"; }
summary() {  # the summary JSON, from every stage's status and outputs
  [ -x "$S/tools/bin/python" ] || return 0
  "$S/tools/bin/python" -I - "$O" "$C" "$WHL" "$SMOKE" $STAGES <<'EOF'
import json, sys
from pathlib import Path
o, commit, wheel, smoke, stages = Path(sys.argv[1]), sys.argv[2], sys.argv[3], sys.argv[4] == "1", sys.argv[5:]
def read(p, default=None):
    try:
        return Path(p).read_text().strip()
    except OSError:
        return default
def load(p):
    try:
        return json.loads(Path(p).read_text())
    except (OSError, ValueError):
        return None
res = {"commit": commit, "wheel": wheel, "wheel_sha256": read(o / "setup" / "wheel.sha256"),
       "smoke": smoke, "stages": {}, "verdicts": {}, "reported": {}}
for s in stages:
    d = o / s
    res["stages"][s] = {"status": read(d / "status", "absent"), "exit": read(d / "exit"),
                        "seconds": read(d / "seconds"), "failed": read(d / "failed")}
q = load(o / "g123" / "release_0_5_q100.json")
if q:
    v = q.get("verdicts", {})
    for k in ("Q0", "Q1", "Q3a G1", "Q3a G2", "Q3a G3 alloc", "Q3a G3 memory controls valid",
              "Q3a G3 memory"):
        if k in v:
            res["verdicts"][k] = v[k]
rt = load(o / "realtime" / "report.json")
if rt is not None and read(o / "realtime" / "status") == "complete":
    # The thresholds' own verdict, and the program's (its deterministic and functional checks too).
    res["verdicts"]["#76 real-time thresholds"] = not rt.get("timing", {}).get("failed", ["?"])
    res["verdicts"]["tests/test_mpc.py --timing mandatory, every check"] = (
        read(o / "realtime" / "test_mpc.exit") == "0")
    res["reported"]["#76 measured"] = {
        "gil.max_gap_ms": rt.get("gil", {}).get("max_gap_ms"),
        "gil.switches_inside": rt.get("gil", {}).get("switches_inside"),
        "late.on_time": rt.get("late", {}).get("on_time"),
        "timing_failed": rt.get("timing", {}).get("failed"), "failures": rt.get("failures")}
for f in ("mpc_timing_cpp", "mpc_timing_py"):
    t = load(o / "mpc_timing" / f"{f}.json")
    if t:
        res["reported"][f] = {"file": str(o / "mpc_timing" / f"{f}.json"),
                              "records_usable": t["failures"] == 0,
                              "cases": {c["name"]: {k: c[k] for k in ("runs", "reached", "outcomes",
                                        "overruns")} for c in t["cases"]}}
for f in ("trace_cost", "outcome_cost"):
    if (o / "i101" / f"{f}.json").exists():
        res["reported"][f] = str(o / "i101" / f"{f}.json")
san = load(o / "sanitizers" / "summary.json")
if san:
    res["reported"]["sanitizers"] = san
tmp = o / "summary.json.tmp"
tmp.write_text(json.dumps(res, indent=1) + "\n")
tmp.rename(o / "summary.json")
EOF
}
die() {  # an operational failure in the current stage
  echo "FAILED: $*"
  if [ -n "${CUR:-}" ]; then
    echo failed > "$O/$CUR/status"; echo 1 > "$O/$CUR/exit"
    { date -u +%FT%TZ; echo "FAILED: $*"; } > "$O/$CUR/failed"
    echo "EXIT=1" >> "$O/$CUR/stage.log"
  fi
  summary; say "end: operational failure in ${CUR:-start}"; echo EXIT=1; exit 1
}
quiet() {  # 0 if the host is quiet for a timing stage (or SMOKE=1), else 1
  local others ok=0 waited=0 l
  others=$(tmux ls -F '#S' 2>/dev/null | grep -v -- "-final-0-5-$TS\$" || true)
  while :; do
    l=$(load3 | cut -d' ' -f1)
    if awk -v l="$l" -v m="$LOAD_MAX" 'BEGIN{exit !(l <= m)}'; then ok=$((ok + 1)); else ok=0; fi
    [ $ok -ge "$QUIET_CHECKS" ] && break
    [ "$SMOKE" = 1 ] && break
    [ $waited -ge "$QUIET_WAIT_S" ] && break
    sleep 30; waited=$((waited + 30))
  done
  echo "quiet check: load $l (at most $LOAD_MAX on $ok consecutive checks, $QUIET_CHECKS needed; waited $waited s); other tmux sessions: ${others:-none}"
  [ "$SMOKE" = 1 ] && { echo "SMOKE: the quiet check is not enforced"; return 0; }
  [ $ok -ge "$QUIET_CHECKS" ] && [ -z "$others" ]
}
begin() {  # begin <stage> [timing]: 0 to run it, 1 to skip it (ONLY)
  CUR=$1
  mkdir -p "$O/$1"
  if [ "$1" != setup ] && [ -n "$ONLY" ] && ! grep -qw -- "$1" <<< "$ONLY"; then
    echo "not run" > "$O/$1/status"; say "not run $1: ONLY=$ONLY" | tee "$O/$1/stage.log"
    echo "EXIT=not-run" >> "$O/$1/stage.log"; CUR=""; summary; return 1
  fi
  STAGE_T0=$(date +%s)
  echo incomplete > "$O/$1/status"
  say "begin $1"
  say "begin $1" > "$O/$1/stage.log"
  if [ "${2:-}" = timing ] && ! quiet >> "$O/$1/stage.log" 2>&1; then
    tail -2 "$O/$1/stage.log"
    echo refused > "$O/$1/status"; echo 3 > "$O/$1/exit"; echo EXIT=3 >> "$O/$1/stage.log"
    summary; say "refused $1: the host is not quiet; nothing later runs"; echo EXIT=3; exit 3
  fi
  tail -1 "$O/$1/stage.log"
  return 0
}
finish() {  # finish <stage> <exit>
  echo "$2" > "$O/$1/exit"; echo $(( $(date +%s) - STAGE_T0 )) > "$O/$1/seconds"
  echo complete > "$O/$1/status"
  say "complete $1, exit $2" >> "$O/$1/stage.log"; echo "EXIT=$2" >> "$O/$1/stage.log"
  say "complete $1 in $(cat "$O/$1/seconds") s (exit $2)"; CUR=""; summary
}
run() { "$@" >> "$O/$CUR/stage.log" 2>&1; }  # a command's output into the stage's log

{
  say "start: candidate $C, wheel $WHL, TS $TS, smoke $SMOKE, only ${ONLY:-all}, host $(hostname)"
  sha "$0" "$WHL"
  echo "c++ $(c++ --version | head -1); uv $(uv --version); kernel $(uname -sr)"
  command -v lscpu > /dev/null && lscpu | grep -E "Model name|^CPU\(s\)|Thread"
  [ -r /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor ] \
    && echo "governor $(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor)"
  command -v free > /dev/null && free -g | head -2
  echo "CPUs $NCPU; pinning: ${PIN:-none (no taskset on this host)}"
  tmux ls 2>/dev/null || echo "no tmux sessions"

  begin setup
  W=$(dirname "$M")/mj_franka-wt-${C:0:7}-final  # beside the clone: ~/code on siddh
  [ -d "$W" ] || git -C "$M" worktree add -q --detach "$W" "$C" || die "worktree $C"
  [ "$(git -C "$W" rev-parse HEAD)" = "$(git -C "$M" rev-parse "$C")" ] || die "$W is not at $C"
  [ "$(git -C "$W" status --porcelain | wc -l | tr -d ' ')" = 0 ] || die "$W is dirty"
  echo "candidate tree clean: $W at $(git -C "$W" rev-parse HEAD)" | tee -a "$O/setup/stage.log"
  cmp "$0" "$W/bench/siddh-final-0-5.sh" || die "this script is not $C's"
  sha "$WHL" | cut -d' ' -f1 > "$S/wheel.sha256"
  run uv venv -q --python 3.12 --python-preference only-managed "$S/tools" || die tools
  VIRTUAL_ENV=$S/tools run uv pip install -q cmake==4.5.1 ninja || die tools
  CMAKE=$S/tools/bin/cmake
  export PATH=$S/tools/bin:$PATH
  run uv venv -q --python 3.12 --python-preference only-managed "$S/venv" || die "wheel venv"
  # numpy: the frozen baseline's (runs/20261223T080821Z-i105-baseline/py040-freeze.txt)
  VIRTUAL_ENV=$S/venv run uv pip install -q "$WHL" numpy==2.5.5 || die "wheel venv"
  VIRTUAL_ENV=$S/venv uv pip freeze > "$S/venv-freeze.txt"; cat "$S/venv-freeze.txt"
  PY=$S/venv/bin/python
  "$PY" -I - "$WHL" "$W" <<'EOF' >> "$S/stage.log" 2>&1 || die "the wheel is not $C's"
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
  tail -1 "$S/stage.log"
  "$PY" -I -c 'import mj_franka,mujoco,numpy,sys;print("wheel mj_franka",mj_franka.__version__,mj_franka.__file__,"mujoco",mujoco.__version__,"numpy",numpy.__version__,"python",sys.version.split()[0])'
  CD=$("$PY" -I -c 'import mj_franka; print(mj_franka.get_cmake_dir())')
  EIG=""; [ -d "$E" ] && EIG="-DEIGEN3_INCLUDE_DIR=$E"
  run "$CMAKE" -S "$W/bench/wheel" -B "$S/build-wheel" -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_PREFIX_PATH="$CD" $EIG && run "$CMAKE" --build "$S/build-wheel" --target mpc_timing \
    || die "bench/wheel's mpc_timing against the wheel"
  run "$CMAKE" -S "$W/examples/downstream" -B "$S/build-downstream" -G Ninja \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$CD" \
    && run "$CMAKE" --build "$S/build-downstream" --target mpc_handoff \
    || die "examples/downstream's mpc_handoff against the wheel"
  echo "warnings: $(grep -c 'warning:' "$S/stage.log")"
  sha "$S/build-wheel/mpc_timing" "$S/build-downstream/mpc_handoff" \
    "$("$PY" -I -c 'import mj_franka; print(mj_franka.get_library())')" | tee "$S/binaries.txt"
  finish setup 0

  if begin g123 timing; then
    G=$O/g123 QO=$R/${TS}-final-qualify-100
    if [ ! -e "$R/$BTS-i105-baseline.log" ]; then
      echo "not run: no frozen baseline $R/$BTS-i105-baseline.log on this host (siddh's)" \
        | tee -a "$G/stage.log"
      echo "not run" > "$G/status"; echo "EXIT=not-run" >> "$G/stage.log"; CUR=""; summary
    else
      echo "bench/siddh-qualify-100.sh from $W, TS ${TS}-final, its log $R/${TS}-final-qualify-100.log" >> "$G/stage.log"
      ONLY="setup q0 q1 q3a_g1 q3a_g2 q3a_g3 q3a_eval" SMOKE=$SMOKE RESUME=0 \
        bash "$W/bench/siddh-qualify-100.sh" "$C" "$WHL" "${TS}-final" >> "$G/stage.log" 2>&1
      rc=$?
      ln -s "$R/${TS}-final-qualify-100.log" "$G/qualify-100.log"; ln -s "$QO" "$G/qualify-100"
      tail -3 "$R/${TS}-final-qualify-100.log" | tee -a "$G/stage.log"
      [ -s "$QO/release_0_5_q100.json" ] && cp "$QO/release_0_5_q100.json" "$G/"
      # 0 done; 2 stopped at a failed Q0 or Q1 gate (a result); anything else operational.
      [ $rc = 0 ] || [ $rc = 2 ] || die "bench/siddh-qualify-100.sh ended EXIT=$rc"
      finish g123 $rc
    fi
  fi

  if begin i101 timing; then
    I=$O/i101 X=$W/python/mj_franka/models/panda/panda.xml
    say "bench/trace_cost.py, 16 workers, $ROUNDS rounds" >> "$I/stage.log"
    run $PIN "$PY" -I "$W/bench/trace_cost.py" "$X" panda 16 $ROUNDS "$I/trace_cost.json" \
      || die "bench/trace_cost.py"
    say "bench/outcome_cost.py, 16 workers, $ROUNDS rounds $SMK" >> "$I/stage.log"
    run $PIN "$PY" -I "$W/bench/outcome_cost.py" "$X" panda 16 $ROUNDS "$I/outcome_cost.json" $SMK \
      || die "bench/outcome_cost.py"
    sha "$I"/*.json | tee -a "$I/stage.log"
    finish i101 0
  fi

  if begin mpc_timing timing; then
    T=$O/mpc_timing
    say "bench/mpc_timing (C++ planner), $REPS reps, at most $TICKS ticks" >> "$T/stage.log"
    run "$S/build-wheel/mpc_timing" --out "$T/mpc_timing_cpp.json" --reps $REPS --ticks $TICKS
    rc1=$?
    [ $rc1 = 0 ] || [ $rc1 = 1 ] || die "mpc_timing ended $rc1"
    say "bench/mpc_timing.py (Python planner), $REPS reps, at most $TICKS ticks" >> "$T/stage.log"
    run "$PY" -I "$W/bench/mpc_timing.py" "$T/mpc_timing_py.json" --reps $REPS --ticks $TICKS
    rc2=$?
    [ $rc2 = 0 ] || [ $rc2 = 1 ] || die "mpc_timing.py ended $rc2"
    [ -s "$T/mpc_timing_cpp.json" ] && [ -s "$T/mpc_timing_py.json" ] || die "no timing output"
    sha "$T"/*.json | tee -a "$T/stage.log"
    # 1: a run's records were not usable (dropped, not consecutive, or executor allocations)
    finish mpc_timing $(( rc1 | rc2 ))
  fi

  if begin realtime timing; then
    RT=$O/realtime
    run "$S/build-downstream/mpc_handoff" --out "$RT/mpc-handoff.json" || die mpc_handoff
    (cd "$RT" && "$PY" -I "$W/tests/test_mpc.py" "$RT/report.json" --cpp "$RT/mpc-handoff.json" \
      --timing mandatory) >> "$RT/stage.log" 2>&1
    rc=$?
    echo $rc > "$RT/test_mpc.exit"
    [ -s "$RT/report.json" ] || die "tests/test_mpc.py wrote no report (exit $rc)"
    grep -E "^gil|^late" "$RT/stage.log" | tail -4
    finish realtime $rc
  fi

  if begin sanitizers; then
    run env PY="$PY" CMAKE="$CMAKE" JOBS=$NCPU bash "$W/bench/sanitize.sh" "$W" "$O/sanitizers/out" all
    rc=$?
    [ $rc = 2 ] && die "a sanitizer build failed"
    cp "$O/sanitizers/out/summary.json" "$O/sanitizers/summary.json"
    finish sanitizers $rc
  fi

  summary
  say "done: $O/summary.json"; sha "$O/summary.json"
  echo EXIT=0
} >> "$LOG" 2>&1
