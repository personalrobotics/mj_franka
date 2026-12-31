#!/usr/bin/env bash
# #210: where Python's added rollout time goes on MuJoCo 4.2.0, against 3.14.0, in one session on
# siddh. Diagnostic only; reads the two frozen baselines and #153's study run, never writes them.
#
#   bash runs/<TS>-i210.sh <tools commit> <TS>       (inside flock ~/code/siddh-timing.lock)
#
# Engines and their frozen artifacts (sha256-verified against the logs that made them):
#   42   runs/20261229T061617Z-i105-baseline-42: pywheel (0.5.0 wheel, mujoco 4.2.0, numpy 2.5.5),
#        build-wheel/rollout_bench (native on the wheel's archive), instrument at 8d8dbfc
#   314  runs/20261223T080821Z-i105-baseline: py040 (0.4.0, mujoco 3.14.0, numpy 2.5.5),
#        build-wheel/rollout_bench, instrument at ae6bb01; #153's embed_bench from
#        runs/20261223T172108Z-pygap/bpg-wheel
# Arms per engine: N native; P the released Python path (py_rollout_bench.py); PN the same with
# mjcb_time cleared (#153's gap_notime.py, 407a6a3); EM the native instrument in a process that
# started an interpreter and imported numpy and mujoco (#153's embed_bench; for 42 built here
# against the 0.5.0 wheel's archive). For 42 also P26: P with numpy 2.6.0 instead of 2.5.5.
# Comparisons (bench/rollout_compare.py, unchanged; CPUs 0-15; 12 Python units, Panda):
#   N/P and N/PN on both engines at $PAIRS pairs (default 20), interleaved by engine;
#   N/EM on both and P/P26 on 42 at $PAIRS2 pairs (default 10).
# Progress: one line per pair (about 25-30 s); stall threshold 20 minutes on the log.
# Completion marker: EXIT= at the log's end (0 done; 1 an operational failure).
# Outputs: runs/<TS>-i210/<comparison>/summary.json.
set -uo pipefail
T=$1 TS=$2 NP=${PAIRS:-20} NP2=${PAIRS2:-10}
export PATH=$HOME/.local/bin:$PATH PYTHONDONTWRITEBYTECODE=1
M=$HOME/code/mj_franka R=$M/runs O=$R/$TS-i210 E=$M/.cache/eigen-3.4.0
B42=$R/20261229T061617Z-i105-baseline-42 L42=$R/20261229T061617Z-i105-baseline-42.log
B314=$R/20261223T080821Z-i105-baseline L314=$R/20261223T080821Z-i105-baseline.log
G153=$R/20261223T172108Z-pygap L153=$R/20261223T172108Z-pygap.log
W42=$HOME/code/mj_franka-wt-8d8dbfc W314=$HOME/code/mj_franka-wt-ae6bb01
WHL=$R/m42-wheel-5fa7065/mj_franka-0.5.0-cp312-cp312-manylinux_2_27_x86_64.manylinux_2_28_x86_64.whl
[ -e "$O" ] && { echo "$O exists; runs are never overwritten"; exit 1; }
mkdir -p "$O/launch" "$O/src"
stage() { echo "== $(date -u +%T) $*; load $(cut -d' ' -f1-3 /proc/loadavg)"; }
die() { echo "FAILED: $*"; echo EXIT=1; exit 1; }
verify() {  # verify <log> <file>: the file's sha256 is the one <log> recorded for it
  local h; h=$(sha256sum "$2" | cut -d' ' -f1)
  grep -q "^$h  $2$" "$1" || die "$2 does not match the sha256 $1 logged"
  echo "verified $h  $2"
}
quiet() {  # wait up to 30 minutes for a 1-minute load at most 2
  for i in $(seq 60); do
    awk -v l="$(cut -d' ' -f1 /proc/loadavg)" 'BEGIN{exit !(l <= 2)}' && return 0; sleep 30
  done
  die "the host did not become quiet"
}
{
  stage "start: tools $T, TS $TS, pairs $NP and $NP2, host $(hostname)"; date -u +%FT%TZ
  WT=$HOME/code/mj_franka-wt-${T:0:7}-i210
  echo "tools worktree $WT at $(git -C $WT rev-parse HEAD), dirty $(git -C $WT status --porcelain | wc -l)"
  [ "$(git -C $WT rev-parse HEAD)" = "$(git -C $M rev-parse $T)" ] || die "$WT is not at $T"
  [ "$(git -C $WT status --porcelain | wc -l)" = 0 ] || die "$WT is dirty"
  sha256sum "$0"; uptime; tmux ls
  echo "c++ $(c++ --version | head -1); uv $(uv --version); kernel $(uname -r)"
  lscpu | grep -E "Model name|^CPU\(s\)|Thread"; free -g | head -2
  for c in 0 15; do d=/sys/devices/system/cpu/cpu$c/cpufreq; echo "cpu$c governor $(cat $d/scaling_governor) max $(cat $d/cpuinfo_max_freq)"; done

  stage "frozen artifacts"
  for l in $L42 $L314 $L153; do grep -q '^EXIT=0$' $l || die "$l does not end EXIT=0"; done
  verify $L42 $B42/build-wheel/rollout_bench
  verify $L42 $W42/bench/rollout_bench.cpp
  verify $L42 $W42/bench/py_rollout_bench.py
  verify $L42 $W42/bench/rollout_compare.py
  verify $L314 $B314/build-wheel/rollout_bench
  verify $L314 $W314/bench/py_rollout_bench.py
  verify $L314 $W314/bench/rollout_compare.py
  verify $L153 $G153/bpg-wheel/embed_bench
  cmp $W42/bench/rollout_compare.py $WT/bench/rollout_compare.py || die "rollout_compare.py differs"
  cmp $W42/bench/rollout_bench.cpp $WT/bench/rollout_bench.cpp || die "rollout_bench.cpp differs"
  sha256sum $WHL | grep -q '^baad9327b049df11306300121d75f996a9753be2115c5ad01a8181f42646cfaa ' \
    || die "the 0.5.0 wheel is not the baseline's"
  VIRTUAL_ENV=$B42/pywheel uv pip freeze > $O/pywheel-freeze-now.txt
  cmp $B42/pywheel-freeze.txt $O/pywheel-freeze-now.txt || die "the 4.2.0 wheel venv changed"
  VIRTUAL_ENV=$B314/py040 uv pip freeze > $O/py040-freeze-now.txt
  cmp $B314/py040-freeze.txt $O/py040-freeze-now.txt || die "the 0.4.0 venv changed"
  grep -E "^(mj-franka|mujoco|numpy)==" $O/pywheel-freeze-now.txt $O/py040-freeze-now.txt
  for f in gap_notime.py embed_main.cpp; do
    git -C $M show 407a6a3:bench/pygap/$f > $O/src/$f || die "407a6a3:$f"; sha256sum $O/src/$f
  done

  stage "tools; the numpy 2.6.0 venv; embed_bench against the 0.5.0 wheel's archive"
  uv venv -q --python 3.12 --python-preference only-managed $O/tools \
    && VIRTUAL_ENV=$O/tools uv pip install -q cmake==4.5.1 ninja || die tools
  CMAKE=$O/tools/bin/cmake; export PATH=$O/tools/bin:$PATH
  grep -vE '^(mj-franka|numpy)==' $B42/pywheel-freeze.txt > $O/pins26.txt; echo numpy==2.6.0 >> $O/pins26.txt
  uv venv -q --python 3.12 --python-preference only-managed $O/py26 \
    && VIRTUAL_ENV=$O/py26 uv pip install -q "$WHL" -c $O/pins26.txt || die "numpy 2.6.0 venv"
  VIRTUAL_ENV=$O/py26 uv pip freeze > $O/py26-freeze.txt
  diff $B42/pywheel-freeze.txt $O/py26-freeze.txt
  [ "$(diff $B42/pywheel-freeze.txt $O/py26-freeze.txt | grep -c '^[<>]')" = 2 ] \
    || die "the numpy 2.6.0 venv differs from the baseline's in more than numpy"
  PY42=$B42/pywheel/bin/python
  cat > $O/src/CMakeLists.txt <<EOF
# #153's embed_bench (407a6a3, bench/pygap/CMakeLists.txt), alone, against the 0.5.0 wheel's archive.
cmake_minimum_required(VERSION 3.24)
project(i210_embed LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(mj_franka 0.5 CONFIG REQUIRED)
find_package(Python 3.12 COMPONENTS Interpreter Development.Embed REQUIRED)
include($WT/cmake/eigen.cmake)
set(FROZEN $WT/bench/rollout_bench.cpp)
add_executable(embed_bench embed_main.cpp \${FROZEN})
set_source_files_properties(\${FROZEN} PROPERTIES COMPILE_DEFINITIONS main=frozen_main)
target_link_libraries(embed_bench PRIVATE mj_franka::mj_franka Eigen3::Eigen Python::Python)
target_compile_options(embed_bench PRIVATE -ffp-contract=off)
mjf_link_mujoco(embed_bench)
EOF
  BP=$($PY42 -I -c 'import sys; print(sys.base_prefix)')
  SP42=$($PY42 -I -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')
  $CMAKE -S $O/src -B $O/build-embed42 -G Ninja -DCMAKE_BUILD_TYPE=Release -DEIGEN3_INCLUDE_DIR=$E \
    -DCMAKE_PREFIX_PATH="$($PY42 -I -c 'import mj_franka; print(mj_franka.get_cmake_dir())')" \
    -DPython_ROOT_DIR=$BP > $O/build-embed42.log 2>&1 \
    && $CMAKE --build $O/build-embed42 >> $O/build-embed42.log 2>&1 \
    || { tail -30 $O/build-embed42.log; die "embed_bench 4.2"; }
  sha256sum $O/build-embed42/embed_bench; ldd $O/build-embed42/embed_bench | grep -E "mujoco|python"

  SP314=$($B314/py040/bin/python -I -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')
  BP314=$($B314/py040/bin/python -I -c 'import sys; print(sys.base_prefix)')
  wrap() {  # wrap <name> <env assignments ...> -- <command ...>
    local f=$O/launch/$1.sh; shift
    { echo '#!/bin/sh'; printf 'exec env'; while [ "$1" != -- ]; do printf " '%s'" "$1"; shift; done
      shift; printf " '%s'" "$@"; echo ' "$@"'; } > $f
    chmod +x $f; echo "$f: $(tail -1 $f)"
  }
  wrap N42 PYTHONDONTWRITEBYTECODE=1 -- $B42/build-wheel/rollout_bench
  wrap P42 PYTHONDONTWRITEBYTECODE=1 -- $PY42 -I $W42/bench/py_rollout_bench.py
  wrap PN42 PYTHONDONTWRITEBYTECODE=1 -- $PY42 -I $O/src/gap_notime.py $W42/bench/py_rollout_bench.py
  wrap EM42 PYTHONDONTWRITEBYTECODE=1 PYTHONHOME=$BP PYTHONPATH=$SP42 MJF_EMBED=numpy,mujoco -- \
    $O/build-embed42/embed_bench
  wrap P26 PYTHONDONTWRITEBYTECODE=1 -- $O/py26/bin/python -I $W42/bench/py_rollout_bench.py
  wrap N314 PYTHONDONTWRITEBYTECODE=1 -- $B314/build-wheel/rollout_bench
  wrap P314 PYTHONDONTWRITEBYTECODE=1 -- $B314/py040/bin/python -I $W314/bench/py_rollout_bench.py
  wrap PN314 PYTHONDONTWRITEBYTECODE=1 -- $B314/py040/bin/python -I $O/src/gap_notime.py \
    $W314/bench/py_rollout_bench.py
  wrap EM314 PYTHONDONTWRITEBYTECODE=1 PYTHONHOME=$BP314 PYTHONPATH=$SP314 MJF_EMBED=numpy,mujoco -- \
    $G153/bpg-wheel/embed_bench

  stage "check: each arm once (impedance-free, 1 worker, 1 rep); digests per engine must agree"
  for a in N42 P42 PN42 EM42 P26 N314 P314 PN314 EM314; do
    case $a in *314) W=$W314 ;; *) W=$W42 ;; esac
    $O/launch/$a.sh impedance-free $W/python/mj_franka/models/panda/panda.xml panda 1 1 0 \
      > $O/check-$a.json 2> $O/check-$a.err || { cat $O/check-$a.err; die "check $a"; }
    echo "$a $(grep -o '"output_fnv1a": "[0-9a-f]*"' $O/check-$a.json) $(grep gap_notime $O/check-$a.err)"
  done
  [ "$(grep -ho '"output_fnv1a": "[0-9a-f]*"' $O/check-{N42,P42,PN42,EM42,P26}.json | sort -u | wc -l)" = 1 ] \
    || die "4.2.0 arms' digests differ"
  [ "$(grep -ho '"output_fnv1a": "[0-9a-f]*"' $O/check-{N314,P314,PN314,EM314}.json | sort -u | wc -l)" = 1 ] \
    || die "3.14.0 arms' digests differ"

  U=""; for w in 1 16; do for c in pool-free pool-contact impedance-free impedance-contact \
    impedance-free-trace impedance-contact-trace; do U="$U $c:panda:$w"; done; done
  CMP="$O/tools/bin/python -I $WT/bench/rollout_compare.py"
  cmpare() {  # cmpare <name> <pairs> <engine> <A arm> <B arm>
    local W=$W42; [ $3 = 314 ] && W=$W314
    quiet; stage "$1: A=$4 B=$5, mujoco $3, $2 pairs, CPUs 0-15"
    $CMP $O/$1 $2 0-15 $W/python/mj_franka/models A=$O/launch/$4.sh B=$O/launch/$5.sh $U || die $1
    stage "$1 done"
  }
  cmpare c1-n-p-42 $NP 42 N42 P42
  cmpare c2-n-p-314 $NP 314 N314 P314
  cmpare c3-n-pn-42 $NP 42 N42 PN42
  cmpare c4-n-pn-314 $NP 314 N314 PN314
  cmpare c5-n-em-42 $NP2 42 N42 EM42
  cmpare c6-n-em-314 $NP2 314 N314 EM314
  cmpare c7-p-p26-42 $NP2 42 P42 P26

  stage done; sha256sum $O/*/summary.json; uptime
  echo EXIT=0
} > "$R/$TS-i210.log" 2>&1
