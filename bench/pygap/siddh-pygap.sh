#!/usr/bin/env bash
# The Python/native gap study on 0.4.0 (bench/pygap/README.md), on siddh, for a tmux session:
#
#   cp bench/pygap/siddh-pygap.sh runs/<TS>-pygap.sh
#   bash runs/<TS>-pygap.sh <tools commit> <v0.4.0 commit> <baseline TS> <TS>
#
# Reads #105's frozen baseline run (runs/<baseline TS>-i105-baseline: the 0.4.0 wheel's venv, its
# wheel-linked rollout_bench, the instrument's worktree), checked against the sha256 it logged,
# and never writes there. Stages, stopping at the first operational failure:
#   1. tools; v0.4.0's extension built from source on this host twice, as released and with
#      bench/pygap/patch_binding.py's timers, each in a venv pinned to the 0.4.0 venv's packages;
#      bench/pygap built against the wheel's archive and against the source build's
#   2. linkage report (no timing): compilers, dynamic sections, exported symbols, PLT slots
#   3. factorial controls: bench/rollout_compare.py, unchanged, on the frozen instrument's work,
#      4 units, $PAIRS pairs each (10 by default)
#   4. the mjcb_time control (bench/pygap/gap_notime.py): the released Python path, and the
#      frozen instrument under an embedded import, with the hook mujoco's import sets cleared;
#      bench/rollout_compare.py on #105's 12 Python units, $PAIRS pairs, against native and,
#      unchanged, against the released Python path
#   5. sweeps of candidate count and horizon: released wheel, the timed source build, and the
#      released wheel with the hook cleared
# Progress: one line per pair; stall threshold 20 minutes on the log. Completion marker: EXIT= at
# the log's end (0 done, 1 an operational failure). Outputs: runs/<TS>-pygap/.
set -uo pipefail
G=$1 V=$2 BTS=$3 TS=$4 NP=${PAIRS:-10} NS=${SWEEP_PAIRS:-5}
export PATH=$HOME/.local/bin:$PATH
M=$HOME/code/mj_franka R=$M/runs O=$R/$TS-pygap LOG=$R/$TS-pygap.log E=$M/.cache/eigen-3.4.0
BO=$R/$BTS-i105-baseline BLOG=$R/$BTS-i105-baseline.log
[ -e "$O" ] && { echo "$O exists; runs are never overwritten"; exit 1; }
mkdir -p "$O/launch"
stage() { echo "== $(date -u +%T) $*; load $(cut -d' ' -f1-3 /proc/loadavg)"; }
die() { echo "FAILED: $*"; echo EXIT=1; exit 1; }
{
  stage "start: tools $G, v0.4.0 $V, baseline run $BTS, host $(hostname)"; date -u +%FT%TZ
  sha256sum "$0"
  echo "c++ $(c++ --version | head -1); uv $(uv --version); kernel $(uname -r)"
  cat /proc/cmdline
  lscpu | grep -E "Model name|^CPU\(s\)|Thread|L3"; tmux ls
  for c in 0 1 15; do
    d=/sys/devices/system/cpu/cpu$c/cpufreq
    echo "cpu$c governor $(cat $d/scaling_governor) epp $(cat $d/energy_performance_preference 2>/dev/null) prefcore $(cat $d/amd_pstate_prefcore_ranking 2>/dev/null) highest $(cat $d/amd_pstate_highest_perf 2>/dev/null) max $(cat $d/cpuinfo_max_freq)"
  done
  echo "boost $(cat /sys/devices/system/cpu/cpufreq/boost 2>/dev/null)"
  echo "ranking 0-15: $(for c in $(seq 0 15); do cat /sys/devices/system/cpu/cpu$c/cpufreq/amd_pstate_prefcore_ranking 2>/dev/null; done | tr '\n' ' ')"

  stage "frozen baseline: $BO"
  grep -q '^EXIT=0$' $BLOG || die "the baseline log does not end EXIT=0"
  WA=$(sed -n 's/.*exec .* -I \(.*\)\/bench\/py_rollout_bench.py.*/\1/p' $BLOG)
  NWA=$BO/build-wheel/rollout_bench PY040=$BO/py040/bin/python
  for f in $NWA $WA/bench/rollout_bench.cpp $WA/bench/py_rollout_bench.py $WA/bench/rollout_compare.py; do
    h=$(sha256sum $f | cut -d' ' -f1)
    grep -q "^$h  $f$" $BLOG || die "$f does not match the sha256 the baseline logged"
    echo "verified $h  $f"
  done
  VIRTUAL_ENV=$BO/py040 uv pip freeze > $O/py040-freeze-now.txt
  cmp $BO/py040-freeze.txt $O/py040-freeze-now.txt || die "the 0.4.0 venv changed"
  WG=$HOME/code/mj_franka-wt-${G:0:7}-pygap
  [ -d $WG ] || git -C $M worktree add -q --detach $WG $G || die "worktree $G"
  [ "$(git -C $WG rev-parse HEAD)" = "$(git -C $M rev-parse $G)" ] || die "$WG is not at $G"
  [ "$(git -C $WG status --porcelain | wc -l)" = 0 ] || die "$WG is dirty"
  cmp "$0" $WG/bench/pygap/siddh-pygap.sh || die "this script is not $G's"
  cmp $WA/bench/rollout_bench.cpp $WG/bench/rollout_bench.cpp || die "instrument differs"
  git -C $M diff --quiet $V $(git -C $WA rev-parse HEAD) -- src include python cmake CMakeLists.txt \
    pyproject.toml || die "$V's library differs from the baseline's"
  PG=$WG/bench/pygap

  uv venv -q --python 3.12 --python-preference only-managed $O/tools \
    && VIRTUAL_ENV=$O/tools uv pip install -q cmake==4.5.1 ninja || die tools
  CMAKE=$O/tools/bin/cmake
  export PATH=$O/tools/bin:$PATH
  grep -v '^mj-franka==' $BO/py040-freeze.txt > $O/pins.txt
  for name in pysrc pytimed; do
    W=$HOME/code/mj_franka-wt-${V:0:7}-$name-$TS
    git -C $M worktree add -q --detach $W $V || die "worktree $W"
    [ $name = pytimed ] && { $PY040 -I $PG/patch_binding.py $W || die patch; git -C $W diff --stat; }
    stage "build $name from $W"
    uv venv -q --python 3.12 --python-preference only-managed $O/$name \
      && VIRTUAL_ENV=$O/$name uv pip install -q "$W" -c $O/pins.txt \
        -C cmake.define.EIGEN3_INCLUDE_DIR=$E -C build-dir=$O/build-$name > $O/build-$name.log 2>&1 \
      || { tail -30 $O/build-$name.log; die "build $name"; }
    VIRTUAL_ENV=$O/$name uv pip freeze > $O/$name-freeze.txt
    [ "$(diff $BO/py040-freeze.txt $O/$name-freeze.txt | grep -c '^[<>]')" = 2 ] \
      || { diff $BO/py040-freeze.txt $O/$name-freeze.txt; die "$name's venv differs in more than mj-franka"; }
    $O/$name/bin/python -I -c 'import mj_franka._core as c; print(c.__file__, "timers", hasattr(c, "_gap_last"))'
  done
  BP=$($PY040 -I -c 'import sys; print(sys.base_prefix)')
  SP=$($PY040 -I -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')
  for side in wheel:py040:$BO/py040 src:pysrc:$O/pysrc; do
    IFS=: read tag _ venv <<< "$side"
    CD=$($venv/bin/python -I -c 'import mj_franka; print(mj_franka.get_cmake_dir())')
    stage "bench/pygap against the $tag archive ($CD)"
    $CMAKE -S $PG -B $O/bpg-$tag -G Ninja -DCMAKE_BUILD_TYPE=Release -DEIGEN3_INCLUDE_DIR=$E \
      -DCMAKE_PREFIX_PATH="$CD" -DPython_ROOT_DIR=$BP > $O/bpg-$tag.log 2>&1 \
      && $CMAKE --build $O/bpg-$tag >> $O/bpg-$tag.log 2>&1 || { tail -30 $O/bpg-$tag.log; die "bpg $tag"; }
    sha256sum $O/bpg-$tag/{gap_bench,embed_bench,dl_bench,libgap_frozen.so}
  done
  BW=$O/bpg-wheel BS=$O/bpg-src
  wrap() {  # wrap <name> <env assignments ...> -- <command ...>
    local f=$O/launch/$1.sh; shift
    { echo '#!/bin/sh'; printf 'exec env'; while [ "$1" != -- ]; do printf " '%s'" "$1"; shift; done
      shift; printf " '%s'" "$@"; echo ' "$@"'; } > $f
    chmod +x $f; echo "$f: $(tail -1 $f)"
  }
  EMB="PYTHONHOME=$BP PYTHONPATH=$SP"
  wrap embed-none -- $BW/embed_bench
  wrap embed-init $EMB MJF_EMBED= -- $BW/embed_bench
  wrap embed-numpy $EMB MJF_EMBED=numpy -- $BW/embed_bench
  wrap embed-mujoco $EMB MJF_EMBED=numpy,mujoco -- $BW/embed_bench
  wrap embed-all $EMB MJF_EMBED=numpy,mujoco,mj_franka -- $BW/embed_bench
  wrap embed-mujoco-notime "PYTHONHOME=$BP" "PYTHONPATH=$SP:$PG" MJF_EMBED=numpy,mujoco,gap_notime \
    -- $BW/embed_bench
  wrap dl MJF_GAP_FROZEN=$BW/libgap_frozen.so -- $BW/dl_bench
  wrap pydl-bare MJF_GAP_FROZEN=$BW/libgap_frozen.so -- $PY040 -I $PG/py_dl.py
  wrap pydl-all MJF_GAP_FROZEN=$BW/libgap_frozen.so MJF_GAP_IMPORTS=numpy,mujoco,mj_franka -- \
    $PY040 -I $PG/py_dl.py
  wrap py040 -- $PY040 -I $WA/bench/py_rollout_bench.py
  wrap py040-notime -- $PY040 -I $PG/gap_notime.py $WA/bench/py_rollout_bench.py
  wrap src-native -- $BS/embed_bench
  wrap pysrc -- $O/pysrc/bin/python -I $WA/bench/py_rollout_bench.py
  wrap pytimed -- $O/pytimed/bin/python -I $WA/bench/py_rollout_bench.py
  wrap gap-wheel -- $BW/gap_bench
  wrap gap-py040 MJF_GAP_MXCSR=$BW/libgap_mxcsr.so -- $PY040 -I $PG/gap_bench.py
  wrap gap-src -- $BS/gap_bench
  wrap gap-py040-notime MJF_GAP_MXCSR=$BW/libgap_mxcsr.so -- $PY040 -I $PG/gap_notime.py \
    $PG/gap_bench.py
  wrap gap-pytimed MJF_GAP_MXCSR=$BW/libgap_mxcsr.so -- $O/pytimed/bin/python -I $PG/gap_bench.py

  stage "linkage report"
  {
    EXT=$(ls $BO/py040/lib/python3.12/site-packages/mj_franka/_core*.so)
    ARC=$($PY040 -I -c 'import mj_franka; print(mj_franka.get_library())')
    SEXT=$(ls $O/pysrc/lib/python3.12/site-packages/mj_franka/_core*.so)
    for f in $EXT $ARC $SEXT $NWA $BW/gap_bench $BW/libgap_frozen.so; do
      echo "### $f"; sha256sum $f
      readelf -p .comment $f 2>/dev/null | grep -v "^$" | sort | uniq -c | head -8
    done
    for f in $EXT $SEXT $BW/libgap_frozen.so $NWA $BW/embed_bench; do
      echo "### dynamic: $f"; readelf -d $f | grep -E "NEEDED|RUNPATH|RPATH|FLAGS|SYMBOLIC|BIND_NOW"
      echo "exported mj_franka:: functions: $(nm -D --defined-only -C $f 2>/dev/null | grep -c ' T mj_franka::')"
      echo "PLT slots: $(readelf -r $f | grep -c JUMP_SLOT), to mj_franka::: $(readelf -rW $f | grep JUMP_SLOT | c++filt | grep -c 'mj_franka::')"
      ldd $f | grep -E "mujoco|stdc|gcc_s|libm\.|python"
    done
    echo "### mj_franka:: text symbol sizes, archive against the extension"
    nm -C -S --defined-only $ARC 2>/dev/null | awk '$3 ~ /[Tt]/' | grep 'mj_franka::' \
      | awk '{s=$2; $1=$2=$3=""; print $0 "\t" s}' | sort -u > $O/sizes-archive.txt
    nm -C -S --defined-only $EXT | awk '$3 ~ /[Tt]/' | grep 'mj_franka::' \
      | awk '{s=$2; $1=$2=$3=""; print $0 "\t" s}' | sort -u > $O/sizes-extension.txt
    echo "archive $(wc -l < $O/sizes-archive.txt), extension $(wc -l < $O/sizes-extension.txt), both with equal size $(comm -12 $O/sizes-archive.txt $O/sizes-extension.txt | wc -l)"
    sha256sum $BO/py040/lib/python3.12/site-packages/mujoco/libmujoco.so.3.14.0
  } > $O/linkage.txt 2>&1
  cat $O/linkage.txt

  U="pool-contact:panda:1 impedance-contact:panda:1 pool-contact:panda:16 impedance-contact:panda:16"
  CMP="$O/tools/bin/python -I $WA/bench/rollout_compare.py"
  MD=$WA/python/mj_franka/models L=$O/launch
  for f in "embed-none:$NWA" "embed-init:$NWA" "embed-numpy:$NWA" "embed-mujoco:$NWA" \
      "embed-all:$NWA" "embed-mujoco-notime:$NWA" "dl:$NWA" "pydl-bare:$NWA" "pydl-all:$NWA" \
      "py040:$NWA" \
      "pysrc:$L/src-native.sh" "pytimed:$L/pysrc.sh"; do
    b=${f%%:*} a=${f#*:}
    stage "factorial $b against $(basename $a), 4 units, $NP pairs, CPUs 0-15"
    $CMP $O/f-$b $NP 0-15 $MD A=$a B=$L/$b.sh $U || die "factorial $b"
  done

  U12=""
  for w in 1 16; do for c in pool-free pool-contact impedance-free impedance-contact \
      impedance-free-trace impedance-contact-trace; do U12="$U12 $c:panda:$w"; done; done
  for f in "py040-notime:$NWA" "py040-notime:$L/py040.sh" "py040:$NWA"; do
    b=${f%%:*} a=${f#*:}
    stage "mjcb_time control: $b against $(basename $a), 12 units, $NP pairs, CPUs 0-15"
    $CMP $O/c-$b-vs-$(basename $a .sh) $NP 0-15 $MD A=$a B=$L/$b.sh $U12 || die "control $b"
    grep -h "gap_notime" $O/c-$b-vs-$(basename $a .sh)/*.err | sed 's/0x[0-9a-f]*/<addr>/' | sort | uniq -c
  done

  PTS=""
  for k in pool impedance; do
    for n in 1 4 16 64; do for T in 10 100 1000 3000; do PTS="$PTS $k:free:$n:$T:1"; done; done
    for n in 16 64; do PTS="$PTS $k:free:$n:1000:16"; done
  done
  SW="$PY040 -I $PG/sweep.py"
  stage "sweep: released wheel, native against Python, $NS pairs, CPUs 0-15"
  $SW $O/s-wheel $NS 0-15 $MD/panda/panda.xml panda A=$L/gap-wheel.sh B=$L/gap-py040.sh $PTS \
    || die "sweep wheel"
  stage "sweep: timed source build, native against Python, $NS pairs, CPUs 0-15"
  $SW $O/s-timed $NS 0-15 $MD/panda/panda.xml panda A=$L/gap-src.sh B=$L/gap-pytimed.sh $PTS \
    || die "sweep timed"
  stage "sweep: released wheel with mjcb_time cleared, native against Python, $NS pairs, CPUs 0-15"
  $SW $O/s-notime $NS 0-15 $MD/panda/panda.xml panda A=$L/gap-wheel.sh B=$L/gap-py040-notime.sh \
    $PTS || die "sweep notime"

  stage done; sha256sum $O/*/summary.json
  echo EXIT=0
} > "$LOG" 2>&1
