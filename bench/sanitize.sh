#!/usr/bin/env bash
# The library and the Mpc programs under AddressSanitizer and ThreadSanitizer, each its own build
# (docs/async_mpc.md, "Qualification": the C++ schedule test under ASan and TSan, as a separate job
# from timing). Not a timing job: run it on any host, alone or after the timing stages.
#
#   bash bench/sanitize.sh <source tree> <out dir> [asan|tsan|all]
#
# PY is a Python whose site-packages hold the pinned mujoco wheel (cmake/mujoco.cmake; default
# python3), CMAKE a cmake (default cmake; Ninja is used when on PATH), JOBS the build's parallelism
# (default: every CPU). For each sanitizer:
#   1. the library (MJF_TESTS=OFF) built with -fsanitize=<s> -fno-omit-frame-pointer -g -O1 and
#      installed into <out dir>/<s>/prefix. With GCC, ASan adds --param=asan-globals=0: GCC 13's
#      ASan metadata for the internal-linkage constants of franka_rate.hpp points into sections
#      the linker discards, so the downstream link fails. Heap, stack and use-after-free checks
#      are unaffected; overflows of global arrays go unchecked under GCC only;
#   2. examples/downstream against that install, with the same flags: mpc_checks (the executor's
#      schedule, fallbacks, shutdown, final checkpoint, termination), mpc_handoff (SphereMpc's
#      deterministic schedule), mpc_sphere (the C++ sphere planner on Mpc against SphereMpc),
#      mpc_controls (every control and both arms) and mpc_observe (observation mode, #103);
#   3. each program run once, with halt_on_error=1 (ASan with leak detection where the platform
#      has it; TSan with bench/tsan.supp, and on Linux with address randomization off), its output in <out dir>/<s>/<program>.log and its report in <program>.json.
# <out dir>/<s>/summary.json lists each program's exit status and the sanitizer reports found in
# its log ("ERROR: AddressSanitizer", "ERROR: LeakSanitizer", "WARNING: ThreadSanitizer"), and
# <out dir>/summary.json both sanitizers'. Exit status 0 only if every program exited 0 with no
# report; 1 if one did not; 2 if a build failed. A program's own checks still apply: exit 1 from
# a failed check is a failure here too.
set -uo pipefail
SRC=$(cd "$1" && pwd) OUT=$2 WHICH=${3:-all}
PY=${PY:-python3} CMAKE=${CMAKE:-cmake}
JOBS=${JOBS:-$(getconf _NPROCESSORS_ONLN 2>/dev/null || echo 4)}
case $WHICH in asan) SANS=address ;; tsan) SANS=thread ;; all) SANS="address thread" ;;
  *) echo "usage: bash bench/sanitize.sh <source tree> <out dir> [asan|tsan|all]"; exit 2 ;; esac
PROGRAMS="mpc_checks mpc_handoff mpc_sphere mpc_controls mpc_observe"
GEN=""; command -v ninja > /dev/null && GEN="-G Ninja"
mkdir -p "$OUT"; OUT=$(cd "$OUT" && pwd)
say() { echo "== $(date -u +%T) $*"; }
say "source $SRC ($(git -C "$SRC" rev-parse HEAD 2>/dev/null || echo 'not a git tree'), dirty $(
  git -C "$SRC" status --porcelain 2>/dev/null | wc -l | tr -d ' ')); sanitizers $SANS; jobs $JOBS"
echo "c++ $(c++ --version | head -1); $("$CMAKE" --version | head -1); mujoco $("$PY" -I -c 'import mujoco; print(mujoco.__version__)')"
FAILED=0
for SAN in $SANS; do
  S=$OUT/$( [ $SAN = address ] && echo asan || echo tsan )
  [ -e "$S" ] && { echo "$S exists; runs are never overwritten"; exit 2; }
  mkdir -p "$S"
  FLAGS="-fsanitize=$SAN -fno-omit-frame-pointer -g -O1"
  [ $SAN = address ] && c++ --version | head -1 | grep -qv clang && FLAGS="$FLAGS --param=asan-globals=0"
  say "$SAN: the library ($FLAGS)"
  "$CMAKE" -S "$SRC" -B "$S/build" $GEN -DCMAKE_BUILD_TYPE=RelWithDebInfo -DMJF_TESTS=OFF \
    -DCMAKE_CXX_FLAGS="$FLAGS" -DCMAKE_CXX_FLAGS_RELWITHDEBINFO="" \
    -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=$SAN" -DCMAKE_SHARED_LINKER_FLAGS="-fsanitize=$SAN" \
    -DMJF_PYTHON_EXECUTABLE="$PY" -DCMAKE_INSTALL_PREFIX="$S/prefix" > "$S/build.log" 2>&1 \
    && "$CMAKE" --build "$S/build" -j "$JOBS" >> "$S/build.log" 2>&1 \
    && "$CMAKE" --install "$S/build" >> "$S/build.log" 2>&1 \
    || { tail -30 "$S/build.log"; echo "FAILED: the $SAN library build"; exit 2; }
  say "$SAN: examples/downstream's $PROGRAMS"
  "$CMAKE" -S "$SRC/examples/downstream" -B "$S/build-downstream" $GEN \
    -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_CXX_FLAGS="$FLAGS" -DCMAKE_CXX_FLAGS_RELWITHDEBINFO="" \
    -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=$SAN" -DCMAKE_SHARED_LINKER_FLAGS="-fsanitize=$SAN" \
    -DCMAKE_PREFIX_PATH="$S/prefix" -DMJF_PYTHON_EXECUTABLE="$PY" > "$S/build-downstream.log" 2>&1 \
    && "$CMAKE" --build "$S/build-downstream" -j "$JOBS" --target $PROGRAMS \
      >> "$S/build-downstream.log" 2>&1 \
    || { tail -30 "$S/build-downstream.log"; echo "FAILED: the $SAN downstream build"; exit 2; }
  echo "warnings: library $(grep -c 'warning:' "$S/build.log"), downstream $(grep -c 'warning:' "$S/build-downstream.log")"
  export ASAN_OPTIONS=halt_on_error=1:abort_on_error=0:detect_stack_use_after_return=1:strict_init_order=1
  case $(uname -s) in Linux) ASAN_OPTIONS=$ASAN_OPTIONS:detect_leaks=1 ;; esac
  export TSAN_OPTIONS=halt_on_error=1:second_deadlock_stack=1:suppressions=$(cd "$(dirname "$0")" && pwd)/tsan.supp
  # TSan maps its shadow at fixed addresses; with Linux's high mmap randomization it aborts at
  # start ("unexpected memory mapping"), so its programs run with randomization off.
  RUN=""; [ $SAN = thread ] && [ "$(uname -s)" = Linux ] && RUN="setarch $(uname -m) -R"
  { echo "{"; first=1
    for P in $PROGRAMS; do
      say "$SAN: run $P" >&2
      t0=$(date +%s)
      $RUN "$S/build-downstream/$P" --out "$S/$P.json" > "$S/$P.log" 2>&1
      rc=$?
      n=$(grep -cE "ERROR: (Address|Leak)Sanitizer|WARNING: ThreadSanitizer" "$S/$P.log")
      echo "$P: exit $rc, $n sanitizer reports, $(( $(date +%s) - t0 )) s; $(tail -1 "$S/$P.log")" >&2
      [ "$rc" = 0 ] && [ "$n" = 0 ] || FAILED=1
      [ $first = 1 ] || echo ","; first=0
      printf '"%s": {"exit": %d, "sanitizer_reports": %d, "seconds": %d}' "$P" "$rc" "$n" \
        $(( $(date +%s) - t0 ))
    done; echo; echo "}"; } > "$S/summary.json.tmp" && mv "$S/summary.json.tmp" "$S/summary.json"
  cat "$S/summary.json"
done
{ echo "{"; first=1
  for s in asan tsan; do
    [ -e "$OUT/$s/summary.json" ] || continue
    [ $first = 1 ] || echo ","; first=0
    printf '"%s": ' $s; cat "$OUT/$s/summary.json"
  done; echo "}"; } > "$OUT/summary.json.tmp" && mv "$OUT/summary.json.tmp" "$OUT/summary.json"
say "done: $([ $FAILED = 0 ] && echo 'every program clean' || echo 'a program failed or reported')"
exit $FAILED
