#!/usr/bin/env bash
# Build the baseline harness against the pinned mj_assembly checkout (its planner/arm.hpp
# verbatim), the MuJoCo and ssik wheels of that checkout's environment, and the pinned Eigen.
# Flags are assembly's planner build (planner/build.py): -O2 -DNDEBUG -ffp-contract=off -std=c++20,
# with OpenMP where the compiler has it. Usage: build.sh <out_dir>; prints the binary path.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
CACHE=${MJF_CACHE:-$ROOT/.cache}
OUT=${1:?usage: build.sh <out_dir>}
mkdir -p "$OUT" && OUT=$(cd "$OUT" && pwd)
ASM=$CACHE/mj_assembly
EIGEN=$CACHE/eigen-$(python3 -c "import json;print(json.load(open('$ROOT/reference/pin.json'))['eigen']['version'])")
FLAGS=$(python3 -c "import json;print(' '.join(json.load(open('$ROOT/reference/pin.json'))['flags']))")
read -r MUJOCO SSIK_INC < <(cd "$ASM" && uv run --frozen python -c \
  "import mujoco,os,ssik.cpp;print(os.path.dirname(mujoco.__file__), ssik.cpp.get_include())")
CXX=${CXX:-c++}
mkdir -p "$OUT"
INCLUDES=(-I"$ASM/planner" -I"$MUJOCO/include" -I"$SSIK_INC" -I"$EIGEN")
if [ "$(uname)" = Darwin ]; then
  LIB=$(ls "$MUJOCO"/libmujoco.*.dylib)
  # The wheel's dylib has a framework-relative install name (as in planner/build.py).
  mkdir -p "$OUT/mujoco.framework/Versions/A"
  ln -sf "$LIB" "$OUT/mujoco.framework/Versions/A/$(basename "$LIB")"
  OMP=()  # Apple clang ships no OpenMP runtime: the harness runs one worker here
  LINK=("$LIB" -Wl,-rpath,"$OUT")
else
  LIB=$(ls "$MUJOCO"/libmujoco.so.*)
  OMP=(-fopenmp)
  LINK=("$LIB" -Wl,-rpath,"$MUJOCO")
fi
# shellcheck disable=SC2086
"$CXX" $FLAGS ${OMP[@]+"${OMP[@]}"} "${INCLUDES[@]}" "$ROOT/reference/baseline.cpp" "${LINK[@]}" \
  -o "$OUT/baseline"
echo "$OUT/baseline"
