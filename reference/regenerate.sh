#!/usr/bin/env bash
# Regenerate the frozen assembly reference from a clean checkout (issue #1):
#   fetch the pinned sources, export the scene, build the baseline, roll out the committed plan,
#   build the corpus and traces, and write a manifest of every input and output digest.
#
#   reference/regenerate.sh [label]     # label defaults to the short host name
#
# Writes reference/out/<label>/. If reference/data/<label>/manifest.json is committed, exits 1
# unless every regenerated reference file matches it byte for byte.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
CACHE=${MJF_CACHE:-$ROOT/.cache}
LABEL=${1:-$(hostname -s)}
OUT=$ROOT/reference/out/$LABEL
ASM=$CACHE/mj_assembly
echo "regenerate: $(date -u +%FT%TZ) host $(hostname -s) label $LABEL commit $(git -C "$ROOT" rev-parse HEAD)"

"$ROOT/reference/fetch.sh"
rm -rf "$OUT"
mkdir -p "$OUT"
(cd "$ROOT" && uv run --project "$ASM" --frozen python reference/export_scene.py "$ASM" "$OUT/scene")
"$ROOT/reference/build.sh" "$OUT/build"
mkdir -p "$OUT/rollout"
# The committed plan was made on macOS arm64; elsewhere it may not replay, which manifest.py records.
"$OUT/build/baseline" rollout "$OUT/scene" "$OUT/rollout" || true
"$OUT/build/baseline" reference "$OUT/scene" "$OUT/reference"
COMMITTED=$ROOT/reference/data/$LABEL/manifest.json
[ -f "$COMMITTED" ] || COMMITTED=""
(cd "$ROOT" && uv run --project "$ASM" --frozen python reference/manifest.py "$OUT" "$COMMITTED")
