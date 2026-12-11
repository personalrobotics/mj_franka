#!/usr/bin/env bash
# Before tagging a release (docs/releasing.md): build a wheel from this checkout, install it into a
# fresh venv, and from an empty directory outside the checkout run the README's commands, the
# franky offline check and the package version check. It is the local mirror of the release
# workflow's qualify job for one Python, and catches packaging faults that a development install
# hides.
#
#   tools/release_precheck.sh [python-version]      # default 3.12
set -euo pipefail

cd "$(dirname "$0")/.."
ROOT=$(pwd)
PY=${1:-3.12}
WORK=$(mktemp -d -t mj-franka-precheck.XXXXXX)
trap 'rm -rf "$WORK"' EXIT
want=$(sed -n 's/^version = "\(.*\)"$/\1/p' pyproject.toml)

echo "[precheck] mj-franka $want, $(git rev-parse --short HEAD)$(git diff --quiet HEAD || echo ' (dirty)'), Python $PY"
echo "[precheck] building the wheel"
uv build --wheel --python "$PY" --python-preference only-managed --out-dir "$WORK/dist" -q
wheel=$(ls "$WORK"/dist/mj_franka-"$want"-*.whl)
echo "[precheck] built $(basename "$wheel")"

echo "[precheck] installing into a fresh venv"
uv venv -q --python "$PY" --python-preference only-managed "$WORK/venv"
VIRTUAL_ENV="$WORK/venv" uv pip install -q "$wheel"
if VIRTUAL_ENV="$WORK/venv" uv pip freeze | grep -qi '^franky'; then
  echo "[precheck] FAIL: franky is installed"; exit 1
fi

# The documented commands call `python`, so the venv is activated, as in CI.
export VIRTUAL_ENV="$WORK/venv" PATH="$WORK/venv/bin:$PATH"
mkdir "$WORK/empty" && cd "$WORK/empty"
echo "[precheck] 1/3 version"
"$WORK/venv/bin/python" -I -c "import mj_franka, sys; v = mj_franka.__version__; print(' ', v); sys.exit(v != '$want')"
echo "[precheck] 2/3 the README's commands and outputs"
"$WORK/venv/bin/python" -I "$ROOT/tests/doc_check.py" "$ROOT/README.md"
echo "[precheck] 3/3 the franky offline check"
"$WORK/venv/bin/python" -I "$ROOT/tests/test_franky.py" "$WORK/franky-report.json" | tail -1
echo "[precheck] PASS"
