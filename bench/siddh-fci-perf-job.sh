#!/usr/bin/env bash
# E7 (#58 PR 7; docs/fci.md#performance-e7). Build mj_franka at a worktree commit into a fresh venv with the pinned
# franky-sim and pylibfranka, then bench/fci_perf.py run <run dir>/e7 <args>.
# Usage: job.sh <run dir> <worktree> [fci_perf args]. Completion marker: EXIT= in the log.
set -u
R="$1"; W="$2"; shift 2; UV="$HOME/.local/bin/uv"
mkdir -p "$R" && cd "$R"
echo "start $(date -u +%FT%TZ) host $(hostname) load: $(cut -d" " -f1-3 /proc/loadavg)"
echo "kernel $(uname -r); $(lscpu | grep 'Model name')"
echo "commit $(git -C "$W" rev-parse HEAD) dirty=$(git -C "$W" status --porcelain | wc -l)"
"$UV" venv -q --python 3.12 --python-preference only-managed "$R/venv" || exit 2
echo "== $(date -u +%T) build and install"
"$UV" pip install -q --python "$R/venv/bin/python" "$W" -r "$W/tests/requirements-fci-franky-sim.txt" || exit 3
"$UV" pip freeze --python "$R/venv/bin/python" > "$R/freeze.txt"
grep -iE "^(franky|pylibfranka|mj-franka|mujoco|numpy|pin)" "$R/freeze.txt"
mkdir -p "$R/cwd" && cd "$R/cwd"
echo "== $(date -u +%T) E7: fci_perf.py $*"
"$R/venv/bin/python" -I "$W/bench/fci_perf.py" run "$R/e7" "$@"
E7=$?; echo "e7_exit=$E7"
echo "end $(date -u +%FT%TZ) load: $(cut -d" " -f1-3 /proc/loadavg)"
exit $E7
