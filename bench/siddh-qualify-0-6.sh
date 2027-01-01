#!/usr/bin/env bash
# rc1 chain on siddh: smoke G1-G3 (1 pair), smoke G3 memory (1 repeat, 2 diag), then the full
# 30-pair G1-G3 and the full G3 memory; stops at the first run whose log does not end EXIT=0.
# Each run under flock ~/code/siddh-timing.lock, one at a time. Smokes are not results.
set -uo pipefail
M=$HOME/code/mj_franka R=$M/runs K=$M/.cache/rc1-0-6-0 C=88a5ff81b26baac0d36ee5e8156151f003670a2c
WHL=$K/mj_franka-0.6.0rc1-cp312-cp312-manylinux_2_27_x86_64.manylinux_2_28_x86_64.whl
ts() { sleep 2; date -u +%Y%m%dT%H%M%SZ; }
ok() { local l=$1; local e; e=$(grep '^EXIT=' "$l" | tail -1); echo "$(date -u +%FT%TZ) $l: ${e:-no EXIT line}"; [ "$e" = EXIT=0 ]; }
echo "chain start $(date -u +%FT%TZ) commit $C; load $(cut -d' ' -f1-3 /proc/loadavg)"; sha256sum $K/*
T=$(ts); cp $K/rc1-candidate-42.sh $R/$T-i105-rc1-smoke2.sh
PAIRS=1 flock $HOME/code/siddh-timing.lock bash $R/$T-i105-rc1-smoke2.sh $C 20261229T061617Z $WHL rc1-smoke2 $T
ok $R/$T-i105-rc1-smoke2.log || { echo CHAIN=smoke-g12-failed; exit 1; }
T=$(ts); cp $K/rc1-g3-memory-42.sh $R/$T-g3-memory.sh
REPEATS=1 DIAG=2 flock $HOME/code/siddh-timing.lock bash $R/$T-g3-memory.sh $C $T
ok $R/$T-g3-memory.log || { echo CHAIN=smoke-g3-failed; exit 1; }
echo "smoke G3 run $T (not a result)"
T=$(ts); cp $K/rc1-candidate-42.sh $R/$T-i105-rc1.sh
flock $HOME/code/siddh-timing.lock bash $R/$T-i105-rc1.sh $C 20261229T061617Z $WHL rc1 $T
ok $R/$T-i105-rc1.log || { echo CHAIN=g12-failed; exit 1; }
T=$(ts); cp $K/rc1-g3-memory-42.sh $R/$T-g3-memory.sh
flock $HOME/code/siddh-timing.lock bash $R/$T-g3-memory.sh $C $T
ok $R/$T-g3-memory.log || { echo CHAIN=g3-failed; exit 1; }
echo CHAIN=done
