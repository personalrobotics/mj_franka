#!/usr/bin/env bash
# #154: the standalone CI checks of SRC (a mj_franka checkout) with VENV's Python (PROTOCOL.md).
#   screen.sh VENV SRC OUT   writes OUT/<check>.txt, its JSON report where it has one, and OUT/rc.txt
V=$1 SRC=$2 OUT=$3; mkdir -p $OUT; cd $OUT
run() { n=$1; shift; "$V/bin/python" -I "$@" > $OUT/$n.txt 2>&1; echo "$n rc=$?" >> $OUT/rc.txt; }
: > $OUT/rc.txt
for t in motion motion_session cartesian cartesian_session joint_impedance fci_core fci_checks payload \
         impedance_axis impedance_frame torque_step impedance_native torque_session \
         cartesian_impedance_internal fci_stiffness_frame profiles models self_collision; do
  run $t $SRC/tests/test_$t.py $OUT/$t.json
done
run quickstart_fr3 -m mj_franka.quickstart --robot fr3
for r in panda fr3; do
  run mounted_tool_$r $SRC/examples/mounted_tool.py --robot $r --out $OUT/mounted-tool-$r.json
  run mpc_sphere_$r $SRC/examples/mpc_sphere.py --robot $r --out $OUT/mpc-sphere-$r.json
done
echo DONE >> $OUT/rc.txt
