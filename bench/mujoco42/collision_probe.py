"""#154: the tool-T contacts one engine generates at recorded positions, against exact geometry.

    python -I collision_probe.py <corpus> <diverge.npz> <step> [<box geom>]

Sets qpos to the positions at the start of <step> in a diverge.py recording (the same positions in
every engine), runs collision detection only (mj_kinematics, mj_collision; no dynamics), and prints
the tool's contacts with <box geom> (default: the first box it touches there): count, depth,
height and normal. Then the exact answer for a vertical cylinder against an upright box, which
reduces to a disk against a rectangle in the box's plane (both axes vertical to within the
printed tilt): the region (face or corner), the depth and the normal, tool to box as MuJoCo's
contact frame has it for the pair (tool, box). Needs only mujoco and numpy, so any release can run it
(the #154 bisection: 3.14.0 to 4.2.0).
"""

import json
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import build_pusht  # noqa: E402

corpus, rec, step = Path(sys.argv[1]), np.load(sys.argv[2]), int(sys.argv[3])
m = build_pusht.build(corpus)
d = mujoco.MjData(m)
tool = m.geom("tool").id
d.qpos[:] = rec["qpos"][step - 1]
mujoco.mj_kinematics(m, d)
mujoco.mj_collision(m, d)
cons = [c for c in d.contact[:d.ncon] if tool in (c.geom1, c.geom2)]
box = int(sys.argv[4]) if len(sys.argv) > 4 else next(
    (int(c.geom2 if c.geom1 == tool else c.geom1) for c in cons
     if m.geom_type[c.geom2 if c.geom1 == tool else c.geom1] == mujoco.mjtGeom.mjGEOM_BOX), None)
out = {"mujoco": mujoco.__version__, "step": step, "box_geom": box, "contacts": []}
for c in cons:
    other = c.geom2 if c.geom1 == tool else c.geom1
    if other != box:
        continue
    sign = 1.0 if c.geom1 == tool else -1.0  # frame[0:3] points from geom1 to geom2
    out["contacts"].append({"depth": -float(c.dist), "z": float(c.pos[2]),
                            "normal_tool_to_box": (sign * c.frame[:3]).round(6).tolist()})
if box is not None:
    R, BR = d.geom_xmat[tool].reshape(3, 3), d.geom_xmat[box].reshape(3, 3)
    r = m.geom_size[tool][0]
    e = m.geom_size[box][:2]
    p = (BR.T @ (d.geom_xpos[tool] - d.geom_xpos[box]))[:2]
    tilt = float(np.arccos(min(1.0, abs((BR.T @ R[:, 2])[2]))))
    if np.all(np.abs(p) <= e):
        k = int(np.argmin(e - np.abs(p)))
        n = np.zeros(2)
        n[k] = np.sign(p[k])
        depth, region = r + (e[k] - abs(p[k])), "inside"
    else:
        q = np.clip(p, -e, e)
        v = p - q
        n, depth = v / np.linalg.norm(v), r - np.linalg.norm(v)
        region = "corner" if np.all(np.abs(p) > e) else "face"
    nw = -(BR @ np.array([n[0], n[1], 0.0]))  # box-to-tool reversed: tool to box
    out["exact"] = {"region": region, "depth": float(depth), "normal_tool_to_box": nw.round(6).tolist(),
                    "axis_tilt_rad": tilt}
    for c in out["contacts"]:
        c["angle_to_exact_deg"] = float(np.degrees(np.arccos(np.clip(np.dot(c["normal_tool_to_box"], nw), -1, 1))))
print(json.dumps(out))
