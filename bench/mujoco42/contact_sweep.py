"""#154: how often each engine's tool-T contact normals disagree with exact geometry, over every
physics step of a plan as executed (the corpus edges, replayed from their boundaries in 3.14).

    python -I contact_sweep.py record <X> <corpus> <qpos.npy>      # 3.14 only: the executed positions
    python -I contact_sweep.py probe  <X> <corpus> <qpos.npy> <out.json>   # each engine, collision only

probe sets each recorded qpos, runs mj_kinematics + mj_collision (no dynamics), and for every
tool-box contact compares the normal with the exact disk-against-rectangle normal (both axes
vertical; collision_probe.py's computation), and the depth with the exact depth.
"""
import json, sys
from pathlib import Path
import numpy as np
import mujoco

X, corpus = Path(sys.argv[2]), Path(sys.argv[3])
sys.path.insert(0, str(X)); import build_pusht  # noqa: E402
m = build_pusht.build(corpus); d = mujoco.MjData(m)
nq, nv, nu, A, n = map(int, (corpus / "items.txt").read_text().split("\n")[0].split())

if sys.argv[1] == "record":
    import mj_franka
    cfg = mj_franka.Config.panda(); cfg.fingers, cfg.reflex_site = ["", ""], "flange"
    ctl = mj_franka.Controller(mj_franka.Panda(m, cfg))
    P = np.fromfile(corpus / "physics.f64", "<f8").reshape(n, -1)
    C = np.fromfile(corpus / "controller.f64", "<f8").reshape(n, 36)
    Q = np.fromfile(corpus / "targets.f64", "<f8").reshape(n, A, 7)
    rows = []
    for i in range(n):
        p = P[i]; mujoco.mj_resetData(m, d); d.time = p[0]
        d.qpos[:], d.qvel[:], d.ctrl[:] = p[1:1 + nq], p[1 + nq:1 + nq + nv], p[1 + nq + nv:]
        mujoco.mj_forward(m, d); ctl.restore(np.ascontiguousarray(C[i]))
        for t in range(A):
            ctl.begin_tick(d, np.ascontiguousarray(Q[i, t])); stop = False
            for _ in range(cfg.substeps):
                rows.append(np.r_[i, d.qpos])  # positions at which this step's collision runs
                mujoco.mj_step1(m, d); ctl.after_step1(d); mujoco.mj_step2(m, d)
                if ctl.after_step2(d): stop = True; break
            if stop: break
            ctl.limit_use(d); mujoco.mj_forward(m, d)
    np.save(sys.argv[4], np.array(rows)); print(len(rows), "steps", mujoco.__version__)
    sys.exit()

rows = np.load(sys.argv[4]); tool = m.geom("tool").id; r = m.geom_size[tool][0]
boxes = {g for g in range(m.ngeom) if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX
         and m.body(int(m.geom_bodyid[g])).name.startswith("tee")}
angles, ddepth, counts, extra, missing, worst = [], [], [], 0, 0, []
for k, row in enumerate(rows):
    d.qpos[:] = row[1:]; mujoco.mj_kinematics(m, d); mujoco.mj_collision(m, d)
    per = {}
    for c in d.contact[:d.ncon]:
        if tool in (c.geom1, c.geom2):
            o = int(c.geom2 if c.geom1 == tool else c.geom1)
            if o in boxes:
                sign = 1.0 if c.geom1 == tool else -1.0
                per.setdefault(o, []).append((sign * np.array(c.frame[:3]), -float(c.dist)))
    for b, cs in per.items():
        BR = d.geom_xmat[b].reshape(3, 3); e = m.geom_size[b][:2]
        p = (BR.T @ (d.geom_xpos[tool] - d.geom_xpos[b]))[:2]
        if np.all(np.abs(p) <= e):
            j = int(np.argmin(e - np.abs(p))); nn = np.zeros(2); nn[j] = np.sign(p[j]); depth = r + e[j] - abs(p[j]); region = "inside"
        else:
            q = np.clip(p, -e, e); v = p - q; nn, depth = v / np.linalg.norm(v), r - np.linalg.norm(v)
            region = "corner" if np.all(np.abs(p) > e) else "face"
        nw = -(BR @ np.array([nn[0], nn[1], 0.0]))
        counts.append(len(cs))
        for nrm, dep in cs:
            a = float(np.degrees(np.arccos(np.clip(nrm @ nw, -1, 1))))
            angles.append((a, region)); ddepth.append(dep - depth)
            if a > 10: worst.append((a, int(row[0]), k, region))
angles_a = np.array([a for a, _ in angles]); regions = np.array([g for _, g in angles])
def frac(mask, th): return float((angles_a[mask] > th).mean()) if mask.any() else None
out = {"mujoco": mujoco.__version__, "steps": len(rows), "contact_steps": len(counts), "contacts": len(angles_a),
       "multi_contact_pairs": int(sum(c > 1 for c in counts)),
       "angle_deg_percentiles": dict(zip(["50", "90", "99", "max"], np.percentile(angles_a, [50, 90, 99, 100]).round(3).tolist())) if len(angles_a) else None,
       "over_5deg": frac(np.ones(len(angles_a), bool), 5), "over_10deg": frac(np.ones(len(angles_a), bool), 10), "over_90deg": frac(np.ones(len(angles_a), bool), 90),
       "by_region": {g: {"contacts": int((regions == g).sum()), "over_10deg": frac(regions == g, 10)} for g in ("face", "corner", "inside")},
       "edges_with_over_10deg": sorted({w[1] for w in worst}),
       "depth_error_mm_abs_p99": float(np.percentile(np.abs(ddepth), 99) * 1000) if ddepth else None}
Path(sys.argv[5]).write_text(json.dumps(out, indent=1) + "\n"); print(json.dumps(out))
