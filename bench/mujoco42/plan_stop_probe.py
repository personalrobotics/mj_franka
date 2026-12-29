"""#154: why the whole-plan open-loop replay stops in one engine: the step it stops at (or the
same step in the other engine), the contacts there with their forces, and the arm's constraint
torques. Same replay as fidelity.py's pusht_plan.   python -I plan_stop_probe.py <X> <corpus> <tick>"""
import json, sys
from pathlib import Path
import mj_franka, mujoco, numpy as np
sys.path.insert(0, sys.argv[1]); import build_pusht
corpus, T = Path(sys.argv[2]), int(sys.argv[3])
m = build_pusht.build(corpus); d = mujoco.MjData(m)
cfg = mj_franka.Config.panda(); cfg.fingers, cfg.reflex_site = ["", ""], "flange"
ctl = mj_franka.Controller(mj_franka.Panda(m, cfg))
nq, nv, nu, A, n = map(int, (corpus / "items.txt").read_text().split("\n")[0].split())
P = np.fromfile(corpus / "physics.f64", "<f8").reshape(n, -1)[0]
C = np.fromfile(corpus / "controller.f64", "<f8").reshape(n, 36)[0]
Q = np.fromfile(corpus / "targets.f64", "<f8").reshape(n, A, 7).reshape(-1, 7)
mujoco.mj_resetData(m, d); d.time = P[0]
d.qpos[:], d.qvel[:], d.ctrl[:] = P[1:1 + nq], P[1 + nq:1 + nq + nv], P[1 + nq + nv:]
mujoco.mj_forward(m, d); ctl.restore(np.ascontiguousarray(C))
f6 = np.zeros(6); peak_use = []
def snap(tag):
    cons = []
    for k in range(d.ncon):
        c = d.contact[k]; mujoco.mj_contactForce(m, d, k, f6)
        cons.append({"pair": f"{m.geom(c.geom1).name or c.geom1}-{m.geom(c.geom2).name or c.geom2}",
                     "dist": round(float(c.dist), 6), "normal_N": round(float(f6[0]), 2)})
    return {"at": tag, "time": float(d.time), "contacts": cons,
            "qfrc_constraint_arm": np.round(d.qfrc_constraint[:7], 2).tolist()}
out = {"mujoco": mujoco.__version__}
for t, q in enumerate(Q):
    ctl.begin_tick(d, np.ascontiguousarray(q)); stop = False
    for s in range(cfg.substeps):
        mujoco.mj_step1(m, d); ctl.after_step1(d); mujoco.mj_step2(m, d); stop = ctl.after_step2(d)
        if stop or (t == T and s == cfg.substeps - 1): break
    r = ctl.limit_use(d)
    if t >= T - 3: peak_use.append((t, getattr(ctl.last_tick, "reflex_use", None)))
    if stop or t == T:
        out["stopped"] = bool(stop); out["tick"] = t; out["substep"] = s
        out.update(snap("stop" if stop else "tick end")); break
    mujoco.mj_forward(m, d)
out["reflex_use_last_ticks"] = peak_use
print(json.dumps(out))
