"""#154: localize where two engines' Push-T edge first parts (PROTOCOL.md, "consequential").

    python -I diverge.py record <corpus> <action> <out.npz>     # in each engine
    python -I diverge.py compare <A.npz> <B.npz>

record runs one corpus action from its boundary state on mj_pusht's path (fidelity.py's) and
stores, per physics step, before and after the solve: qpos, qvel, qacc, the contacts (geom pair,
distance, position, frame, dim, the six-component force) sorted by geom pair, nefc, the solver's
iterations and its final improvement. compare reports the first step at which each quantity
differs between engines, the size of the difference there, and the contacts present in one
engine only.
"""

import json
import sys
from pathlib import Path

import numpy as np


def record(corpus, action, out):
    import mj_franka
    import mujoco

    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import build_pusht

    corpus, action = Path(corpus), int(action)
    m = build_pusht.build(corpus)
    d = mujoco.MjData(m)
    cfg = mj_franka.Config.panda()
    cfg.fingers, cfg.reflex_site = ["", ""], "flange"
    ctl = mj_franka.Controller(mj_franka.Panda(m, cfg))
    head = (corpus / "items.txt").read_text().split("\n")
    nq, nv, nu, A, n = map(int, head[0].split())
    p = np.fromfile(corpus / "physics.f64", "<f8").reshape(n, -1)[action]
    c = np.fromfile(corpus / "controller.f64", "<f8").reshape(n, 36)[action]
    q = np.fromfile(corpus / "targets.f64", "<f8").reshape(n, A, 7)[action]
    mujoco.mj_resetData(m, d)
    d.time = p[0]
    d.qpos[:], d.qvel[:], d.ctrl[:] = p[1:1 + nq], p[1 + nq:1 + nq + nv], p[1 + nq + nv:]
    mujoco.mj_forward(m, d)
    ctl.restore(np.ascontiguousarray(c))
    rows = {k: [] for k in ("qpos", "qvel", "qacc", "nefc", "niter", "improvement", "ncon")}
    contacts = []
    f6 = np.zeros(6)
    for t in range(A):
        ctl.begin_tick(d, np.ascontiguousarray(q[t]))
        for _ in range(cfg.substeps):
            mujoco.mj_step1(m, d)
            ctl.after_step1(d)
            mujoco.mj_step2(m, d)
            stop = ctl.after_step2(d)
            rows["qpos"].append(d.qpos.copy())
            rows["qvel"].append(d.qvel.copy())
            rows["qacc"].append(d.qacc.copy())
            rows["nefc"].append(d.nefc)
            rows["niter"].append(int(d.solver_niter[0]))
            it = max(int(d.solver_niter[0]) - 1, 0)
            rows["improvement"].append(float(d.solver[it].improvement) if d.solver_niter[0] else 0.0)
            rows["ncon"].append(d.ncon)
            step = []
            for k in range(d.ncon):
                con = d.contact[k]
                mujoco.mj_contactForce(m, d, k, f6)
                step.append((min(con.geom1, con.geom2), max(con.geom1, con.geom2), con.dist,
                             *con.pos, *con.frame, con.dim, *f6))
            contacts.append(sorted(step))
            if stop:
                break
        if stop:
            break
        ctl.limit_use(d)
        mujoco.mj_forward(m, d)
    kmax = max(len(s) for s in contacts)
    C = np.full((len(contacts), kmax, 22), np.nan)  # pair, dist, pos, frame, dim, force
    for i, s in enumerate(contacts):
        if s:
            C[i, :len(s)] = np.array(s)
    names = np.array([m.geom(g).name or f"geom{g}" for g in range(m.ngeom)])
    np.savez_compressed(out, contacts=C, names=names, mujoco=mujoco.__version__,
                        **{k: np.array(v) for k, v in rows.items()})
    print(f"{len(contacts)} steps, up to {kmax} contacts per step, mujoco {mujoco.__version__}")


def compare(fa, fb):
    a, b = np.load(fa), np.load(fb)
    n = min(len(a["qpos"]), len(b["qpos"]))
    rep = {"steps": [len(a["qpos"]), len(b["qpos"])]}
    for k in ("ncon", "nefc", "niter", "qacc", "qvel", "qpos"):
        x, y = a[k][:n], b[k][:n]
        diff = np.abs(x.astype(float) - y.astype(float)).reshape(n, -1).max(axis=1)
        idx = np.flatnonzero(diff > 0)
        rep[k] = {"first_step": int(idx[0]) if len(idx) else None,
                  "at_first": float(diff[idx[0]]) if len(idx) else 0.0, "max": float(diff.max())}
    names = a["names"]
    first_pairs = None
    for s in range(n):
        pa = {(int(r[0]), int(r[1])) for r in a["contacts"][s] if np.isfinite(r[0])}
        pb = {(int(r[0]), int(r[1])) for r in b["contacts"][s] if np.isfinite(r[0])}
        if pa != pb:
            first_pairs = {"step": s, "only_A": sorted(f"{names[g1]}-{names[g2]}" for g1, g2 in pa - pb),
                           "only_B": sorted(f"{names[g1]}-{names[g2]}" for g1, g2 in pb - pa)}
            break
    rep["first_contact_set_change"] = first_pairs
    # Contact geometry at the first step where anything differs.
    s0 = min(v["first_step"] for v in rep.values() if isinstance(v, dict) and v.get("first_step") is not None)
    ca, cb = a["contacts"][s0], b["contacts"][s0]
    rows = []
    for ra in ca:
        if not np.isfinite(ra[0]):
            continue
        match = [rb for rb in cb if np.isfinite(rb[0]) and rb[0] == ra[0] and rb[1] == ra[1]]
        if match:
            rb = min(match, key=lambda r: np.linalg.norm(r[3:6] - ra[3:6]))
            rows.append({"pair": f"{names[int(ra[0])]}-{names[int(ra[1])]}",
                         "ddist": float(abs(ra[2] - rb[2])), "dpos": float(np.linalg.norm(ra[3:6] - rb[3:6])),
                         "dframe": float(np.abs(ra[6:15] - rb[6:15]).max()),
                         "dforce": float(np.abs(ra[16:22] - rb[16:22]).max()),
                         "force_A": ra[16:19].tolist(), "force_B": rb[16:19].tolist()})
    rep["first_divergent_step"] = s0
    rep["contacts_at_first"] = rows
    rep["counts_at_first"] = {"ncon": [int(a["ncon"][s0]), int(b["ncon"][s0])],
                              "nefc": [int(a["nefc"][s0]), int(b["nefc"][s0])],
                              "niter": [int(a["niter"][s0]), int(b["niter"][s0])]}
    print(json.dumps(rep, indent=1))


if __name__ == "__main__":
    if sys.argv[1] == "record":
        record(*sys.argv[2:5])
    else:
        compare(*sys.argv[2:4])
