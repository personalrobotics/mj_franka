"""#154's fidelity recorder (bench/mujoco42/PROTOCOL.md): the same inputs through one engine.

    python -I fidelity.py inputs <models> <out>            # once, in A: the fixed Pool inputs
    python -I fidelity.py record <models> <inputs> <corpus> <out>

<models> holds panda/panda.xml and fr3/fr3.xml (the same files for both engines); <corpus> is
export_pusht.py's Push-T corpus. Every input is engine-independent: model sources, joint and
Cartesian targets, positions, velocities, controls, times and the controller's 36 scalars. No
compiled model or checkpoint crosses engines.

"inputs" writes, per robot and scene (#105's free and contact scenes), the Pool joint targets that
rollout_bench derives in-process from its own impedance batch, so that both engines run the same
targets: pool_<robot>_<scene>.npy (32 x 100 x 7) and pool_<robot>_<scene>_ticks.npy.

"record" writes <out>/<case>.npz and <out>/checks.json:
  imp_<robot>_<scene>   ImpedancePool (1 worker) with its trace: per period q, end-effector
                        position, arm contact and the reflex's 13-value load; status and periods
  pool_<robot>_<scene>  the fixed joint targets tick by tick through Controller.run (one row per
                        call, Pool's semantics): per tick qpos, qvel, contacts, load, reflex use;
                        the stop, its tick and its substep
  pusht_edges           each corpus action from its boundary state, physics step by physics step on
                        mj_pusht's path (begin_tick, mj_step1, after_step1, mj_step2, after_step2):
                        per tick the planner state; per step tool-T contact, the largest tool
                        contact force, an arm link touching anything outside the arm, the reflex
  pusht_plan            the whole plan open loop from the first boundary: the planner state per tick
checks.json, within this engine (each must hold; PROTOCOL.md):
  repeat         a second recording of every imp and pool case is bitwise the first
  pool_batch     Pool.rollout at 1 and 16 workers, and with the items reversed, ends every item in
                 the tick-by-tick chain's world state and result, bitwise (sibling and worker
                 independence, and the per-call path against the batch)
  continuation   CartesianImpedance and Controller checkpoints taken mid-run, in contact, restored
                 into fresh data and continued, end bitwise where the uninterrupted run ends
  prefix         an ImpedancePool item's first 400 periods, replayed standalone from the parent by
                 CartesianImpedance.step, give the batch trace's rows bitwise
"""

import json
import sys
from pathlib import Path

import mj_franka
import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import build_pusht  # noqa: E402

ITEMS, PERIODS, MOVE, TICK = 32, 1000, 800, 10
TICKS = PERIODS // TICK
INT = mujoco.mjtState.mjSTATE_INTEGRATION


def scene(models, robot, contact):
    """#105's scene (bench/py_rollout_bench.py): model, data, Panda, home, q0, T0."""
    config = mj_franka.Config.panda() if robot == "panda" else mj_franka.Config.fr3()
    spec = mujoco.MjSpec.from_file(str(Path(models) / robot / f"{robot}.xml"))
    m0 = spec.compile()
    d0 = mujoco.MjData(m0)
    home = mujoco.mj_name2id(m0, mujoco.mjtObj.mjOBJ_KEY, "home")
    mujoco.mj_resetDataKeyframe(m0, d0, home)
    mujoco.mj_forward(m0, d0)
    q0 = d0.qpos[:7].copy()
    T0 = np.asarray(mj_franka.CartesianImpedance(mj_franka.Panda(m0, config)).forward(q0))
    if contact:
        g = spec.worldbody.add_geom()
        g.type = mujoco.mjtGeom.mjGEOM_SPHERE
        g.size[0] = 0.05
        g.pos = [T0[0, 3] + 0.20, T0[1, 3], T0[2, 3]]
        g.contype, g.conaffinity = 1, 2
    m = spec.compile()
    d = mujoco.MjData(m)
    panda = mj_franka.Panda(m, config)
    mujoco.mj_resetDataKeyframe(m, d, home)
    mujoco.mj_forward(m, d)
    return m, d, panda, home, q0, T0


def targets_for(T0):
    k = np.arange(1, PERIODS + 1)
    s = np.sin(np.pi / 2 * np.minimum(k, MOVE) / MOVE) ** 2
    t = np.broadcast_to(T0, (ITEMS, PERIODS, 4, 4)).copy()
    for i in range(ITEMS):
        t[i, :, 0, 3] += 0.30 * s
        t[i, :, 1, 3] += (-0.30 + 0.60 * i / (ITEMS - 1)) * s
    return t


def impedance_parent(m, d, panda):
    ci = mj_franka.CartesianImpedance(panda)
    ci.start(d)
    return ci, ci.capture(d)


def joint_parent(m, d, panda, home, q0):
    mujoco.mj_resetDataKeyframe(m, d, home)
    mujoco.mj_forward(m, d)
    ctl = mj_franka.Controller(panda)
    ctl.reset(q0)
    return ctl, mj_franka.Checkpoint.capture(panda, d, ctl)


def steps(ci, d, tg, a, b):
    """Step targets a..b-1 while the control runs; the periods run."""
    k = a
    while k < b and ci.status == mj_franka.MotionStatus.RUNNING:
        ci.step(d, np.ascontiguousarray(tg[k]))
        k += 1
    return k


def get_state(m, d):
    s = np.zeros(mujoco.mj_stateSize(m, INT))
    mujoco.mj_getState(m, d, s, INT)
    return s


def cases():
    for robot in ("panda", "fr3"):
        for sc in ("free", "contact"):
            yield robot, sc


def inputs(models, out):
    out = Path(out)
    out.mkdir(parents=True)
    for robot, sc in cases():
        m, d, panda, home, q0, T0 = scene(models, robot, sc == "contact")
        _, parent = impedance_parent(m, d, panda)
        r = mj_franka.ImpedancePool(panda, mj_franka.ImpedanceConfig(), 1, False).rollout(
            parent, targets_for(T0), trace=True)
        ticks = np.maximum(1, np.asarray(r["periods"]) // TICK).astype(np.int32)
        joints = np.zeros((ITEMS, TICKS, 7))
        for i in range(ITEMS):
            for t in range(ticks[i]):
                row = 0 if r["periods"][i] < TICK else (t + 1) * TICK - 1
                joints[i, t] = r["trace"][i, row, 1:8]
        np.save(out / f"pool_{robot}_{sc}.npy", joints)
        np.save(out / f"pool_{robot}_{sc}_ticks.npy", ticks)
    (out / "inputs.json").write_text(json.dumps({"mujoco": mujoco.__version__,
                                                 "mj_franka": mj_franka.__version__}) + "\n")


def record_imp(models, robot, sc):
    m, d, panda, home, q0, T0 = scene(models, robot, sc == "contact")
    _, parent = impedance_parent(m, d, panda)
    r = mj_franka.ImpedancePool(panda, mj_franka.ImpedanceConfig(), 1, False).rollout(
        parent, targets_for(T0), trace=True)
    worlds = np.stack([np.asarray(c.world) for c in r["children"]])
    return {"trace": np.asarray(r["trace"]), "status": np.asarray(r["status"], int),
            "periods": np.asarray(r["periods"], int), "child_world": worlds}


def pool_chain(m, d, panda, parent, joints, ticks, ctl):
    """Item by item, tick by tick: Controller.run on one row (Pool's stop rule)."""
    n = len(joints)
    out = {k: np.full((n, TICKS, w), np.nan) for k, w in
           (("qpos", m.nq), ("qvel", m.nv), ("load", 13))}
    out["ncon"] = np.full((n, TICKS), -1)
    out["reflex_use"] = np.full((n, TICKS), np.nan)
    stop, stop_tick, stop_sub, worlds = np.zeros(n, int), np.zeros(n, int), np.zeros(n, int), []
    for i in range(n):
        parent.restore(panda, d, ctl)
        for t in range(int(ticks[i])):
            res = ctl.run(d, np.ascontiguousarray(joints[i, t:t + 1]))
            lt = ctl.last_tick
            out["qpos"][i, t], out["qvel"][i, t] = d.qpos, d.qvel
            out["load"][i, t], out["reflex_use"][i, t] = lt.load, lt.reflex_use
            out["ncon"][i, t] = d.ncon
            if int(res.stop) != 0:
                stop[i], stop_tick[i], stop_sub[i] = int(res.stop), t, res.stop_substep
                break
        else:
            stop_tick[i] = int(ticks[i])
        worlds.append(get_state(m, d))
    out.update(stop=stop, stop_tick=stop_tick, stop_substep=stop_sub, child_world=np.stack(worlds))
    return out


def record_pool(models, inp, robot, sc):
    m, d, panda, home, q0, T0 = scene(models, robot, sc == "contact")
    ctl, parent = joint_parent(m, d, panda, home, q0)
    joints = np.load(Path(inp) / f"pool_{robot}_{sc}.npy")
    ticks = np.load(Path(inp) / f"pool_{robot}_{sc}_ticks.npy")
    rec = pool_chain(m, d, panda, parent, joints, ticks, ctl)
    # Within this engine: the batch at 1 and 16 workers, and reversed, against the chain.
    batch_ok = {}
    for w in (1, 16):
        for order in ("forward", "reversed"):
            idx = np.arange(ITEMS) if order == "forward" else np.arange(ITEMS)[::-1]
            r = mj_franka.Pool(panda, w).rollout(parent, np.ascontiguousarray(joints[idx]),
                                                 np.ascontiguousarray(ticks[idx]))
            ok = True
            for j, i in enumerate(idx):
                ok &= bool(np.array_equal(np.asarray(r["children"][j].world), rec["child_world"][i]))
                ok &= bool(int(r["stop"][j]) == rec["stop"][i])
            batch_ok[f"{w}_{order}"] = ok
    return rec, batch_ok


def continuation(models, robot):
    """Checkpoints mid-run in contact: restored into fresh data and continued, against the
    uninterrupted run."""
    m, d, panda, home, q0, T0 = scene(models, robot, True)
    tg = targets_for(T0)[ITEMS // 2]
    ci, parent = impedance_parent(m, d, panda)
    split = steps(ci, d, tg, 0, 300)
    mid = ci.capture(d)
    end = steps(ci, d, tg, split, PERIODS)
    full = get_state(m, d)
    d2 = mujoco.MjData(m)
    ci2 = mj_franka.CartesianImpedance(panda)
    ci2.restore(d2, mid)
    end2 = steps(ci2, d2, tg, split, PERIODS)
    imp_ok = bool(split == 300 and end == end2 and np.array_equal(full, get_state(m, d2)))
    # The Controller: the joint path of the same candidate, checkpoint at tick 30.
    joints = scene_joints(models, robot)
    ctl, jparent = joint_parent(m, d, panda, home, q0)
    jparent.restore(panda, d, ctl)
    ctl.run(d, np.ascontiguousarray(joints[:30]))
    jmid = mj_franka.Checkpoint.capture(panda, d, ctl)
    ctl.run(d, np.ascontiguousarray(joints[30:]))
    jfull = get_state(m, d)
    d3 = mujoco.MjData(m)
    ctl3 = mj_franka.Controller(panda)
    jmid.restore(panda, d3, ctl3)
    ctl3.run(d3, np.ascontiguousarray(joints[30:]))
    return {"impedance": imp_ok, "controller": bool(np.array_equal(jfull, get_state(m, d3)))}


_joints = {}


def scene_joints(models, robot):
    return _joints[robot]


def prefix(models, robot):
    m, d, panda, home, q0, T0 = scene(models, robot, True)
    tg = targets_for(T0)
    _, parent = impedance_parent(m, d, panda)
    r = mj_franka.ImpedancePool(panda, mj_franka.ImpedanceConfig(), 4).rollout(parent, tg, trace=True)
    i = ITEMS // 2
    d2 = mujoco.MjData(m)
    ci = mj_franka.CartesianImpedance(panda)
    ci.restore(d2, parent)
    ok = True
    for k in range(min(400, int(r["periods"][i]))):
        ci.step(d2, np.ascontiguousarray(tg[i, k]))
        ok &= bool(np.array_equal(d2.qpos[:7], r["trace"][i, k, 1:8]))
    return ok


def pusht(corpus, out):
    corpus = Path(corpus)
    meta = json.loads((corpus / "corpus.json").read_text())
    m = build_pusht.build(corpus)
    d = mujoco.MjData(m)
    cfg = mj_franka.Config.panda()
    cfg.fingers, cfg.reflex_site = ["", ""], "flange"
    panda = mj_franka.Panda(m, cfg)
    ctl = mj_franka.Controller(panda)
    head = (corpus / "items.txt").read_text().split("\n")
    nq, nv, nu, A, n = map(int, head[0].split())
    kinds = [ln.split()[0] for ln in head[1:1 + n]]
    P = np.fromfile(corpus / "physics.f64", "<f8").reshape(n, 1 + nq + nv + nu)
    C = np.fromfile(corpus / "controller.f64", "<f8").reshape(n, 36)
    Q = np.fromfile(corpus / "targets.f64", "<f8").reshape(n, A, 7)
    pl = meta["planner"]
    tcp = m.site(pl["tcp_site"]).id
    tool = m.geom("tool").id
    links = set(mj_franka.models.links("panda", hand=False))
    arm = np.array([m.body(int(b)).name in links for b in m.geom_bodyid])
    tee_bodies = {b for b in range(m.nbody) if m.body(b).name.startswith("tee")}
    tee = np.array([int(b) in tee_bodies for b in m.geom_bodyid])
    f6 = np.zeros(6)

    def state():
        px = lambda xy: (np.asarray(xy) - pl["center"]) / pl["scale"] + 256  # noqa: E731
        out_ = [*px(d.site_xpos[tcp][:2])]
        for t in pl["tees"]:
            c, s = np.cos(t["yaw0"]), np.sin(t["yaw0"])
            R = np.array([[c, -s], [s, c]])
            q = t["qadr"]
            out_ += [*px(np.asarray(t["p0"]) + R @ d.qpos[q[:2]]), (t["yaw0"] + d.qpos[q[3]]) % (2 * np.pi)]
        return np.array(out_)

    def set_parent(i):
        p = P[i]
        mujoco.mj_resetData(m, d)
        d.time = p[0]
        d.qpos[:], d.qvel[:], d.ctrl[:] = p[1:1 + nq], p[1 + nq:1 + nq + nv], p[1 + nq + nv:]
        mujoco.mj_forward(m, d)
        ctl.restore(np.ascontiguousarray(C[i]))

    def tick(q, steps):
        ctl.begin_tick(d, np.ascontiguousarray(q))
        stopped = False
        for _ in range(cfg.substeps):
            mujoco.mj_step1(m, d)
            ctl.after_step1(d)
            mujoco.mj_step2(m, d)
            stopped = ctl.after_step2(d)
            k = d.ncon
            g1, g2 = d.contact.geom1[:k], d.contact.geom2[:k]
            peak = 0.0
            for c in np.flatnonzero((g1 == tool) | (g2 == tool)):
                mujoco.mj_contactForce(m, d, int(c), f6)
                peak = max(peak, float(np.linalg.norm(f6[:3])))
            steps.append((bool(np.any(((g1 == tool) & tee[g2]) | ((g2 == tool) & tee[g1]))), peak,
                          bool(k and np.any(arm[g1] != arm[g2])), bool(stopped)))
            if stopped:
                break
        ctl.limit_use(d)
        if not stopped:
            mujoco.mj_forward(m, d)
        return stopped

    edges = {"state": np.full((n, A + 1, len(state())), np.nan), "steps": [], "stopped_tick": np.full(n, -1)}
    for i in range(n):
        set_parent(i)
        edges["state"][i, 0] = state()
        steps = []
        for t in range(A):
            if tick(Q[i, t], steps):
                edges["stopped_tick"][i] = t
                break
            edges["state"][i, t + 1] = state()
        edges["steps"].append(np.array(steps, float))
    smax = max(len(s) for s in edges["steps"])
    S = np.full((n, smax, 4), np.nan)
    for i, s in enumerate(edges["steps"]):
        S[i, :len(s)] = s
    np.savez_compressed(out / "pusht_edges.npz", state=edges["state"], steps=S,
                        stopped_tick=edges["stopped_tick"], kinds=np.array(kinds))
    # The plan open loop from the first boundary.
    set_parent(0)
    plan_state = [state()]
    stop_at = -1
    for t, q in enumerate(Q.reshape(-1, 7)):
        if tick(q, []):
            stop_at = t
            break
        plan_state.append(state())
    np.savez_compressed(out / "pusht_plan.npz", state=np.array(plan_state), stopped_tick=stop_at)


def main(argv):
    if argv[1] == "inputs":
        return inputs(argv[2], argv[3])
    models, inp, corpus, out = argv[2], argv[3], argv[4], Path(argv[5])
    out.mkdir(parents=True)
    checks = {"repeat": {}, "pool_batch": {}, "continuation": {}, "prefix": {}}
    for robot, sc in cases():
        a, b = record_imp(models, robot, sc), record_imp(models, robot, sc)
        np.savez_compressed(out / f"imp_{robot}_{sc}.npz", **a)
        checks["repeat"][f"imp_{robot}_{sc}"] = all(np.array_equal(a[k], b[k], equal_nan=True) for k in a)
        rec, batch = record_pool(models, inp, robot, sc)
        again, _ = record_pool(models, inp, robot, sc)
        np.savez_compressed(out / f"pool_{robot}_{sc}.npz", **rec)
        checks["repeat"][f"pool_{robot}_{sc}"] = all(
            np.array_equal(rec[k], again[k], equal_nan=True) for k in rec)
        checks["pool_batch"][f"{robot}_{sc}"] = batch
        if sc == "contact":
            _joints[robot] = np.load(Path(inp) / f"pool_{robot}_contact.npy")[ITEMS // 2]
            checks["continuation"][robot] = continuation(models, robot)
            checks["prefix"][robot] = prefix(models, robot)
        print(robot, sc, "recorded", flush=True)
    pusht(corpus, out)
    print("pusht recorded", flush=True)
    flat = [v for c in checks.values() for v in (c.values() if isinstance(c, dict) else [c])]
    flat = [x for v in flat for x in (v.values() if isinstance(v, dict) else [v])]
    checks["all_pass"] = all(flat)
    checks["mujoco"], checks["mj_franka"] = mujoco.__version__, mj_franka.__version__
    (out / "checks.json").write_text(json.dumps(checks, indent=1) + "\n")
    print(json.dumps(checks))
    return 0 if checks["all_pass"] else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
