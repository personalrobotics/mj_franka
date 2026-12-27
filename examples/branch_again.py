"""Branch, choose, branch again, with both kernels behind one contract (docs/rollout.md).

    python examples/branch_again.py [report.json]

From a parent in contact with a table, each kernel runs a batch, the application picks one child
by its own rule among those that may be branched from (mj_franka.branchable), and a second batch
branches from that child:
  Pool           joint targets per 10 ms tick: presses of increasing depth, then side sweeps
  ImpedancePool  Cartesian impedance per 1 ms: slides along x, then along y
Each batch has a zero-period candidate ("stay"), whose child is its parent, bit for bit. Each
parent's bytes are unchanged by its batches, and the chosen path, replayed from the first parent
on one controller, equals the batches' children bitwise. A last batch of presses too deep for
the reflex is rejected in full: the application must replan, and branching from a stopped child
is refused.

Needs only the installed package. Writes the report (statuses, periods, digests of the chosen
children) when given a path, and exits 1 if a check fails.
"""

import hashlib
import json
import math
import sys

import mujoco
import numpy as np

import mj_franka

FAILURES = []


def check(ok, what):
    print(f"  {'ok  ' if ok else 'FAIL'} {what}")
    if not ok:
        FAILURES.append(what)


def scene():
    """The packaged Panda and a table whose top is 1.2 cm below the fingertips at home."""
    spec = mujoco.MjSpec.from_file(str(mj_franka.models.path("panda")))
    spec.worldbody.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                            size=[0.2, 0.2, 0.245], pos=[0.55, 0.0, 0.245])
    return spec.compile()


def home(model):
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    return data


def snapshot(cp):
    """A checkpoint's bytes, every block."""
    return b"".join(a.tobytes() for a in (cp.world, cp.controller, cp.control, cp.extra))


def digest(cp):
    return hashlib.sha256(snapshot(cp)).hexdigest()[:16]


def choose(batch, score):
    """The application's rule: the highest score among the children that may be branched from;
    None when every candidate was rejected."""
    ok = mj_franka.branchable(batch.status)
    if not ok.any():
        return None
    return int(np.flatnonzero(ok)[np.argmax(np.asarray(score)[ok])])


def summary(batch):
    return {"status": [mj_franka.RolloutStatus(int(s)).name.lower() for s in batch.status],
            "periods": [int(p) for p in batch.periods]}


def ramp(n, k):
    return (1.0 - math.cos(math.pi * min(1.0, (k + 1) / n))) / 2.0


def joint_targets(q, moves, ticks):
    """Per candidate (joint, offset): a cosine ramp from q to q + offset over half the ticks."""
    out = np.repeat(q[None, None], len(moves), 0).repeat(ticks, 1).copy()
    for i, (joint, offset) in enumerate(moves):
        for k in range(ticks):
            out[i, k, joint] = q[joint] + offset * ramp(ticks // 2, k)
    return out


def pool_part(model, panda, report):
    print("Pool: joint targets, 10 ms ticks")
    data, controller = home(model), mj_franka.Controller(panda)
    q = data.qpos[:7].copy()
    controller.reset(q)
    table = model.geom("table").id

    def tick():
        controller.tick(data, q)
        controller.limit_use(data)  # the limit monitor advances with every tick

    while not any(table in (c.geom1, c.geom2) for c in data.contact[:data.ncon]):
        q[1] += 0.0002  # creep joint 2 down until the fingertips touch
        tick()
    for _ in range(20):
        tick()
    parent = mj_franka.Checkpoint.capture(panda, data, controller)
    before = snapshot(parent)
    pool = mj_franka.Pool(panda, workers=4)

    depths = [0.0] + [0.006 * (i + 1) for i in range(7)]  # rad past contact on joint 2
    T = 100
    t1 = joint_targets(q, [(1, z) for z in depths], T)
    p1 = np.full(len(depths), T, np.int32)
    p1[0] = 0  # stay
    first = pool.rollout(parent, t1, p1)
    print(f"  presses {summary(first)['status']}")
    check(first.children[0] == parent and first.status[0] == mj_franka.RolloutStatus.COMPLETE
          and first.periods[0] == 0, "the zero-period candidate's child is its parent")
    best = choose(first, depths)  # the deepest press that may be branched from
    check(best is not None and best > 0, f"a press may be branched from (chosen: {best})")

    sweeps = [0.0, -0.04, -0.02, 0.02, 0.04]  # rad on joint 1, holding the chosen depth
    q2 = t1[best, -1]
    t2 = joint_targets(q2, [(0, s) for s in sweeps], T)
    p2 = np.full(len(sweeps), T, np.int32)
    p2[0] = 0
    mid = first.children[best]
    second = pool.rollout(mid, t2, p2)
    print(f"  sweeps {summary(second)['status']}")
    best2 = choose(second, np.abs(sweeps))  # the widest sweep that may be branched from
    check(best2 is not None, f"a sweep may be branched from (chosen: {best2})")
    check(snapshot(parent) == before, "the first parent's bytes are unchanged")

    # the chosen path on one controller: restore the parent, run, capture; then continue
    data, controller = mujoco.MjData(model), mj_franka.Controller(panda)
    parent.restore(panda, data, controller)
    controller.run(data, t1[best][:p1[best]])
    one = mj_franka.Checkpoint.capture(panda, data, controller)
    check(one == mid, "the chosen press replays bitwise")
    one.restore(panda, data, controller)
    controller.run(data, t2[best2][:p2[best2]])
    two = mj_franka.Checkpoint.capture(panda, data, controller)
    check(two == second.children[best2], "the chosen sweep replays bitwise")

    # all rejected: every press too deep, every candidate stopped
    deep = [0.08, 0.1, 0.12, 0.14]
    rejected = pool.rollout(parent, joint_targets(q, [(1, z) for z in deep], T))
    print(f"  deep presses {summary(rejected)['status']}")
    check(choose(rejected, deep) is None, "every deep press was rejected: replan, do not branch")
    try:
        pool.rollout(rejected.children[0], t2)
        refused = False
    except ValueError as e:
        refused = "cannot be branched from" in str(e)
    check(refused, "branching from a stopped child is refused")
    report["pool"] = {"first": summary(first), "chosen": best, "second": summary(second),
                      "chosen_again": best2, "rejected": summary(rejected),
                      "digests": [digest(mid), digest(second.children[best2])]}


def ee_home(model, data):
    """The end effector's pose at home, as ImpedanceConfig's defaults define it: link7, the
    flange (0.107 m along z), the Franka Hand's F_T_NE."""
    link7 = model.body("link7").id
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = data.xmat[link7].reshape(3, 3), data.xpos[link7]
    F, NE = np.eye(4), np.eye(4)
    F[2, 3] = 0.107
    c, s = math.cos(-math.pi / 4), math.sin(-math.pi / 4)
    NE[:2, :2], NE[2, 3] = [[c, -s], [s, c]], 0.1034
    return T @ F @ NE


def cartesian_targets(T0, moves, periods):
    """Per candidate (dx, dy, dz): a cosine ramp from T0 to T0 + move over half the periods."""
    out = np.repeat(T0[None, None], len(moves), 0).repeat(periods, 1).copy()
    for i, move in enumerate(moves):
        for k in range(periods):
            out[i, k, :3, 3] += ramp(periods // 2, k) * np.asarray(move)
    return out


def impedance_part(model, panda, report):
    print("ImpedancePool: Cartesian impedance, 1 ms periods")
    config = mj_franka.ImpedanceConfig()
    data, ci = home(model), mj_franka.CartesianImpedance(panda, config)
    ci.start(data)
    T0 = ee_home(model, data)
    press = cartesian_targets(T0, [(0, 0, -0.02)], 2000)[0]  # 2 cm down: 8 mm into the table
    for target in press:
        ci.step(data, target)
    parent = ci.capture(data)
    before = snapshot(parent)
    pool = mj_franka.ImpedancePool(panda, config, 4)

    base = press[-1]
    slides = [0.0, 0.01, 0.02, 0.03, 0.04]
    P = 1000
    moves = [(x, 0, 0) for x in slides] + [(0, 0, -0.15)]  # the last presses through the reflex
    t1 = cartesian_targets(base, moves, P)
    p1 = np.full(len(moves), P, np.int32)
    p1[0] = 0
    first = pool.rollout(parent, t1, p1, trace=True)
    print(f"  slides {summary(first)['status']}")
    check(first.children[0] == parent and first.periods[0] == 0,
          "the zero-period candidate's child is its parent")
    check(bool(np.all(first.valid == (np.arange(P)[None] < first.periods[:, None]))),
          "the trace's valid mask covers each candidate's executed periods")
    check(first.status[-1] == mj_franka.RolloutStatus.REFLEX, "the deep press met the reflex")
    best = choose(first, [x for x, _, _ in moves])  # the longest slide that may be branched from
    check(best is not None and best > 0, f"a slide may be branched from (chosen: {best})")

    t2 = cartesian_targets(t1[best, -1], [(0, y, 0) for y in (0.0, -0.02, 0.02)], P)
    p2 = np.full(3, P, np.int32)
    p2[0] = 0
    mid = first.children[best]
    second = pool.rollout(mid, t2, p2)
    print(f"  slides along y {summary(second)['status']}")
    best2 = choose(second, [0.0, 0.02, 0.02])
    check(best2 is not None, f"a y slide may be branched from (chosen: {best2})")
    check(snapshot(parent) == before, "the first parent's bytes are unchanged")

    data = mujoco.MjData(model)
    ci = mj_franka.CartesianImpedance(panda, config)
    ci.restore(data, parent)
    for target in t1[best][:p1[best]]:
        ci.step(data, target)
    one = ci.capture(data)
    check(one == mid, "the chosen slide replays bitwise")
    ci.restore(data, one)
    for target in t2[best2][:p2[best2]]:
        ci.step(data, target)
    check(ci.capture(data) == second.children[best2], "the chosen y slide replays bitwise")
    report["impedance"] = {"first": summary(first), "chosen": best, "second": summary(second),
                           "chosen_again": best2,
                           "digests": [digest(mid), digest(second.children[best2])]}


def main():
    model = scene()
    panda = mj_franka.Panda(model, mj_franka.models.config("panda"))
    report = {"mujoco": mujoco.__version__, "mj_franka": mj_franka.__version__}
    pool_part(model, panda, report)
    impedance_part(model, panda, report)
    report["failures"] = FAILURES
    if len(sys.argv) > 1:
        with open(sys.argv[1], "w") as f:
            json.dump(report, f, indent=1, sort_keys=True)
            f.write("\n")
    print("FAIL" if FAILURES else "all checks passed")
    return 1 if FAILURES else 0


if __name__ == "__main__":
    raise SystemExit(main())
