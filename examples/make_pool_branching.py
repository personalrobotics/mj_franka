"""Branch across command modes with make_pool (docs/rollout.md, D10).

    python examples/make_pool_branching.py [report.json]

1. A joint position Motion presses the hand onto a table: the first parent, in contact.
2. make_pool(motion) runs presses and lifts from it. One press is deep enough to trip the reflex.
   The application rejects every child that is not COMPLETE or FINISHED and picks one by its own
   rule: the deepest accepted press.
3. The chosen child is switched to joint impedance: its world state goes into a fresh MjData, a
   JointImpedance starts there and is captured (docs/rollout.md, "Switching modes from a
   child"). That capture is the second parent.
4. make_pool(joint_impedance) runs desired states from it. The application picks the gentlest
   lift and branches again from that child.
5. A batch of presses that are all too deep is rejected in full: there is no child to branch
   from, and the application keeps its parent.
No batch changes the bytes of its parent. Needs only the installed package. Writes a report
(statuses, the choices and digests of the chosen children) when given a path, and exits 1 if a
check fails.
"""

import hashlib
import json
import sys

import mujoco
import numpy as np

import mj_franka

T = 600  # periods per candidate, 1 ms each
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


def snapshot(cp):
    return b"".join(a.tobytes() for a in (cp.world, cp.controller, cp.control, cp.extra))


def digest(cp):
    return hashlib.sha256(snapshot(cp)).hexdigest()[:16]


def ramp(n):
    """0 to 1 over n periods (cosine), then 1, for T periods."""
    return (1 - np.cos(np.pi * np.minimum(1.0, np.arange(1, T + 1) / n))) / 2


def joint_moves(q, offsets):
    """Per candidate, joint 2 moved by an offset (rad) over 300 periods from q: n x T x 7."""
    out = np.repeat(q[None, None], len(offsets), 0).repeat(T, 1).copy()
    for i, dz in enumerate(offsets):
        out[i, :, 1] += dz * ramp(300)
    return out


def choose(batch, score):
    """The application's rule: the highest score among the accepted children, or None."""
    ok = np.isin(batch.status, (mj_franka.RolloutStatus.COMPLETE, mj_franka.RolloutStatus.FINISHED))
    if not ok.any():
        return None
    return int(np.flatnonzero(ok)[np.argmax(np.asarray(score)[ok])])  # first of any tie


def names(batch):
    return [mj_franka.RolloutStatus(int(s)).name.lower() for s in batch.status]


def switch(child, make_control, model):
    """A running parent of a new control's mode, started from child's world state. The control
    is built fresh: a control's start() runs once."""
    data = mujoco.MjData(model)
    mujoco.mj_setState(model, data, child.world, mujoco.mjtState.mjSTATE_INTEGRATION)
    mujoco.mj_forward(model, data)
    control = make_control()
    control.start(data)
    return control.capture(data)


def main():
    model = scene()
    panda = mj_franka.Panda(model, mj_franka.models.config("panda"))
    table = model.geom("table").id
    report = {}

    print("1. a joint position motion presses onto the table")
    motion = mj_franka.Motion(panda, mj_franka.MotionConfig(mj_franka.MotionType.JOINT_POSITION))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    motion.start(data)
    q = data.qpos[:7].copy()
    while not any(table in (c.geom1, c.geom2) for c in data.contact[:data.ncon]):
        q[1] += 0.00002
        motion.step(data, q)
    for _ in range(100):
        motion.step(data, q)
    parent = motion.capture(data)
    before = snapshot(parent)

    print("2. make_pool(motion): presses and lifts, then choose")
    offsets = [0.002, 0.004, -0.05, 0.4]  # rad on joint 2: presses, a lift, too deep
    pool = mj_franka.make_pool(motion, workers=4)
    batch = pool.rollout(parent, joint_moves(q, offsets))
    best = choose(batch, offsets)  # the deepest accepted press
    print(f"  {names(batch)}: candidate {best}")
    check(batch.status[3] == mj_franka.RolloutStatus.REFLEX, "the deepest press trips the reflex")
    check(best == 1, "the deepest accepted press is chosen")
    check(snapshot(parent) == before, "the parent's bytes are unchanged")
    report["motion"] = {"status": names(batch), "chosen": best,
                        "child": digest(batch.children[best])}

    print("3. switch the chosen child to joint impedance")
    def joint_impedance():
        return mj_franka.JointImpedance(panda)

    parent2 = switch(batch.children[best], joint_impedance, model)
    before2 = snapshot(parent2)
    check(parent2.layout == "joint_impedance", "the new parent is a joint impedance checkpoint")
    check(np.array_equal(parent2.world[1:8], batch.children[best].world[1:8]),
          "it starts at the chosen child's joints")

    print("4. make_pool(joint_impedance): desired states, choose, branch again")
    q2 = parent2.world[1:8].copy()  # world = [time, qpos, ...]
    lifts = [-0.02, -0.05, 0.4]  # rad on joint 2: lifts, then too deep
    jpool = mj_franka.make_pool(joint_impedance(), workers=4)
    q_d = joint_moves(q2, lifts)
    dq_d = np.diff(q_d, axis=1, prepend=q_d[:, :1]) / 0.001
    batch2 = jpool.rollout(parent2, q_d, dq_d)
    best2 = choose(batch2, [-abs(x) for x in lifts])  # the gentlest accepted lift
    print(f"  {names(batch2)}: candidate {best2}")
    check(best2 == 0, "the gentlest accepted lift is chosen")
    child = batch2.children[best2]
    q3 = joint_moves(child.world[1:8].copy(), [0.0, -0.02])  # hold, or lift a little more
    again = jpool.rollout(child, q3, np.diff(q3, axis=1, prepend=q3[:, :1]) / 0.001)
    print(f"  from that child: {names(again)}")
    check(mj_franka.branchable(again.status).all(), "the batch from the chosen child runs")
    check(snapshot(parent2) == before2, "the second parent's bytes are unchanged")
    report["joint_impedance"] = {"status": names(batch2), "chosen": best2,
                                 "child": digest(child), "again": names(again)}

    print("5. every candidate too deep: nothing to branch from")
    deep = joint_moves(q2, [0.4, 0.5])
    rejected = jpool.rollout(parent2, deep, np.diff(deep, axis=1, prepend=deep[:, :1]) / 0.001)
    check(choose(rejected, [0.0, 0.0]) is None, "all rejected: the application keeps its parent")
    report["all_rejected"] = names(rejected)

    if len(sys.argv) > 1:
        with open(sys.argv[1], "w") as f:
            json.dump(report, f, indent=1, sort_keys=True)
            f.write("\n")
    print("FAIL" if FAILURES else "all checks passed")
    return 1 if FAILURES else 0


if __name__ == "__main__":
    raise SystemExit(main())
