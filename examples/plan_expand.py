"""Expand a planner's search node: branch, reject, rank, expand the best three (docs/futures.md).

    python examples/plan_expand.py [report.json]

A Panda's hand stands behind a box on a table. The node is that state, saved as a checkpoint. A
planner expands it by simulating 28 candidate pushes from the same checkpoint in one batch: seven
directions at four heights, each a Cartesian impedance target path. Then it expands the best three
children again, with 14 pushes each, and reports the best two-push plan. The goal is to move the
box to a point on the table.

Three responsibilities decide what happens to each candidate, and the report keeps them apart:
  robot termination        mj_franka's collision reflex, limits and faults, always on. Pushes
                           toward a post beside the box hit it and the reflex stops them:
                           status reflex, cause REFLEX, nothing for the application to do.
  application termination  this planner's own rule, compiled: mj_franka.stop_on_contact stops a
                           candidate whose hand touches the table, with this planner's reason code
                           2 (status judge, reason 2, app_reason 2, cause APPLICATION). Continuing
                           a push that scrapes the table would be wasted simulation.
  scoring                  ordinary NumPy after the rollout. A candidate is kept only if it ran
                           its whole push (batch.eligible(): complete, so its child may also be
                           branched from) and the box ended upright (tipped at most 25 degrees)
                           and on the table (batch.terminal.bodies). The rest are ranked by the
                           box's distance to its goal (batch.rank).
ids carry each candidate's identity into the next level: a child's pushes get ids
100 * (its id + 1) + j.

Needs only the installed package. Writes the report (statuses, reasons, rejections, rankings and
the chosen plan) when given a path, and exits 1 if a check fails.
"""

import json
import sys

import mujoco
import numpy as np

import mj_franka as mjf

FAILURES = []
TABLE_TOP = 0.30                       # m
BOX_GOAL = np.array([0.72, 0.03])      # m, where the planner wants the box's center
ANGLES = np.radians([-45, -30, -15, 0, 15, 30, 45])   # push directions about +x
HEIGHTS = [-0.04, 0.0, 0.03, 0.05]     # m, the push's height change: -0.04 dives into the table
PERIODS = 3000                         # 1 ms periods: a 2.5 s push, then 0.5 s holding
TOUCHED_TABLE = 2                      # this planner's reason code for its own stop
TIPPED_DEG = 25.0


def check(ok, what):
    print(f"  {'ok  ' if ok else 'FAIL'} {what}")
    if not ok:
        FAILURES.append(what)


def scene():
    """The packaged Panda, a table, a fixed post and a free 5 cm box."""
    spec = mujoco.MjSpec.from_file(str(mjf.models.path("panda")))
    spec.worldbody.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                            size=[0.25, 0.3, TABLE_TOP / 2], pos=[0.65, 0, TABLE_TOP / 2])
    spec.worldbody.add_geom(name="post", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                            size=[0.02, 0.1, 0], pos=[0.66, -0.12, 0.4])
    box = spec.worldbody.add_body(name="box", pos=[0.63, 0, TABLE_TOP + 0.025])
    box.add_freejoint()
    box.add_geom(name="box", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.025] * 3, mass=0.1,
                 friction=[0.3, 0.005, 0.0001], solref=[0.02, 1])
    return spec.compile()


def ramp(k, n):
    """0 to 1 over n periods, smoothly (sin^2), then 1."""
    return np.sin(np.pi / 2 * np.minimum(k, n) / n) ** 2


def pushes(pose, family, distance=0.15):
    """Target paths from pose: for each (angle, height), the hand moves distance in that direction
    over 2.5 s, its height changing by height, and holds. Orientation is kept."""
    s = ramp(np.arange(1, PERIODS + 1), 2500)[:, None]
    targets = np.tile(pose, (len(family), PERIODS, 1, 1))
    for i, (a, dz) in enumerate(family):
        targets[i, :, :3, 3] = pose[:3, 3] + s * [distance * np.cos(a), distance * np.sin(a), dz]
    return targets


def tilt_deg(quat):
    """The angle between the box's z axis and the world's, per candidate (quat: n x 4, w x y z)."""
    w, x, y, z = quat.T
    return np.degrees(np.arccos(np.clip(1 - 2 * (x * x + y * y), -1, 1)))


def expand(pool, parent, pose, family, ids, stop, label):
    """One batch from parent (the hand at pose), then the planner's own rejection and ranking."""
    batch = pool.rollout(parent, pushes(pose, family), ids=ids,
                         bodies=["box"], terminate=stop)
    box = batch.terminal.bodies.pos[:, 0]                  # n x 3, the box at each child
    tilt = tilt_deg(batch.terminal.bodies.quat[:, 0])
    upright = tilt <= TIPPED_DEG
    on_table = box[:, 2] > TABLE_TOP
    distance = np.linalg.norm(box[:, :2] - BOX_GOAL, axis=1)  # the score: lower is better
    # eligible(): complete (or finished), so neither stop is kept; & combines it with the pose.
    order = batch.rank(distance, accept=batch.eligible() & upright & on_table)
    rows = []
    for i in range(len(batch)):
        status = mjf.RolloutStatus(int(batch.status[i])).name.lower()
        why = (None if i in order else
               "robot: " + status if status in ("reflex", "limit", "fault", "stop_force") else
               f"application: reason {int(batch.reason[i])}" if status.startswith("judge") else
               "score: tipped" if not upright[i] else "score: off the table")
        rows.append({"id": int(batch.ids[i]), "angle_deg": round(float(np.degrees(family[i][0]))),
                     "height_m": family[i][1], "status": status, "reason": int(batch.reason[i]),
                     "app_reason": int(batch.terminal.app_reason[i]),
                     "cause": mjf.RolloutCause(int(batch.terminal.cause[i])).name,
                     "box": box[i].tolist(), "tilt_deg": float(tilt[i]),
                     "distance_m": float(distance[i]), "rejected": why})
    counts = {}
    for r in rows:
        key = (r["rejected"] or "kept").split(":")[0]
        counts[key] = counts.get(key, 0) + 1
    parts = [f"{v} kept" if k == "kept" else f"{v} rejected by the {k}" for k, v in counts.items()]
    print(f"{label}: {len(batch)} candidates; " + ", ".join(parts))
    return batch, order, distance, rows


def main():
    model = scene()
    panda = mjf.Panda(model, mjf.models.config("panda"))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    box_q = model.joint(model.body("box").jntadr[0]).qposadr[0]
    data.qpos[box_q:box_q + 7] = model.qpos0[box_q:box_q + 7]  # the keyframe has no box
    mujoco.mj_forward(model, data)

    # The node: a standalone approach lowers the hand behind the box (1.5 s, then 0.5 s holding).
    control = mjf.CartesianImpedance(panda)
    control.start(data)
    home = control.pose(data)
    behind = np.array([0.54, 0.0, 0.335])
    for k in range(1, 2001):
        target = home.copy()
        target[:3, 3] += ramp(k, 1500) * (behind - home[:3, 3])
        control.step(data, target)
    node = control.capture(data)
    pool = mjf.make_pool(control, workers=8)
    stop = mjf.stop_on_contact(model, ["hand", "left_finger", "right_finger"], "table",
                               reason=TOUCHED_TABLE)
    report = {"mujoco": mujoco.__version__, "mj_franka": mjf.__version__,
              "box_goal": BOX_GOAL.tolist()}

    family = [(a, dz) for a in ANGLES for dz in HEIGHTS]
    first, order, distance, rows = expand(pool, node, control.pose(data), family,
                                          np.arange(len(family)), stop, "level 1")
    status = np.array([r["status"] for r in rows])
    check(np.any((status == "reflex") & (first.terminal.cause == mjf.RolloutCause.REFLEX)),
          "the robot's reflex stopped the pushes into the post (cause REFLEX)")
    judged = status == "judge"
    check(np.any(judged) and np.all(first.reason[judged] == TOUCHED_TABLE)
          and np.all(first.terminal.app_reason[judged] == TOUCHED_TABLE)
          and np.all(first.terminal.cause[judged] == mjf.RolloutCause.APPLICATION),
          "the application's callback stopped every dive into the table, with its code 2")
    check(any(r["rejected"] == "score: tipped" for r in rows), "the score rejected tipped boxes")
    check(len(order) >= 3, f"at least three children to expand ({len(order)} kept)")
    report["level1"] = {"candidates": rows, "ranked_ids": first.ids[order].tolist()}

    # Expand the best three: from each child, 14 lower pushes, ids 100 * (id + 1) + j.
    family2 = [(a, dz) for a in ANGLES for dz in (0.0, 0.03)]
    best_plan, report["level2"] = None, []
    for i in order[:3]:
        child = first.children[i]
        ids = 100 * (int(first.ids[i]) + 1) + np.arange(len(family2))
        second, order2, distance2, rows2 = expand(pool, child, first.terminal.ee[i], family2,
                                                  ids, stop, f"level 2 from id {int(first.ids[i])}")
        report["level2"].append({"from": int(first.ids[i]), "candidates": rows2,
                                 "ranked_ids": second.ids[order2].tolist()})
        if len(order2) and (best_plan is None or distance2[order2[0]] < best_plan[2]):
            j = order2[0]
            best_plan = (int(first.ids[i]), int(second.ids[j]), float(distance2[j]))

    check(best_plan is not None, "some two-push plan was kept")
    if best_plan is None:  # no child was kept, or none of its pushes: nothing to index
        print("no two-push plan was kept: keep the node and replan\nFAIL")
        return 1
    one = float(distance[order[0]])
    first_id, second_id, two = best_plan
    print(f"best one push: id {int(first.ids[order[0]])}, box {one * 100:.1f} cm from its goal")
    print(f"best two pushes: ids {first_id} then {second_id}, box {two * 100:.1f} cm from its goal")
    check(two < one, "the second push brings the box closer than the best single push")
    report["plan"] = {"ids": [first_id, second_id], "distance_m": two,
                      "single_push": {"id": int(first.ids[order[0]]), "distance_m": one}}
    report["failures"] = FAILURES
    if len(sys.argv) > 1:
        with open(sys.argv[1], "w") as f:
            json.dump(report, f, indent=1, sort_keys=True)
            f.write("\n")
    print("FAIL" if FAILURES else "all checks passed")
    return 1 if FAILURES else 0


if __name__ == "__main__":
    raise SystemExit(main())
