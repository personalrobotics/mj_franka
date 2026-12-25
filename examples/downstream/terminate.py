"""Your own compiled stop from Python: terminate.cpp's ForbiddenContact (docs/futures.md, #101).

    python examples/downstream/terminate.py <build-dir> [report.json]

<build-dir> is where this directory's CMakeLists.txt built the extension module
terminate_example (Python's development headers needed), against the installed mj_franka:

    cmake -S examples/downstream -B build-downstream \\
      -DCMAKE_PREFIX_PATH="$(python -c 'import mj_franka; print(mj_franka.get_cmake_dir())')" \\
      -DMJF_PYTHON_EXECUTABLE="$(which python)"
    cmake --build build-downstream --target terminate_example

A batch can end a candidate for three kinds of reason, and they are kept apart:
  robot termination        mj_franka's reflexes, limits and faults. Always active, in C++; reported
                           in batch.status and batch.terminal.cause.
  application termination  optional: a compiled Terminate passed as terminate=, here the C++
                           ForbiddenContact, which stops a candidate with the application's own
                           code. Reported as JUDGE (at a period's end, branchable) or JUDGE_STEP
                           (inside Pool's 10 ms tick, not branchable), with the code in
                           batch.reason and batch.terminal.app_reason.
  scoring                  your NumPy after the rollout, with no callback at all.
Stop a candidate early only when continuing is wasteful or meaningless (it touched something it
must never touch, or it has already succeeded); otherwise let it run and score it afterwards. When
the robot and the callback stop the same step, the robot's status and cause are kept and the
callback's code goes in app_reason.

ForbiddenContact's codes, which mean something only to this application:
  1 success    the hand's position after the step is in a goal box;
  2 rejected   a hand or finger geom touches the table, even between the physics steps of a tick;
  3 budget     the candidate has run more physics steps than its id's budget.

The scene is the packaged Panda with a table 1 cm below the fingertips at home. Shown:
  Pool from home: hold, press (2), lift (1), a budgeted hold (3), each stop inside a tick a
    JUDGE_STEP whose stop_step names the physics step, and not branchable;
  ImpedancePool (1 ms periods): a lift completes, and a descent onto the table stopped by code 2 as JUDGE, at a period
    boundary, branchable, and continued from its child;
  precedence: with the hand on the table, a deep press meets the reflex at physics step S; a
    budget of S steps fires at that same step: the status and cause are the reflex's and
    app_reason is 3. With S - 1, the callback stops first.

Writes the report (statuses, codes, causes, steps) when given a path; exits 1 if a check fails.
"""

import json
import sys

import mujoco
import numpy as np

import mj_franka

FAILURES = []
RS, RC = mj_franka.RolloutStatus, mj_franka.RolloutCause


def check(ok, what):
    print(f"  {'ok  ' if ok else 'FAIL'} {what}")
    if not ok:
        FAILURES.append(what)


def scene():
    """The Panda with a table whose top is 1 cm below the end effector at home."""
    bare = mujoco.MjModel.from_xml_path(str(mj_franka.models.path("panda")))
    d = home(bare)
    x, y, z = mj_franka.Controller(mj_franka.Panda(bare, mj_franka.models.config("panda"))) \
        .pose(d)[:3, 3]
    top = z - 0.01
    spec = mujoco.MjSpec.from_file(str(mj_franka.models.path("panda")))
    spec.worldbody.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                            size=[0.2, 0.2, top / 2], pos=[x, y, top / 2])
    return spec.compile()


def home(model):
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    return data


def hand_geoms(model):
    return [g for g in range(model.ngeom)
            if model.body(model.geom_bodyid[g]).name in ("hand", "left_finger", "right_finger")]


def presses(q, depths, ticks=60):
    """Joint 2 ramped by each depth (rad) over half the ticks, then held: down is positive."""
    out = np.repeat(q[None, None], len(depths), 0).repeat(ticks, 1).copy()
    for i, dz in enumerate(depths):
        out[i, :, 1] += dz * np.minimum(1.0, np.arange(1, ticks + 1) / (ticks // 2))
    return out


def summary(batch):
    return {"status": [RS(int(s)).name.lower() for s in batch.status],
            "reason": batch.reason.tolist(), "app_reason": batch.terminal.app_reason.tolist(),
            "cause": [RC(int(c)).name.lower() for c in batch.terminal.cause],
            "steps": batch.steps.tolist(), "stop_step": batch.stop_step.tolist(),
            "branchable": batch.branchable().tolist()}


def pool_part(te, model, panda, report):
    print("Pool, 10 ms ticks, from home:")
    d = home(model)
    q = d.qpos[:7].copy()
    control = mj_franka.Controller(panda)
    control.reset(q)
    parent = mj_franka.Checkpoint.capture(panda, d, control)
    z0 = d.xpos[model.body("hand").id, 2]
    table = model.geom("table").id
    # Codes 1, 2, 3: the goal is the hand 5 mm higher; the table is forbidden; id 40 has 150 steps.
    stop = te.forbidden_contact(model, model.body("hand").id, [-np.inf, -np.inf, z0 + 0.005],
                                [np.inf] * 3, hand_geoms(model), [table], budgets={40: 150})
    names = ["hold", "press", "lift", "budgeted hold"]
    targets = presses(q, [0.0, 0.02, -0.02, 0.0])
    ids = np.array([10, 20, 30, 40], np.int64)
    pool = mj_franka.Pool(panda, 4)
    b = pool.rollout(parent, targets, ids=ids, terminate=stop)
    for i, name in enumerate(names):
        print(f"  {name:14s} {RS(int(b.status[i])).name:10s} reason {int(b.reason[i])}  "
              f"steps {int(b.steps[i])}  stop_step {int(b.stop_step[i])}")
    check(b.reason.tolist() == [0, 2, 1, 3], "codes: hold 0, press 2, lift 1, budget 3")
    check(b.status[0] == RS.COMPLETE and b.terminal.cause[0] == RC.NONE, "the hold completes")
    stopped = [1, 2, 3]
    check(all(b.terminal.cause[i] == RC.APPLICATION for i in stopped)
          and b.terminal.app_reason.tolist() == b.reason.tolist(),
          "each stop's cause is APPLICATION, and app_reason equals reason")
    check(int(b.steps[3]) == 150, "the budget stops id 40 after exactly 150 physics steps")
    inside = [i for i in stopped if b.status[i] == RS.JUDGE_STEP]
    check(len(inside) > 0 and all(not b.branchable()[i] and 0 < b.stop_step[i] < 10
                                  for i in inside),
          f"stops inside a tick ({', '.join(names[i] for i in inside)}) are JUDGE_STEP, with "
          "stop_step inside the tick, and not branchable")
    try:
        pool.rollout(b.children[inside[0]], targets[:1])
        check(False, "branching from a JUDGE_STEP child is refused")
    except ValueError:
        check(True, "branching from a JUDGE_STEP child is refused")
    report["pool"] = summary(b)


def impedance_part(te, model, panda, report):
    print("ImpedancePool, 1 ms periods, from home:")
    d = home(model)
    ci = mj_franka.CartesianImpedance(panda)
    ci.start(d)
    parent = ci.capture(d)
    pose = ci.pose(d)
    stop = te.forbidden_contact(model, model.body("hand").id, [np.inf] * 3, [np.inf] * 3,
                                hand_geoms(model), [model.geom("table").id])
    P = 2000
    s = 0.5 - 0.5 * np.cos(np.pi * np.minimum(1.0, np.arange(1, P + 1) / 1500))
    targets = np.tile(pose, (2, P, 1, 1))
    targets[0, :, 2, 3] += 0.02 * s   # a lift 2 cm, clear of the table
    targets[1, :, 2, 3] -= 0.03 * s   # a descent 3 cm, 2 cm into the table
    pool = mj_franka.make_pool(ci, workers=2)
    b = pool.rollout(parent, targets, terminate=stop)
    for i, name in enumerate(["lift", "descent"]):
        print(f"  {name:14s} {RS(int(b.status[i])).name:10s} reason {int(b.reason[i])}  "
              f"periods {int(b.periods[i])}")
    check(b.status[0] == RS.COMPLETE and b.status[1] == RS.JUDGE and b.reason[1] == 2,
          "the descent is stopped by code 2 as JUDGE, at a period boundary")
    check(bool(b.branchable()[1]) and b.terminal.cause[1] == RC.APPLICATION,
          "a JUDGE child may be branched from")
    lift = np.tile(b.terminal.ee[1], (1, 500, 1, 1))
    lift[0, :, 2, 3] += 0.01 * np.minimum(1.0, np.arange(1, 501) / 400)
    again = pool.rollout(b.children[1], lift)
    check(again.status[0] == RS.COMPLETE, "the child lifts off the table and completes")
    report["impedance"] = {"first": summary(b), "again": summary(again)}


def precedence_part(te, model, panda, report):
    print("Precedence: the reflex and the callback at the same physics step:")
    d = home(model)
    q = d.qpos[:7].copy()
    control = mj_franka.Controller(panda)
    control.reset(q)
    hand = set(hand_geoms(model))
    table = model.geom("table").id

    def on_table():
        return any((c.geom1 in hand and c.geom2 == table) or (c.geom2 in hand and c.geom1 == table)
                   for c in d.contact[:d.ncon])

    # Press joint 2 forward until the hand meets the table, then hold. limit_use advances the
    # monitored limit's history each tick, as a pool's ticks do, so the checkpoint carries it.
    while not on_table():
        q[1] += 0.0002
        control.tick(d, q)
        control.limit_use(d)
    for _ in range(20):
        control.tick(d, q)
        control.limit_use(d)
    parent = mj_franka.Checkpoint.capture(panda, d, control)
    targets = presses(q, [0.02])
    pool = mj_franka.Pool(panda, 1)
    base = pool.rollout(parent, targets)
    S = int(base.steps[0])

    def budget(steps):  # only the budget can fire: no goal box, no forbidden geoms
        return te.forbidden_contact(model, model.body("hand").id, [np.inf] * 3, [np.inf] * 3,
                                    [], [], budgets={0: steps})

    same = pool.rollout(parent, targets, terminate=budget(S))
    early = pool.rollout(parent, targets, terminate=budget(S - 1))
    print(f"  without a callback  {RS(int(base.status[0])).name}, cause "
          f"{RC(int(base.terminal.cause[0])).name}, at physics step {S}")
    print(f"  budget {S:<12d} {RS(int(same.status[0])).name}, cause "
          f"{RC(int(same.terminal.cause[0])).name}, app_reason {int(same.terminal.app_reason[0])}")
    print(f"  budget {S - 1:<12d} {RS(int(early.status[0])).name}, reason {int(early.reason[0])}")
    check(base.status[0] == RS.REFLEX, "the deep press meets the reflex")
    check(same.status[0] == RS.REFLEX and same.reason[0] == 0
          and same.terminal.cause[0] == base.terminal.cause[0]
          and same.terminal.cause_index[0] == base.terminal.cause_index[0]
          and same.terminal.app_reason[0] == 3,
          "at the same step the robot's status and cause are kept, the code is app_reason")
    check(early.status[0] in (RS.JUDGE, RS.JUDGE_STEP) and early.reason[0] == 3
          and int(early.steps[0]) == S - 1, "one step earlier the callback stops first")
    report["precedence"] = {"reflex_step": S, "without": summary(base), "same": summary(same),
                            "earlier": summary(early)}


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    sys.path.insert(0, sys.argv[1])
    import terminate_example as te

    model = scene()
    panda = mj_franka.Panda(model, mj_franka.models.config("panda"))
    report = {"mujoco": mujoco.__version__, "mj_franka": mj_franka.__version__}
    pool_part(te, model, panda, report)
    impedance_part(te, model, panda, report)
    precedence_part(te, model, panda, report)
    report["failures"] = FAILURES
    if len(sys.argv) > 2:
        with open(sys.argv[2], "w") as f:
            json.dump(report, f, indent=1, sort_keys=True)
            f.write("\n")
    print("FAIL" if FAILURES else "all checks passed")
    return 1 if FAILURES else 0


if __name__ == "__main__":
    raise SystemExit(main())
