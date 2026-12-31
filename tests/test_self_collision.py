"""Arm self-collision in the packaged models (#110; docs/api.md, "Contact"), from the installed
package.

    python tests/test_self_collision.py <report.json>

Each robot (mj_franka.models.ROBOTS) runs through Controller ticks (10 ms, the profile's 10 1 ms
steps), from the home keyframe, on two variants of the same model:
  new  the packaged model (robot geoms contype 2, conaffinity 3; franka_description's SRDF pairs
       excluded)
  old  the same compiled model with the robot geoms' and bodies' conaffinity set to 1, the bits
       before 0.4: no robot-robot pair
A motion moves joint 4 from home over MOVE ticks ((1 - cos) / 2) and holds it HOLD ticks. Checks,
declared before the first run:
  into      joint 4 to 0.075 rad above its lower limit, with the hand. old: no robot-robot
            contact, no reflex, every tick run. new: the first robot-robot contact is between the
            hand or a finger and link0 or link1, and the reflex stops the arm in that tick; joint
            4 stops at least 0.05 rad short of old's.
  clear     joint 4 to CLEAR (-2.86 rad), where every robot pair is at least 10 mm apart: no
            robot-robot contact or reflex, and old and new bitwise equal at every tick (qpos,
            qvel, ctrl, contacts).
  starts    no robot-robot contact at home, with and without the hand, nor at the start of
            tests/motion_libfranka's press into joint 4's lower limit (joint 4 -3.0, joint 6 3.0
            rad).
  gripper   holding home 100 ticks, the controller's grasp force closes the fingers on nothing:
            no robot-robot contact at any tick, old and new bitwise equal.
  tool      the bare arm with examples/mounted_tool.py's pusher (contype 2, conaffinity 1),
            joint 4 to 0.03 rad above its lower limit. old: no pusher-arm contact, no reflex.
            new: the first robot-robot contact is the pusher's with a link, and the reflex stops
            the arm in that tick.
  batch     one Pool.rollout from home of into, clear and two clear siblings (joint 4 to -2.0 and
            -2.5 rad): into stops on the reflex at the tick and step of its standalone run, the
            others run every tick and end in their standalone runs' state, bitwise; 1 and 4
            workers give the same children.
  through   with the reflex and the limit monitor off (PandaConfig.reflex, .limits = False):
            into's motion, 30 ticks held, then back to home over MOVE ticks. The arm comes into contact and separates (no robot-
            robot contact at the end). A checkpoint at the end of the first tick in contact,
            restored and run on, ends bitwise as the uninterrupted run, and so does a
            Pool.rollout from it.
  identity  a checkpoint captured on old is refused by new (ValueError).
Reported, not checked: at into's reflex stop, the external torque, the wrench estimate at the
reflex site and the self-contact forces (mj_contactForce). The estimate assumes the load acts at
the site, so for a self-contact it describes no force on the hand.

Departures from the plan, decided before the first run: the motions run through Controller ticks
(the reflex's layer, which Pool rollouts and checkpoints use), not Motion; the load estimate is
compared with the self-contact forces, not with a separate external press.

Run 1 (macOS arm64) failed two checks; both were amended, and the amendments are kept here:
- fr3 tool: the first pusher-link1 contact was found at the end of tick 180 and the reflex
  stopped the arm in the first physics step of tick 181, the first step in which the contact acts.
  "In that tick" is amended, for into and tool alike, to "in that tick or at the first physics
  step of the next".
- fr3 through: this file's runner ignored limit use, which Controller.run and Pool stop on (over
  1, after the reflex); with the reflex off, the FR3's limit monitor stopped the Pool one tick
  after the contact, so the pooled continuation differed. The runner now stops as Controller.run
  does; through turns the limit monitor off too, so the arm passes through contact, and checks,
  with it on, that the Pool stops where this runner does (a check added after run 1). Run 2 failed
  through on both arms because that amendment dropped the restored run's per-tick limit_use call,
  which Controller.run makes; it was put back.

The report holds per check its values and digests; two runs on one host write it byte for byte.
Exits 1 on any failure.
"""

import hashlib
import json
import math
import sys
from pathlib import Path

import mj_franka
import mujoco
import numpy as np
from mj_franka import models

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "examples"))
import mounted_tool  # noqa: E402

MOVE, HOLD = 200, 50  # ticks
INTO, TOOL = 0.075, 0.03  # rad above joint 4's lower limit
CLEAR = -2.86  # rad: every robot pair at least 10 mm apart, both arms
SIBLINGS = (-2.0, -2.5)
ROBOT = ("link", "hand", "left_finger", "right_finger", "pusher")
failures = []


def check(ok, what):
    print(("PASS " if ok else "FAIL ") + what)
    if not ok:
        failures.append(what)


def robot_bodies(m):
    return {b for b in range(m.nbody) if m.body(b).name.startswith(ROBOT)}


def old(m):
    """The model with the robot's conaffinity 1, as before 0.4 (modified in place)."""
    bodies = robot_bodies(m)
    for g in range(m.ngeom):
        if m.geom_bodyid[g] in bodies and m.geom_contype[g]:
            m.geom_conaffinity[g] = 1
    for b in bodies:
        m.body_conaffinity[b] = 1
    return m


def variants(robot, hand=True, tool=False):
    make = (lambda: mounted_tool.scene(robot)) if tool else (lambda: models.load(robot, hand=hand))
    return {"new": make(), "old": old(make())}


def robot_contacts(m, d):
    """{(body, body): deepest distance} over contacts between two robot bodies."""
    bodies, out = robot_bodies(m), {}
    for c in d.contact[: d.ncon]:
        if m.geom_bodyid[c.geom1] in bodies and m.geom_bodyid[c.geom2] in bodies:
            pair = tuple(sorted(m.body(m.geom_bodyid[g]).name for g in c.geom))
            out[pair] = min(out.get(pair, 0.0), float(c.dist))
    return out


def world(m, d):
    out = np.empty(mujoco.mj_stateSize(m, mujoco.mjtState.mjSTATE_INTEGRATION))
    mujoco.mj_getState(m, d, out, mujoco.mjtState.mjSTATE_INTEGRATION)
    return out


def start(m, robot, hand, reflex=True, limits=True):
    config = models.config(robot, hand=hand)
    config.reflex, config.limits = reflex, limits
    panda = mj_franka.Panda(m, config)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    mujoco.mj_forward(m, d)
    controller = mj_franka.Controller(panda)
    controller.reset(d.qpos[:7].copy())
    return panda, d, controller


def targets(q0, legs):
    """Joint targets per tick: for each (joint-4 goal, ticks to it, ticks held), a (1 - cos) / 2
    move from the previous goal, then the hold."""
    out, q4 = [], q0[3]
    for goal, move, hold in legs:
        for k in range(move):
            t = q0.copy()
            t[3] = q4 + (goal - q4) * (1.0 - math.cos(math.pi * (k + 1) / move)) / 2.0
            out.append(t)
        out += [np.r_[q0[:3], goal, q0[4:]]] * hold
        q4 = goal
    return np.ascontiguousarray(out)


def run(m, panda, d, controller, plan):
    """Tick through plan to its end or a stop, in Controller.run's order (the reflex, then limit
    use over 1): per tick a digest row, the first robot-robot contact, and the stop."""
    h = hashlib.sha256()
    first, stop, ticks, result = None, None, 0, None
    for k, target in enumerate(plan):
        result = controller.tick(d, target)
        use = controller.limit_use(d)
        ticks = k + 1
        h.update(d.qpos.tobytes() + d.qvel.tobytes() + d.ctrl.tobytes())
        h.update(np.array([d.ncon], "<i8").tobytes())
        for c in d.contact[: d.ncon]:
            h.update(np.array([c.geom1, c.geom2], "<i8").tobytes() + np.float64(c.dist).tobytes())
        rc = robot_contacts(m, d)
        if rc and first is None:
            first = {"tick": k, "pairs": ["-".join(p) for p in sorted(rc)]}
        if result.reflex or use > 1.0:
            stop = {"kind": "reflex" if result.reflex else "limit", "tick": k,
                    "substeps": int(result.substeps)}
            break
    return {"digest": h.hexdigest(), "ticks": ticks, "first": first, "stop": stop,
            "q4": float(d.qpos[3]), "load": np.array(result.load), "end_contacts": robot_contacts(m, d)}


def at_contact(n):
    """The reflex stopped the arm at the first robot-robot contact: in the tick that found it, or
    at the first physics step of the next tick (the first step in which the contact acts)."""
    f, s = n["first"], n["stop"]
    return (f is not None and s is not None and s["kind"] == "reflex"
            and (s["tick"] == f["tick"] or (s["tick"] == f["tick"] + 1 and s["substeps"] == 1)))


def into(robot, r):
    ms = variants(robot)
    goal = ms["new"].jnt_range[3, 0] + INTO
    out = {}
    for v, m in ms.items():
        panda, d, c = start(m, robot, True)
        out[v] = run(m, panda, d, c, targets(d.qpos[:7].copy(), [(goal, MOVE, HOLD)]))
        if v == "new" and out[v]["stop"]:
            f = np.zeros(6)
            forces = []
            bodies = robot_bodies(m)
            for i, con in enumerate(d.contact[: d.ncon]):
                if m.geom_bodyid[con.geom1] in bodies and m.geom_bodyid[con.geom2] in bodies:
                    mujoco.mj_contactForce(m, d, i, f)
                    forces.append(round(float(f[0]), 1))
            out[v]["self_contact_normal_N"] = forces
    o, n = out["old"], out["new"]
    check(o["first"] is None and o["stop"] is None and o["ticks"] == MOVE + HOLD,
          f"{robot} into, old: no robot-robot contact, no reflex, {o['ticks']} ticks, joint 4 "
          f"{o['q4']:.4f}")
    pairs = n["first"]["pairs"] if n["first"] else []
    ok_pairs = bool(pairs) and all(
        set(p.split("-")) & {"hand", "left_finger", "right_finger"}
        and set(p.split("-")) & {"link0", "link1"} for p in pairs)
    check(ok_pairs and at_contact(n) and n["q4"] >= o["q4"] + 0.05,
          f"{robot} into, new: first contact {pairs} at tick "
          f"{n['first'] and n['first']['tick']}, reflex at {n['stop']}, joint 4 {n['q4']:.4f}")
    load = n["load"]
    r["into"] = {"old": {"ticks": o["ticks"], "q4": round(o["q4"], 6)},
                 "new": {"first": n["first"], "stop": n["stop"], "q4": round(n["q4"], 6),
                         "tau_ext_Nm": [round(float(x), 1) for x in load[:7]],
                         "wrench_estimate": [round(float(x), 1) for x in load[7:]],
                         "self_contact_normal_N": n.get("self_contact_normal_N")}}
    print(f"  {robot} into: tau_ext {r['into']['new']['tau_ext_Nm']} N m; wrench estimate "
          f"{r['into']['new']['wrench_estimate']}; self-contact normal forces "
          f"{n.get('self_contact_normal_N')} N")


def clear(robot, r):
    ms = variants(robot)
    m = ms["new"]
    d = mujoco.MjData(m)
    d.qpos[:] = m.key("home").qpos
    d.qpos[3] = CLEAR
    saved = m.geom_margin.copy()
    m.geom_margin[:] = 0.010
    mujoco.mj_forward(m, d)
    near = robot_contacts(m, d)
    m.geom_margin[:] = saved
    out = {}
    for v, mv in ms.items():
        panda, d, c = start(mv, robot, True)
        out[v] = run(mv, panda, d, c, targets(d.qpos[:7].copy(), [(CLEAR, MOVE, HOLD)]))
    o, n = out["old"], out["new"]
    check(not near and n["first"] is None and n["stop"] is None and o["digest"] == n["digest"],
          f"{robot} clear: nothing within 10 mm at joint 4 {CLEAR}; no contact or reflex; old and "
          f"new bitwise equal ({o['digest'] == n['digest']})")
    r["clear"] = {"digest": n["digest"], "ticks": n["ticks"]}


def starts(robot, r):
    seen = {}
    for hand in (True, False):
        m = models.load(robot, hand=hand)
        d = mujoco.MjData(m)
        mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
        mujoco.mj_forward(m, d)
        seen[f"home {'hand' if hand else 'bare'}"] = sorted(robot_contacts(m, d))
    m = models.load(robot)
    d = mujoco.MjData(m)
    d.qpos[:] = m.key("home").qpos
    d.qpos[3], d.qpos[5] = -3.0, 3.0
    mujoco.mj_forward(m, d)
    seen["motion_libfranka press"] = sorted(robot_contacts(m, d))
    check(not any(seen.values()), f"{robot} starts: robot-robot contacts {seen}")
    r["starts"] = {k: ["-".join(p) for p in v] for k, v in seen.items()}


def gripper(robot, r):
    out = {}
    for v, m in variants(robot).items():
        panda, d, c = start(m, robot, True)
        out[v] = run(m, panda, d, c, targets(d.qpos[:7].copy(), [(d.qpos[3], 1, 99)]))
        out[v]["fingers"] = [round(float(x), 6) for x in d.qpos[7:9]]
    o, n = out["old"], out["new"]
    check(n["first"] is None and n["stop"] is None and o["digest"] == n["digest"],
          f"{robot} gripper: fingers closed to {n['fingers']} m, no robot-robot contact, old and "
          f"new bitwise equal ({o['digest'] == n['digest']})")
    r["gripper"] = {"fingers_m": n["fingers"], "digest": n["digest"]}


def tool(robot, r):
    ms = variants(robot, tool=True)
    goal = ms["new"].jnt_range[3, 0] + TOOL
    out = {}
    for v, m in ms.items():
        panda, d, c = start(m, robot, False)
        out[v] = run(m, panda, d, c, targets(d.qpos[:7].copy(), [(goal, MOVE, HOLD)]))
    o, n = out["old"], out["new"]
    pairs = n["first"]["pairs"] if n["first"] else []
    check(o["first"] is None and o["stop"] is None,
          f"{robot} tool, old: no robot-robot contact, no reflex, joint 4 {o['q4']:.4f}")
    check(bool(pairs) and all("pusher" in p for p in pairs) and at_contact(n),
          f"{robot} tool, new: first contact {pairs} at tick {n['first'] and n['first']['tick']}, "
          f"reflex at {n['stop']}")
    r["tool"] = {"first": n["first"], "stop": n["stop"]}


def digest(world_, controller_):
    return hashlib.sha256(world_.tobytes() + controller_.tobytes()).hexdigest()


def batch(robot, r):
    m = models.load(robot)
    panda, d, c = start(m, robot, True)
    cp = mj_franka.Checkpoint.capture(panda, d, c)
    q0 = d.qpos[:7].copy()
    goals = [m.jnt_range[3, 0] + INTO, CLEAR, *SIBLINGS]
    plans = np.ascontiguousarray([targets(q0, [(g, MOVE, HOLD)]) for g in goals])
    n = np.full(len(goals), MOVE + HOLD, np.int32)
    four = mj_franka.Pool(panda, workers=4).rollout(cp, plans, n)
    one = mj_franka.Pool(panda, workers=1).rollout(cp, plans, n)
    same_workers = all(digest(a.world, a.controller) == digest(b.world, b.controller)
                       for a, b in zip(four.children, one.children))
    alone = []
    for i, plan in enumerate(plans):
        d, c = mujoco.MjData(m), mj_franka.Controller(panda)
        cp.restore(panda, d, c)
        res = run(m, panda, d, c, plan)
        child = four.children[i]
        alone.append({"ticks": res["ticks"], "stop": res["stop"],
                      "same": world(m, d).tobytes() == child.world.tobytes()
                      and c.save().tobytes() == child.controller.tobytes()})
    status = [int(s) for s in four.status]
    s0 = alone[0]["stop"]
    ok = (status[0] == int(mj_franka.RolloutStatus.REFLEX) and s0 is not None
          and int(four.periods[0]) == s0["tick"] + 1
          and int(four.stop_step[0]) == s0["substeps"]
          and all(s == int(mj_franka.RolloutStatus.COMPLETE) for s in status[1:])
          and all(int(t) == MOVE + HOLD for t in four.periods[1:])
          and all(a["same"] for a in alone[1:]))
    check(ok and same_workers,
          f"{robot} batch: status {status}, periods {[int(t) for t in four.periods]}; into's "
          f"standalone stop {s0}; the others equal their standalone runs "
          f"{[a['same'] for a in alone[1:]]}; 1 and 4 workers the same ({same_workers})")
    r["batch"] = {"status": status, "periods": [int(t) for t in four.periods],
                  "stop_step": [int(s) for s in four.stop_step],
                  "children": [digest(x.world, x.controller) for x in four.children]}


def through(robot, r):
    m = models.load(robot)
    goal = m.jnt_range[3, 0] + INTO
    plan = None
    stops = {}
    for limits in (True, False):  # with the limit monitor on, the Pool's stop is reported
        panda, d, c = start(m, robot, True, reflex=False, limits=limits)
        q0 = d.qpos[:7].copy()
        plan = targets(q0, [(goal, MOVE, 30), (q0[3], MOVE, 30)])
        if limits:
            res = mj_franka.Pool(panda, workers=1).rollout(
                mj_franka.Checkpoint.capture(panda, d, c), plan[None],
                np.array([len(plan)], np.int32))
            stops = {"status": int(res.status[0]), "periods": int(res.periods[0])}
            lim = run(m, panda, d, c, plan)["stop"]
    split, cp = None, None
    for k, target in enumerate(plan):
        c.tick(d, target)
        assert c.limit_use(d) == 0.0  # limits off
        if split is None and robot_contacts(m, d):
            split, cp = k + 1, mj_franka.Checkpoint.capture(panda, d, c)
    whole = digest(world(m, d), c.save())
    end = robot_contacts(m, d)
    rest = np.ascontiguousarray(plan[split:]) if split else plan[:0]
    resumed = pooled = None
    if cp is not None:
        d2, c2 = mujoco.MjData(m), mj_franka.Controller(panda)
        cp.restore(panda, d2, c2)
        for target in rest:
            c2.tick(d2, target)
            assert c2.limit_use(d2) == 0.0  # as Controller.run, once per tick
        resumed = digest(world(m, d2), c2.save())
        out = mj_franka.Pool(panda, workers=2).rollout(
            cp, np.ascontiguousarray(rest[None]), np.array([len(rest)], np.int32))
        pooled = digest(out.children[0].world, out.children[0].controller)
    check(split is not None and not end and resumed == whole and pooled == whole,
          f"{robot} through: in contact from tick {split}, none at the end ({sorted(end)}); "
          f"restored and pooled continuations equal the uninterrupted run "
          f"({resumed == whole}, {pooled == whole})")
    kinds = {int(mj_franka.RolloutStatus.COMPLETE): None,
             int(mj_franka.RolloutStatus.REFLEX): "reflex",
             int(mj_franka.RolloutStatus.LIMIT): "limit"}
    agree = (kinds.get(stops["status"], "?") == (lim and lim["kind"])
             and stops["periods"] == (lim["tick"] + 1 if lim else len(plan)))
    check(agree, f"{robot} through, limits on: the Pool's stop {stops} is this runner's {lim}")
    r["through"] = {"split_tick": split, "end": whole, "limits_on": {"pool": stops, "run": lim}}


def identity(robot, r):
    ms = variants(robot)
    po, d, c = start(ms["old"], robot, True)
    cp = mj_franka.Checkpoint.capture(po, d, c)
    pn = mj_franka.Panda(ms["new"], models.config(robot))
    try:
        cp.restore(pn, mujoco.MjData(ms["new"]), mj_franka.Controller(pn))
        refused, why = False, ""
    except ValueError as e:
        refused, why = True, str(e)
    check(refused, f"{robot} identity: a checkpoint from the old model is refused ({why})")
    r["identity"] = refused


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    out = Path(sys.argv[1])
    report = {"mujoco": mujoco.__version__, "mj_franka": mj_franka.__version__}
    for robot in models.ROBOTS:
        r = report[robot] = {}
        for case in (into, clear, starts, gripper, tool, batch, through, identity):
            case(robot, r)
    out.write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"{len(failures)} failure(s); wrote {out}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
