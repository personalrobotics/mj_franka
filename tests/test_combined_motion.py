"""A motion generator and an external torque law in one motion (Motion and CartesianMotion with
MotionConfig.external_torque; docs/motion.md, "With an external torque"; issue #97), from an
installed wheel, on both packaged robots.

    python tests/test_combined_motion.py <report.json> --cpp <dir>

<dir> holds examples/downstream/combined_motion's traces (--out <dir>, run with --robot panda and
--robot fr3). libfranka's own control loop is the reference for every published command and the
callback order (tests/motion_libfranka/combined.cpp, C1 and C2); this file checks the behaviour
around it. Declared on #97 before the first run (the protocol's cases C3 to C6; each robot
follows its own libfranka: the Panda 0.9.2, generator then law; the FR3 0.21.3, law then
generator):

  C3 example   libfranka's joint_impedance_control (a 5 cm circle by a Cartesian pose motion,
               0.25 m/s, 20 s + 2 s, from its q_goal; JointImpedanceLaw on q_d, Coriolis, the
               defaults) and examples/joint_motion.py's position case with the same law, from
               examples/combined_motion.py: each finishes with no fault or reflex; its trace
               equals the C++ example's (examples/downstream/combined_motion.cpp) bitwise.
               Declared: the circle's max |q_d - q| below 0.05 rad. Amended (below): each case's
               max |q_d - q| equals its regression reference within 1e-10 rad.
  C4 transitions
     a  start from rest: the first published torque is rate-limited from tau_J_d = 0, and the law
        sees q_d = the measured joints (its task torque is exactly its 5 N m feedforward)
     b  a joint-velocity reversal (+-0.3 rad/s on joint 1): finishes, no fault
     c  a generator finish at rest: Panda: the last torque is the previous one, bitwise, the law
        not called; FR3: the last torque is new. Finished.
     d  a law finish at rest (the last command 1e-9 rad off): Panda: both streams new; FR3: the
        last motion command is the previous one, bitwise, the new command unused. Finished.
     e  a law finish while moving at 0.1 rad/s (joint position): Panda:
        motion_finished_while_moving; FR3: joint_motion_generator_velocity_discontinuity (the
        re-sent q_c stops q_d in one period)
     f  a NaN feedforward: fault "Commanding value is infinite or NaN.", data unchanged
     g  a 5 N m feedforward step: with the torque rate limiter off, fault
        controller_torque_discontinuity, data unchanged; with it on, no fault
     h  joint 2 lowered at 0.01 rad/s into a table (top 0.49 m): the reflex, after at least 20
        periods in contact
     i  started again after the reflex: runs and finishes
     j  stop(): stopped, at rest (|dq_d| <= 1e-3)
  C5 checkpoint  h's run, as a joint and as a Cartesian pose motion (the poses of h's joints),
               split halfway between first contact and the reflex: the restored continuation
               equals the uninterrupted one bitwise through the reflex. Two siblings from one
               checkpoint (feedforward 0 and +2 N m on joint 2), run in either order, give the
               same results. A plain TorqueControl checkpoint is refused.
  C6 no second controller  zero task torque (K = D = 0) with Coriolis while the generator moves
               q_d by joint_motion.py's amplitudes from home: every |q - q0| <= 1e-6 rad for its
               2500 periods. A native Motion (its servo tracks q_d) on the same commands moves
               more than 0.1 rad.
  repeat       the report is the same, byte for byte, on a second run on the same build

Amendments, each disclosed on #97 with the result that prompted it:
  - Before the first run, C3's joint-position case: its max |q_d - q| is reported, not gated (a
    development smoke run gave 0.082 rad on the Panda and 0.087 on the FR3).
  - After the first run, C3's circle: the declared bound failed. Max |q_d - q| was 0.1423 rad
    (Panda, period 2134) and 0.1418 rad (FR3, period 2141), both on joint 7. The example's law
    damps toward zero velocity (-D dq), so a joint lags q_d by about D dq_d / K while it moves:
    joint 7 (K 50, D 15) by 0.3 rad per rad/s. The circle's max |q_d - q| is now reported, not
    gated; nothing else in C3 changed.
  - After review, completing the one above: each C3 case's max |q_d - q| is gated against the
    value the runs measured, as a regression reference (TRACKING below, full precision from
    macOS arm64 and Linux x86-64, which gave the same values bitwise, as did every repeat on
    either). Tolerance 1e-10 rad: the largest difference between the two platforms' q or q_d
    anywhere in these four traces is 1.3e-15 rad, so a platform's rounding moves the maximum
    by a few 1e-15 at most; 1e-10 leaves a margin of more than 1e4 over that, and is far below
    any change in the law, the gains or the generator (the declared bound was off by 0.09 rad).

Writes the report (SHA-256 of each trace, the key numbers) and exits 1 on any failure.
"""

import argparse
import hashlib
import importlib.util
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import mujoco
import numpy as np

import mj_franka
from mj_franka import hardware

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("combined_motion",
                                              ROOT / "examples" / "combined_motion.py")
ex = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ex)

POS, VEL = mj_franka.MotionType.JOINT_POSITION, mj_franka.MotionType.JOINT_VELOCITY
GEN, LAW, NONE = (mj_franka.MotionFinish.GENERATOR, mj_franka.MotionFinish.CONTROLLER,
                  mj_franka.MotionFinish.NONE)
S = mj_franka.MotionStatus
failures = []


def check(ok, what):
    print(("PASS " if ok else "FAIL ") + what)
    if not ok:
        failures.append(what)


def digest(*arrays):
    h = hashlib.sha256()
    for a in arrays:
        h.update(np.ascontiguousarray(a, dtype=np.float64).tobytes())
    return h.hexdigest()


def world(robot, table=False):
    """The robot at home: (model, panda, data)."""
    if table:
        s = mujoco.MjSpec.from_file(str(mj_franka.models.path(robot)))
        s.worldbody.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                             size=[0.2, 0.2, 0.245], pos=[0.55, 0.0, 0.245])
        model = s.compile()
    else:
        model = mj_franka.models.load(robot)
    panda = mj_franka.Panda(model, mj_franka.models.config(robot))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    return model, panda, data


def motion(panda, kind=POS, law=None, torque=None):
    c = mj_franka.MotionConfig(kind)
    c.external_torque = True
    if torque is not None:
        c.torque = torque
    return mj_franka.Motion(panda, c, law if law is not None else hardware.JointImpedanceLaw())


def state(data):
    return data.time, data.qpos.copy(), data.qvel.copy()


def unchanged(data, before):
    return (data.time == before[0] and np.array_equal(data.qpos, before[1])
            and np.array_equal(data.qvel, before[2]))


def touching(model, data):
    table = model.geom("table").id
    return any(table in (c.geom1, c.geom2) for c in data.contact[:data.ncon])


# ---- C3 ----

# Each case's max |q_d - q| (rad) as measured, the regression reference (see the amendments).
TRACKING = {("panda", "circle"): 0.14225795448469758, ("panda", "position"): 0.08216368336282531,
            ("fr3", "circle"): 0.1418274844574512, ("fr3", "position"): 0.08719130424272892}
TRACKING_TOL = 1e-10

def c3(robot, cpp, report):
    for case, width in (("circle", 16), ("position", 7)):
        m, t = ex.run(robot, case)
        n = len(t["q"])
        flags = t["flags"]
        published = (t["published"].transpose(0, 2, 1).reshape(n, 16) if case == "circle"
                     else t["published"])
        rows = np.hstack([published, t["q_d"], t["dq_d"], t["q"], t["dq"], t["tau_published"],
                          t["tau"]])
        track = float(np.abs(t["q_d"] - t["q"]).max())
        name = f"{robot} C3 {case}"
        check(m.status == S.FINISHED and not (t["status"] == int(S.FAULT)).any(),
              f"{name}: {n} periods, finished, no fault or reflex ({m.status.name})")
        tracking = abs(track - TRACKING[robot, case]) <= TRACKING_TOL
        check(tracking, f"{name}: max |q_d - q| {track!r} rad, the reference "
                        f"{TRACKING[robot, case]!r} within {TRACKING_TOL} rad")
        path = Path(cpp) / f"combined-{robot}-{case}.bin"
        theirs = np.fromfile(path) if path.exists() else np.zeros(0)
        same = theirs.size == rows.size and np.array_equal(theirs.reshape(rows.shape), rows)
        check(same, f"{name}: the C++ example's trace ({path.name}) equals Python's bitwise")
        report[f"{robot}/C3/{case}"] = {"periods": n, "status": m.status.name,
                                        "max_tracking_rad": round(track, 6),
                                        "tracking_as_reference": tracking,
                                        "sha256": digest(rows), "cpp_equal": bool(same),
                                        "law_skipped_last": bool(flags[-1]
                                                                 & mj_franka.MOTION_LAW_SKIPPED)}


# ---- C4 ----

def hold(q0, n):
    return np.ascontiguousarray(np.tile(q0, (n, 1)))


def c4(robot, report):
    fr3 = robot == "fr3"
    r = {}

    # a: start from rest.
    _, panda, data = world(robot)
    q0 = data.qpos[:7].copy()
    m = motion(panda)
    m.start(data)
    target = np.zeros(7)
    target[0] = 5.0
    p = m.step(data, q0, NONE, target)
    task = np.array(p.tau_task)
    # libfranka's kMaxTorqueRate: 1000 - kLimitEps = 999.999 N m/s, for one 1 ms period.
    ok = (np.array_equal(task, target) and abs(p.tau_published[0] - 0.999999) <= 1e-12
          and bool(p.flags & mj_franka.MOTION_TORQUE_LIMITED))
    check(ok, f"{robot} C4a start: task torque {task[0]} N m (q_d = q), published "
              f"{p.tau_published[0]:.15g} N m, rate-limited from tau_J_d = 0")
    r["a"] = {"published": p.tau_published[0], "task": task[0]}

    # b: a joint-velocity reversal.
    _, panda, data = world(robot)
    v = np.zeros((2000, 7))
    v[:500, 0], v[500:1000, 0] = 0.3, -0.3
    m = motion(panda, VEL)
    m.start(data)
    t = m.run(data, v, GEN, np.zeros((2000, 7)))
    check(m.status == S.FINISHED, f"{robot} C4b velocity reversal: {m.status.name} after "
                                  f"{len(t['q'])} periods ({m.reason})")
    r["b"] = {"status": m.status.name, "sha256": digest(t["q"], t["tau_published"])}

    # c: a generator finish at rest, with a feedforward that changes every period.
    _, panda, data = world(robot)
    q0 = data.qpos[:7].copy()
    ff = np.zeros((300, 7))
    ff[:, 0] = 0.2 * np.sin(np.arange(300) / 10)
    m = motion(panda)
    m.start(data)
    t = m.run(data, hold(q0, 300), GEN, ff)
    skipped = bool(t["flags"][-1] & mj_franka.MOTION_LAW_SKIPPED)
    resent = np.array_equal(t["tau_published"][-1], t["tau_published"][-2])
    want = (not skipped and not resent) if fr3 else (skipped and resent)
    check(m.status == S.FINISHED and want,
          f"{robot} C4c generator finish: {m.status.name}; last torque "
          f"{'re-sent, law not called' if skipped and resent else 'new'}")
    r["c"] = {"status": m.status.name, "law_skipped": skipped, "torque_resent": bool(resent)}

    # d: a law finish at rest; the last command 1e-9 rad off on joint 1.
    _, panda, data = world(robot)
    q0 = data.qpos[:7].copy()
    cmd = hold(q0, 300)
    cmd[-1, 0] += 1e-9
    m = motion(panda)
    m.start(data)
    t = m.run(data, cmd, LAW, ff)
    gskipped = bool(t["flags"][-1] & mj_franka.MOTION_GENERATOR_SKIPPED)
    mresent = np.array_equal(t["published"][-1], t["published"][-2])
    tnew = not np.array_equal(t["tau_published"][-1], t["tau_published"][-2])
    want = (gskipped and mresent and tnew) if fr3 else (not gskipped and not mresent and tnew)
    check(m.status == S.FINISHED and want,
          f"{robot} C4d law finish: {m.status.name}; last motion command "
          f"{'re-sent, the new one unused' if gskipped and mresent else 'new'}, "
          f"torque {'new' if tnew else 're-sent'}")
    r["d"] = {"status": m.status.name, "generator_skipped": gskipped,
              "command_resent": bool(mresent), "torque_new": bool(tnew)}

    # e: a law finish while moving at 0.1 rad/s.
    _, panda, data = world(robot)
    q0 = data.qpos[:7].copy()
    k = np.arange(1, 1001)
    speed = 0.1 * np.where(k < 500, np.sin(np.pi * k / 1000) ** 2, 1.0)
    cmd = np.ascontiguousarray(q0 + np.outer(np.cumsum(speed) * 1e-3, np.eye(7)[0]))
    m = motion(panda)
    m.start(data)
    t = m.run(data, cmd, LAW, np.zeros((1000, 7)))
    want = ("joint_motion_generator_velocity_discontinuity" if fr3
            else "motion_finished_while_moving")
    check(m.status == S.FAULT and m.reason == want and len(t["q"]) == 1000,
          f"{robot} C4e law finish while moving: {m.status.name} ({m.reason}) at period "
          f"{len(t['q']) - 1}")
    r["e"] = {"status": m.status.name, "reason": m.reason}

    # f: a NaN feedforward.
    _, panda, data = world(robot)
    q0 = data.qpos[:7].copy()
    m = motion(panda)
    m.start(data)
    m.run(data, hold(q0, 100), NONE, np.zeros((100, 7)))
    before = state(data)
    bad = np.zeros(7)
    bad[0] = np.nan
    m.step(data, q0, NONE, bad)
    check(m.status == S.FAULT and m.reason == "Commanding value is infinite or NaN."
          and unchanged(data, before),
          f"{robot} C4f NaN torque: {m.status.name} ({m.reason}), data unchanged")
    r["f"] = {"status": m.status.name, "reason": m.reason}

    # g: a 5 N m feedforward step, the torque rate limiter off and on.
    for limit in (False, True):
        _, panda, data = world(robot)
        q0 = data.qpos[:7].copy()
        m = motion(panda, torque=mj_franka.TorqueConfig(limit, 100.0))
        m.start(data)
        m.run(data, hold(q0, 100), NONE, np.zeros((100, 7)))
        before = state(data)
        step = np.zeros((200, 7))
        step[:, 0] = 5.0
        m.step(data, q0, NONE, step[0])
        faulted = m.status == S.FAULT and m.reason == "controller_torque_discontinuity"
        if limit:
            m.run(data, hold(q0, 199), GEN, step[1:])
            check(m.status == S.FINISHED,
                  f"{robot} C4g 5 N m step, limiter on: {m.status.name} ({m.reason})")
        else:
            check(faulted and unchanged(data, before),
                  f"{robot} C4g 5 N m step, limiter off: {m.status.name} ({m.reason}), data "
                  "unchanged")
        r[f"g_limit_{'on' if limit else 'off'}"] = {"status": m.status.name, "reason": m.reason}

    # h, i: into the table, then again.
    model, panda, data = world(robot, table=True)
    q0 = data.qpos[:7].copy()
    m = motion(panda)
    m.start(data)
    cmd = lowering(q0)
    first = None
    for k in range(len(cmd)):
        m.step(data, cmd[k], NONE, np.zeros(7))
        if first is None and touching(model, data):
            first = k
        if m.status != S.RUNNING:
            break
    reflex = k
    check(m.status == S.REFLEX and first is not None and reflex - first >= 20,
          f"{robot} C4h into the table: {m.status.name}; first contact at period {first}, "
          f"the reflex at {reflex}")
    r["h"] = {"status": m.status.name, "first_contact": first, "reflex": reflex}
    q1 = data.qpos[:7].copy()
    m.start(data)
    t = m.run(data, hold(q1, 300), GEN, np.zeros((300, 7)))
    check(m.status == S.FINISHED, f"{robot} C4i started again after the reflex: "
                                  f"{m.status.name} ({m.reason}) after {len(t['q'])} periods")
    r["i"] = {"status": m.status.name}

    # j: stop().
    _, panda, data = world(robot)
    q0 = data.qpos[:7].copy()
    cmd = ex.position_commands(q0)
    m = motion(panda)
    m.start(data)
    m.run(data, cmd[:700], NONE, np.zeros((700, 7)))
    m.stop()
    n = 0
    while m.status == S.RUNNING and n < 2000:
        p = m.step(data, cmd[700], NONE, np.zeros(7))
        n += 1
    rest = float(np.abs(p.dq_d).max())
    check(m.status == S.STOPPED and rest <= 1e-3 and bool(p.flags & mj_franka.MOTION_STOPPING),
          f"{robot} C4j stop(): {m.status.name} after {n} periods, |dq_d| {rest:.2g} rad/s")
    r["j"] = {"status": m.status.name, "periods": n}
    report[f"{robot}/C4"] = r


def lowering(q0, n=12000):
    """Joint 2 down at 0.01 rad/s, the speed reached smoothly over 500 periods
    (tests/test_joint_impedance.py's contact case)."""
    k = np.arange(1, n + 1)
    speed = 0.01 * np.where(k < 500, np.sin(np.pi * k / 1000) ** 2, 1.0)
    return np.ascontiguousarray(q0 + np.outer(np.cumsum(speed) * 1e-3, np.eye(7)[1]))


# ---- C5 ----

def c5(robot, report):
    for kind in ("joint", "Cartesian pose"):
        model, panda, data = world(robot, table=True)
        q0 = data.qpos[:7].copy()
        law = hardware.JointImpedanceLaw()

        def make():
            if kind == "joint":
                return motion(panda, law=law)
            c = mj_franka.CartesianConfig(mj_franka.CartesianType.POSE)
            c.external_torque = True
            return mj_franka.CartesianMotion(panda, c, law)

        m = make()
        joints = lowering(q0)
        cmd = joints if kind == "joint" else np.array([m.forward(q) for q in joints])

        def step(mo, d, k, ff):
            target = np.zeros(7)
            target[1] = ff
            if kind == "joint":
                return mo.step(d, cmd[k], NONE, target)
            # One period through run(), whose trace carries what step() does not return.
            t = mo.run(d, cmd[k:k + 1], None, NONE, target[None])
            return SimpleNamespace(**{f: t[f][0] for f in ("q", "dq", "tau", "tau_published",
                                                           "q_d", "status")})

        def rows(mo, d, start, ff=0.0):
            out = []
            for k in range(start, len(cmd)):
                p = step(mo, d, k, ff)
                out.append(np.concatenate([p.q, p.dq, p.tau, p.tau_published, p.q_d,
                                           [float(int(p.status))]]))
                if mo.status != S.RUNNING:
                    break
            return np.array(out)

        m.start(data)
        first = None
        for k in range(len(cmd)):
            step(m, data, k, 0.0)
            if first is None and touching(model, data):
                first = k
            if m.status != S.RUNNING:
                break
        reflex = k
        name = f"{robot} C5 {kind}"
        if m.status != S.REFLEX or first is None:
            check(False, f"{name}: the run ended {m.status.name} ({m.reason}), first contact "
                         f"{first}")
            continue
        at = (first + reflex) // 2

        _, _, data = world(robot, table=True)
        m = make()
        m.start(data)
        for k in range(at):
            step(m, data, k, 0.0)
        cp = m.capture(data)
        in_contact = touching(model, data)
        straight = rows(m, data, at)
        other, d2 = make(), mujoco.MjData(model)
        other.restore(d2, cp)
        again = rows(other, d2, at)
        same = np.array_equal(straight, again) and int(straight[-1, -1]) == int(S.REFLEX)
        check(in_contact and same,
              f"{name}: split in contact at period {at} (first contact {first}, the reflex "
              f"{reflex}); {len(again)} restored periods bitwise equal through the reflex")

        sib = {}
        for order in ((0.0, 2.0), (2.0, 0.0)):
            for ff in order:
                other.restore(d2, cp)
                sib.setdefault(ff, []).append(rows(other, d2, at, ff))
        siblings = (all(np.array_equal(a, b) for a, b in (sib[0.0], sib[2.0]))
                    and np.array_equal(sib[0.0][0], straight)
                    and not np.array_equal(sib[0.0][0], sib[2.0][0]))
        check(siblings, f"{name}: siblings (feedforward 0 and +2 N m on joint 2) from one "
                        "checkpoint give the same results in either order")

        torque = mj_franka.TorqueControl(panda)
        _, _, d3 = world(robot, table=True)
        torque.start(d3)
        try:
            other.restore(d3, torque.capture(d3))
            refused = False
        except ValueError:
            refused = True
        check(refused, f"{name}: a TorqueControl checkpoint is refused")
        report[f"{robot}/C5/{kind}"] = {"first_contact": first, "reflex": reflex, "split": at,
                                        "sha256": digest(straight),
                                        "sibling_sha256": digest(sib[2.0][0])}


# ---- C6 ----

def c6(robot, report):
    _, panda, data = world(robot)
    q0 = data.qpos[:7].copy()
    cmd = ex.position_commands(q0)
    law = hardware.JointImpedanceLaw(stiffness=np.zeros(7), damping=np.zeros(7))
    m = motion(panda, law=law)
    m.start(data)
    t = m.run(data, cmd, GEN, np.zeros((len(cmd), 7)))
    moved = float(np.abs(t["q"] - q0).max())
    desired = float(np.abs(t["q_d"] - q0).max())
    check(m.status == S.FINISHED and len(t["q"]) == 2500 and moved <= 1e-6,
          f"{robot} C6 zero task torque: q_d moved {desired:.3f} rad, the arm {moved:.2g} rad "
          f"over {len(t['q'])} periods ({m.status.name})")
    _, panda, data = world(robot)
    native = mj_franka.Motion(panda, mj_franka.MotionConfig(POS))
    native.start(data)
    tn = native.run(data, cmd)
    servo = float(np.abs(tn["q"] - q0).max())
    check(servo > 0.1, f"{robot} C6 a native Motion's servo on the same commands moves "
                       f"{servo:.3f} rad")
    report[f"{robot}/C6"] = {"arm_moved_rad": moved, "q_d_moved_rad": round(desired, 6),
                             "native_moved_rad": round(servo, 6)}


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("report")
    ap.add_argument("--cpp", required=True, help="combined_motion's --out directory")
    args = ap.parse_args()
    report = {"mj_franka": mj_franka.__version__, "mujoco": mujoco.__version__}
    for robot in ("panda", "fr3"):
        c3(robot, args.cpp, report)
        c4(robot, report)
        c5(robot, report)
        c6(robot, report)
    report["failures"] = failures
    Path(args.report).write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"{len(failures)} failure(s); report: {args.report}")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
