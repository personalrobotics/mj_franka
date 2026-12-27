"""The common rollout and checkpoint contract (docs/rollout.md, issue #99), from an installed wheel.
The checks below were declared before the first run.

    python tests/test_rollout_contract.py <report.json>

  refusals    Pool and ImpedancePool each refuse, before any worker is touched, with ValueError
              (TypeError for a wrong kind of argument) whose message names the cause:
              - a parent of another model;
              - a parent of the other kernel's layout;
              - a parent of another control configuration (ImpedancePool: libfranka's rate
                limiter off against on);
              - a parent that may not be branched from (a reflex-stopped child);
              - a nonfinite target in a period to be run;
              - periods negative, above T, non-whole, or of the wrong length;
              - targets of the wrong shape;
              - nonfinite gains (ImpedancePool);
              - ImpedancePool: nonfinite targets in two items of a batch large enough that its
                workers check it (16 x 4096 periods, #153): the lower item is named, with its
                period.
              After all of them, a valid batch on the same kernel equals a fresh kernel's
              bitwise: children, results and trace.
  identity    zero-period candidates mixed with moves in one batch on 4 workers: each one's child
              equals its parent bit for bit, the caller's extra included, with status COMPLETE,
              0 periods, 0 steps and stop_step 0. Every child carries the parent's extra.
  layouts     Checkpoint.layout is "tick" for Checkpoint.capture, "torque" for TorqueControl and
              CartesianImpedance alike, "joint_impedance" for JointImpedance. A torque checkpoint
              restored as a tick one, and a tick one into TorqueControl, are refused naming both
              layouts. from_state with 0.4's arguments builds a tick checkpoint that Pool accepts.
  stops       ImpedancePool with libfranka's rate limiter off, from a parent of that configuration
              pressed onto the table (the row before a rejection has a load), on 1 and 4 workers: a 20 cm target jump at period 1 (rejected before its physics
              step), one at period 11 (after 10 that stepped), and a candidate without a jump.
              The rejected candidates end FAULT with periods counting the rejecting period, steps
              only the physics steps executed (0 and 10) and stop_step 0; the other is COMPLETE
              with steps = periods. Each child's world time is the parent's plus steps timesteps,
              and each child is bitwise a standalone CartesianImpedance's at the same point. The
              rejecting period's trace row is valid, with the previous row's time (the parent's
              for period 1) and zero load; rows after it are NaN and invalid. Each candidate's
              terminal record (docs/outcomes.md, #101) is its child's state, bitwise (time, q,
              dq), with its last row's load (zero after a rejection), the standalone
              CartesianImpedance's pose() and, for a fault, its reason as the message.
  0.4 forms   each works and warns DeprecationWarning, with 0.4's values, which agree with the new
              form's: Pool.rollout(ticks=) and RolloutBatch["stop", "ticks", "steps",
              "stop_substep", "children"]; ImpedancePool.rollout(checkpoint=), float periods and
              RolloutBatch["status"] (0.4's MotionStatus), ["periods"], ["trace"].
Writes the report and exits 1 if any check failed. Running it twice gives the same report.
"""

import json
import math
import sys
import warnings

import mujoco
import numpy as np

import mj_franka

FAILURES = []
REPORT = {}


def check(section, name, ok, detail=""):
    REPORT.setdefault(section, {})[name] = {"ok": bool(ok), "detail": detail}
    print(f"{section:10} {'ok  ' if ok else 'FAIL'} {name}{': ' + detail if detail else ''}")
    if not ok:
        FAILURES.append(f"{section}: {name}")


def scene(table_x=0.55):
    """The packaged Panda and a table whose top is 1.2 cm below the fingertips at home."""
    spec = mujoco.MjSpec.from_file(str(mj_franka.models.path("panda")))
    spec.worldbody.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                            size=[0.2, 0.2, 0.245], pos=[table_x, 0.0, 0.245])
    return spec.compile()


def home(model):
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    return data


def ramp(n, k):
    return (1.0 - math.cos(math.pi * min(1.0, (k + 1) / n))) / 2.0


def tick_parent(model, panda, extra):
    """A tick checkpoint with the fingertips on the table, and its joint targets."""
    data, controller = home(model), mj_franka.Controller(panda)
    q = data.qpos[:7].copy()
    controller.reset(q)
    table = model.geom("table").id
    while not any(table in (c.geom1, c.geom2) for c in data.contact[:data.ncon]):
        q[1] += 0.0002
        controller.tick(data, q)
        controller.limit_use(data)
    for _ in range(20):
        controller.tick(data, q)
        controller.limit_use(data)
    return mj_franka.Checkpoint.capture(panda, data, controller, extra), q


def presses(q, depths, T):
    out = np.repeat(q[None, None], len(depths), 0).repeat(T, 1).copy()
    for i, z in enumerate(depths):
        out[i, :, 1] += z * np.array([ramp(T // 2, k) for k in range(T)])
    return out


def ee_home(model, data):
    link7 = model.body("link7").id
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = data.xmat[link7].reshape(3, 3), data.xpos[link7]
    F, NE = np.eye(4), np.eye(4)
    F[2, 3] = 0.107
    c, s = math.cos(-math.pi / 4), math.sin(-math.pi / 4)
    NE[:2, :2], NE[2, 3] = [[c, -s], [s, c]], 0.1034
    return T @ F @ NE


def slides(T0, moves, P):
    out = np.repeat(T0[None, None], len(moves), 0).repeat(P, 1).copy()
    for i, m in enumerate(moves):
        for k in range(P):
            out[i, k, :3, 3] += ramp(P // 2, k) * np.asarray(m)
    return out


def torque_parent(model, panda, config):
    data, ci = home(model), mj_franka.CartesianImpedance(panda, config)
    ci.start(data)
    press = slides(ee_home(model, data), [(0, 0, -0.02)], 2000)[0]
    for target in press:
        ci.step(data, target)
    return ci.capture(data), press[-1]


def refused(call, *needles, kind=ValueError):
    """The call raises kind with every needle in its message; returns (ok, message)."""
    try:
        call()
    except kind as e:
        msg = str(e)
        return all(n in msg for n in needles), msg
    except Exception as e:  # noqa: BLE001 (the wrong exception is a finding, reported)
        return False, f"{type(e).__name__}: {e}"
    return False, "not refused"


def same_batch(a, b):
    fields = ["status", "reason", "periods", "steps", "stop_step"]
    ok = all(np.array_equal(getattr(a, f), getattr(b, f)) for f in fields)
    ok = ok and len(a.children) == len(b.children)
    ok = ok and all(x == y for x, y in zip(a.children, b.children))
    if a.trace is not None or b.trace is not None:
        ok = ok and a.trace is not None and b.trace is not None
        ok = ok and np.array_equal(a.trace, b.trace, equal_nan=True)
        ok = ok and np.array_equal(a.valid, b.valid)
    return bool(ok)


def deprecated(call):
    """call() under recorded warnings: (result, the DeprecationWarning messages)."""
    with warnings.catch_warnings(record=True) as w:
        warnings.simplefilter("always")
        out = call()
    return out, [str(x.message) for x in w if issubclass(x.category, DeprecationWarning)]


def main():
    model, other = scene(), scene(0.56)
    panda = mj_franka.Panda(model, mj_franka.models.config("panda"))
    panda_other = mj_franka.Panda(other, mj_franka.models.config("panda"))
    extra = np.array([7.0, 0.5])  # the caller's: a schema tag, then its own state

    # ---------------- Pool ----------------
    parent, q = tick_parent(model, panda, extra)
    other_parent, _ = tick_parent(other, panda_other, extra)
    T = 60
    targets = presses(q, [0.0, 0.006, 0.012, 0.018], T)
    pool = mj_franka.Pool(panda, workers=4)
    stopped = pool.rollout(parent, presses(q, [0.12], T)).children[0]
    impedance_config = mj_franka.ImpedanceConfig()
    torque_cp, base = torque_parent(model, panda, impedance_config)
    bad = targets.copy()
    bad[2, 10, 3] = np.nan
    cases = {
        "another model": (lambda: pool.rollout(other_parent, targets), ["another model"]),
        "torque layout": (lambda: pool.rollout(torque_cp, targets), ["torque", "tick"]),
        "stopped parent": (lambda: pool.rollout(stopped, targets),
                           ["reflex", "cannot be branched from"]),
        "nonfinite target": (lambda: pool.rollout(parent, bad), ["item 2", "not finite"]),
        "negative periods": (lambda: pool.rollout(parent, targets, np.array([1, -1, 1, 1], np.int32)),
                             ["[0, T]"]),
        "periods above T": (lambda: pool.rollout(parent, targets, np.array([1, T + 1, 1, 1], np.int32)),
                            ["[0, T]"]),
        "non-whole periods": (lambda: pool.rollout(parent, targets, np.array([1.5, 1, 1, 1])),
                              ["whole"]),
        "periods length": (lambda: pool.rollout(parent, targets, np.array([1, 1], np.int32)),
                           ["one entry per item"]),
        "targets shape": (lambda: pool.rollout(parent, targets[..., :6]), ["targets"]),
    }
    for name, (call, needles) in cases.items():
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", DeprecationWarning)  # the non-whole float's
            ok, msg = refused(call, *needles)
        check("refusals", f"Pool: {name}", ok, msg)
    periods = np.array([0, T, 0, T], np.int32)
    after = pool.rollout(parent, targets, periods)
    fresh = mj_franka.Pool(panda, workers=4).rollout(parent, targets, periods)
    check("refusals", "Pool: the next valid batch equals a fresh pool's", same_batch(after, fresh))

    zero = [i for i in range(4) if periods[i] == 0]
    check("identity", "Pool: zero-period children are their parent",
          all(after.children[i] == parent for i in zero))
    check("identity", "Pool: zero-period results",
          all(after.status[i] == mj_franka.RolloutStatus.COMPLETE and after.periods[i] == 0
              and after.steps[i] == 0 and after.stop_step[i] == 0 for i in zero))
    check("identity", "Pool: every child carries the parent's extra",
          all(np.array_equal(c.extra, extra) for c in after.children))

    # ---------------- ImpedancePool ----------------
    P = 400
    ctargets = slides(base, [(0, 0, 0), (0.01, 0, 0), (0, 0, 0), (0, 0.01, 0)], P)
    ipool = mj_franka.ImpedancePool(panda, impedance_config, 4)
    istopped = ipool.rollout(torque_cp, slides(base, [(0, 0, -0.15)], 1000)).children[0]
    raw = mj_franka.ImpedanceConfig()
    raw.torque = mj_franka.TorqueConfig(limit_rate=False, cutoff_frequency=1000.0)
    raw_pool = mj_franka.ImpedancePool(panda, raw, 1)
    other_torque, _ = torque_parent(other, panda_other, impedance_config)
    cbad = ctargets.copy()
    cbad[1, 5, 0, 3] = np.inf
    K = np.repeat(np.diag([150.0] * 3 + [10.0] * 3)[None], 4, 0)
    D = np.repeat(np.diag(2 * np.sqrt([150.0] * 3 + [10.0] * 3))[None], 4, 0)
    Kbad = K.copy()
    Kbad[3, 0, 0] = np.nan
    icases = {
        "another model": (lambda: ipool.rollout(other_torque, ctargets), ["another model"]),
        "tick layout": (lambda: ipool.rollout(parent, ctargets), ["tick", "torque"]),
        "another control configuration": (lambda: raw_pool.rollout(torque_cp, ctargets),
                                          ["control configuration"]),
        "stopped parent": (lambda: ipool.rollout(istopped, ctargets),
                           ["reflex", "cannot be branched from"]),
        "nonfinite target": (lambda: ipool.rollout(torque_cp, ctargets), None),
        "negative periods": (lambda: ipool.rollout(torque_cp, ctargets,
                                                   np.array([1, -1, 1, 1], np.int32)), ["[0, T]"]),
        "periods above T": (lambda: ipool.rollout(torque_cp, ctargets,
                                                  np.array([1, P + 1, 1, 1], np.int32)), ["[0, T]"]),
        "non-whole periods": (lambda: ipool.rollout(torque_cp, ctargets, np.array([1.5, 1, 1, 1])),
                              ["whole"]),
        "periods length": (lambda: ipool.rollout(torque_cp, ctargets, np.array([1], np.int32)),
                           ["one entry per item"]),
        "targets shape": (lambda: ipool.rollout(torque_cp, ctargets[:, :, :3]), ["targets"]),
        "nonfinite gains": (lambda: ipool.rollout(torque_cp, ctargets, stiffness=Kbad, damping=D),
                            ["item 3", "gains"]),
    }
    icases["nonfinite target"] = (lambda: ipool.rollout(torque_cp, cbad), ["item 1", "not finite"])
    big = np.repeat(ctargets[:1, -1:], 16, 0).repeat(4096, 1).copy()
    big[9, 4000, 1, 3] = np.nan
    big[3, 4095, 0, 0] = np.inf
    icases["nonfinite targets, checked on the workers"] = (
        lambda: ipool.rollout(torque_cp, big), ["item 3's target at period 4095", "not finite"])
    for name, (call, needles) in icases.items():
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", DeprecationWarning)
            ok, msg = refused(call, *needles)
        check("refusals", f"ImpedancePool: {name}", ok, msg)
    iperiods = np.array([0, P, 0, P], np.int32)
    iafter = ipool.rollout(torque_cp, ctargets, iperiods, stiffness=K, damping=D, trace=True)
    ifresh = mj_franka.ImpedancePool(panda, impedance_config, 4).rollout(
        torque_cp, ctargets, iperiods, stiffness=K, damping=D, trace=True)
    check("refusals", "ImpedancePool: the next valid batch equals a fresh pool's",
          same_batch(iafter, ifresh))
    check("identity", "ImpedancePool: zero-period children are their parent",
          all(iafter.children[i] == torque_cp for i in (0, 2)))
    check("identity", "ImpedancePool: zero-period results",
          all(iafter.status[i] == mj_franka.RolloutStatus.COMPLETE and iafter.periods[i] == 0
              and iafter.steps[i] == 0 and not iafter.valid[i].any() for i in (0, 2)))

    # ---------------- stops ----------------
    # A command rejected before its physics step counts in periods, not in steps (#100).
    rparent0, rbase = torque_parent(model, panda, raw)
    press = slides(rbase, [(0, 0, -0.03)], 4000)[:, :2500]  # on the table: the load is nonzero
    rparent = mj_franka.ImpedancePool(panda, raw, 1).rollout(rparent0, press).children[0]
    SP = 40
    jumps = np.repeat(press[:, -1:], 3, 0).repeat(SP, 1).copy()
    jumps[0, 0:, 2, 3] += 0.2   # rejected at period 1
    jumps[1, 10:, 2, 3] += 0.2  # rejected at period 11
    dt = model.opt.timestep
    for w in (1, 4):
        b = mj_franka.ImpedancePool(panda, raw, w).rollout(rparent, jumps, trace=True)
        expect = [(mj_franka.RolloutStatus.FAULT, 1, 0, 0), (mj_franka.RolloutStatus.FAULT, 11, 10, 0),
                  (mj_franka.RolloutStatus.COMPLETE, SP, SP, 0)]
        for i, (st, p, n, z) in enumerate(expect):
            got = (b.status[i], int(b.periods[i]), int(b.steps[i]), int(b.stop_step[i]))
            check("stops", f"{w} workers, item {i}: status, periods, steps, stop_step",
                  got == (st, p, n, z), str(got))
            t = rparent.world[0]
            for _ in range(n):
                t += dt
            check("stops", f"{w} workers, item {i}: world time is the parent's plus steps",
                  b.children[i].world[0] == t, f"{b.children[i].world[0]!r} vs {t!r}")
            ci, d = mj_franka.CartesianImpedance(panda, raw), mujoco.MjData(model)
            ci.restore(d, rparent)
            for k in range(SP):
                ci.step(d, jumps[i, k])
                if ci.status != mj_franka.MotionStatus.RUNNING:
                    break
            check("stops", f"{w} workers, item {i}: child equals a standalone run's",
                  b.children[i] == ci.capture(d))
            v = b.valid[i]
            check("stops", f"{w} workers, item {i}: rows valid up to periods, NaN after",
                  v[:p].all() and not v[p:].any() and np.isnan(b.trace[i, p:]).all())
            # The terminal record (docs/outcomes.md, #101): the child's state, bitwise, with the
            # last row's load (zero for a rejected command) and the fault's check as its message.
            r, world, nq = b.terminal, b.children[i].world, model.nq
            check("stops", f"{w} workers, item {i}: the terminal record is the child's state",
                  r.time[i] == world[0] and np.array_equal(r.q[i], world[1:8])
                  and np.array_equal(r.dq[i], world[1 + nq:8 + nq])
                  and np.array_equal(r.q[i], d.qpos[:7])
                  and np.array_equal(r.load[i], b.trace[i, p - 1, 12:])
                  and np.array_equal(r.ee[i], ci.pose(d))
                  and r.message[i] == (ci.reason if st == mj_franka.RolloutStatus.FAULT else ""),
                  repr(r.message[i]))
        check("stops", f"{w} workers: in contact, the row before the rejecting one has a load",
              b.trace[1, 9, 12:].any() and b.trace[1, 9, 11] == 1.0)
        for i, p in ((0, 1), (1, 11)):
            row = b.trace[i, p - 1]
            before = rparent.world[0] if p == 1 else b.trace[i, p - 2, 0]
            check("stops", f"{w} workers, item {i}: the rejecting row has the previous time and "
                  "zero load", row[0] == before and not row[12:].any(), str(row[[0, 12]]))

    # ---------------- layouts ----------------
    data = home(model)
    tc = mj_franka.TorqueControl(panda)
    tc.start(data)
    ji = mj_franka.JointImpedance(panda)
    ji.start(home(model))
    layouts = {"Checkpoint.capture": (parent.layout, "tick"),
               "TorqueControl": (tc.capture(data).layout, "torque"),
               "CartesianImpedance": (torque_cp.layout, "torque"),
               "JointImpedance": (ji.capture(home(model)).layout, "joint_impedance")}
    for name, (got, want) in layouts.items():
        check("layouts", name, got == want, got)
    ok, msg = refused(lambda: torque_cp.restore(panda, home(model), mj_franka.Controller(panda)),
                      "torque", "tick")
    check("layouts", "a torque checkpoint restored as tick is refused", ok, msg)
    ok, msg = refused(lambda: tc.restore(home(model), parent), "tick", "torque")
    check("layouts", "a tick checkpoint restored into TorqueControl is refused", ok, msg)
    migrated = mj_franka.Checkpoint.from_state(panda, parent.world, parent.controller, extra)
    check("layouts", "0.4's from_state builds a tick checkpoint equal to the capture",
          migrated.layout == "tick" and migrated == parent)

    # ---------------- 0.4 forms ----------------
    ticks = np.array([T, 30, 0, T], np.int32)
    new = pool.rollout(parent, targets, ticks)
    old, warned = deprecated(lambda: pool.rollout(parent, targets, ticks=ticks))
    values, warned_keys = deprecated(lambda: {k: old[k] for k in
                                              ("stop", "ticks", "steps", "stop_substep", "children")})
    stop_of = {int(mj_franka.RolloutStatus.COMPLETE): int(mj_franka.Stop.NONE),
               int(mj_franka.RolloutStatus.REFLEX): int(mj_franka.Stop.REFLEX),
               int(mj_franka.RolloutStatus.JUDGE): int(mj_franka.Stop.TASK),
               int(mj_franka.RolloutStatus.LIMIT): int(mj_franka.Stop.LIMIT)}
    agree = (same_batch(new, old)
             and [stop_of[int(s)] for s in new.status] == [int(s) for s in values["stop"]]
             and np.array_equal(values["ticks"], new.periods)
             and np.array_equal(values["steps"], new.steps)
             and all(int(values["stop_substep"][i]) == (int(new.stop_step[i]) if new.stop_step[i]
                                                       else panda.config.substeps if ticks[i] else 0)
                     for i in range(4))
             and all(a == b for a, b in zip(values["children"], new.children)))
    check("0.4 forms", "Pool: ticks= and the dict keys give 0.4's values",
          agree and len(warned) == 1 and len(warned_keys) == 5, f"{len(warned) + len(warned_keys)} warnings")
    inew = ipool.rollout(torque_cp, ctargets, iperiods, trace=True)
    iold, iwarned = deprecated(lambda: ipool.rollout(checkpoint=torque_cp, targets=ctargets,
                                                     periods=iperiods.astype(float), trace=True))
    ivalues, iwarned_keys = deprecated(lambda: {k: iold[k] for k in
                                                ("status", "periods", "trace", "children")})
    motion_of = {int(mj_franka.RolloutStatus.COMPLETE): int(mj_franka.MotionStatus.RUNNING),
                 int(mj_franka.RolloutStatus.REFLEX): int(mj_franka.MotionStatus.REFLEX),
                 int(mj_franka.RolloutStatus.STOP_FORCE): int(mj_franka.MotionStatus.STOPPED),
                 int(mj_franka.RolloutStatus.FINISHED): int(mj_franka.MotionStatus.FINISHED)}
    iagree = (same_batch(inew, iold)
              and [motion_of[int(s)] for s in inew.status] == [int(s) for s in ivalues["status"]]
              and np.array_equal(ivalues["periods"], inew.periods)
              and np.array_equal(ivalues["trace"], inew.trace, equal_nan=True)
              and all(a == b for a, b in zip(ivalues["children"], inew.children)))
    check("0.4 forms", "ImpedancePool: checkpoint=, float periods and the dict keys give 0.4's "
          "values", iagree and len(iwarned) == 2 and len(iwarned_keys) == 4,
          f"{len(iwarned) + len(iwarned_keys)} warnings")
    check("0.4 forms", "branchable is complete or judge",
          [mj_franka.branchable(s) for s in mj_franka.RolloutStatus]
          == [s in (mj_franka.RolloutStatus.COMPLETE, mj_franka.RolloutStatus.JUDGE)
              for s in mj_franka.RolloutStatus])

    REPORT["failures"] = FAILURES
    REPORT["mujoco"] = mujoco.__version__
    with open(sys.argv[1], "w") as f:
        json.dump(REPORT, f, indent=1, sort_keys=True)
        f.write("\n")
    print("FAIL" if FAILURES else "all checks passed")
    return 1 if FAILURES else 0


if __name__ == "__main__":
    raise SystemExit(main())
