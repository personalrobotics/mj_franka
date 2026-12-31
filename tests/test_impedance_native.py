"""The native external Cartesian impedance controller and its batches against #29's reference
(docs/impedance.md, issue #29), from an installed wheel. The predictions and tolerances below were
declared before the first run.

    python tests/test_impedance_native.py <report.json>

mj_franka.CartesianImpedance computes libfranka 0.9.2's Cartesian impedance example in C++ each
period, from the arm's own state, with the robot model's kinematics, and sends it through
TorqueControl. tests/test_impedance_axis.py (#29's reference) computes the same law in Python with
MuJoCo's kinematics. Every comparison runs both, in this process, on the same build, with
libfranka's filter and limiter off as in the reference.

  same state   d5, c90, o45: on every period's state of the reference run (q, dq, target), the
               native law's task torque is within 1e-9 N m of the reference's, each joint. The
               states come from a copy of the reference's loop that must reproduce its task
               torque bitwise (so they are the reference's states).
  gains        compliance_gains(K_C, 10, R) equals test_impedance_frame.gains(R) within 1e-9
               (N/m, N s/m), for R = I, R_y(90), R_y(45)
  closed loop  d1, d2, d5, d10, k300, reflex (the reference's default gains) and c0, c90, o45
               (the frame test's gains), each a native CartesianImpedance on the reference's scene
               and targets: the same number of periods; over the final 500 periods (means) the
               plate force within 1e-6 N of the reference's, each component, and z - z_d within
               1e-9 m; o45's e_x within 1e-9 m; reflex: the collision reflex at the same period,
               tripped by the same channel
  batch        from a checkpoint 4 s into d5's hold, in contact: eight continuations of 3000
               periods (hold; 2 cm deeper; 6 cm up; 3 cm along +x; 3 cm along -y; 15 cm deeper in
               1 s; hold at twice the normal stiffness, per-item gains; 2 cm deeper at twice the
               lateral stiffness), in one ImpedancePool batch with trace:
               - each item equals a standalone CartesianImpedance run restored from the same
                 checkpoint, bitwise: every period's time, joints, end effector position and
                 load; its status and periods; its child checkpoint
               - the batch on 1 worker and on 4 workers: bitwise the same
               - predicted outcomes: "15 cm deeper" ends in the reflex; "6 cm up" ends with no
                 arm contact; every other item runs all 3000 periods with the arm in contact at
                 its last period
  prefix       the selected item ("3 cm along +x", sliding in contact): its first 500 periods,
               executed standalone from the checkpoint, equal the batch trace's first 500 rows
               bitwise, and the state after them equals the child of a batch run of that item
               with periods = 500, bitwise
Writes the report and exits 1 if any check failed.
"""

import importlib.util
import json
import platform
import sys
from pathlib import Path

import mujoco
import numpy as np

import mj_franka

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tests"))
import test_impedance_axis as axis  # noqa: E402
import test_impedance_frame as frame  # noqa: E402

FAILURES = []
RAW = mj_franka.TorqueConfig(limit_rate=False, cutoff_frequency=1000.0)


def check(ok, what):
    if not ok:
        FAILURES.append(what)
        print(f"  FAIL {what}")


def default_gains(K_z):
    K = np.diag([axis.K_LATERAL, axis.K_LATERAL, K_z, axis.K_ROT, axis.K_ROT, axis.K_ROT])
    return K, np.diag(2.0 * np.sqrt(np.diag(K)))


def depths(delta):
    """The reference's target depth below home, per period (its target_depth)."""
    depth = axis.GAP + delta
    press0 = axis.RAMP + axis.SETTLE
    press = int(round((depth - (axis.GAP - axis.STANDOFF)) / axis.PRESS_SPEED / axis.DT))
    out = []
    for k in range(1, press0 + press + axis.HOLD + 1):
        if k <= axis.RAMP:
            out.append((axis.GAP - axis.STANDOFF) * np.sin(np.pi / 2 * k / axis.RAMP) ** 2)
        elif k <= press0:
            out.append(axis.GAP - axis.STANDOFF)
        else:
            out.append(min(axis.GAP - axis.STANDOFF + axis.PRESS_SPEED * (k - press0) * axis.DT,
                           depth))
    return np.array(out)


def scene(home_z):
    surface = home_z - axis.RADIUS - axis.GAP
    m = axis.build(surface)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    mujoco.mj_forward(m, d)
    return m, d


def impedance(m, K, D):
    config = mj_franka.ImpedanceConfig()
    config.torque = RAW
    # #29's reference applied its torque unfiltered and unchecked: the robot's torque rate check
    # (#134) is off here, so the comparison stays the reference's. Its target steps change the
    # torque by up to 3.9 N m in a period, which a robot would refuse (tests/test_torque_session.py,
    # rate).
    config.check_rate = False
    config.NE_T_EE = axis.TOOL
    config.stiffness, config.damping = K, D
    panda = mj_franka.Panda(m, mj_franka.models.config("panda"))
    return panda, config, mj_franka.CartesianImpedance(panda, config)


def reference_states(home_z, delta, K, D):
    """A copy of test_impedance_axis.run's loop: per period the state the torque was computed on
    (q, dq), the target position, and the task torque."""
    m, d = scene(home_z)
    ctl = mj_franka.Controller(mj_franka.Panda(m, mj_franka.models.config("panda")))
    ctl.reset(d.qpos[:7].copy())
    link7 = m.body("link7").id
    act = [m.actuator(f"actuator{j + 1}").id for j in range(7)]
    kp, kv = m.actuator_gainprm[act, 0].copy(), -m.actuator_biasprm[act, 2].copy()
    dofs = [m.jnt_dofadr[m.joint(f"joint{j + 1}").id] for j in range(7)]
    T0 = axis.ee_pose(m, d, link7)
    p0, q_d = T0[:3, 3].copy(), axis.quat_of(T0[:3, :3])
    jacp, jacr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
    rows = {k: [] for k in ("q", "dq", "p_d", "tau")}
    for z in depths(delta):
        p_d = p0 - np.array([0.0, 0.0, z])
        ctl.begin_tick(d, d.qpos[:7].copy())
        mujoco.mj_step1(m, d)
        ctl.after_step1(d)
        T = axis.ee_pose(m, d, link7)
        q, dq = d.qpos[:7].copy(), d.qvel[dofs].copy()
        mujoco.mj_jac(m, d, jacp, jacr, T[:3, 3], link7)
        J = np.vstack([jacp[:, dofs], jacr[:, dofs]])
        e = np.empty(6)
        e[:3] = T[:3, 3] - p_d
        q_c = axis.quat_of(T[:3, :3])
        if np.dot(q_d, q_c) < 0.0:
            q_c = -q_c
        err = axis.qmul(q_c * np.array([1, -1, -1, -1]), q_d)
        e[3:] = -T[:3, :3] @ err[1:]
        tau = J.T @ (-K @ e - D @ (J @ dq))
        d.ctrl[act] = q + (tau + kv * dq) / kp
        mujoco.mj_step2(m, d)
        for key, v in (("q", q), ("dq", dq), ("p_d", p_d), ("tau", tau)):
            rows[key].append(v)
        if ctl.after_step2(d):
            break
    return T0, {k: np.array(v) for k, v in rows.items()}


def closed_loop(home_z, delta, K, D):
    """A native CartesianImpedance on the reference's scene and targets, stepped from Python to
    read the plate force after every period."""
    m, d = scene(home_z)
    panda, config, ci = impedance(m, K, D)
    probe, plate = m.geom("probe").id, m.geom("plate").id
    T0 = axis.ee_pose(m, d, m.body("link7").id)
    ci.start(d)
    rows = {k: [] for k in ("z", "z_d", "e", "F", "load")}
    for z in depths(delta):
        target = T0.copy()
        target[2, 3] -= z
        s = ci.step(d, target)
        F, _ = axis.contact_force(m, d, probe, plate)
        for key, v in (("z", s.O_T_EE[2, 3]), ("z_d", target[2, 3]),
                       ("e", s.O_T_EE[:3, 3] - target[:3, 3]), ("F", F),
                       ("load", s.torque.load)):
            rows[key].append(v)
        if ci.status != mj_franka.MotionStatus.RUNNING:
            break
    return ci.status, {k: np.array(v) for k, v in rows.items()}


def main():
    report_path = Path(sys.argv[1])
    report = {"kind": "simulation reference", "mujoco": mujoco.__version__,
              "platform": f"{platform.system()} {platform.machine()}"}
    m0 = axis.build(None)
    d0 = mujoco.MjData(m0)
    mujoco.mj_resetDataKeyframe(m0, d0, m0.key("home").id)
    mujoco.mj_forward(m0, d0)
    home_z = float(axis.ee_pose(m0, d0, m0.body("link7").id)[2, 3])

    # gains
    out = {}
    for name, R in (("I", np.eye(3)), ("R_y90", frame.R_Y90), ("R_y45", frame.R_Y45)):
        K, D = mj_franka.compliance_gains(frame.K_C, [10.0] * 3, R)
        Kf, Df = frame.gains(R)
        out[name] = float(max(np.abs(K - Kf).max(), np.abs(D - Df).max()))
        check(out[name] <= 1e-9, f"gains {name}: compliance_gains differs by {out[name]:.3g}")
    report["gains_max_diff"] = out
    print(f"gains: compliance_gains against the frame test's, largest difference "
          f"{max(out.values()):.2g}")

    # same state
    report["same_state"] = {}
    for name, delta, (K, D) in (("d5", 0.05, default_gains(150.0)),
                                ("c90", frame.DELTA, frame.gains(frame.R_Y90)),
                                ("o45", frame.DELTA, frame.gains(frame.R_Y45))):
        T0, r = reference_states(home_z, delta, K, D)
        if name == "d5":
            _, rt = axis.run(name, home_z)
        else:
            K_n = (frame.plate_response(frame.R_Y45)[0] if name == "o45"
                   else frame.normal_stiffness(frame.R_Y90))
            lateral = frame.plate_response(frame.R_Y45)[1] if name == "o45" else (0.0, 0.0)
            _, rt = axis.run(name, home_z, case=(K_n, delta, False), gains=(K, D),
                             lateral=lateral)
        copy_ok = bool(np.array_equal(r["tau"], rt["tau"]))
        check(copy_ok, f"same state {name}: the loop copy does not reproduce the reference")
        m, _ = scene(home_z)
        _, _, ci = impedance(m, K, D)
        diff = 0.0
        for q, dq, p_d, tau in zip(r["q"], r["dq"], r["p_d"], r["tau"]):
            target = T0.copy()
            target[:3, 3] = p_d
            diff = max(diff, float(np.abs(ci.torque(q, dq, target) - tau).max()))
        report["same_state"][name] = {"periods": len(r["tau"]), "copy_bitwise": copy_ok,
                                      "max_task_torque_diff_Nm": diff}
        check(diff <= 1e-9, f"same state {name}: task torque differs by {diff:.3g} N m")
        print(f"same state {name}: {len(r['tau'])} periods, native law within {diff:.2g} N m")

    # closed loop
    report["closed_loop"] = {}
    cases = [(n, axis.CASES[n][1], default_gains(axis.CASES[n][0]), None, axis.CASES[n][0])
             for n in ("d1", "d2", "d5", "d10", "k300", "reflex")]
    for n in ("c0", "c90", "o45"):
        R = frame.CASES[n][0]
        K_n = frame.plate_response(R)[0] if n == "o45" else frame.normal_stiffness(R)
        lateral = frame.plate_response(R)[1] if n == "o45" else (0.0, 0.0)
        cases.append((n, frame.DELTA, frame.gains(R), lateral, K_n))
    for name, delta, (K, D), lateral, K_n in cases:
        if lateral is None:
            ref, rt = axis.run(name, home_z)
        else:
            ref, rt = axis.run(name, home_z, case=(K_n, delta, False), gains=(K, D),
                               lateral=lateral)
        status, t = closed_loop(home_z, delta, K, D)
        o = {"periods": len(t["z"]), "reference_periods": ref["steps"],
             "status": status.name.lower()}
        check(o["periods"] == o["reference_periods"],
              f"closed loop {name}: {o['periods']} periods, reference {o['reference_periods']}")
        if name == "reflex":
            thresholds = np.array(mj_franka.models.config("panda").reflex_thresholds)
            by = axis.CHANNELS[int(np.argmax(np.abs(t["load"][-1]) / thresholds))]
            o.update(tripped_by=by, reference_tripped_by=ref["reflex"]["tripped_by"],
                     reflex_s=o["periods"] * axis.DT, reference_reflex_s=ref["reflex"]["time_s"])
            check(status == mj_franka.MotionStatus.REFLEX, f"closed loop {name}: {o['status']}")
            check(by == o["reference_tripped_by"], f"closed loop {name}: tripped by {by}")
            line = f"reflex at {o['reflex_s']:.3f} s by {by} (reference " \
                   f"{o['reference_reflex_s']:.3f} s by {o['reference_tripped_by']})"
        else:
            w = slice(-axis.WINDOW, None)
            F = t["F"][w].mean(0)
            offset = float((t["z"][w] - t["z_d"][w]).mean())
            ref_offset = ref["z"] - ref["z_d"]
            o.update(F=F.tolist(), reference_F=ref["F"], offset_m=offset,
                     reference_offset_m=ref_offset,
                     F_diff_N=float(np.abs(F - np.array(ref["F"])).max()),
                     offset_diff_m=abs(offset - ref_offset))
            check(status == mj_franka.MotionStatus.RUNNING, f"closed loop {name}: {o['status']}")
            check(o["F_diff_N"] <= 1e-6, f"closed loop {name}: plate force differs by "
                  f"{o['F_diff_N']:.3g} N")
            check(o["offset_diff_m"] <= 1e-9, f"closed loop {name}: z - z_d differs by "
                  f"{o['offset_diff_m']:.3g} m")
            line = (f"plate F_z {F[2]:.6g} N (reference {ref['F'][2]:.6g}), z - z_d "
                    f"{offset * 1000:.6g} mm (reference {ref_offset * 1000:.6g})")
            if name == "o45":
                e_x = float(t["e"][w][:, 0].mean())
                o.update(e_x_m=e_x, reference_e_x_m=ref["e"][0])
                check(abs(e_x - ref["e"][0]) <= 1e-9, f"closed loop {name}: e_x differs by "
                      f"{abs(e_x - ref['e'][0]):.3g} m")
                line += f", e_x {e_x * 1000:.6g} mm (reference {ref['e'][0] * 1000:.6g})"
        report["closed_loop"][name] = o
        print(f"closed loop {name}: {o['periods']} periods; {line}")

    # batch: from 4 s into d5's hold, in contact
    m, d = scene(home_z)
    K, D = default_gains(150.0)
    panda, config, ci = impedance(m, K, D)
    T0 = axis.ee_pose(m, d, m.body("link7").id)
    ci.start(d)
    lead = depths(0.05)[:-axis.HOLD + 4000]
    for z in lead:
        target = T0.copy()
        target[2, 3] -= z
        ci.step(d, target)
    checkpoint = ci.capture(d)
    base = T0.copy()
    base[2, 3] -= lead[-1]
    N, T = 8, 3000
    s = np.sin(np.pi / 2 * np.minimum(np.arange(1, T + 1), 1000) / 1000) ** 2
    moves = {"hold": (0, 0, 0), "deeper": (0, 0, -0.02), "up": (0, 0, 0.06),
             "+x": (0.03, 0, 0), "-y": (0, -0.03, 0), "15 cm deeper": (0, 0, -0.15),
             "hold, stiff": (0, 0, 0), "deeper, stiff lateral": (0, 0, -0.02)}
    names = list(moves)
    targets = np.repeat(base[None, None], N, 0).repeat(T, 1).copy()
    for i, name in enumerate(names):
        targets[i, :, :3, 3] += s[:, None] * np.array(moves[name])
    Ks, Ds = np.repeat(K[None], N, 0), np.repeat(D[None], N, 0)
    Ks[6], Ds[6] = default_gains(300.0)
    Ks[7] = np.diag([1200.0, 1200.0, 150.0, 10.0, 10.0, 10.0])
    Ds[7] = np.diag(2.0 * np.sqrt(np.diag(Ks[7])))
    pool4 = mj_franka.ImpedancePool(panda, config, 4)
    pool1 = mj_franka.ImpedancePool(panda, config, 1)
    b4 = pool4.rollout(checkpoint, targets, stiffness=Ks, damping=Ds, trace=True)
    b1 = pool1.rollout(checkpoint, targets, stiffness=Ks, damping=Ds, trace=True)
    same_workers = bool(np.array_equal(b4.trace, b1.trace, equal_nan=True) and
                        np.array_equal(b4.status, b1.status) and
                        np.array_equal(b4.periods, b1.periods) and
                        all(a == b for a, b in zip(b4.children, b1.children)))
    # The standalone control's status as the batch's (docs/rollout.md).
    MS, RS = mj_franka.MotionStatus, mj_franka.RolloutStatus
    as_rollout = {MS.RUNNING: RS.COMPLETE, MS.FINISHED: RS.FINISHED, MS.STOPPED: RS.STOP_FORCE,
                  MS.REFLEX: RS.REFLEX, MS.FAULT: RS.FAULT}
    check(same_workers, "batch: 1 worker and 4 workers differ")
    items = {}
    for i, name in enumerate(names):
        ci.set_gains(Ks[i], Ds[i])
        ci.restore(d, checkpoint)
        st = ci.run(d, targets[i])
        n = len(st["q"])
        ee = np.array([ci.forward(q)[:3, 3] for q in st["q"]])
        row = b4.trace[i]
        equal = bool(n == b4.periods[i] and int(as_rollout[ci.status]) == int(b4.status[i]) and
                     np.array_equal(row[:n, 0], st["time"]) and
                     np.array_equal(row[:n, 1:8], st["q"]) and
                     np.array_equal(row[:n, 8:11], ee) and
                     np.array_equal(row[:n, 12:25], st["load"]) and
                     ci.capture(d) == b4.children[i])
        status = RS(int(b4.status[i])).name.lower()
        contact = bool(row[n - 1, 11] == 1.0) if n else False
        items[name] = {"periods": int(b4.periods[i]), "status": status,
                       "contact_at_end": contact, "standalone_bitwise": equal}
        check(equal, f"batch {name}: differs from its standalone run")
        if name == "15 cm deeper":
            check(status == "reflex", f"batch {name}: {status}, not reflex")
        elif name == "up":
            check(not contact, f"batch {name}: the arm is still in contact at the end")
        else:
            check(status == "complete" and n == T and contact,
                  f"batch {name}: {status}, {n} periods, contact at end {contact}")
        print(f"batch {name}: {status}, {n} periods, contact at end {contact}; standalone "
              f"{'bitwise equal' if equal else 'DIFFERENT'}")
    report["batch"] = {"items": items, "workers_1_vs_4_bitwise": same_workers}

    # prefix of the selected item
    sel, P = names.index("+x"), 500
    ci.set_gains(Ks[sel], Ds[sel])
    ci.restore(d, checkpoint)
    st = ci.run(d, targets[sel, :P])
    after = ci.capture(d)
    one = pool4.rollout(checkpoint, targets, periods=np.where(np.arange(N) == sel, P, 0),
                        stiffness=Ks, damping=Ds, trace=True)
    prefix_rows = bool(np.array_equal(b4.trace[sel, :P, 1:8], st["q"]) and
                       np.array_equal(b4.trace[sel, :P, 12:25], st["load"]))
    prefix_state = bool(after == one.children[sel])
    check(prefix_rows and prefix_state, f"prefix: rows {prefix_rows}, state {prefix_state}")
    report["prefix"] = {"item": "+x", "periods": P, "rows_bitwise": prefix_rows,
                        "state_bitwise": prefix_state,
                        "contact_throughout": bool(np.all(b4.trace[sel, :P, 11] == 1.0))}
    print(f"prefix: +x's first {P} periods standalone: rows "
          f"{'bitwise equal' if prefix_rows else 'DIFFERENT'}, state "
          f"{'bitwise equal' if prefix_state else 'DIFFERENT'}; in contact throughout: "
          f"{report['prefix']['contact_throughout']}")

    report["failures"] = FAILURES
    report_path.write_text(json.dumps(report, indent=1) + "\n")
    print(f"{'FAIL' if FAILURES else 'PASS'}: {len(FAILURES)} failed checks; report "
          f"{report_path.name}")
    return 1 if FAILURES else 0


if __name__ == "__main__":
    sys.exit(main())
