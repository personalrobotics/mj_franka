"""The public torque step against #29's reference (docs/torque.md, issue #29), from an installed
wheel. The predictions and tolerances below were declared before the first run; the torque check
was amended once, after run 1 (docs/torque.md, "Results"), before run 2.

    python tests/test_torque_step.py <report.json>

examples/impedance_press.py writes libfranka's Cartesian impedance example against
mj_franka.TorqueControl, as a user would: the controller computes the task torque from the MjData,
adds TorqueControl.coriolis, and calls step(), with libfranka's filter and limiter off (#29's
reference applied its torque unfiltered). tests/test_impedance_axis.py, #29's reference, applies
the same law through the Controller's embedding path, each servo's target set so that it outputs
the task torque, and the Controller's Coriolis feedforward in qfrc_applied. Everything runs here,
in this process, on the same build.

  scene        the example's scene and the reference's compile to the same model, byte for byte
  exact        d5 and reflex: the order-matched reference loop below gives, bitwise, the same task
               torque as the example in every period, and the same number of periods
  torque       d5 and reflex, against the frozen #29 reference: the largest per-joint, per-period
               task-torque difference at most 1e-8 N m (reported with its joint and period); the
               same number of periods
  equilibrium  d5: the plate force over the final 500 periods (mean) within 1e-6 N of the
               reference's, each component; the mean offset z - z_d within 1e-9 m
  reflex       reflex: the collision reflex at the same period as the reference's (73.167 s),
               tripped by the same channel, F_z
  reference    the reference's own checks pass in both cases
  defaults     reported, not judged: d5 with libfranka's defaults (100 Hz filter, rate limiter)
The checkpoint and its replay are the example's own case (bitwise; doc_check runs it). Writes the
report and exits 1 if any check failed.

The order-matched reference loop is test_impedance_axis.run's loop, independent of TorqueControl
and of the example, with one change: Coriolis is applied as the torque step applies it. The
Controller's feedforward is off, and each servo's target is set so that it outputs
tau_task + (qfrc_bias - qfrc_gravcomp), summed in that order, with qfrc_applied zero. The frozen
reference instead lets the servo output tau_task and adds Coriolis in qfrc_applied: the same
torques added in another order, so it agrees to rounding only.

Amendment (after run 1, which failed the original torque check, 1e-9 N m, by 1.05e-9 N m on both
macOS and Linux): the torque check became the two checks "exact" and "torque". 1e-8 N m is a
regression tolerance chosen after diagnosing that discrepancy (rounding from the order of addition,
grown by the stiff contact): 2.5e-9 relative to the task torques of about 4 N m.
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

spec = importlib.util.spec_from_file_location("impedance_press",
                                              ROOT / "examples" / "impedance_press.py")
example = importlib.util.module_from_spec(spec)
spec.loader.exec_module(example)

FAILURES = []


def check(ok, what):
    if not ok:
        FAILURES.append(what)
        print(f"  FAIL {what}")


def model_bytes(m):
    buf = np.zeros(mujoco.mj_sizeModel(m), np.uint8)
    mujoco.mj_saveModel(m, None, buf)
    return buf


def order_matched(name, home_z):
    """test_impedance_axis.run's control loop for CASES[name], with Coriolis applied as the torque
    step applies it (see the module docstring). Returns the task torque per period."""
    K_z, delta, _ = axis.CASES[name]
    surface = home_z - axis.RADIUS - axis.GAP
    m = axis.build(surface)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    mujoco.mj_forward(m, d)
    config = mj_franka.models.config("panda")
    config.feedforward = False  # the one change, with the servo target below
    ctl = mj_franka.Controller(mj_franka.Panda(m, config))
    ctl.reset(d.qpos[:7].copy())
    link7 = m.body("link7").id
    act = [m.actuator(f"actuator{j + 1}").id for j in range(7)]
    kp, kv = m.actuator_gainprm[act, 0].copy(), -m.actuator_biasprm[act, 2].copy()
    dofs = [m.jnt_dofadr[m.joint(f"joint{j + 1}").id] for j in range(7)]
    T0 = axis.ee_pose(m, d, link7)
    p0, q_d = T0[:3, 3].copy(), axis.quat_of(T0[:3, :3])
    depth = axis.GAP + delta
    K = np.diag([axis.K_LATERAL, axis.K_LATERAL, K_z, axis.K_ROT, axis.K_ROT, axis.K_ROT])
    D = np.diag(2.0 * np.sqrt(np.diag(K)))
    press0 = axis.RAMP + axis.SETTLE
    press = int(round((depth - (axis.GAP - axis.STANDOFF)) / axis.PRESS_SPEED / axis.DT))
    jacp, jacr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
    taus = []
    for k in range(1, press0 + press + axis.HOLD + 1):
        if k <= axis.RAMP:
            z = (axis.GAP - axis.STANDOFF) * np.sin(np.pi / 2 * k / axis.RAMP) ** 2
        elif k <= press0:
            z = axis.GAP - axis.STANDOFF
        else:
            z = min(axis.GAP - axis.STANDOFF + axis.PRESS_SPEED * (k - press0) * axis.DT, depth)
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
        applied = tau + (d.qfrc_bias[dofs] - d.qfrc_gravcomp[dofs])
        d.ctrl[act] = q + (applied + kv * dq) / kp
        d.qfrc_applied[dofs] = 0.0
        mujoco.mj_step2(m, d)
        taus.append(tau)
        if ctl.after_step2(d):
            break
    return np.array(taus)


def main():
    report_path = Path(sys.argv[1])
    report = {"kind": "simulation reference", "mujoco": mujoco.__version__,
              "platform": f"{platform.system()} {platform.machine()}", "cases": {}}
    home_z = float(example.home_ee()[2, 3])
    surface = home_z - example.RADIUS - example.GAP
    m = example.scene(surface)
    same_scene = bool(np.array_equal(model_bytes(m), model_bytes(axis.build(surface))))
    check(same_scene, "scene: the example's model differs from the reference's")
    report["same_scene"] = same_scene
    raw = mj_franka.TorqueConfig(limit_rate=False, cutoff_frequency=1000.0)

    for name, past in (("d5", 0.05), ("reflex", 0.15)):
        ref, rt = axis.run(name, home_z)
        p = example.Press(m, 150.0, raw)
        t = p.run(example.profile(past))
        matched = order_matched(name, home_z)
        exact = bool(matched.shape == t["tau_task"].shape and
                     np.array_equal(matched, t["tau_task"]))
        check(exact, f"exact {name}: the order-matched reference differs ({len(matched)} periods)")
        n = min(len(t["tau_task"]), len(rt["tau"]))
        diff = np.abs(t["tau_task"][:n] - rt["tau"][:n])
        period, joint = np.unravel_index(int(np.argmax(diff)), diff.shape)
        tau_err = float(diff.max())
        out = {"periods": len(t["z"]), "reference_periods": ref["steps"],
               "exact_order_matched": exact, "order_matched_periods": len(matched),
               "max_task_torque_diff_Nm": tau_err,
               "max_diff_at": {"period": int(period) + 1, "joint": int(joint) + 1,
                               "reference_torque_Nm": float(rt["tau"][period, joint])},
               "status": p.torque.status.name.lower()}
        check(out["periods"] == out["reference_periods"],
              f"torque {name}: {out['periods']} periods, reference {out['reference_periods']}")
        check(tau_err <= 1e-8, f"torque {name}: task torque differs by {tau_err:.3g} N m")
        print(f"{name}: order-matched reference {'bitwise equal' if exact else 'DIFFERENT'} over "
              f"{len(matched)} periods; frozen reference: largest difference {tau_err:.3g} N m, "
              f"joint {out['max_diff_at']['joint']}, period {out['max_diff_at']['period']}")
        if name == "d5":
            F, offset = example.window(t)
            ref_offset = ref["z"] - ref["z_d"]
            out.update(F=F.tolist(), reference_F=ref["F"], offset_m=offset,
                       reference_offset_m=ref_offset,
                       F_diff_N=float(np.abs(F - np.array(ref["F"])).max()),
                       offset_diff_m=abs(offset - ref_offset))
            check(p.torque.status == mj_franka.MotionStatus.RUNNING, f"equilibrium {name}: "
                  f"{out['status']}")
            check(out["F_diff_N"] <= 1e-6, f"equilibrium {name}: plate force differs by "
                  f"{out['F_diff_N']:.3g} N")
            check(out["offset_diff_m"] <= 1e-9, f"equilibrium {name}: z - z_d differs by "
                  f"{out['offset_diff_m']:.3g} m")
            print(f"{name}: {out['periods']} periods; task torque within {tau_err:.2g} N m of the "
                  f"reference; plate F_z {F[2]:.6g} N (reference {ref['F'][2]:.6g}), z - z_d "
                  f"{offset * 1000:.6g} mm (reference {ref_offset * 1000:.6g})")
        else:
            channels = axis.CHANNELS
            by = channels[int(np.argmax(np.abs(t["load"][-1]) / 20.0))]
            out.update(reflex_s=len(t["z"]) * example.DT, tripped_by=by,
                       reference_reflex_s=ref["reflex"]["time_s"],
                       reference_tripped_by=ref["reflex"]["tripped_by"],
                       plate_F_z_N=float(t["F"][-1][2]))
            check(p.torque.status == mj_franka.MotionStatus.REFLEX,
                  f"reflex {name}: {out['status']}")
            check(by == out["reference_tripped_by"], f"reflex {name}: tripped by {by}, reference "
                  f"{out['reference_tripped_by']}")
            print(f"{name}: reflex at {out['reflex_s']:.3f} s (reference "
                  f"{out['reference_reflex_s']:.3f}), tripped by {by} (reference "
                  f"{out['reference_tripped_by']}); task torque within {tau_err:.2g} N m")
        report["cases"][name] = out

    p = example.Press(m, 150.0, mj_franka.TorqueConfig())
    t = p.run(example.profile(0.05))
    F, offset = example.window(t)
    report["cases"]["d5_defaults"] = {"periods": len(t["z"]), "F": F.tolist(), "offset_m": offset,
                                      "status": p.torque.status.name.lower()}
    print(f"d5 with libfranka's defaults: plate F_z {F[2]:.6g} N, z - z_d {offset * 1000:.6g} mm")

    check(not axis.FAILURES, f"reference: its own checks failed: {axis.FAILURES}")
    report["failures"] = FAILURES
    report_path.write_text(json.dumps(report, indent=1) + "\n")
    print(f"{'FAIL' if FAILURES else 'PASS'}: {len(FAILURES)} failed checks; report "
          f"{report_path.name}")
    return 1 if FAILURES else 0


if __name__ == "__main__":
    sys.exit(main())
