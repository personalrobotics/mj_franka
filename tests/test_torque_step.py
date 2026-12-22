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
  rate         (#134, declared on #134 before its first run) the robot's torque rate check on
               both arms, from the packaged arm at home under zero torque (gravity compensated):
               S1 joint 1 steps by 1.01 N m in period 100, limiter off: FAULT in that period with
                  controller_torque_discontinuity, the data and tau_J_d unchanged
               S2 the same by 0.99 N m: runs all 200 periods
               S3 a 5 N m step, limiter on: runs all 200 periods; the published torque rises by
                  libfranka's kMaxTorqueRate x 1 ms (0.999999 N m) in period 100, flag LIMITED
               S4 joint 7 ramps by 0.9 N m per period to 18 N m, past its 12 N m limit, and holds,
                  limiter off: runs all 50 periods (the commanded torque is checked, not the
                  applied one)
               S5 started from a reported tau_J_d of 3 N m on joint 1 (start(data, tau_J_d)), then
                  3.5 N m held, limiter off: runs all 50 periods
               Planted defects, each a TorqueControl with its own check off and a wrong rule in
               front of it (the right rule in front of it must give the library's traces bitwise):
               P1 against the last applied (measured) torque: S4 and S5 fail; P2 one period late
               (the change into period k judged in period k + 1): S1 fails; P4 the reported
               tau_J_d ignored (checked from zero): S5 fails. P3, the check skipped when the
               limiter is on, is the right rule on every input: libfranka's limiter keeps each
               change within 0.999999 N m, so no case can show it; reported, not judged.
The rate check is off (check_rate=False) in the #29 cases above, whose reference applied its
torque unchecked; their torque never steps past the rate there, so it would not fire.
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
import fci_franky_sim_client as client  # noqa: E402  (libfranka's limiter arithmetic)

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


RAW = mj_franka.TorqueConfig(limit_rate=False, cutoff_frequency=1000.0)
LIMITED = mj_franka.TorqueConfig(limit_rate=True, cutoff_frequency=1000.0)
_INTEGRATION = mujoco.mjtState.mjSTATE_INTEGRATION


def world_state(m, d):
    x = np.empty(mujoco.mj_stateSize(m, _INTEGRATION))
    mujoco.mj_getState(m, d, x, _INTEGRATION)
    return x


def scenarios():
    """name: (config, n, torques (n x 7), reported tau_J_d or None)."""
    out = {}
    for name, size in (("S1", 1.01), ("S2", 0.99)):
        t = np.zeros((200, 7))
        t[100:, 0] = size
        out[name] = (RAW, t, None)
    t = np.zeros((200, 7))
    t[100:, 0] = 5.0
    out["S3"] = (LIMITED, t, None)
    t = np.zeros((50, 7))
    t[:, 6] = np.minimum(0.9 * np.arange(1, 51), 18.0)
    out["S4"] = (RAW, t, None)
    t = np.zeros((50, 7))
    t[:, 0] = 3.5
    basis = np.zeros(7)
    basis[0] = 3.0
    out["S5"] = (RAW, t, basis)
    return out


class Planted:
    """A TorqueControl with its own rate check off and a rule in front of it, as a wrong check
    would sit in the plant. The rule sees the torque about to be published (the filter is off
    where it is used; with the limiter on, libfranka's limiter's output against the plant's
    tau_J_d, fci_franky_sim_client.shape's arithmetic) and the last ones."""

    def __init__(self, panda, config, rule, basis):
        self.c = mj_franka.TorqueControl(panda, config, check_rate=False)
        self.rule, self.config = rule, config
        self.basis = np.zeros(7) if basis is None else basis
        self.pub, self.applied = [], []
        self.status, self.reason = mj_franka.MotionStatus.RUNNING, ""

    def start(self, d):
        self.c.start(d, self.basis if self.rule != "P4" else None)
        self.pub = [self.basis if self.rule != "P4" else np.zeros(7)]
        self.applied = [np.zeros(7)]

    def step(self, d, tau):
        command = np.asarray(tau, dtype=float)
        tau = command  # the torque the rule judges: what the plant will publish
        if self.config.limit_rate:
            tau = client.shape(command, np.array(self.c.tau_J_d), client.MAX_CUTOFF, True)
        limit = 1.0  # max_torque_rate x 1 ms, the profiles' 1000 N m/s
        if self.rule in ("right", "P3", "P4"):
            skip = self.rule == "P3" and self.config.limit_rate
            refuse = not skip and np.max(np.abs(tau - self.pub[-1])) > limit
        elif self.rule == "P1":
            refuse = np.max(np.abs(tau - self.applied[-1])) > limit
        else:  # P2: the change into the last period, judged now
            refuse = len(self.pub) > 1 and np.max(np.abs(self.pub[-1] - self.pub[-2])) > limit
        if refuse:
            self.status, self.reason = mj_franka.MotionStatus.FAULT, \
                "controller_torque_discontinuity"
            return None
        r = self.c.step(d, command)
        self.pub.append(np.array(r.published))
        self.applied.append(np.array(r.applied))
        self.status, self.reason = self.c.status, self.c.reason
        return r


def run_scenario(robot, name, rule=None):
    """One scenario on robot through TorqueControl (rule None) or a planted plant. Returns the
    outcome, the per-period published and q rows, and whether it is as declared."""
    m = mj_franka.models.load(robot)
    panda = mj_franka.Panda(m, mj_franka.models.config(robot))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    config, taus, basis = scenarios()[name]
    if rule is None:
        c = mj_franka.TorqueControl(panda, config)
        if basis is None:
            c.start(d)
        else:
            c.start(d, basis)
    else:
        c = Planted(panda, config, rule, basis)
        c.start(d)
    pub, q, flags = [], [], []
    end, unchanged, tau_J_d_kept = len(taus), None, None
    for k, tau in enumerate(taus):
        before, kept = world_state(m, d), np.array(c.tau_J_d if rule is None else c.pub[-1])
        r = c.step(d, tau)
        if c.status != mj_franka.MotionStatus.RUNNING:
            end = k
            unchanged = bool(np.array_equal(world_state(m, d), before))
            tau_J_d_kept = bool(np.array_equal(
                np.array(c.tau_J_d if rule is None else c.pub[-1]), kept))
            break
        pub.append(np.array(r.published))
        q.append(np.array(r.q))
        flags.append(int(r.flags))
    out = {"status": c.status.name, "reason": c.reason, "periods": end}
    if name == "S1":
        ok = (c.status == mj_franka.MotionStatus.FAULT
              and c.reason == "controller_torque_discontinuity" and end == 100
              and unchanged and tau_J_d_kept)
        out.update(data_unchanged=unchanged, tau_J_d_unchanged=tau_J_d_kept)
    else:
        ok = c.status == mj_franka.MotionStatus.RUNNING and end == len(taus)
    if name == "S3" and ok:
        rise = float(pub[100][0] - pub[99][0])
        out.update(rise_Nm=rise, limited=bool(flags[100] & mj_franka.TORQUE_LIMITED))
        ok = rise == 0.999999 * 1.0 or abs(rise - 0.999999) <= 1e-12
        ok = ok and out["limited"]
    return out, ok, (np.array(pub), np.array(q))


def rate_cases():
    """The robot's torque rate check (#134): S1-S5 on both arms, then the planted defects."""
    out = {}
    names = list(scenarios())
    for robot in ("panda", "fr3"):
        res = {}
        for name in names:
            o, ok, rows = run_scenario(robot, name)
            check(ok, f"rate {robot} {name}: {o}")
            _, right_ok, right_rows = run_scenario(robot, name, "right")
            same = (right_ok and len(rows[0]) == len(right_rows[0])
                    and all(np.array_equal(a, b) for a, b in zip(rows, right_rows)))
            check(same, f"rate {robot} {name}: the right rule in front of an unchecked plant "
                  "does not give the library's trace")
            o["planted_harness_matches"] = bool(same)
            res[name] = o
            print(f"rate {robot} {name}: {o}")
        planted = {}
        for rule, want in (("P1", {"S4", "S5"}), ("P2", {"S1"}), ("P3", set()),
                           ("P4", {"S5"})):
            failed = sorted(n for n in names if not run_scenario(robot, n, rule)[1])
            planted[rule] = failed
            check(set(failed) == want, f"rate {robot} planted {rule}: fails {failed}, declared "
                  f"{sorted(want)}")
            print(f"rate {robot} planted {rule}: fails {failed} (declared {sorted(want)})")
        res["planted"] = planted
        out[robot] = res
    return out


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

    report["rate"] = rate_cases()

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
