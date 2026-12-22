"""Torque laws through a TorqueSession (docs/hardware.md, issue #49), from an installed wheel. The
predictions and tolerances below were declared before the first run.

    python tests/test_torque_session.py <report.json>

A TorqueSession runs a native TorqueLaw once per 1 ms period from an observation. run_simulated
fills that observation from the simulation (the end effector pose and its zero Jacobian from the
robot model's kinematics under the session's end effector, Coriolis from TorqueControl.coriolis,
tau_J_d from TorqueControl.tau_J_d) and steps TorqueControl with the requested torque. On a robot
the same observation comes from franka::RobotState and franka::Model (src/franka_adapters.hpp,
tests/franka_adapters).

  agreement   #29's frozen contact trace (tests/test_impedance_axis.py's scene and targets, with
              its translated and rotated tool NE_T_EE): d5 (the reference's gains, 5 cm past the
              plate), o45 (tests/test_impedance_frame.py's oblique compliance frame R_y(45)),
              reflex (15 cm past: the collision reflex), each with libfranka's filter and limiter
              off, as #29's reference; and d5 with libfranka's defaults (100 Hz filter, rate
              limiter). Each runs twice from the same state: a native CartesianImpedance through
              its targets, and a TorqueSession of CartesianImpedanceLaw with the same gains through
              run_simulated, its targets queued then finish().
              - requested torque, all 7 joints, every period the native run has: within 1e-12 N m
                (bitwise expected: one function)
              - published and applied torque, q, dq, the reflex's load: bitwise; the session's
                trace: tau_task and O_T_EE bitwise equal to the native's
              - reflex: the session ends REFLEX at the native's period; the others run every
                native period, then hold the measured pose at the first period after the queue
                (the rest target), and end FINISHED at rest (every |dq| <= 0.01 rad/s) within
                max_stop_periods
  lifecycle   in free space (the same scene without the plate), the reference's gains:
              - finish: a held pose for 500 periods ends FINISHED in period 501 (at rest);
                the last row has MOTION_LAST
              - stop at 300 of a 10 cm move: STOPPED; every row from 300 has MOTION_REST and the
                target the measured pose of row 300
              - underrun: the same move without finish(): STOPPED, the rows after the queue have
                MOTION_UNDERRUN
              - rest limit: max_stop_periods 5 and rest_velocity 0 during the move: FAULT ("the
                stop did not reach rest") at the 6th ending period
              - refusals: no target queued; a first target 5 cm from the measured pose
              - invalid input (ValueError, nothing queued): a NaN target, a target that is not a
                homogeneous transform, n x 7 targets for a 16-wide law; a full queue: False
              - a control with another filter than the session's: ValueError
              - trace drops: trace_steps 100 keeps 100 rows and counts the rest dropped
  rate        (#134, declared on #134 before its first run) the robot's torque rate check
              (controller_torque_discontinuity), on as on a robot: with libfranka's filter and
              limiter off, the stop at 300 and the underrun at 1000 above make the law's torque
              jump to the rest target's by more than 1 N m in one period, which a robot refuses:
              each ends FAULT with that reason in that period, the faulted row's q and dq equal
              the row before's and the data is left as that row left it; with libfranka's
              defaults the same two end STOPPED.
The agreement and lifecycle cases above run with the rate check off (check_rate=False): they
compare with #29's reference, which applied its torque unfiltered and unchecked, and their traces
are unchanged by #134. Their torque steps past the rate are the rate cases.
Writes the report and exits 1 if any check failed.
"""

import json
import platform
import sys
from pathlib import Path

import mujoco
import numpy as np

import mj_franka
from mj_franka import hardware

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tests"))
import test_impedance_axis as axis  # noqa: E402
import test_impedance_frame as frame  # noqa: E402
import test_impedance_native as native  # noqa: E402

TOLERANCE = 1e-12  # N m, requested torque, native against the session
FAILURES = []
DEFAULTS = mj_franka.TorqueConfig()  # libfranka's: 100 Hz filter, rate limiter


def check(ok, what):
    if not ok:
        FAILURES.append(what)
        print(f"  FAIL {what}")


def targets_of(T0, delta):
    zs = native.depths(delta)
    T = np.repeat(T0[None], len(zs), axis=0)
    T[:, 2, 3] -= zs
    return T


def session_config(torque):
    c = hardware.TorqueSessionConfig()
    c.torque = torque
    c.NE_T_EE = axis.TOOL
    return c


def by_session(m, d, K, D, torque, targets, finish=True, stop_at=-1, configure=None,
               check_rate=False):
    panda = mj_franka.Panda(m, mj_franka.models.config("panda"))
    law = hardware.CartesianImpedanceLaw(K, D)
    c = session_config(torque)
    if configure:
        configure(c)
    s = hardware.TorqueSession(law, c)
    if len(targets):
        check(s.submit(targets), "the queue refused the targets")
    if finish:
        s.finish()
    control = mj_franka.TorqueControl(panda, torque, check_rate=check_rate)
    trace = hardware.run_simulated(s, control, d, stop_at)
    return s, trace, s.drain()


def agreement(name, home_z, delta, K, D, torque):
    m, d = native.scene(home_z)
    T0 = axis.ee_pose(m, d, m.body("link7").id)
    targets = targets_of(T0, delta)
    config = mj_franka.ImpedanceConfig()
    config.torque = torque
    config.check_rate = False  # as by_session's: #29's reference applied its torque unchecked
    config.NE_T_EE = axis.TOOL
    config.stiffness, config.damping = K, D
    panda = mj_franka.Panda(m, mj_franka.models.config("panda"))
    ci = mj_franka.CartesianImpedance(panda, config)
    ci.start(d)
    a = ci.run(d, targets)
    status_a = ci.status

    m, d = native.scene(home_z)
    s, b, rows = by_session(m, d, K, D, torque, targets)
    n = len(a["requested"])
    out = {"targets": len(targets), "native_periods": n, "native_status": str(status_a),
           "session_periods": len(b["requested"]), "session_status": str(s.status),
           "reason": s.reason}
    if len(b["requested"]) < n:
        check(False, f"{name}: the session ran {len(b['requested'])} periods, fewer than {n}")
        return out
    out["requested_max_diff"] = float(np.abs(a["requested"] - b["requested"][:n]).max())
    check(out["requested_max_diff"] <= TOLERANCE,
          f"{name}: requested torque differs by {out['requested_max_diff']:.3g} N m")
    out["requested_bitwise"] = bool(np.array_equal(a["requested"], b["requested"][:n]))
    for key in ("published", "applied", "q", "dq", "load"):
        same = np.array_equal(a[key], b[key][:n])
        out[f"{key}_bitwise"] = bool(same)
        if not same:
            first = int(np.nonzero(np.any(a[key] != b[key][:n], axis=1))[0][0])
            check(False, f"{name}: {key} first differs at period {first}")
    check(np.array_equal(a["tau_task"], rows["tau_task"][:n]), f"{name}: tau_task differs")
    check(np.array_equal(a["O_T_EE"], rows["O_T_EE"][:n]), f"{name}: O_T_EE differs")
    if name == "reflex":
        check(status_a == mj_franka.MotionStatus.REFLEX, f"{name}: native {status_a}, not reflex")
        check(s.status == hardware.Status.REFLEX and len(b["requested"]) == n,
              f"{name}: session {s.status} after {len(b['requested'])} periods, native {n}")
    else:
        check(n == len(targets), f"{name}: the native run ended after {n} of {len(targets)}")
        rest = rows["target"][n:]
        held = rows["O_T_EE"][n].T.reshape(16)  # column-major, as the target
        out["ending_periods"] = len(b["requested"]) - n
        check(np.array_equal(rest, np.repeat(held[None], len(rest), axis=0)),
              f"{name}: the rest target is not the measured pose of the first ending period")
        check(np.all(rows["flags"][n:] & hardware.MOTION_REST), f"{name}: ending rows lack REST")
        check(s.status == hardware.Status.FINISHED,
              f"{name}: session {s.status} ({s.reason}), not finished")
        check(np.abs(rows["dq"][-1]).max() <= 0.01, f"{name}: not at rest in its last period")
    print(f"agreement {name:12s} {n:6d} native periods ({status_a}); session "
          f"{len(b['requested'])} ({s.status}); requested max diff "
          f"{out['requested_max_diff']:.3g} N m, bitwise {out['requested_bitwise']}; published, "
          f"applied, q, dq, load bitwise: "
          f"{all(out[k + '_bitwise'] for k in ('published', 'applied', 'q', 'dq', 'load'))}")
    return out


def lifecycle(home_z):
    out = {}
    m0 = axis.build(None)

    def fresh():
        d = mujoco.MjData(m0)
        mujoco.mj_resetDataKeyframe(m0, d, m0.key("home").id)
        mujoco.mj_forward(m0, d)
        return d

    d = fresh()
    T0 = axis.ee_pose(m0, d, m0.body("link7").id)
    K, D = native.default_gains(150.0)
    held = np.repeat(T0[None], 500, axis=0)
    move = np.repeat(T0[None], 1000, axis=0)
    move[:, 0, 3] += 0.10 * np.sin(np.pi / 2 * np.arange(1, 1001) / 1000) ** 2

    s, b, rows = by_session(m0, fresh(), K, D, native.RAW, held)
    out["finish"] = {"periods": len(b["requested"]), "status": str(s.status)}
    check(s.status == hardware.Status.FINISHED and len(b["requested"]) == 501,
          f"finish: {s.status} after {len(b['requested'])} periods, not finished after 501")
    check(bool(rows["flags"][-1] & hardware.MOTION_LAST), "finish: the last row lacks LAST")

    s, b, rows = by_session(m0, fresh(), K, D, native.RAW, move, stop_at=300)
    held_at = rows["O_T_EE"][300].T.reshape(16)
    out["stop"] = {"periods": len(b["requested"]), "status": str(s.status)}
    check(s.status == hardware.Status.STOPPED, f"stop: {s.status} ({s.reason})")
    check(np.all(rows["flags"][300:] & hardware.MOTION_REST) and
          not np.any(rows["flags"][:300] & hardware.MOTION_REST), "stop: REST rows wrong")
    check(np.array_equal(rows["target"][300:],
                         np.repeat(held_at[None], len(rows["target"]) - 300, axis=0)),
          "stop: the rest target is not the measured pose at the stop")

    s, b, rows = by_session(m0, fresh(), K, D, native.RAW, move, finish=False)
    out["underrun"] = {"periods": len(b["requested"]), "status": str(s.status)}
    check(s.status == hardware.Status.STOPPED, f"underrun: {s.status} ({s.reason})")
    check(np.all(rows["flags"][1000:] & hardware.MOTION_UNDERRUN) and
          not np.any(rows["flags"][:1000] & hardware.MOTION_UNDERRUN), "underrun: flags wrong")

    def limit(c):
        c.max_stop_periods, c.rest_velocity = 5, 0.0

    s, b, rows = by_session(m0, fresh(), K, D, native.RAW, move, stop_at=300, configure=limit)
    out["rest_limit"] = {"periods": len(b["requested"]), "status": str(s.status),
                         "reason": s.reason}
    check(s.status == hardware.Status.FAULT and s.reason == "the stop did not reach rest"
          and len(b["requested"]) == 306,
          f"rest limit: {s.status} ({s.reason}) after {len(b['requested'])} periods, not 306")

    s, b, _ = by_session(m0, fresh(), K, D, native.RAW, np.zeros((0, 4, 4)))
    out["refused_empty"] = s.reason
    check(s.status == hardware.Status.REFUSED and len(b["requested"]) == 0,
          f"empty queue: {s.status}")
    off = move.copy()
    off[:, 2, 3] += 0.05
    s, b, _ = by_session(m0, fresh(), K, D, native.RAW, off)
    out["refused_misaligned"] = s.reason
    check(s.status == hardware.Status.REFUSED and "from the measured" in s.reason
          and len(b["requested"]) == 0, f"misaligned: {s.status} ({s.reason})")

    law = hardware.CartesianImpedanceLaw(K, D)
    small = session_config(native.RAW)
    small.max_commands = 600
    s = hardware.TorqueSession(law, small)
    rejected = {}
    for what, bad in (("NaN", np.where(np.arange(16).reshape(4, 4) == 5, np.nan, held[0])[None]),
                      ("not homogeneous", (held[0] * np.array([[1.1], [1], [1], [1]]))[None]),
                      ("n x 7", np.zeros((3, 7)))):
        try:
            s.submit(bad)
            rejected[what] = "accepted"
        except ValueError as e:
            rejected[what] = str(e)
    out["invalid"] = rejected
    check(all(v != "accepted" for v in rejected.values()), f"invalid input accepted: {rejected}")
    check(s.submit(held) and not s.submit(held[:101]), "the queue's room is not enforced")

    panda = mj_franka.Panda(m0, mj_franka.models.config("panda"))
    s = hardware.TorqueSession(law, session_config(native.RAW))
    s.submit(held)
    try:
        hardware.run_simulated(s, mj_franka.TorqueControl(panda, DEFAULTS), fresh())
        out["filter_mismatch"] = "accepted"
    except ValueError as e:
        out["filter_mismatch"] = str(e)
    check(out["filter_mismatch"] != "accepted", "a control with another filter was accepted")

    def small_trace(c):
        c.trace_steps = 100

    s, b, rows = by_session(m0, fresh(), K, D, native.RAW, move, configure=small_trace)
    out["trace"] = {"periods": len(b["requested"]), "kept": len(rows["time"]),
                    "dropped": s.dropped_rows}
    check(len(rows["time"]) == 100 and s.dropped_rows == len(b["requested"]) - 100,
          f"trace drops: {out['trace']}")
    for k, v in out.items():
        print(f"lifecycle {k}: {v}")
    return out


def rate(home_z):
    """The robot's torque rate check on the lifecycle's stop and underrun (#134)."""
    out = {}
    m0 = axis.build(None)

    def fresh():
        d = mujoco.MjData(m0)
        mujoco.mj_resetDataKeyframe(m0, d, m0.key("home").id)
        mujoco.mj_forward(m0, d)
        return d

    T0 = axis.ee_pose(m0, fresh(), m0.body("link7").id)
    K, D = native.default_gains(150.0)
    move = np.repeat(T0[None], 1000, axis=0)
    move[:, 0, 3] += 0.10 * np.sin(np.pi / 2 * np.arange(1, 1001) / 1000) ** 2
    for name, at, kwargs in (("stop", 300, {"stop_at": 300}), ("underrun", 1000,
                                                                {"finish": False})):
        d = fresh()
        s, b, _ = by_session(m0, d, K, D, native.RAW, move, check_rate=True, **kwargs)
        n = len(b["requested"])
        jump = float(np.abs(b["published"][-1] - b["published"][-2]).max()) if n > 1 else 0.0
        unchanged = bool(n > 1 and np.array_equal(b["q"][-1], b["q"][-2])
                         and np.array_equal(b["dq"][-1], b["dq"][-2])
                         and np.array_equal(d.qpos[:7], b["q"][-2])
                         and np.array_equal(d.qvel[:7], b["dq"][-2]))
        out[f"{name}_limiter_off"] = {"periods": n, "status": str(s.status), "reason": s.reason,
                                      "step_Nm": jump, "data_unchanged": unchanged}
        check(s.status == hardware.Status.FAULT and s.reason == "controller_torque_discontinuity"
              and n == at + 1 and jump > 1.0 and unchanged,
              f"rate {name}, limiter off: {s.status} ({s.reason}) after {n} periods (want FAULT "
              f"in period {at + 1}), step {jump:.6g} N m, data unchanged {unchanged}")
        s, b, _ = by_session(m0, fresh(), K, D, DEFAULTS, move, check_rate=True, **kwargs)
        out[f"{name}_defaults"] = {"periods": len(b["requested"]), "status": str(s.status),
                                   "reason": s.reason}
        check(s.status == hardware.Status.STOPPED,
              f"rate {name}, libfranka's defaults: {s.status} ({s.reason}), not stopped")
    for k, v in out.items():
        print(f"rate {k}: {v}")
    return out


def main():
    report_path = Path(sys.argv[1])
    report = {"mujoco": mujoco.__version__, "platform": f"{platform.system()} {platform.machine()}",
              "tolerance_requested_nm": TOLERANCE}
    m0 = axis.build(None)
    d0 = mujoco.MjData(m0)
    mujoco.mj_resetDataKeyframe(m0, d0, m0.key("home").id)
    mujoco.mj_forward(m0, d0)
    home_z = float(axis.ee_pose(m0, d0, m0.body("link7").id)[2, 3])

    d5 = native.default_gains(150.0)
    o45 = frame.gains(frame.R_Y45)
    report["agreement"] = {
        "d5": agreement("d5", home_z, 0.05, *d5, native.RAW),
        "o45": agreement("o45", home_z, frame.DELTA, *o45, native.RAW),
        "reflex": agreement("reflex", home_z, axis.CASES["reflex"][1], *d5, native.RAW),
        "d5_defaults": agreement("d5_defaults", home_z, 0.05, *d5, DEFAULTS),
    }
    report["lifecycle"] = lifecycle(home_z)
    report["rate"] = rate(home_z)
    report["failures"] = FAILURES
    report_path.write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(("PASS" if not FAILURES else f"FAIL: {len(FAILURES)} failed checks") +
          f"; report {report_path}")
    return 1 if FAILURES else 0


if __name__ == "__main__":
    sys.exit(main())
