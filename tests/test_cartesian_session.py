"""The Cartesian motion session (mj_franka.hardware.CartesianSession, docs/hardware.md, issue #50)
against the native motion (mj_franka.CartesianMotion, issue #28), from an installed wheel, on
examples/cartesian_motion.py's sequences and the packaged Panda with its translated and rotated
tool.

    python tests/test_cartesian_session.py <report.json>

hardware.run_simulated stands in for libfranka and the robot: each period it asks the session for
a command and hands it to CartesianMotion.step, as libfranka's control loop would. Declared before
running:

  agreement   per case, the same commands run natively (CartesianMotion.run) and through a session
              (submit, finish, run_simulated) from the same state. In every native period the
              command, published command, published elbow, O_T_EE_c, q_d, q and dq are equal
              bitwise; the session hands over command k in period k; it ends one period later, its
              last row flagged last, because it ends a motion in the first period that starts at
              rest; the statuses agree. Cases: pose (translation and rotation), pose_rotate,
              velocity, velocity_rotate, reversal (a twist and its reverse), elbow (elbows
              commanded; every other case commands none), stop_pose and stop_velocity (stop()
              before the same period in both), each followed for the stops by a second motion from
              where the first ended.
  underrun    a queue that runs out mid-motion without finish() is a stop at that period: equal
              bitwise to the native motion stopped there; status stopped; the stopping periods
              flagged underrun
  moving      finish() with the arm moving at the end of the queue: the same stop, then status
              finished (where CartesianMotion.run would fault motion_finished_while_moving)
  refused     a pose motion whose first command is 5 cm from the end effector is refused, with no
              period run and the arm untouched; a velocity motion needs no alignment
  rest limit  a stop that does not reach rest within max_stop_periods (5 periods after the
              ramp, with rest_velocity 1e-12) ends in a fault
  invalid     submit refuses, queueing nothing: a NaN, a pose that is not homogeneous, an elbow
              sign of 0.5, elbows on a session without them, and none on a session with them
  robot error a fault from the simulated robot (a twist step with the rate limiter off) ends the
              session with its reason, and the trace holds every period up to it
  trace       a trace of 100 rows holds the first 100 periods; the rest are counted as dropped
  external    a session for a motion with an external torque is refused at construction
              (ValueError): not offered on a robot (#98); checked, not recorded in the report
Writes the report and exits 1 on the first failure, naming the case, field and first period that
differ.
"""

import copy
import importlib.util
import json
import sys
from pathlib import Path

import numpy as np

import mj_franka
from mj_franka import hardware

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("cartesian_motion",
                                              ROOT / "examples" / "cartesian_motion.py")
ex = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ex)

POSE, VELOCITY = ex.POSE, ex.VELOCITY
TRACKED = ("command", "published", "elbow_published", "O_T_EE_c", "q_d", "q", "dq")


def fail(msg):
    sys.exit(f"FAIL {msg}")


def make_session(kind, elbow=False, **config):
    c = hardware.CartesianSessionConfig(ex.config(kind), elbow=elbow)
    for k, v in config.items():
        setattr(c, k, v)
    return hardware.CartesianSession(c)


def through_session(panda, data, kind, commands, elbows=None, finish=True, stop_at=-1, **config):
    s = make_session(kind, elbow=elbows is not None, **config)
    if not s.submit(commands, elbows):
        fail("the queue refused the commands")
    if finish:
        s.finish()
    m = mj_franka.CartesianMotion(panda, s.config.motion)
    periods = hardware.run_simulated(s, m, data, stop_at=stop_at)
    return s, periods, s.drain()


def native(panda, data, kind, commands, elbows=None, stop_at=-1):
    m = mj_franka.CartesianMotion(panda, ex.config(kind))
    m.start(data)
    if stop_at < 0:
        return m, m.run(data, commands, elbows)
    e = (lambda a, b: None) if elbows is None else (lambda a, b: elbows[a:b])
    first = m.run(data, commands[:stop_at], e(0, stop_at), finish=False)
    m.stop()
    rest = m.run(data, commands[stop_at:], e(stop_at, None), finish=False)
    return m, {k: np.concatenate([first[k], rest[k]]) for k in first}


def first_difference(got, want, n):
    """The first tracked field and period where the session's periods differ from the native."""
    for k in TRACKED:
        a, b = got[k][:n], want[k]
        if a.shape != b.shape:
            return k, -1
        same = np.all((a == b).reshape(n, -1), axis=1)
        if not same.all():
            return k, int(np.argmin(same))
    return None


def agree(name, kind, commands, elbows=None, stop_at=-1, finish=True, after=None, ends=None):
    """Run the case both ways and check the agreement; returns (report row, data after, the
    session's trace, the session). ends=(native commands, period): the session's queue ends
    there, so the native motion is stopped at that period instead, given commands to step
    through (ignored while it stops); its status must then be STOPPED."""
    panda, data = ex.world()
    if after is not None:
        data = after
    if ends is None:
        m_native, want = native(panda, copy.copy(data), kind, commands, elbows, stop_at=stop_at)
    else:
        m_native, want = native(panda, copy.copy(data), kind, ends[0], stop_at=ends[1])
        if m_native.status.name != "STOPPED":
            fail(f"agreement: {name} the native stop ended {m_native.status.name}")
    s, got, trace = through_session(panda, data, kind, commands, elbows, finish=finish,
                                    stop_at=stop_at)
    n = len(want["period"])
    if len(got["period"]) != n + 1:
        fail(f"agreement: {name} ran {len(got['period'])} periods, native {n} + 1")
    diff = first_difference(got, want, n)
    if diff:
        fail(f"agreement: {name} first differs from the native motion in {diff[0]} at period "
             f"{diff[1]}")
    sent = min(len(commands), n) if stop_at < 0 else stop_at
    width = (4, 4) if kind == POSE else (6,)
    if not (np.array_equal(trace["index"][:sent], np.arange(sent))
            and np.array_equal(trace["values"][:sent], commands[:sent].reshape((sent,) + width))):
        fail(f"agreement: {name} a queued command was not sent in its own period")
    if not (np.all(trace["flags"][sent:] & hardware.MOTION_REST)
            and np.all(trace["index"][sent:] == -1)):
        fail(f"agreement: {name} periods after the queue are not stop commands")
    if trace["flags"][-1] & hardware.MOTION_LAST == 0:
        fail(f"agreement: {name} the trace does not end with the last command")
    status = m_native.status.name
    if ends is not None:
        status = "FINISHED" if finish else "STOPPED"
    if s.status.name != status:
        fail(f"agreement: {name} session {s.status.name} ({s.reason}), expected {status}")
    return {"type": kind.name, "native_periods": int(n), "session_periods": int(n + 1),
            "stopping_periods": int(len(commands) and n - sent),
            "status": s.status.name}, data, trace, s


def agreement():
    out = {}
    t0 = ex.start_pose(POSE)
    rev = ex.twist_commands()[:1000]
    cases = {
        "pose": (POSE, ex.pose_commands(t0), None, -1),
        "pose_rotate": (POSE, ex.pose_commands(t0, shift=(0, 0, 0), axis=(1, 0.5, -0.2),
                                               angle=0.6), None, -1),
        "velocity": (VELOCITY, ex.twist_commands(), None, -1),
        "velocity_rotate": (VELOCITY, ex.twist_commands((0, 0, 0, 0.4, -0.3, 0.5)), None, -1),
        "reversal": (VELOCITY, np.vstack([rev, -rev, np.zeros((ex.HOLD, 6))]), None, -1),
        "elbow": (POSE, np.repeat(t0[None], 2500, axis=0),
                  ex.elbow_commands(ex.world()[1].qpos[2]), -1),
        "stop_pose": (POSE, ex.pose_commands(t0), None, 700),
        "stop_velocity": (VELOCITY, ex.twist_commands(), None, 500),
    }
    for name, (kind, commands, elbows, stop_at) in cases.items():
        row, data, _, _ = agree(name, kind, commands, elbows, stop_at)
        if stop_at >= 0:  # a second motion from where the stop left the arm
            panda = ex.world()[0]
            m = mj_franka.CartesianMotion(panda, ex.config(kind))
            t1 = m.forward(data.qpos[:7].copy())
            second = (ex.pose_commands(t1, shift=(-0.05, 0.04, 0.06), angle=-0.3) if kind == POSE
                      else -ex.twist_commands())
            row["second"], _, _, _ = agree(name + "+second", kind, second, after=data)
        out[name] = row
    return out


def underrun_and_moving():
    t0 = ex.start_pose(POSE)
    full = ex.pose_commands(t0)
    cmds = full[:700]  # mid-motion
    under, _, trace, _ = agree("underrun", POSE, cmds, finish=False, ends=(full, 700))
    if not np.all(trace["flags"][700:] & hardware.MOTION_UNDERRUN):
        fail("underrun: the stopping periods are not flagged underrun")
    moving, _, trace, _ = agree("moving", POSE, cmds, finish=True, ends=(full, 700))
    if np.any(trace["flags"] & hardware.MOTION_UNDERRUN):
        fail("moving: a finished queue is flagged underrun")
    return {"underrun": under, "moving": moving}


def refused():
    panda, data = ex.world()
    q0 = data.qpos.copy()
    t0 = ex.start_pose(POSE)
    far = ex.pose_commands(t0)
    far[:, 0, 3] += 0.05
    s = make_session(POSE)
    s.submit(far)
    s.finish()
    got = hardware.run_simulated(s, mj_franka.CartesianMotion(panda, s.config.motion), data)
    if s.status.name != "REFUSED" or len(got["period"]) or not np.array_equal(data.qpos, q0):
        fail(f"refused: {s.status.name} ({s.reason}) after {len(got['period'])} periods")
    v = make_session(VELOCITY)
    v.submit(ex.twist_commands())
    v.finish()
    hardware.run_simulated(v, mj_franka.CartesianMotion(panda, v.config.motion), data)
    if v.status.name != "FINISHED":
        fail(f"refused: a velocity motion ended {v.status.name} ({v.reason})")
    return {"reason": s.reason, "velocity": v.status.name}


def rest_limit():
    panda, data = ex.world()
    m = ex.config(POSE)
    m.max_stop_periods = 5
    m.rest_velocity = 1e-12  # libfranka's filter takes tens of periods to settle this far
    s = hardware.CartesianSession(hardware.CartesianSessionConfig(m))
    s.submit(ex.pose_commands(ex.start_pose(POSE)))
    s.finish()
    hardware.run_simulated(s, mj_franka.CartesianMotion(panda, m), data, stop_at=700)
    if s.status.name != "FAULT" or "did not reach rest" not in s.reason:
        fail(f"rest limit: {s.status.name} ({s.reason})")
    return {"status": s.status.name, "reason": s.reason}


def invalid():
    t0 = ex.start_pose(POSE)
    good = ex.pose_commands(t0)[:10]
    out = {}

    def refuses(name, session, commands, elbows=None):
        try:
            session.submit(commands, elbows)
        except ValueError as e:
            out[name] = str(e)
            return
        fail(f"invalid: {name} was queued")

    nan = good.copy()
    nan[3, 0, 3] = np.nan
    refuses("nan", make_session(POSE), nan)
    skew = good.copy()
    skew[2, :3, :3] *= 1.01
    refuses("not_homogeneous", make_session(POSE), skew)
    bad_sign = np.stack([np.zeros(10), np.full(10, 0.5)], axis=1)
    refuses("elbow_sign", make_session(POSE, elbow=True), good, bad_sign)
    refuses("elbows_unexpected", make_session(POSE), good, np.tile([0.0, -1.0], (10, 1)))
    refuses("elbows_missing", make_session(POSE, elbow=True), good)
    s = make_session(POSE)
    refuses("nothing_queued", s, nan)
    panda, data = ex.world()
    hardware.run_simulated(s, mj_franka.CartesianMotion(panda, s.config.motion), data)
    if s.status.name != "REFUSED":
        fail(f"invalid: a session with nothing queued ended {s.status.name}")
    out["nothing_queued"] = s.reason
    return out


def robot_error():
    panda, data = ex.world()
    m = ex.config(VELOCITY)
    m.limit_rate = False
    m.cutoff_frequency = 1000.0
    c = hardware.CartesianSessionConfig(m)
    s = hardware.CartesianSession(c)
    step = np.zeros((100, 6))
    step[10:, 0] = 0.5  # a 0.5 m/s step: a velocity discontinuity
    s.submit(step)
    s.finish()
    got = hardware.run_simulated(s, mj_franka.CartesianMotion(panda, m), data)
    trace = s.drain()
    if s.status.name != "FAULT" or len(trace["index"]) != len(got["period"]):
        fail(f"robot error: {s.status.name} ({s.reason}), {len(trace['index'])} rows for "
             f"{len(got['period'])} periods")
    return {"status": s.status.name, "reason": s.reason, "periods": int(len(got["period"]))}


def trace_drops():
    panda, data = ex.world()
    s = make_session(VELOCITY, trace_steps=100)
    s.submit(ex.twist_commands())
    s.finish()
    got = hardware.run_simulated(s, mj_franka.CartesianMotion(panda, s.config.motion), data)
    trace = s.drain()
    n = len(got["period"])
    if len(trace["index"]) != 100 or s.dropped_rows != n - 100 or trace["step"][-1] != 99:
        fail(f"trace: {len(trace['index'])} rows, {s.dropped_rows} dropped of {n}")
    return {"periods": int(n), "kept": 100, "dropped": int(s.dropped_rows)}


def external():
    for kind in (POSE, VELOCITY):
        m = ex.config(kind)
        m.external_torque = True
        try:
            hardware.CartesianSession(hardware.CartesianSessionConfig(m))
        except ValueError as e:
            print(f"external: {m.type.name} refused: {e}")
            continue
        fail(f"external: a {m.type.name} session with an external torque was accepted")


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    external()
    report = {"kind": "simulation", "mujoco": __import__("mujoco").__version__,
              "agreement": agreement(), **underrun_and_moving(), "refused": refused(),
              "rest_limit": rest_limit(), "invalid": invalid(), "robot_error": robot_error(),
              "trace": trace_drops()}
    Path(sys.argv[1]).write_text(json.dumps(report, indent=1) + "\n")
    for k, v in report.items():
        print(f"{k}: {v}")
    print(f"PASS; report {sys.argv[1]}")


if __name__ == "__main__":
    main()
