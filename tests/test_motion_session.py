"""The motion session (mj_franka.hardware.MotionSession, docs/hardware.md, issue #34) against the
native motion (mj_franka.Motion, issue #27), from an installed wheel, on examples/joint_motion.py's
cases and the packaged Panda.

    python tests/test_motion_session.py <report.json>

hardware.run_simulated stands in for libfranka and the robot: each period it asks the session
for a command and hands it to Motion.step, as libfranka's control loop would. So the session's
plumbing can be checked bitwise against the native motion:

  agreement   per case and motion, the same commands run natively (Motion.run) and through a
              session (submit, finish, run_simulated) from the same state: published command,
              q_d, q and dq are equal bitwise in every native period; the session hands over
              command k in period k; it ends with one more period, the rest command marked last,
              because it ends a motion in the first period that starts at rest. The stop case
              calls stop() before the same period in both.
  underrun    a queue that runs out without finish() ends at rest: status stopped, the rest
              periods flagged underrun
  refused     a position motion whose first command is 0.05 rad from the joints is refused, with
              no period run and the arm untouched
  moving      finish() with the arm still moving at the end of the queue: rest commands bring it
              to rest, then the session finishes (where Motion.run would fault)
  rest limit  a stop that cannot reach rest within max_stop_periods ends in a fault
  robot error a NaN command is refused by submit; a fault from the simulated robot (a velocity
              step with the rate limiter off) ends the session with its reason, and the trace
              holds every period up to it
  trace       a trace of 100 rows holds the first 100 periods; the rest are counted as dropped
  external    a session for a motion with an external torque is refused at construction
              (ValueError): not offered on a robot (#98); checked, not recorded in the report
Writes the report and exits 1 on the first failure.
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
spec = importlib.util.spec_from_file_location("joint_motion", ROOT / "examples" / "joint_motion.py")
ex = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ex)

POS, VEL = mj_franka.MotionType.JOINT_POSITION, mj_franka.MotionType.JOINT_VELOCITY
TRACKED = ("published", "q_d", "q", "dq")


def fail(msg):
    sys.exit(f"FAIL {msg}")


def session(kind, **config):
    c = hardware.MotionSessionConfig(mj_franka.MotionConfig(kind))
    for k, v in config.items():
        setattr(c, k, v)
    return hardware.MotionSession(c)


def through_session(panda, data, kind, commands, finish=True, stop_at=-1, **config):
    s = session(kind, **config)
    if not s.submit(commands):
        fail("the queue refused the commands")
    if finish:
        s.finish()
    m = mj_franka.Motion(panda, s.config.motion)
    periods = hardware.run_simulated(s, m, data, stop_at=stop_at)
    return s, m, periods, s.drain()


def native(panda, data, kind, commands, stop_at):
    m = ex.motion(panda, kind)
    m.start(data)
    if stop_at < 0:
        return m, m.run(data, commands)
    first = m.run(data, commands[:stop_at], finish=False)
    m.stop()
    rest = m.run(data, commands[stop_at:], finish=False)
    return m, {k: np.concatenate([first[k], rest[k]]) for k in first}


def agreement():
    """Every case, each motion run natively and through a session from the same state."""
    out = {}
    for name, legs in ex.cases().items():
        panda, data = ex.world()
        rows = []
        for i, (kind, commands, *_) in enumerate(legs):
            stop_at = ex.STOP_AT if name == "stop" else -1
            if name == "switch" and i > 0:  # the next motion's commands, from where this one is
                q0 = ex.arm(data)
                commands = (ex.position_commands(q0, -ex.VELOCITY / 2) if kind == POS
                            else ex.velocity_commands(-ex.VELOCITY))
            if name == "stop":
                commands = ex.position_commands(ex.arm(data))
            m_native, want = native(panda, copy.copy(data), kind, commands, stop_at)
            s, m, got, trace = through_session(panda, data, kind, commands, stop_at=stop_at)
            n = len(want["period"])
            if len(got["period"]) != n + 1:
                fail(f"agreement: {name}[{i}] ran {len(got['period'])} periods, native {n} + 1")
            for k in TRACKED:
                if not np.array_equal(got[k][:n], want[k]):
                    fail(f"agreement: {name}[{i}] {k} differs from the native motion")
            sent = min(len(commands), n) if stop_at < 0 else stop_at
            if not (np.array_equal(trace["index"][:sent], np.arange(sent))
                    and np.array_equal(trace["values"][:sent], commands[:sent])
                    and np.array_equal(got["command"][:sent], commands[:sent])):
                fail(f"agreement: {name}[{i}] a queued command was not sent in its own period")
            rest = trace["flags"][sent:]
            if not (np.all(rest & hardware.MOTION_REST) and np.all(trace["index"][sent:] == -1)):
                fail(f"agreement: {name}[{i}] periods after the queue are not rest commands")
            if trace["flags"][-1] & hardware.MOTION_LAST == 0 or len(trace["index"]) != n + 1:
                fail(f"agreement: {name}[{i}] the trace does not end with the last command")
            want_status = m_native.status.name
            if s.status.name != want_status:
                fail(f"agreement: {name}[{i}] session {s.status.name} ({s.reason}), native "
                     f"{want_status}")
            rows.append({"motion": kind.name, "native_periods": int(n),
                         "queued_sent": int(sent), "rest_periods": int(n + 1 - sent),
                         "status": s.status.name})
        out[name] = rows
    return out


def underrun():
    panda, data = ex.world()
    commands = ex.position_commands(ex.arm(data))[:700]  # moving at 700
    s, m, got, trace = through_session(panda, data, POS, commands, finish=False)
    rest = trace["flags"][700:]
    if (s.status != hardware.Status.STOPPED
            or not np.all(rest & hardware.MOTION_UNDERRUN)
            or np.any(trace["flags"][:700] & hardware.MOTION_UNDERRUN)
            or np.abs(got["dq_d"][-1]).max() > 1e-3):
        fail(f"underrun: {s.status.name} ({s.reason})")
    return {"status": s.status.name, "rest_periods": int(len(rest))}


def refused():
    panda, data = ex.world()
    q0 = ex.arm(data)
    commands = ex.position_commands(q0 + 0.05)
    before = data.qpos.copy()
    s, m, got, trace = through_session(panda, data, POS, commands)
    if (s.status != hardware.Status.REFUSED or len(got["period"]) or len(trace["step"])
            or not np.array_equal(data.qpos, before)):
        fail(f"refused: {s.status.name}, {len(got['period'])} periods")
    return {"reason": s.reason}


def moving():
    panda, data = ex.world()
    commands = ex.position_commands(ex.arm(data))[:700]
    m_native, _ = native(panda, copy.copy(data), POS, commands, -1)
    s, m, got, trace = through_session(panda, data, POS, commands)
    if s.status != hardware.Status.FINISHED or np.abs(got["dq_d"][-1]).max() > 1e-3:
        fail(f"moving: {s.status.name} ({s.reason})")
    return {"status": s.status.name, "rest_periods": int(len(got["period"]) - 700),
            "native": m_native.reason}


def rest_limit():
    panda, data = ex.world()
    commands = ex.position_commands(ex.arm(data))
    cfg = mj_franka.MotionConfig(POS)
    cfg.max_stop_periods = 5
    s, m, got, trace = through_session(panda, data, POS, commands, stop_at=700, motion=cfg)
    if s.status != hardware.Status.FAULT or "rest" not in s.reason or len(got["period"]) > 706:
        fail(f"rest limit: {s.status.name} ({s.reason}) after {len(got['period'])} periods")
    return {"reason": s.reason, "periods": int(len(got["period"]))}


def robot_error():
    panda, data = ex.world()
    commands = ex.velocity_commands()
    commands[300, 2] = np.nan
    try:
        session(VEL).submit(commands)
    except ValueError:
        pass
    else:
        fail("robot error: submit accepted a NaN command")
    # With the rate limiter off, a 10 rad/s step exceeds the robot's velocity limit.
    commands[300] = 0.0
    commands[300, 0] = 10.0
    cfg = mj_franka.MotionConfig(VEL)
    cfg.limit_rate = False
    s, m, got, trace = through_session(panda, data, VEL, commands, motion=cfg)
    if (s.status != hardware.Status.FAULT or s.reason != m.reason
            or len(trace["step"]) != 301 or len(got["period"]) != 301):
        fail(f"robot error: {s.status.name} ({s.reason}), {len(trace['step'])} rows")
    return {"reason": s.reason, "rows": int(len(trace["step"]))}


def trace_drops():
    panda, data = ex.world()
    commands = ex.velocity_commands()
    s, m, got, trace = through_session(panda, data, VEL, commands, trace_steps=100)
    n = len(got["period"])
    if len(trace["step"]) != 100 or not np.array_equal(trace["step"], np.arange(100)) \
            or s.dropped_rows != n - 100:
        fail(f"trace: {len(trace['step'])} rows, {s.dropped_rows} dropped of {n}")
    return {"rows": 100, "dropped": int(s.dropped_rows)}


def external():
    for kind in (POS, VEL):
        cfg = mj_franka.MotionConfig(kind)
        cfg.external_torque = True
        try:
            hardware.MotionSession(hardware.MotionSessionConfig(cfg))
        except ValueError as e:
            print(f"external: {kind.name} refused: {e}")
            continue
        fail(f"external: a {kind.name} session with an external torque was accepted")


def main():
    external()
    report_path = Path(sys.argv[1])
    report = {"agreement": agreement()}
    print(f"agreement: {report['agreement']}")
    for name, check in (("underrun", underrun), ("refused", refused), ("moving", moving),
                        ("rest_limit", rest_limit), ("robot_error", robot_error),
                        ("trace", trace_drops)):
        report[name] = check()
        print(f"{name}: {report[name]}")
    report_path.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n")
    print(f"PASS; report {report_path}")


if __name__ == "__main__":
    main()
