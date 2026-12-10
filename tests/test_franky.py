"""The franky frontend (mj_franka.franky_io) against native MuJoCo and the libfranka backend's
session path, offline, from an installed wheel (issue #26). No robot, no network; franky only for
the optional API check.

    python tests/test_franky.py <report.json>

Uses examples/franky_panda.py's target sequence and configuration on the packaged Panda.

  agreement   the native run's recorded observations, replayed through the franky frontend
              (franky_offline): every period's reference equals the native ctrl bitwise and its
              published torque the native torque (actuator force + Coriolis feedforward) within
              1e-12 N*m; both equal the libfranka backend's session path (run_recorded)
              bitwise. Three planted faults must each be reported, with the first differing
              field and period: Coriolis omitted, a reference one tick stale, an observation one
              period stale.
  closed      the frontend in closed loop on the external-torque path (franky_offline.MuJoCo,
              the arm's actuators off): the torque each period receives and the resulting joint
              positions equal, bitwise, an independent native rollout that applies the session's
              torque one period after its state. The cost of that period (against the same
              rollout without it) and the native servo path's difference are reported; so is
              the peak torque rate, against libfranka's limiter, which is not reproduced.
  attribution in every callback, the torque applied is the one published in the previous
              callback (zero in the first): each observation's command drives the next period
  end         finish: the session ends after its hold and franky's TorqueStopMotion is
              enqueued; stop() ends it at the next period; a reflex and a fault from the robot
              end it with status and message and a trace up to them; a refused start and an
              error reading the joints change nothing on the robot
  franky      with franky installed: the motions the frontend builds have the declared settings
Writes the report and exits 1 on the first failure. The report holds no timing; the callback cost
is printed only.
"""

import importlib.util
import json
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

from mj_franka import franky_io, franky_offline, hardware

spec = importlib.util.spec_from_file_location(
    "franky_panda", Path(__file__).resolve().parents[1] / "examples" / "franky_panda.py")
ex = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ex)

TORQUE_RATE_LIMIT = 1000.0  # N*m/s, libfranka's limiter (limit_rate = True)


def fail(msg):
    sys.exit(f"FAIL {msg}")


def agreement(rec, periods):
    """Native vs the libfranka backend's session path vs the franky frontend, before transport."""
    s = ex.session()
    s.start(rec["q"][0])
    lib = hardware.run_recorded(s, {k: rec[k] for k in ("q", "dq", "coriolis")})
    _, _, _, fr = ex.offline(rec)
    native = {k: rec[k][:periods - 1] for k in ("q_ref", "tau")}
    out = {}
    for name, got in (("libfranka", lib), ("franky", fr)):
        if len(got["q_ref"]) != periods:
            fail(f"agreement: {name} issued {len(got['q_ref'])} commands, expected {periods}")
        diff = ex.first_difference({k: got[k][:-1] for k in ("q_ref", "tau")}, native)
        if diff:
            fail(f"agreement: {name}'s {diff[0]} differs from native at period {diff[1]} "
                 f"by {diff[2]:.3e}")
        out[name] = {"periods": periods - 1, "q_ref": "bitwise",
                     "tau_max_error": float(np.abs(got["tau"][:-1] - native["tau"]).max())}
    if fr["q_ref"].tobytes() != lib["q_ref"].tobytes() or fr["tau"].tobytes() != lib["tau"].tobytes():
        fail("agreement: the franky frontend's commands differ from the session path's")
    out["franky_vs_libfranka"] = "bitwise (q_ref and tau, every period)"

    planted = {}
    stale = hardware.Session(ex.config())
    stale.submit(np.ascontiguousarray(np.vstack([ex.HOME, ex.targets()])))
    stale.finish(ex.HOLD)
    for name, kw in (("coriolis omitted", {"coriolis": False}),
                     ("reference one tick stale", {"s": stale}),
                     ("observation one period stale", {"stale_state": True})):
        _, _, _, got = ex.offline(rec, **kw)
        n = min(len(got["q_ref"]), periods) - 1
        diff = ex.first_difference({k: got[k][:n] for k in ("q_ref", "tau")},
                                   {k: v[:n] for k, v in native.items()})
        if not diff:
            fail(f"agreement: the planted fault '{name}' was not detected")
        planted[name] = {"field": diff[0], "period": diff[1], "size": diff[2]}
    out["planted"] = planted
    out["peak_coriolis_nm"] = float(np.abs(rec["coriolis"]).max())  # what omitting it removes
    return out


class Recorded(franky_offline.MuJoCo):
    """The closed-loop plant, recording the joint positions after every period."""

    def __init__(self, *a):
        super().__init__(*a)
        self.qpos = []

    def end(self, tau):
        super().end(tau)
        self.qpos.append(self.d.qpos[self.qadr].copy())


def plant():
    model = mujoco.MjModel.from_xml_path(str(ex.mj_franka.models.path("panda")))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    for f in ("finger1", "finger2"):  # the hand closed, as the native controller commands it
        data.ctrl[model.actuator(f).id] = -60.0
    return Recorded(model, data)


def closed(rec, periods):
    p = plant()
    robot = franky_offline.Robot(p)
    s = ex.session()
    run = franky_io.FrankyRun(robot, s, franky=franky_offline)
    if run.run() != hardware.Status.FINISHED:
        fail(f"closed: the frontend ended {s.status.name}: {s.refusal}")
    cycles = run.cycles()
    running = int(cycles["running"].sum())
    if running != periods:
        fail(f"closed: {running} session periods, expected {periods}")
    applied, qpos = np.array(robot.applied), np.array(p.qpos)

    # The reference: each torque applied one period after its state, through franky's
    # non-binding rate limiter against the previous period's torque; to one period past the
    # session's last command.
    ref, s1 = plant(), ex.session()
    s1.start(ref.peek()["q"])
    pending, last, d_applied = np.zeros(7), np.zeros(7), []
    for n in range(periods + 1):
        o = ref.begin()
        if n < periods:
            _, tau, _ = s1.step(o["q"], o["dq"], o["coriolis"], time=o["time"],
                                period_steps=0 if n == 0 else 1)
        last = franky_offline.saturate(pending, last, franky_io.FRANKY_MAX_DELTA_TAU)
        ref.end(last)
        d_applied.append(last)
        if n < periods:
            pending = tau
    d_applied, d_qpos = np.array(d_applied), np.array(ref.qpos)
    m = periods + 1
    for what, a, b in (("applied torque", applied[:m], d_applied),
                       ("joint positions", qpos[:m], d_qpos)):
        if a.tobytes() != b.tobytes():
            first = int(np.flatnonzero((a != b).any(axis=1))[0])
            fail(f"closed: the {what} differ from the one-period-delay rollout at period {first}")

    # The same rollout without the delay, and the native servo path.
    z, s0 = plant(), ex.session()
    s0.start(z.peek()["q"])
    z_applied = []
    for n in range(periods):
        o = z.begin()
        _, tau, _ = s0.step(o["q"], o["dq"], o["coriolis"], time=o["time"],
                            period_steps=0 if n == 0 else 1)
        z.end(tau)
        z_applied.append(tau)
    z_qpos = np.array(z.qpos)
    native_q = rec["q"][1:periods]  # native q before period k+1 = after period k
    rate = np.abs(np.diff(applied[:m], axis=0)).max() / franky_offline.PERIOD
    return {
        "periods": periods,
        "delayed_rollout": "bitwise (applied torque and joint positions, every period)",
        "franky_limiter_change_nm": float(np.abs(applied[1:m] - cycles["published"][:m - 1])
                                          .max()),
        "stop_motion_enqueued_after_end_periods": int(
            [c for c in robot.calls if c[0] == "move"][1][1]["period"] - periods),
        "delay_cost_vs_no_delay": {
            "max_joint_error_rad": float(np.abs(qpos[:periods] - z_qpos).max()),
            "max_torque_difference_nm": float(np.abs(applied[1:m] - np.array(z_applied)).max()),
        },
        "no_delay_vs_native_servo_max_joint_error_rad": float(
            np.abs(z_qpos[:periods - 1] - native_q).max()),
        "peak_torque_rate_fraction_of_libfranka_limit": float(rate / TORQUE_RATE_LIMIT),
    }


def attribution(cycles):
    """Which observation's command drove each period: callback c's published torque, through
    franky's rate limiter, is applied in period c + 1."""
    applied, published = cycles["applied"], cycles["published"]
    if np.any(applied[0] != 0):
        fail("attribution: the first period applied a torque before any was published")
    want = franky_offline.saturate(published[:-1], applied[:-1], franky_io.FRANKY_MAX_DELTA_TAU)
    if applied[1:].tobytes() != want.tobytes():
        c = int(np.flatnonzero((applied[1:] != want).any(axis=1))[0]) + 1
        fail(f"attribution: callback {c} applied a torque other than callback {c - 1}'s")
    return {"callbacks": len(applied),
            "rule": "applied[c] = tau_J_d + clamp(published[c - 1] - tau_J_d, +-1e6), "
                    "tau_J_d = applied[c - 1]; applied[0] = 0",
            "max_applied_minus_published_nm": float(np.abs(applied[1:] - published[:-1]).max()),
            "first_rows": [{"callback": c, "observation": c, "published_applies_at": c + 1}
                           for c in range(3)]}


def end_cases(rec, periods):
    obs = {k: rec[k] for k in ("q", "dq", "coriolis")}
    out = {}

    def go(events=None, s=None, robot=None):
        s = ex.session() if s is None else s
        robot = robot or franky_offline.Robot(franky_offline.Replay(obs), events=events)
        run = franky_io.FrankyRun(robot, s, franky=franky_offline)
        status = run.run()
        return s, run, robot, status, s.drain()

    # finish, with the order of robot commands
    s, run, robot, status, trace = go()
    names = [c[0] for c in robot.calls]
    moves = [c[1] for c in robot.calls if c[0] == "move"]
    cb = [c[1]["thresholds"] for c in robot.calls if c[0] == "set_collision_behavior"]
    cfg = ex.config()
    if status != hardware.Status.FINISHED or len(trace["step"]) != periods \
            or not trace["flags"][-1] & hardware.LAST:
        fail(f"end: finish gave {status.name} after {len(trace['step'])} periods")
    if names[:3] != ["state", "set_collision_behavior", "move"] or len(moves) != 2:
        fail(f"end: robot commands {names}")
    want = [cfg.joint_reflex_nm, cfg.joint_reflex_nm, cfg.cartesian_reflex, cfg.cartesian_reflex]
    if len(cb[0]) != 4 or any(list(a) != list(b) for a, b in zip(cb[0], want)):
        fail("end: the collision behavior is not the session's reflex thresholds")
    if moves[0]["motion"] != "SimpleTorqueMotion" or not moves[0]["limit_rate"] \
            or moves[0]["cutoff_frequency"] != franky_io.CUTOFF_FREQUENCY \
            or moves[1]["motion"] != "TorqueStopMotion" or moves[1]["period"] < periods:
        fail(f"end: moves {moves}")
    out["finish"] = {"status": status.name, "periods": len(trace["step"]),
                     "robot_commands": names[:3] + ["move (TorqueStopMotion)"],
                     "move": {k: moves[0][k] for k in ("limit_rate", "cutoff_frequency")},
                     "stop_motion_at_period": moves[1]["period"]}
    out["attribution"] = attribution(run.cycles())

    # stop() from another thread before period 1000: the session ends at that period
    s = ex.session()
    _, _, _, status, trace = go(events={1000: lambda r: s.stop()}, s=s)
    if status != hardware.Status.STOPPED or len(trace["step"]) != 1001 \
            or not trace["flags"][-1] & hardware.LAST:
        fail(f"end: stop gave {status.name} after {len(trace['step'])} periods")
    out["stop"] = {"status": status.name, "stop_before_period": 1000,
                   "periods": len(trace["step"])}

    for name, event, want in (("reflex", franky_offline.reflex(), hardware.Status.REFLEX),
                              ("fault", franky_offline.fault(), hardware.Status.FAULT),
                              ("signal timeout", franky_offline.fault(
                                  "no torque", franky_offline.TorqueSignalTimeoutException),
                               hardware.Status.FAULT)):
        s, _, _, status, trace = go(events={1500: event})
        if status != want or len(trace["step"]) != 1500 or not s.refusal:
            fail(f"end: {name} gave {status.name} after {len(trace['step'])} periods")
        out[name] = {"status": status.name, "at_period": 1500, "periods": len(trace["step"]),
                     "reason": s.refusal}

    bad = hardware.Session(ex.config())
    t = ex.targets().copy()
    t[0, 2] += 0.1
    bad.submit(t)
    s, _, robot, status, trace = go(s=bad)
    if status != hardware.Status.REFUSED or [c[0] for c in robot.calls] != ["state"]:
        fail(f"end: a misaligned start gave {status.name}, robot commands {robot.calls}")
    out["refused"] = {"status": status.name, "robot_commands": ["state"], "reason": s.refusal}

    class Unreachable(franky_offline.Robot):
        @property
        def state(self):
            self.calls.append(("state", {}))
            raise franky_offline.NetworkException("Connection timeout")

    unreachable = Unreachable(franky_offline.Replay(obs))
    s, _, robot, status, trace = go(robot=unreachable)
    if status != hardware.Status.FAULT or [c[0] for c in robot.calls] != ["state"]:
        fail(f"end: an error reading the joints gave {status.name}, commands {robot.calls}")
    out["joints_error"] = {"status": status.name, "robot_commands": ["state"],
                           "reason": s.refusal}
    return out


def franky_api():
    try:
        import franky
    except ImportError:
        return {"checked": False, "why": "franky is not installed"}
    from importlib.metadata import version
    run = franky_io.FrankyRun(None, ex.session(), franky=franky)
    m, stop = run.torque_motion(), run.stop_motion()
    p = m.params
    got = {"compensate_coriolis": p.compensate_coriolis,
           "max_delta_tau": p.safety.max_delta_tau, "signal_timeout": p.signal_timeout,
           "joint_limits": p.safety.lower_joint_limits is None,
           "friction": float(np.abs(p.friction.coulomb).max() + np.abs(p.friction.viscous).max()),
           "initial_torque": float(np.abs(p.initial_torque).max())}
    want = {"compensate_coriolis": False, "max_delta_tau": franky_io.FRANKY_MAX_DELTA_TAU,
            "signal_timeout": franky_io.SIGNAL_TIMEOUT, "joint_limits": True, "friction": 0.0,
            "initial_torque": 0.0}
    if got != want:
        fail(f"franky: SimpleTorqueMotion settings {got}, expected {want}")
    m.set_torque(np.arange(7.0))
    if list(m.get_torque()) != list(np.arange(7.0)):
        fail("franky: set_torque did not publish the torque")
    return {"checked": True, "franky_control": version("franky-control"),
            "simple_torque_motion": got, "torque_stop_motion": type(stop).__name__}


def main():
    report_path = Path(sys.argv[1])
    rec = ex.native()
    periods = (ex.TICKS + ex.HOLD) * ex.config().steps_per_tick + 1
    report = {"sequence": {"ticks": ex.TICKS, "hold_ticks": ex.HOLD, "periods": periods}}
    report["agreement"] = agreement(rec, periods)
    print(f"agreement: {periods - 1} periods; franky frontend = libfranka session path bitwise; "
          f"both = native (q_ref bitwise, tau within "
          f"{report['agreement']['franky']['tau_max_error']:.1e} N*m); planted faults detected: "
          + ", ".join(f"{k} ({v['field']}, period {v['period']})"
                      for k, v in report["agreement"]["planted"].items()))
    report["closed"] = closed(rec, periods)
    c = report["closed"]
    print(f"closed: frontend on the external-torque path = one-period-delay rollout bitwise over "
          f"{periods + 1} periods; delay cost {c['delay_cost_vs_no_delay']['max_joint_error_rad']:.2e}"
          f" rad, {c['delay_cost_vs_no_delay']['max_torque_difference_nm']:.3f} N*m; peak torque "
          f"rate {c['peak_torque_rate_fraction_of_libfranka_limit']:.3f} of libfranka's limit")
    report["end"] = end_cases(rec, periods)
    print("end: " + ", ".join(f"{k} {v['status']}" for k, v in report["end"].items()
                              if isinstance(v, dict) and "status" in v)
          + f"; attribution over {report['end']['attribution']['callbacks']} callbacks")
    report["franky"] = franky_api()
    print(f"franky: {report['franky']}")

    t0, n = time.perf_counter(), 0
    for _ in range(3):
        _, run, _, _ = ex.offline(rec)
        n += len(run.cycles()["time"])
    print(f"callback cost (offline, this host, not a live measurement): "
          f"{(time.perf_counter() - t0) / n * 1e6:.1f} us per period including the stand-in")

    report_path.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n")
    print(f"PASS; report {report_path}")


if __name__ == "__main__":
    main()
