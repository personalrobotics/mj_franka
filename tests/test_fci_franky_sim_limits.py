"""The motion generator checks through franky-sim, to an unchanged pylibfranka client (#79).

    python tests/test_fci_franky_sim_limits.py <report.json> [--robot panda <client>]
    python tests/test_fci_franky_sim_limits.py <report.json> --torque-rate [--robot panda <client>]

Needs Linux x86-64 and tests/requirements-fci-franky-sim.txt. Each case serves a fresh FR3 (the
packaged model at home, or at a keyframe "near", joint 7 20 mrad short of its upper limit)
in-process on loopback. tests/fci_limits_libfranka_client.py (pylibfranka 0.21.3, imports
nothing from mj_franka) runs one Move of the case's commands, built here from the FR3's
profile limits as tests/test_fci_checks.py builds them; "beyond" crosses a limit by 1%,
"inside" stays 1% short of it and returns to rest.

Cases:
  position        joint 7 from "near" to 2 mrad past / short of its limit, a cosine approach
  velocity        joint 1, an S-curve to 1.01 / 0.99 x max_velocity, held, and back to rest
  jerk            joint 1, an acceleration step of 1.01 / 0.99 x max_jerk x DT, held 4
                  periods, then the same back down (inside ends at rest)
  jerk velocity   the beyond jerk case through the joint velocity generator
  finish          joint 1 at a steady 1.01 / 0.99 x max_jerk x DT^2, then the finishing command
  cartesian       an S-curve rotation about the end effector's z to 1.01 / 0.99 x the
                  rotational velocity limit, held, and back to rest (Cartesian velocity)
  cartesian jerk  an angular acceleration step of 1.01 x the rotational jerk limit x DT
  cartesian limit from "near", a rotation taking joint 7 2 mrad past its limit
  cartesian finish a rotation at a steady 1.01 x the rotational jerk limit x DT^2, then finish

With --robot panda (#24): the same cases on the Panda, built from its limits, served at robot
protocol v5, and run by <client>, tests/fci_libfranka092_client.cpp's limits mode (libfranka
0.9.2, the same commands and report); needs tests/requirements-fci-franky-sim-panda.txt. The
same checks.

Declared before the first run. For each beyond case:
  refused    the Move raises libfranka's ControlException: "Motion finished commanded, but the
             robot is still moving!" for a finish, "motion aborted by reflex" otherwise; the
             client then reads robot mode Reflex and last_motion_errors = [the error], exactly
             (the bit libfranka's Errors names); the Arm's _error names the same
  recovered  after automaticErrorRecovery the mode is Idle with no current errors, and the
             next valid Move (a 100-period hold) completes, mode Idle
For each inside case:
  completed  the Move completes, no error bit is set, mode Idle
For every case:
  replay     mj_franka.fci.replay(log) is bitwise
  counts     no cycle lost; one reflex abort for a beyond case, none for an inside case

With --torque-rate (#134, declared on #134 before its first run): the robot's torque rate check
(controller_torque_discontinuity) instead, in torque control alone from home, joint 1's torque
per period, the others zero. On the FR3 pylibfranka's torque control sends each torque as
given (it has no limiter); "limited" shapes it first with libfranka 0.21.3's arithmetic
(tests/fci_franky_sim_client.py's shape) against the state's tau_J_d. On the Panda the libfranka
0.9.2 client runs robot.control(torque callback, limit_rate, no filter).
  torque step beyond   100 periods of 0, then 1.01 N m: refused at its first period as a beyond
                       case is (the same checks), and never applied: the torque segment holds
                       those 100 periods, the refusal is logged at the next with the 1.01 N m
                       command, and that period steps the reflex hold
  torque step inside   100 of 0, 50 of 0.99 N m, 50 of 0 (the last the finish): completed
  torque step limited  100 of 0, then 5 N m for 200 periods, the limiter on: completed
Each with replay and counts as above; a separate report.

Writes the report (deterministic: outcomes and errors) and exits 1 on any failure.
"""

import json
import subprocess
import sys
import tempfile
import threading
from pathlib import Path

import numpy as np

import mj_franka
from mj_franka import fci
from mj_franka import fci_franky_sim as fs

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from test_fci_checks import DT, model_near, s_curve  # noqa: E402

HOST = "127.0.0.1"
# The rotational velocity, acceleration and jerk limits (src/generator_checks.hpp; docs/fr3.md)
ROTATION = {"fr3": (2.5, 17.0, 8500.0), "panda": (2.5, 25.0, 12500.0)}
failures = []


def check(ok, what):
    print(("ok    " if ok else "FAIL  ") + what)
    if not ok:
        failures.append(what)
    return ok


def cases(robot):
    cfg = mj_franka.models.config(robot)
    ROT_VEL, rot_acc, ROT_JERK = ROTATION[robot]
    vmax, amax, jmax = cfg.max_velocity[0], cfg.max_acceleration[0], cfg.max_jerk[0]
    near, hi7 = model_near(robot, 6)
    q7 = near.key("near").qpos[6]
    out = []
    for f, side in ((1.01, "beyond"), (0.99, "inside")):
        n = 1000
        shape = (1 - np.cos(np.pi * np.arange(1, n + 1) / n)) / 2
        target = hi7 + (0.002 if side == "beyond" else -0.002)
        out.append(("position", side, near, "near", "position", 6,
                    (target - q7) * shape, "joint_motion_generator_position_limits_violation"))
        v = s_curve(f * vmax, 0.5 * amax, 0.5 * jmax)
        v = np.concatenate([v, np.full(5, v[-1]), v[::-1]])
        out.append(("velocity", side, None, "home", "position", 0, np.cumsum(v) * DT,
                    "joint_motion_generator_velocity_limits_violation"))
        a = f * jmax * DT
        acc = [a] * 4 + [0.0] + [-a] * 4 + [0.0]
        offsets = np.cumsum(np.cumsum(acc) * DT) * DT
        out.append(("jerk", side, None, "home", "position", 0, offsets,
                    "joint_motion_generator_acceleration_discontinuity"))
        v = s_curve(f * jmax * DT * DT, 0.01, 0.1)
        v = np.concatenate([v, np.full(10, v[-1])])
        out.append(("finish", side, None, "home", "position", 0, np.cumsum(v) * DT,
                    "joint_motion_generator_acceleration_discontinuity"))
        w = s_curve(f * ROT_VEL, 0.5 * min(rot_acc, amax), 0.5 * min(ROT_JERK, jmax))
        w = np.concatenate([w, np.full(5, w[-1]), w[::-1]])
        out.append(("cartesian", side, None, "home", "twist", 0, w,
                    "cartesian_motion_generator_velocity_limits_violation"))
    a = 1.01 * jmax * DT
    out.append(("jerk velocity", "beyond", None, "home", "velocity", 0, np.cumsum([a] * 4) * DT,
                "joint_motion_generator_acceleration_discontinuity"))
    out.append(("cartesian jerk", "beyond", None, "home", "twist", 0,
                np.cumsum([1.01 * ROT_JERK * DT] * 4) * DT,
                "cartesian_motion_generator_acceleration_discontinuity"))
    n = 1000
    shape = (1 - np.cos(np.pi * np.arange(0, n + 1) / n)) / 2
    out.append(("cartesian limit", "beyond", near, "near", "twist", 0,
                np.diff((hi7 + 0.002 - q7) * shape) / DT,
                "cartesian_motion_generator_joint_position_limits_violation"))
    w = s_curve(1.01 * ROT_JERK * DT * DT, 0.01, 0.1)
    out.append(("cartesian finish", "beyond", None, "home", "twist", 0,
                np.concatenate([w, np.full(10, w[-1])]),
                "cartesian_motion_generator_acceleration_discontinuity"))
    return out


def torque_cases():
    """The --torque-rate cases (#134): name, side, model, keyframe, kind, joint, values,
    expected error, limit_rate."""
    error = "controller_torque_discontinuity"
    return [("torque step", "beyond", None, "home", "torque", 0,
             np.concatenate([np.zeros(100), np.full(100, 1.01)]), error, False),
            ("torque step", "inside", None, "home", "torque", 0,
             np.concatenate([np.zeros(100), np.full(50, 0.99), np.zeros(50)]), error, False),
            ("torque step limited", "inside", None, "home", "torque", 0,
             np.concatenate([np.zeros(100), np.full(200, 5.0)]), error, True)]


def run(name, model, keyframe, case, robot="fr3", client=None):
    server = fs.Server(robot, HOST, model=model, keyframe=keyframe)
    stop = threading.Event()
    thread = threading.Thread(target=server.serve, kwargs={"realtime": False, "stop": stop})
    thread.start()
    try:
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "client.json"
            command = ([client, "limits"] if client else
                       [sys.executable, "-I", str(HERE / "fci_limits_libfranka_client.py")])
            proc = subprocess.run([*command, HOST, str(out), json.dumps(case)],
                                  capture_output=True, text=True, timeout=600)
            got = json.loads(out.read_text()) if out.exists() else None
    finally:
        stop.set()
        thread.join()
        server.close()
    if proc.returncode or got is None:
        print(proc.stdout[-1500:], proc.stderr[-1500:])
    check(proc.returncode == 0 and got is not None, f"{name} client: exits 0 and reports")
    return server, got or {}


def main():
    argv = [a for a in sys.argv if a != "--torque-rate"]
    torque_rate = len(argv) != len(sys.argv)
    if len(argv) not in (2, 5) or (len(argv) == 5 and argv[2:4] != ["--robot", "panda"]):
        sys.exit(__doc__)
    robot, client = ("panda", argv[4]) if len(argv) == 5 else ("fr3", None)
    report = {"mj_franka": mj_franka.__version__, "cases": {}}
    if robot != "fr3":
        report["robot"] = robot
    if torque_rate:
        report["torque_rate"] = True
        todo = torque_cases()
    else:
        todo = [(*c, None) for c in cases(robot)]
    for name, side, model, key, kind, joint, values, expected, limit_rate in todo:
        tag = f"{name} {side}"
        case = {"kind": kind, "joint": joint, "values": [float(x) for x in values]}
        if limit_rate is not None:
            case["limit_rate"] = limit_rate
        server, got = run(tag, model, key, case, robot, client)
        outcome = got.get("move", ["missing", 0])[0]
        after = got.get("after_move", {})
        arm_error = server.arm.state()["_error"] if side == "inside" else next(
            (s["refused"]["error"] for s in server.arm.log["segments"] if "refused" in s), None)
        if side == "beyond":
            message = ("Motion finished commanded, but the robot is still moving!"
                       if "finish" in name else "motion aborted by reflex")
            check(message in outcome and after.get("mode") == "Reflex"
                  and after.get("last_motion_errors") == [expected] and arm_error == expected,
                  f"{tag} refused: {outcome[:120]!r}; mode {after.get('mode')}, "
                  f"last_motion_errors {after.get('last_motion_errors')}; Arm {arm_error}")
            rec, nxt = got.get("after_recovery", {}), got.get("after_next", {})
            check(rec.get("mode") == "Idle" and rec.get("current_errors") == []
                  and got.get("next") == "completed" and nxt.get("mode") == "Idle",
                  f"{tag} recovered: {rec}; next Move {got.get('next')}, mode {nxt.get('mode')}")
        else:
            check(outcome == "completed" and after.get("mode") == "Idle"
                  and after.get("last_motion_errors") == [] and arm_error is None,
                  f"{tag} completed: {outcome[:120]!r}; mode {after.get('mode')}, "
                  f"errors {after.get('last_motion_errors')}; Arm {arm_error}")
        if kind == "torque" and side == "beyond":
            # Never applied: the torque segment ran the 100 periods of 0, the refusal is logged
            # at the next with the refused command, and that period stepped the reflex hold.
            segs = server.arm.log["segments"]
            seg = next((s for s in segs if s["kind"] == fci.TORQUE and "refused" in s), None)
            ref = {} if seg is None else seg["refused"]
            steps = 0 if seg is None else len(seg["rows"]["q"])
            after_seg = None if seg is None else next(
                (s for s in segs if s["start_period"] == seg["start_period"] + steps), None)
            want = np.zeros(7)
            want[joint] = values[100]
            check(seg is not None and steps == 100
                  and ref.get("period") == seg["start_period"] + 100
                  and np.array_equal(np.asarray(ref.get("command")), want)
                  and not any(np.array_equal(np.asarray(c)[:7], want)
                              for c in seg["rows"]["command"])
                  and after_seg is not None and after_seg["kind"] == fci.REFLEX
                  and len(after_seg["rows"]["q"]) >= 1,
                  f"{tag} not applied: {steps} torque steps (want 100), refused at period "
                  f"{ref.get('period')} with {ref.get('command')}; then "
                  f"{None if after_seg is None else after_seg['kind']}")
        equal, where = fci.replay(server.arm.log, server.arm.model)
        check(equal, f"{tag} replay: {'bitwise' if equal else where}")
        aborts = server.counts["reflex_aborts"]
        check(server.counts["lost"] == 0 and aborts == (1 if side == "beyond" else 0),
              f"{tag} counts: {server.counts}")
        report["cases"][tag] = {"outcome": outcome.split("\n")[0], "after": after,
                                "arm_error": arm_error, "next": got.get("next")}
    report["failures"] = failures
    Path(sys.argv[1]).write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"{len(failures)} failure(s); report: {sys.argv[1]}")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
