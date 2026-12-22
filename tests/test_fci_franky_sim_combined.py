"""Motion generators with an external torque served through franky-sim to unchanged libfranka
clients (#97, the protocol's C7): libfranka 0.9.2 to the Panda (robot protocol v5) and 0.21.3 to
the FR3 (v10).

    python tests/test_fci_franky_sim_combined.py <report.json> --robot panda|fr3 <client>
    python tests/test_fci_franky_sim_combined.py <report.json> --robot panda|fr3 <client> --basis

<client> is tests/fci_combined_client.cpp built against the robot's libfranka: for the Panda by
tests/build_fci_libfranka092_client.sh (franky-control 2.1.0+libfranka.0.9.2's library), for the
FR3 by tests/fr3_hardware/CMakeLists.txt (the pinned libfranka 0.21.3 .deb). Needs Linux x86-64
and franky-sim (tests/requirements-fci-franky-sim*.txt). The robot is served in this process
(mj_franka.fci_franky_sim, loopback, lockstep, realtime off); the client runs in a subprocess,
calling robot.control(torque_callback, motion_callback) with libfranka's defaults and
libfranka's joint impedance example law on q_d. Its Moves: a joint position motion that the
generator finishes, a Cartesian pose motion that the law finishes, a Cartesian velocity motion
that the generator finishes, a joint velocity motion that the law finishes, then torque control
alone. Under v5 (the Panda), torque control alone is an external controller with a joint velocity
generator whose zeros libfranka filters and rate-limits against the state's dq_d and ddq_d, so the
joint velocity Move is not served: the server refuses its first velocity that no torque control
could send and aborts the Move (docs/fci.md).

Declared on #97 before the first run:
  moves     every Move completes, with no cycle lost and no reflex; libfranka's callback counts
            are its order's: 0.9.2 calls the generator, then the law (a generator finish skips
            the law), 0.21.3 the law, then the generator (a law finish skips the generator);
            the server steps each Move once per command, the finishing one included
  served    each Move is one combined segment of its generator
  replay    mj_franka.fci.replay(log) repeats the served run natively, bitwise
  native    a native Motion or CartesianMotion with an external torque, its filters off and a
            law that passes the received torque through, fed each segment's received generator
            commands and torques from the segment's start, gives the served arm bitwise: q, dq,
            the applied and published torques, and the desired joints and their velocities
  repeat    the report is the same, byte for byte, on a second run on the same host

Declared on #97 before its first run, after review (the Panda's joint velocity Move, and torque
control alone, on both arms). A first version refused any nonzero velocity; it also refused
libfranka's and franky's torque control and was withdrawn (#97). Declared again for the check that
replaced it:
  unserved  Panda: the joint velocity Move throws "libfranka: Move command aborted: invalid input
            provided!" (kInputErrorAborted). The server serves its commands as torque control
            until the first whose velocity no torque control could send from the state it
            answers, and refuses that one before applying it, before the velocity pulse's peak
            (period 500): that period steps the reflex hold, as a refused generator command does,
            and the refusal names the reason. Each callback ran once per command sent (served
            steps + 1). One input abort, no reflex abort; automaticErrorRecovery() succeeds. FR3:
            the Move completes as a combined segment, as the other Moves do.
  torque    torque control alone completes on both arms, after the Panda's recovery: one torque
            segment of 1000 steps, 1000 law callbacks, replayed bitwise. On the Panda it is
            served as before this change: the existing libfranka 0.9.2 and franky torque reports
            stay byte-identical to main's (the C8 gate, contact-panda and idle-panda included).

With --basis (#134, declared on #134 before its first run): the rate check's first-period basis.
The server holds the arm between Moves (idle="hold", paced to the wall clock), with a steady
15 N force down on the hand (xfrc_applied), so the hold's torque, published as tau_J_d, is
nonzero. The client (basis mode) runs one combined joint position Move holding the first state's
q_d for 500 periods with the law, its limiter on and the 100 Hz filter: its limiter starts from
that tau_J_d. (Amended on #134: declared as libfranka's defaults, which are those on 0.9.2, but
0.21.3's default is the limiter off, so the client sets them explicitly.)
  hold      the first state's tau_J_d exceeds 2 N m on some joint; the Move's combined segment
            starts its check from it, as the client read it (bitwise)
  accepted  the Move completes: no refusal, no reflex abort, no cycle lost; replay bitwise
  planted   the same with the server passing no basis (the check from zero, main's behaviour
            before #134): the Move is refused at its first command with
            controller_torque_discontinuity ("motion aborted by reflex")
The report records outcomes and booleans only (the hold's length follows the wall clock).

Writes the report (outcomes, counts, SHA-256 of each served segment) and exits 1 on any failure.
"""

import argparse
import hashlib
import json
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import mujoco
import numpy as np

import mj_franka
from mj_franka import fci, hardware
from mj_franka import fci_franky_sim as fs

HOST = "127.0.0.1"
# The combined Moves: name, generator, which finishes, periods.
MOVES = {"panda": [("position", fci.POSITION, "generator", 2000),
                   ("cartesian_pose", fci.CARTESIAN_POSE, "law", 2000),
                   ("cartesian_velocity", fci.CARTESIAN_VELOCITY, "generator", 1500)],
         "fr3": [("position", fci.POSITION, "generator", 2000),
                 ("cartesian_pose", fci.CARTESIAN_POSE, "law", 2000),
                 ("cartesian_velocity", fci.CARTESIAN_VELOCITY, "generator", 1500),
                 ("velocity", fci.VELOCITY, "law", 1500)]}
NAMES = ["position", "cartesian_pose", "cartesian_velocity", "velocity", "torque"]
TORQUE_STEPS = 1000
INPUT_ERROR = "libfranka: Move command aborted: invalid input provided!"
failures = []


def check(ok, what):
    print(("ok    " if ok else "FAIL  ") + what, flush=True)
    if not ok:
        failures.append(what)
    return ok


def digest(*arrays):
    h = hashlib.sha256()
    for a in arrays:
        h.update(np.ascontiguousarray(a, dtype=np.float64).tobytes())
    return h.hexdigest()


def native(segment, arm):
    """The segment's received streams through a native motion with an external torque, filters
    off, from the segment's start: its trace."""
    panda = segment["panda"]
    model = panda.model
    data = mujoco.MjData(model)
    mujoco.mj_setState(model, data, segment["start"], mujoco.mjtState.mjSTATE_INTEGRATION)
    mujoco.mj_forward(model, data)
    generator = segment["generator"]
    commands = segment["generator_commands"]
    taus = np.ascontiguousarray(np.array(segment["rows"]["command"])[:, :7])
    law = hardware.JointImpedanceLaw(stiffness=np.zeros(7), damping=np.zeros(7))  # tau = target
    if generator in (fci.POSITION, fci.VELOCITY):
        c = mj_franka.MotionConfig(mj_franka.MotionType.JOINT_POSITION if generator == fci.POSITION
                                   else mj_franka.MotionType.JOINT_VELOCITY)
    else:
        c = mj_franka.CartesianConfig(mj_franka.CartesianType.POSE
                                      if generator == fci.CARTESIAN_POSE
                                      else mj_franka.CartesianType.VELOCITY)
        c.NE_T_EE = np.ascontiguousarray(segment["ne_t_ee"])
    c.limit_rate, c.cutoff_frequency = False, 1000.0
    c.external_torque, c.add_coriolis = True, False
    c.torque = mj_franka.TorqueConfig(False, 1000.0)
    none = mj_franka.MotionFinish.NONE
    if generator in (fci.POSITION, fci.VELOCITY):
        m = mj_franka.Motion(panda, c, law)
        m.start(data)
        return m.run(data, np.ascontiguousarray([x[0] for x in commands]), none, taus)
    m = mj_franka.CartesianMotion(panda, c, law)
    m.start(data)
    cmd = (np.array([x[0].reshape(4, 4, order="F") for x in commands])
           if generator == fci.CARTESIAN_POSE else np.array([x[0] for x in commands]))
    elbows = (None if all(x[1] is None for x in commands)
              else np.array([x[1] for x in commands]))
    return m.run(data, np.ascontiguousarray(cmd), elbows, none, taus)


IDLE_SETTLE = 2000  # idle hold periods before the --basis client connects


def basis_run(robot, client, planted):
    """One --basis run; planted: the shim passes no basis. Returns the client's Moves and the
    server."""
    server = fs.Server(robot, HOST, idle="hold")
    server.arm.data.xfrc_applied[server.arm.model.body("hand").id] = [0, 0, -15.0, 0, 0, 0]
    original = fci.Arm.combined
    if planted:
        fci.Arm.combined = lambda self, g, c, e, t, tau_J_d=None: original(self, g, c, e, t)
    stop = threading.Event()
    thread = threading.Thread(target=server.serve, kwargs={"realtime": True, "stop": stop})
    thread.start()
    try:
        # The hold settles under the force before the client connects (about 2 s of idle
        # periods; a client connecting at once would read the hold's first few periods).
        deadline = time.monotonic() + 60
        while server.counts["idle"] < IDLE_SETTLE and time.monotonic() < deadline:
            time.sleep(0.01)
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "client.json"
            proc = subprocess.run([client, HOST, str(out), robot, "basis"], capture_output=True,
                                  text=True, timeout=600)
            got = json.loads(out.read_text()) if out.exists() else {"moves": []}
    finally:
        stop.set()
        thread.join()
        server.close()
        fci.Arm.combined = original
    if proc.returncode:
        print(proc.stdout[-2000:], proc.stderr[-2000:])
    return got["moves"], server, proc.returncode


def basis_main(args):
    robot = args.robot
    report = {"robot": robot, "mj_franka": mj_franka.__version__, "mujoco": mujoco.__version__,
              "basis": {}}
    for planted in (False, True):
        name = "planted" if planted else "accepted"
        moves, server, rc = basis_run(robot, args.client, planted)
        move = moves[0] if moves else {"outcome": "missing", "tau_J_d0": [0.0] * 7}
        h = np.array(move.get("tau_J_d0", [0.0] * 7))
        segments = [s for s in server.arm.log["segments"] if s["kind"] == fci.COMBINED]
        seg = segments[0] if segments else {}
        refused = seg.get("refused", {})
        equal, where = fci.replay(server.arm.log, server.arm.model)
        big = bool(np.abs(h).max() > 2.0)
        same = bool(seg and np.array_equal(seg.get("tau_J_d0"), h))
        check(rc == 0 and big, f"{robot} {name} hold: tau_J_d at the Move's start "
              f"{np.round(h, 3).tolist()}, above 2 N m on some joint: {big}")
        if planted:
            ok = ("motion aborted by reflex" in move["outcome"]
                  and refused.get("error") == "controller_torque_discontinuity"
                  and refused.get("period") == seg.get("start_period")
                  and len(seg["rows"]["q"]) == 0)
            check(ok, f"{robot} planted (no basis): {move['outcome'][:120]!r}; refused "
                  f"{refused.get('error')} at the segment's period "
                  f"{None if not seg else refused.get('period', -1) - seg['start_period']}")
        else:
            ok = (move["outcome"] == "completed" and not refused and same
                  and server.counts["reflex_aborts"] == 0 and server.counts["lost"] == 0
                  and len(seg.get("rows", {"q": []})["q"]) == 500)
            check(ok, f"{robot} accepted: {move['outcome'][:120]!r}; refused {refused or None}; "
                  f"basis as the client read it: {same}; counts {server.counts}")
        check(equal, f"{robot} {name} replay: {'bitwise' if equal else where}")
        report["basis"][name] = {"outcome": move["outcome"].split("\n")[0],
                                 "hold_above_2Nm": big, "basis_as_read": same,
                                 "refused": refused.get("error"), "as_declared": bool(ok),
                                 "replay": bool(equal)}
    report["failures"] = failures
    Path(args.report).write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"{len(failures)} failure(s); report: {args.report}")
    sys.exit(1 if failures else 0)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("report")
    ap.add_argument("client")
    ap.add_argument("--robot", choices=sorted(MOVES), required=True)
    ap.add_argument("--basis", action="store_true")
    args = ap.parse_args()
    if args.basis:
        return basis_main(args)
    robot = args.robot
    server = fs.Server(robot, HOST)
    stop = threading.Event()
    thread = threading.Thread(target=server.serve, kwargs={"realtime": False, "stop": stop})
    thread.start()
    try:
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "client.json"
            proc = subprocess.run([args.client, HOST, str(out), robot], capture_output=True,
                                  text=True, timeout=900)
            got = json.loads(out.read_text()) if out.exists() else {"moves": []}
    finally:
        stop.set()
        thread.join()
        server.close()
    if proc.returncode:
        print(proc.stdout[-2000:], proc.stderr[-2000:])

    report = {"robot": robot, "mj_franka": mj_franka.__version__, "mujoco": mujoco.__version__,
              "moves": {}}
    moves = got["moves"]
    by_name = {m["name"]: m for m in moves}
    combined = [x[0] for x in MOVES[robot]]
    check(proc.returncode == 0 and [m["name"] for m in moves] == NAMES
          and all(by_name[n]["outcome"] == "completed" for n in combined + ["torque"]),
          f"{robot} moves: exit {proc.returncode}; "
          f"{[(m['name'], m['outcome'][:80]) for m in moves]}")
    inputs = server.counts.get("input_aborts", 0)
    check(server.counts["lost"] == 0 and server.counts["reflex_aborts"] == 0
          and inputs == (1 if robot == "panda" else 0),
          f"{robot} lockstep: {server.counts['lost']} cycles lost, "
          f"{server.counts['reflex_aborts']} reflex aborts, {inputs} input aborts")
    equal, where = fci.replay(server.arm.log, server.arm.model)
    check(equal, f"{robot} replay: {'bitwise' if equal else where}")
    segments = [s for s in server.arm.log["segments"] if s["kind"] == fci.COMBINED]
    for (name, generator, finish, n), move, segment in zip(MOVES[robot], moves, segments):
        # libfranka's order: 0.9.2 generator first, 0.21.3 law first; a finish skips the other.
        law_first = robot == "fr3"
        want_motion = n - 1 if law_first and finish == "law" else n
        want_control = n - 1 if not law_first and finish == "generator" else n
        rows = {k: np.array(v) for k, v in segment["rows"].items()}
        steps = len(rows["q"])
        check(segment["generator"] == generator and steps == n
              and (move["motion_calls"], move["control_calls"]) == (want_motion, want_control),
              f"{robot} {name} ({finish} finish): a combined {segment['generator']} segment of "
              f"{steps} steps (want {n}); callbacks motion {move['motion_calls']}, control "
              f"{move['control_calls']} (libfranka's order: {want_motion}, {want_control})")
        t = native(segment, server.arm)
        q_d = np.array([x[2] for x in segment["generator_commands"]])
        dq_d = np.array([x[3] for x in segment["generator_commands"]])
        same = {"q": np.array_equal(t["q"], rows["q"]), "dq": np.array_equal(t["dq"], rows["dq"]),
                "applied": np.array_equal(t["tau"], rows["applied"]),
                "published": np.array_equal(t["tau_published"], rows["published"]),
                "q_d": np.array_equal(t["q_d"], q_d), "dq_d": np.array_equal(t["dq_d"], dq_d)}
        check(all(same.values()) and len(t["q"]) == steps,
              f"{robot} {name}: the native combined motion fed the received streams "
              f"{'equals the served arm bitwise' if all(same.values()) else same} "
              f"({len(t['q'])} periods)")
        report["moves"][name] = {"outcome": move["outcome"], "motion_calls": move["motion_calls"],
                                 "control_calls": move["control_calls"], "steps": steps,
                                 "sha256": digest(rows["q"], rows["dq"], rows["applied"], q_d)}
    check(len(segments) == len(MOVES[robot]),
          f"{robot} served: {len(segments)} combined segments for {len(MOVES[robot])} Moves")
    torques = [s for s in server.arm.log["segments"] if s["kind"] == fci.TORQUE]
    if robot == "panda" and check(len(torques) == 2 and "velocity" in by_name,
                                  f"panda: {len(torques)} torque segments (want 2: the joint "
                                  f"velocity Move's, then torque control's)"):
        # The joint velocity Move under v5: served as torque control until its first nonzero
        # velocity, which is refused before it is applied.
        move, segment = by_name["velocity"], torques.pop(0)
        refused = segment.get("refused", {})
        steps = len(segment["rows"]["q"])
        after = next((s for s in server.arm.log["segments"]
                      if s["start_period"] == segment["start_period"] + steps), None)
        check(move["outcome"] == INPUT_ERROR and move["recovery"] == "recovered"
              and move["motion_calls"] == move["control_calls"] == steps + 1,
              f"panda velocity: {move['outcome']!r}, callbacks motion {move['motion_calls']}, "
              f"control {move['control_calls']} (want {steps + 1} each); recovery "
              f"{move['recovery']!r}")
        check(1 <= steps < 500 and refused.get("error") == fs.UNSERVED_V5_VELOCITY
              and refused.get("period") == segment["start_period"] + steps
              and np.any(np.asarray(refused.get("command", np.zeros(7))) != 0)
              and after is not None and after["kind"] == fci.REFLEX
              and len(after["rows"]["q"]) >= 1,
              f"panda velocity: {steps} period(s) served as torque control (want 1 to 499), then "
              f"refused at period {refused.get('period')}, before applying it: the reflex hold "
              f"steps that period; reason {refused.get('error')!r}")
        report["moves"]["velocity"] = {"outcome": move["outcome"],
                                       "motion_calls": move["motion_calls"],
                                       "control_calls": move["control_calls"],
                                       "recovery": move["recovery"], "served_steps": steps,
                                       "refused_period": refused.get("period"),
                                       "refused_dq_c": [float(v) for v in
                                                        refused.get("command", [])]}
    move = by_name.get("torque", {"outcome": "missing", "motion_calls": -1, "control_calls": -1})
    segment = torques[-1] if torques else {"rows": {"q": []}}
    steps = len(segment["rows"]["q"])
    check(move["outcome"] == "completed" and move["control_calls"] == TORQUE_STEPS
          and move["motion_calls"] == 0 and len(torques) == 1 and steps == TORQUE_STEPS,
          f"{robot} torque: {move['outcome']!r}, {move['control_calls']} law callbacks, one "
          f"torque segment of {steps} steps (want {TORQUE_STEPS}); replayed with the rest")
    if steps:
        rows = {k: np.array(v) for k, v in segment["rows"].items()}
        report["moves"]["torque"] = {"outcome": move["outcome"],
                                     "control_calls": move["control_calls"], "steps": steps,
                                     "sha256": digest(rows["q"], rows["dq"], rows["applied"])}
    report["failures"] = failures
    Path(args.report).write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"{len(failures)} failure(s); report: {args.report}")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
