"""Motion generators with an external torque served through franky-sim to unchanged libfranka
clients (#97, the protocol's C7): libfranka 0.9.2 to the Panda (robot protocol v5) and 0.21.3 to
the FR3 (v10).

    python tests/test_fci_franky_sim_combined.py <report.json> --robot panda|fr3 <client>

<client> is tests/fci_combined_client.cpp built against the robot's libfranka: for the Panda by
tests/build_fci_libfranka092_client.sh (franky-control 2.1.0+libfranka.0.9.2's library), for the
FR3 by tests/fr3_hardware/CMakeLists.txt (the pinned libfranka 0.21.3 .deb). Needs Linux x86-64
and franky-sim (tests/requirements-fci-franky-sim*.txt). The robot is served in this process
(mj_franka.fci_franky_sim, loopback, lockstep, realtime off); the client runs in a subprocess,
calling robot.control(torque_callback, motion_callback) with libfranka's defaults and
libfranka's joint impedance example law on q_d. Its Moves: a joint position motion that the
generator finishes, a Cartesian pose motion that the law finishes, a Cartesian velocity motion
that the generator finishes, and on the FR3 a joint velocity motion that the law finishes (on
the Panda that Move is torque control under v5: docs/fci.md).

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

Writes the report (outcomes, counts, SHA-256 of each served segment) and exits 1 on any failure.
"""

import argparse
import hashlib
import json
import subprocess
import sys
import tempfile
import threading
from pathlib import Path

import mujoco
import numpy as np

import mj_franka
from mj_franka import fci, hardware
from mj_franka import fci_franky_sim as fs

HOST = "127.0.0.1"
MOVES = {"panda": [("position", fci.POSITION, "generator", 2000),
                   ("cartesian_pose", fci.CARTESIAN_POSE, "law", 2000),
                   ("cartesian_velocity", fci.CARTESIAN_VELOCITY, "generator", 1500)],
         "fr3": [("position", fci.POSITION, "generator", 2000),
                 ("cartesian_pose", fci.CARTESIAN_POSE, "law", 2000),
                 ("cartesian_velocity", fci.CARTESIAN_VELOCITY, "generator", 1500),
                 ("velocity", fci.VELOCITY, "law", 1500)]}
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


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("report")
    ap.add_argument("client")
    ap.add_argument("--robot", choices=sorted(MOVES), required=True)
    args = ap.parse_args()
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
    check(proc.returncode == 0 and [m["name"] for m in moves] == [x[0] for x in MOVES[robot]]
          and all(m["outcome"] == "completed" for m in moves),
          f"{robot} moves: exit {proc.returncode}; "
          f"{[(m['name'], m['outcome'][:80]) for m in moves]}")
    check(server.counts["lost"] == 0 and server.counts["reflex_aborts"] == 0,
          f"{robot} lockstep: {server.counts['lost']} cycles lost, "
          f"{server.counts['reflex_aborts']} reflex aborts")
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
    report["failures"] = failures
    Path(args.report).write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"{len(failures)} failure(s); report: {args.report}")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
