"""Motion generators under the robot's internal Cartesian impedance controller, served through
franky-sim to unchanged clients (#96): franky 2.1.0 on both arms (the Panda's libfranka 0.9.2,
robot protocol v5; the FR3's 0.21.3, v10), and pylibfranka 0.21.3 on the FR3.

    python tests/test_fci_franky_sim_cartesian_impedance.py <report.json> --robot panda|fr3

Needs Linux x86-64 and tests/requirements-fci-franky-sim.txt (the FR3) or
tests/requirements-fci-franky-sim-panda.txt (the Panda). Each client gets a fresh arm served in
this process (mj_franka.fci_franky_sim, loopback, lockstep, realtime off) and runs in a
subprocess, importing nothing from mj_franka. Each sets K_x = (1000, 1000, 1000, 100, 100, 100)
and EE_T_K (5 cm along the end effector's x, turned 20 degrees about its z) before its Moves:
  franky     tests/fci_cartesian_impedance_franky_client.py, Robot(..., controller_mode=
             CartesianImpedance): a Cartesian pose Move, a joint position Move and a Cartesian
             velocity Move
  pylibfranka  tests/fci_cartesian_impedance_libfranka_client.py (the FR3 only):
             start_cartesian_pose_control and start_joint_position_control, each with
             ControllerMode.CartesianImpedance
libfranka 0.9.2's C++ control(motion_callback, kCartesianImpedance) is what franky's Panda build
runs, so no separate C++ client is added.

Declared on #96 before the first run (comment 7855246773):
  moves     every call completes; no cycle lost, no reflex abort; the robot reports no error
  settings  setCartesianImpedance and setK are accepted (the server records both), and every
            segment under the controller records the K_x and EE_T_K sent, bitwise
  served    each Move is one cartesian_impedance segment of its generator
  native    a native Motion or CartesianMotion under the controller, its filters off, with the
            segment's K_x, EE_T_K and NE_T_EE, from the segment's start, fed the received
            commands, gives the served arm bitwise: q, dq, the applied and published torques,
            q_d and dq_d
  replay    mj_franka.fci.replay(log) bitwise
  repeat    the report is the same, byte for byte, on a second run on the same host
Declared on #131 before its first run:
  K         every segment's control takes the contact and reflex thresholds' wrench at K: its
            Panda's reflex_offset puts K where MuJoCo's link7, the flange (0.107 m along its
            z), F_T_NE and the EE_T_K sent do, within 1e-12 m, at the segment's start. The
            report is unchanged: it hashes no load

Writes the report (outcomes, steps, SHA-256 of each served segment) and exits 1 on any failure.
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
from mj_franka import fci
from mj_franka import fci_franky_sim as fs

HERE = Path(__file__).resolve().parent
HOST = "127.0.0.1"
K_X = [1000.0, 1000.0, 1000.0, 100.0, 100.0, 100.0]
_a = np.radians(20.0)
EE_T_K = np.array([[np.cos(_a), -np.sin(_a), 0.0, 0.05], [np.sin(_a), np.cos(_a), 0.0, 0.0],
                   [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]])
CLIENTS = {
    "franky": ("fci_cartesian_impedance_franky_client.py",
               [("pose", fci.CARTESIAN_POSE), ("joint", fci.POSITION),
                ("velocity", fci.CARTESIAN_VELOCITY)]),
    "pylibfranka": ("fci_cartesian_impedance_libfranka_client.py",
                    [("pose", fci.CARTESIAN_POSE), ("joint", fci.POSITION)]),
}
ROBOT_CLIENTS = {"panda": ["franky"], "fr3": ["franky", "pylibfranka"]}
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


def native(segment):
    """The segment's received commands through a native motion under the internal Cartesian
    impedance controller, filters off, from the segment's start: its trace."""
    panda = segment["panda"]
    model = panda.model
    data = mujoco.MjData(model)
    mujoco.mj_setState(model, data, segment["start"], mujoco.mjtState.mjSTATE_INTEGRATION)
    mujoco.mj_forward(model, data)
    generator = segment["generator"]
    commands = segment["generator_commands"]
    if generator in (fci.POSITION, fci.VELOCITY):
        c = mj_franka.MotionConfig(mj_franka.MotionType.JOINT_POSITION if generator == fci.POSITION
                                   else mj_franka.MotionType.JOINT_VELOCITY)
    else:
        c = mj_franka.CartesianConfig(mj_franka.CartesianType.POSE
                                      if generator == fci.CARTESIAN_POSE
                                      else mj_franka.CartesianType.VELOCITY)
    c.NE_T_EE = np.ascontiguousarray(segment["ne_t_ee"])
    c.limit_rate, c.cutoff_frequency = False, 1000.0
    c.controller = mj_franka.InternalController.CARTESIAN_IMPEDANCE
    c.cartesian_stiffness = [float(k) for k in segment["cartesian_stiffness"]]
    c.EE_T_K = np.ascontiguousarray(segment["ee_t_k"])
    if generator in (fci.POSITION, fci.VELOCITY):
        m = mj_franka.Motion(panda, c)
        m.start(data)
        return m.run(data, np.ascontiguousarray([x[0] for x in commands]), False)
    m = mj_franka.CartesianMotion(panda, c)
    m.start(data)
    cmd = (np.array([x[0].reshape(4, 4, order="F") for x in commands])
           if generator == fci.CARTESIAN_POSE else np.array([x[0] for x in commands]))
    elbows = (None if all(x[1] is None for x in commands)
              else np.array([x[1] for x in commands]))
    return m.run(data, np.ascontiguousarray(cmd), elbows, False)


def k_error(server, segment):
    """How far the segment's reflex_offset puts K from where MuJoCo's link7 does (m)."""
    model = segment["panda"].model
    data = mujoco.MjData(model)
    mujoco.mj_setState(model, data, segment["start"], mujoco.mjtState.mjSTATE_INTEGRATION)
    mujoco.mj_kinematics(model, data)
    b = model.body("link7").id
    rot = data.xmat[b].reshape(3, 3)
    o_t_f = np.eye(4)
    o_t_f[:3, :3], o_t_f[:3, 3] = rot, data.xpos[b] + 0.107 * rot[:, 2]
    o_t_k = o_t_f @ fci._matrix(server.arm.state()["F_T_NE"]) @ EE_T_K
    sid = model.site("grasp").id
    want = data.site_xmat[sid].reshape(3, 3).T @ (o_t_k[:3, 3] - data.site_xpos[sid])
    got = np.array(segment["panda"].config.reflex_offset)
    return float(np.abs(got - want).max())


def serve(robot, client):
    """One client against a fresh arm: the server and what the client wrote."""
    script, _ = CLIENTS[client]
    server = fs.Server(robot, HOST)
    stop = threading.Event()
    thread = threading.Thread(target=server.serve, kwargs={"realtime": False, "stop": stop})
    thread.start()
    try:
        with tempfile.TemporaryDirectory() as tmp:
            out, settings = Path(tmp) / "client.json", Path(tmp) / "settings.json"
            settings.write_text(json.dumps(
                {"K_x": K_X, "EE_T_K": EE_T_K.reshape(-1, order="F").tolist()}))
            proc = subprocess.run([sys.executable, "-I", str(HERE / script), HOST, str(out),
                                   str(settings)], capture_output=True, text=True, timeout=900)
            got = json.loads(out.read_text()) if out.exists() else {"calls": []}
    finally:
        stop.set()
        thread.join()
        server.close()
    if proc.returncode:
        print(proc.stdout[-2000:], proc.stderr[-2000:])
    return server, proc, got


def run(robot, client):
    name = f"{robot} {client}"
    server, proc, got = serve(robot, client)
    moves = CLIENTS[client][1]
    calls = got["calls"]
    want = ["set_cartesian_impedance", "set_k"] + [m for m, _ in moves]
    check(proc.returncode == 0 and [c["name"] for c in calls] == want
          and all(c["outcome"] == "completed" for c in calls) and not got.get("has_errors"),
          f"{name} moves: exit {proc.returncode}; "
          f"{[(c['name'], c['outcome'][:80]) for c in calls]}; errors {got.get('has_errors')}")
    check(server.counts["lost"] == 0 and server.counts["reflex_aborts"] == 0,
          f"{name} lockstep: {server.counts['lost']} cycles lost, "
          f"{server.counts['reflex_aborts']} reflex aborts")
    settings = [s[0] for s in server.settings]
    segments = [s for s in server.arm.log["segments"] if s["kind"] == fci.CARTESIAN_IMPEDANCE]
    in_force = all(np.array_equal(s["cartesian_stiffness"], K_X)
                   and np.array_equal(s["ee_t_k"], EE_T_K) for s in segments)
    check("setCartesianImpedance" in settings and "setK" in settings and segments and in_force,
          f"{name} settings: the server recorded {settings}; every segment under the controller "
          f"has the K_x and EE_T_K sent: {in_force}")
    errors = [k_error(server, s) for s in segments]
    check(bool(errors) and max(errors) <= 1e-12,
          f"{name} K: the thresholds' wrench at K in every segment, within "
          f"{max(errors, default=float('nan')):.1e} m (#131)")
    kinds = [(s["kind"], s.get("generator")) for s in server.arm.log["segments"]]
    check(kinds == [(fci.CARTESIAN_IMPEDANCE, g) for _, g in moves],
          f"{name} served: segments {kinds}")
    equal, where = fci.replay(server.arm.log, server.arm.model)
    check(equal, f"{name} replay: {'bitwise' if equal else where}")
    out = {"calls": [c["outcome"] for c in calls], "segments": []}
    for (move, generator), segment in zip(moves, segments):
        rows = {k: np.array(v) for k, v in segment["rows"].items()}
        t = native(segment)
        q_d = np.array([x[2] for x in segment["generator_commands"]])
        dq_d = np.array([x[3] for x in segment["generator_commands"]])
        same = {"q": np.array_equal(t["q"], rows["q"]), "dq": np.array_equal(t["dq"], rows["dq"]),
                "applied": np.array_equal(t["tau"], rows["applied"]),
                "published": np.array_equal(t["tau_published"], rows["published"]),
                "q_d": np.array_equal(t["q_d"], q_d), "dq_d": np.array_equal(t["dq_d"], dq_d)}
        steps = len(rows["q"])
        check(all(same.values()) and len(t["q"]) == steps,
              f"{name} {move} native: the native {generator} motion under the controller "
              f"{'equals the served arm bitwise' if all(same.values()) else same} "
              f"({len(t['q'])} periods of {steps})")
        out["segments"].append({"move": move, "generator": generator, "steps": steps,
                                "sha256": digest(rows["q"], rows["dq"], rows["applied"],
                                                 rows["published"], q_d, dq_d)})
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("report")
    ap.add_argument("--robot", choices=sorted(ROBOT_CLIENTS), required=True)
    args = ap.parse_args()
    report = {"robot": args.robot, "mj_franka": mj_franka.__version__,
              "mujoco": mujoco.__version__, "clients": {}}
    for client in ROBOT_CLIENTS[args.robot]:
        report["clients"][client] = run(args.robot, client)
    report["failures"] = failures
    Path(args.report).write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"{len(failures)} failure(s); report: {args.report}")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
