"""A Panda served through franky-sim to unchanged libfranka 0.9.2 clients, robot protocol v5
(#24): its identity, the protocol pairing, and its modes.

    python tests/test_fci_franky_sim_panda.py <report.json> <fci_libfranka092_client>

Needs Linux x86-64 and tests/requirements-fci-franky-sim-panda.txt (franky-sim, franky-control
2.1.0+libfranka.0.9.2, pylibfranka 0.21.3), and the C++ client built from
tests/fci_libfranka092_client.cpp against that wheel's libfranka (.github/workflows/examples.yml).
Each case serves a fresh robot in-process (mj_franka.fci_franky_sim, loopback, realtime off);
each client runs in a subprocess. Contact and the motion generator limits on the Panda are run
by tests/test_fci_franky_sim_contact.py and test_fci_franky_sim_limits.py with --robot panda.

The oracle is MuJoCo on the packaged Panda plant, the fingers where the keyframe puts them (the
published end effector is the hand at the start state, #94).

Declared before the first run (posted on #24):
  E1 identity, kinematics   the client's poses and zero Jacobians of joints 1 to 7, the flange
                            and the end effector, at 20 seeded joint states in the Panda's
                            range, against MuJoCo: within 1e-12. Its end effector pose at the
                            state read against the published O_T_EE: within 1e-12.
  E2 identity, dynamics     its mass matrix against the 7 x 7 arm block of MuJoCo's mj_fullM
                            (finger joints at rest, so locked) less diag(dof_armature), and
                            its Coriolis and gravity torques against MuJoCo's bias terms, with
                            the totals libfranka computed: within 1e-10.
  E3 negative control       the same client against stock franky-sim pinned to v5 (it serves
                            its FR3 model to every client): E1 or E2 off by at least 1e3 x its
                            tolerance.
  E4 pairing                pylibfranka 0.21.3 (v10) against the Panda, and franky 0.9.2 (v5)
                            against the FR3: refused at connect, no Move, no step.
  E5 modes                  franky's linear, asynchronous and velocity examples, its Cartesian
                            client (an elbow, an end-effector frame, a velocity motion) and its
                            waypoint client, each unchanged: every motion completes, no error.
                            (Amended after run 1, below: the pacing of each.)
                            The C++ client's two torque Moves complete, and every state it read
                            equals the Arm state the server published for that message, exactly
                            (float64). For every case: no cycle lost, replay(log) bitwise.

Amended after run 1 (siddh runs/20261217T233519Z-i24-run), checks unchanged:
- E3 hung: the test waited for stock franky-sim's start line on a pipe its Python block-buffers.
  It reads it unbuffered now, with a time limit. No E3 result from run 1.
- E5 failed for franky's asynchronous.py, refused with
  cartesian_motion_generator_joint_velocity_limits_violation 0.78 m out, joint 4 at 2.12 rad/s
  (the Panda's limit 2.175). Every case here served without pacing; the FR3's suite runs the
  examples and the Cartesian client server paced (test_fci_franky_sim_cartesian.py FX, FC), and
  asynchronous.py replaces its motion after a wall-clock 0.5 s, so how far the first motion got
  depends on the pacing. Unpaced, the FR3 refuses it too (joint velocity discontinuity, 0.78 m
  out; runs/i24-probe diag_async). Each franky client is now paced as on the FR3.

Writes the report (deterministic: outcomes, worst errors, versions) and exits 1 on any failure.
"""

import hashlib
import json
import os
import signal
import subprocess
import sys
import tempfile
import threading
from importlib import metadata
from pathlib import Path

import mujoco
import numpy as np

import mj_franka
from mj_franka import fci
from mj_franka import fci_franky_sim as fs

HOST = "127.0.0.1"
HERE = Path(__file__).resolve().parent
TOL = {"pose": 1e-12, "jacobian": 1e-12, "mass": 1e-10, "coriolis": 1e-10, "gravity": 1e-10}
N_STATES = 20
failures = []


def check(ok, what):
    print(("ok    " if ok else "FAIL  ") + what, flush=True)
    if not ok:
        failures.append(what)
    return ok


def serve(robot, on_publish=None, realtime=False):
    server = fs.Server(robot, HOST, on_publish=on_publish)
    stop = threading.Event()
    thread = threading.Thread(target=server.serve, kwargs={"realtime": realtime, "stop": stop})
    thread.start()

    def close():
        stop.set()
        thread.join()
        server.close()
    return server, close


def run(command, timeout=600):
    proc = subprocess.run(command, capture_output=True, text=True, timeout=timeout)
    if proc.returncode:
        print(proc.stdout[-2000:], proc.stderr[-2000:])
    return proc


def states():
    m = mj_franka.models.load("panda")
    rng = np.random.default_rng(24)
    lo, hi = m.jnt_range[:7].T
    return {"q": [rng.uniform(lo, hi).tolist() for _ in range(N_STATES)],
            "dq": [rng.uniform(-1.0, 1.0, 7).tolist() for _ in range(N_STATES)]}


def oracle(got, samples):
    """The worst |client - MuJoCo| per quantity, over the samples."""
    m = mj_franka.models.load("panda")
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    fingers = d.qpos[7:].copy()
    links = [m.body(f"link{i}").id for i in range(1, 8)]
    f_t_ee = np.array(got["state"]["F_T_EE"])
    worst = dict.fromkeys(TOL, 0.0)
    for q, dq, c in zip(samples["q"], samples["dq"], got["samples"]):
        d.qpos[:7], d.qpos[7:], d.qvel[:] = q, fingers, 0.0
        mujoco.mj_forward(m, d)
        for i in range(9):
            b = links[min(i, 6)]
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = d.xmat[b].reshape(3, 3), d.xpos[b]
            if i >= 7:
                T[:3, 3] = T[:3, 3] + T[:3, :3] @ fci._FLANGE
            if i == 8:
                T = T @ f_t_ee
            worst["pose"] = max(worst["pose"], np.abs(np.array(c["pose"][i]) - T).max())
            jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
            mujoco.mj_jac(m, d, jp, jr, T[:3, 3], b)
            worst["jacobian"] = max(worst["jacobian"], np.abs(
                np.array(c["zero_jacobian"][i]) - np.vstack([jp, jr])[:, :7]).max())
        full = np.zeros((m.nv, m.nv))
        mujoco.mj_fullM(m, d, full)
        M = full[:7, :7] - np.diag(m.dof_armature[:7])
        worst["mass"] = max(worst["mass"], np.abs(np.array(c["mass"]) - M).max())
        g = d.qfrc_bias[:7].copy()
        worst["gravity"] = max(worst["gravity"], np.abs(np.array(c["gravity"]) - g).max())
        d.qvel[:7] = dq
        mujoco.mj_forward(m, d)
        worst["coriolis"] = max(worst["coriolis"],
                                np.abs(np.array(c["coriolis"]) - (d.qfrc_bias[:7] - g)).max())
    return worst


def identity_client(tmp, samples):
    path = Path(tmp) / "states.json"
    path.write_text(json.dumps(samples))
    out = Path(tmp) / "identity.json"
    proc = run([sys.executable, "-I", str(HERE / "fci_identity_franky_client.py"), HOST,
                str(out), str(path)])
    return proc, (json.loads(out.read_text()) if out.exists() else None)


def identity(report, samples):
    server, close = serve("panda")
    try:
        with tempfile.TemporaryDirectory() as tmp:
            proc, got = identity_client(tmp, samples)
    finally:
        close()
    if not check(proc.returncode == 0 and got is not None, "E1 client: exits 0 and reports"):
        return
    worst = oracle(got, samples)
    o_t_ee = np.array(server.arm.state()["O_T_EE"]).reshape(4, 4).T  # column-major
    now = float(np.abs(np.array(got["state"]["pose_EE_now"]) - o_t_ee).max())
    check(worst["pose"] <= TOL["pose"] and worst["jacobian"] <= TOL["jacobian"]
          and now <= TOL["pose"],
          f"E1 identity, kinematics: poses {worst['pose']:.1e}, zero Jacobians "
          f"{worst['jacobian']:.1e} over {N_STATES} states x 9 frames; end effector at the "
          f"state read vs the published O_T_EE {now:.1e} (tolerance 1e-12)")
    check(all(worst[k] <= TOL[k] for k in ("mass", "coriolis", "gravity")),
          f"E2 identity, dynamics: mass {worst['mass']:.1e}, Coriolis {worst['coriolis']:.1e}, "
          f"gravity {worst['gravity']:.1e} N m (tolerance 1e-10); m_total "
          f"{got['state']['m_total']} kg (m_ee {got['state']['m_ee']})")
    report["E1_E2"] = {"worst": worst, "end_effector_now": now, "franky_limits": got["limits"],
                       "m_total": got["state"]["m_total"],
                       "description_sha256": hashlib.sha256(
                           server._server.description.encode()).hexdigest()}


def negative(report, samples):
    # Unbuffered, so its "listening" line reaches the pipe as printed.
    stock = subprocess.Popen(
        [sys.executable, "-u", "-m", "franky_sim.run_server", "-s", "mujoco", "--hostname", HOST,
         "--robot-server-version", "5"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, start_new_session=True)
    ready = threading.Event()

    def listen():
        for line in stock.stdout:
            if "Connect to the server" in line:
                ready.set()
    threading.Thread(target=listen, daemon=True).start()
    try:
        if not check(ready.wait(120), "E3 stock franky-sim: listening"):
            return
        with tempfile.TemporaryDirectory() as tmp:
            proc, got = identity_client(tmp, samples)
    finally:
        os.killpg(stock.pid, signal.SIGTERM)
        stock.wait(timeout=30)
    if not check(proc.returncode == 0 and got is not None, "E3 client: exits 0 and reports"):
        return
    worst = oracle(got, samples)
    ratio = max(worst[k] / TOL[k] for k in TOL)
    check(ratio >= 1e3, f"E3 negative control: stock franky-sim's model against the Panda's: "
                        f"{ {k: f'{v:.1e}' for k, v in worst.items()} }, {ratio:.1e} x tolerance")
    report["E3"] = {"worst": worst, "ratio": ratio}


PAIRING = {
    "pylibfranka": "import pylibfranka as fr, sys\n"
                   "fr.Robot(sys.argv[1], fr.RealtimeConfig.kIgnore)\n",
    "franky": "import franky as f, sys\n"
              "f.Robot(sys.argv[1], realtime_config=f.RealtimeConfig.Ignore).state\n",
}


def pairing(report):
    report["E4"] = {}
    for robot, client in (("panda", "pylibfranka"), ("fr3", "franky")):
        server, close = serve(robot)
        try:
            proc = subprocess.run([sys.executable, "-I", "-c", PAIRING[client], HOST],
                                  capture_output=True, text=True, timeout=120)
        finally:
            close()
        last = (proc.stderr.strip().splitlines() or [""])[-1]
        check(proc.returncode != 0 and "ersion" in last and server.counts["steps"] == 0
              and not server.arm.log["segments"],
              f"E4 pairing: {client} against the {robot}: exit {proc.returncode}, {last[:140]!r}; "
              f"{server.counts['steps']} steps, {len(server.arm.log['segments'])} Moves")
        report["E4"][f"{client} -> {robot}"] = last


# Each with the pacing tests/test_fci_franky_sim_cartesian.py runs it with on the FR3 (FX, FC,
# W): the examples wait on the wall clock (asynchronous.py replaces its motion after 0.5 s).
FRANKY_CLIENTS = (("fci_franky_examples_client.py", True), ("fci_cartesian_franky_client.py", True),
                  ("fci_waypoints_franky_client.py", False))


def outcomes(got):
    """Every outcome a franky client reported, and whether it reported an error."""
    out, errors = [], False
    for k, v in got.items():
        if k.endswith("errors"):
            errors |= bool(v)
        elif isinstance(v, str):
            out.append(v)
        elif k == "motions":
            out += [x["outcome"] for x in v]
    return out, errors


def server_checks(name, server):
    equal, where = fci.replay(server.arm.log, server.arm.model)
    check(server.counts["lost"] == 0 and equal and server.counts["reflex_aborts"] == 0,
          f"{name} server: {server.counts['lost']} lost; replay {'bitwise' if equal else where}; "
          f"{len(server.arm.log['segments'])} Moves; {server.counts['reflex_aborts']} reflex "
          f"aborts")


def modes(report, client_binary):
    report["E5"] = {}
    for client, realtime in FRANKY_CLIENTS:
        server, close = serve("panda", realtime=realtime)
        try:
            with tempfile.TemporaryDirectory() as tmp:
                out = Path(tmp) / "client.json"
                proc = run([sys.executable, "-I", str(HERE / client), HOST, str(out)])
                got = json.loads(out.read_text()) if out.exists() else {}
        finally:
            close()
        done, errors = outcomes(got)
        check(proc.returncode == 0 and done and all(x == "completed" for x in done)
              and not errors,
              f"E5 {client}: exit {proc.returncode}; outcomes {[x[:60] for x in done]}; errors "
              f"{errors}")
        server_checks(f"E5 {client}", server)
        report["E5"][client] = done

    published = {}

    def record(message_id, s):
        published[message_id] = {k: np.array(s[k], dtype=float) for k in
                                 ("q", "dq", "tau_J", "O_T_EE", "O_F_ext_hat_K", "m_ee")}

    server, close = serve("panda", on_publish=record)
    try:
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "client.json"
            proc = run([client_binary, "torque", HOST, str(out), "1500"])
            got = json.loads(out.read_text()) if out.exists() else {}
    finally:
        close()
    moves = [m[0] for m in got.get("moves", [])]
    check(proc.returncode == 0 and moves == ["completed", "completed"],
          f"E5 libfranka 0.9.2 torque: exit {proc.returncode}; Moves {[m[:80] for m in moves]}")
    fields = ("q", "dq", "tau_J", "O_T_EE", "O_F_ext_hat_K", "m_ee")
    sizes = (7, 7, 7, 16, 6, 1)
    mismatch, missing = 0, 0
    for row in got.get("states", []):
        p = published.get(int(row[0]))
        if p is None:
            missing += 1
            continue
        for name, value in zip(fields, row[1:]):
            mismatch += not np.array_equal(np.atleast_1d(np.array(value, dtype=float)),
                                           np.atleast_1d(p[name]))
    n = len(got.get("states", []))
    check(n > 0 and mismatch == 0 and missing == 0,
          f"E5 float64: {n} states read; {mismatch} field mismatches, {missing} not published "
          f"({', '.join(f'{f} {s}' for f, s in zip(fields, sizes))})")
    server_checks("E5 libfranka 0.9.2 torque", server)
    report["E5"]["libfranka 0.9.2 torque"] = {"moves": moves, "states": n}


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    report = {"mj_franka": mj_franka.__version__, "mujoco": mujoco.__version__,
              "clients": {p: metadata.version(p) for p in
                          ("franky-control", "franky-sim", "pylibfranka")},
              "tolerances": TOL}
    samples = states()
    identity(report, samples)
    negative(report, samples)
    pairing(report)
    modes(report, sys.argv[2])
    report["failures"] = failures
    Path(sys.argv[1]).write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"{len(failures)} failure(s); report: {sys.argv[1]}")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
