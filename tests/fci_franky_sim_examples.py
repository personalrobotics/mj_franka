"""E0, E1, E3 and E4 (docs/design/fci_server.md, section 5): libfranka 0.21.3's own examples, built
from the tagged sources, against mj_franka's FR3 served by franky-sim in lockstep (#58).

    python tests/fci_franky_sim_examples.py --libfranka <checkout> --eigen <dir> --work <dir> \\
        <report.json>

The checkout is libfranka at tag 0.21.3 (85912fe) with its common submodule. Its examples are
compiled against its headers and linked to the libfranka.so in pylibfranka 0.21.3's wheel (the
same release); --eigen is an Eigen 3.4 include directory for examples_common. Linux x86-64,
with tests/requirements-fci-franky-sim.txt installed. The server runs in this process, paced
to 1 ms (realtime), on loopback.

Each example is built twice: unchanged, and with the one-line change a host without a realtime
kernel needs, Robot(argv[1]) -> Robot(argv[1], RealtimeConfig::kIgnore). The kernel's realtime
flag is not faked.

Declared before the first run (PR 3 serves torque control only):
  E0 unchanged    echo_robot_state, unchanged, on a host without a realtime kernel: exits
                  non-zero, reporting libfranka's realtime error (the expected outcome there)
  E0 kIgnore      echo_robot_state with kIgnore: exits 0 after printing states; no step
  E0 blocked      (PR 3, torque only) communication_test with kIgnore: its first motion is a
                  joint position Move, which this server refused: it exits non-zero naming the
                  aborted Move; no step
  E1 kIgnore      cartesian_impedance_control with kIgnore (otherwise unchanged: its client
                  model from the served URDF, libfranka's 100 Hz filter), stopped by SIGTERM
                  after 5 s: at least 3000 steps; no cycle lost; after the first step each step
                  answers the latest state; the torque TorqueControl published equals the
                  command received, bitwise (the client filtered, the server did not);
                  mj_franka.fci.replay(log) bitwise; the arm holds its pose, q within 1e-3 rad
                  of its start

Declared before PR 5's first run (joint position and velocity served). E0 blocked is replaced:
  E0 kIgnore      communication_test with kIgnore: it moves to its start configuration (a joint
                  position motion), then sends zero torque for 10 s: it exits 0 and prints its
                  success-rate summary; no cycle lost; replay bitwise
  E3 kIgnore      generate_joint_position_motion and generate_joint_velocity_motion with kIgnore
                  (otherwise unchanged: libfranka's 100 Hz filter on the commands): each exits 0
                  after printing "Finished motion"; no cycle lost; two joint segments (the move
                  to the start configuration, then the example's motion), each equal bitwise to
                  a native mj_franka Motion on the commands received (tests/
                  test_fci_franky_sim_joint.py's reference); replay bitwise

Amended after PR 5's finishing-command change (run runs/20261213T232236Z-pr5-test): the native
reference now steps a segment's finishing command with finished set, and the native Motion then
also checks that the motion ends at rest (its rest_velocity, 1e-3 rad/s, an mj_franka model
parameter; the robot's threshold is not documented). generate_joint_position_motion finishes
with libfranka's 100 Hz filter still lagging its cosine, and the native Motion reported
motion_finished_while_moving. E3 gates the bitwise physics, as declared; the native verdict at
each finish is reported, not gated: the robot's checks are #79.

Declared before PR 6's first run with E4 (Cartesian pose and velocity served):
  E4 kIgnore      generate_cartesian_pose_motion and generate_cartesian_velocity_motion with
                  kIgnore (otherwise unchanged: libfranka's 100 Hz filter on the commands; the
                  velocity example's setJointImpedance is dropped, #80): each exits 0 after
                  printing "Finished motion"; no cycle lost; two segments, a joint position
                  motion to the start configuration, then the example's Cartesian motion, equal
                  bitwise to a native Motion and a native CartesianMotion on the commands
                  applied (tests/test_fci_franky_sim_cartesian.py's reference); replay bitwise.
                  The native verdict at each finish is reported, not gated, as E3's.

Writes the report and exits 1 on any failure.
"""

import argparse
import json
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np

import mj_franka
from mj_franka import fci
from mj_franka import fci_franky_sim as fs

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_fci_franky_sim_joint import native  # noqa: E402  (the native Motion reference)
from test_fci_franky_sim_cartesian import native_cartesian  # noqa: E402  (and CartesianMotion's)

HOST = "127.0.0.1"
CONSTRUCT = "franka::Robot robot(argv[1]);"
IGNORE = "franka::Robot robot(argv[1], franka::RealtimeConfig::kIgnore);"
failures = []


def check(ok, what):
    print(("ok    " if ok else "FAIL  ") + what)
    if not ok:
        failures.append(what)
    return ok


def build(libfranka, eigen, work, name, ignore):
    import pylibfranka

    lib = Path(pylibfranka.__file__).parent
    src = (libfranka / "examples" / f"{name}.cpp").read_text()
    if ignore:
        assert src.count(CONSTRUCT) == 1, name
        src = src.replace(CONSTRUCT, IGNORE)
    tag = "kignore" if ignore else "unchanged"
    source = work / f"{name}-{tag}.cpp"
    source.write_text(src)
    exe = work / f"{name}-{tag}"
    cmd = ["g++", "-std=c++17", "-O2", f"-I{libfranka / 'include'}",
           f"-I{libfranka / 'common' / 'include'}", f"-I{libfranka / 'examples'}", f"-I{eigen}",
           str(source), str(libfranka / "examples" / "examples_common.cpp"), "-o", str(exe),
           f"-L{lib}", "-l:libfranka.so.0.21", f"-Wl,-rpath,{lib}",
           # the wheel's bundled Poco and its own dependencies, for the link only
           f"-Wl,-rpath-link,{lib.parent / 'pylibfranka.libs'}", "-pthread"]
    subprocess.run(cmd, check=True)
    return exe


def serve(exe, seconds=None):
    server = fs.Server("fr3", HOST)
    stop = threading.Event()
    thread = threading.Thread(target=server.serve, kwargs={"realtime": True, "stop": stop})
    thread.start()
    proc = subprocess.Popen([str(exe), HOST], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True)
    try:
        if seconds is None:
            out, _ = proc.communicate("\n", timeout=60)
        else:
            proc.stdin.write("\n")
            proc.stdin.flush()
            time.sleep(seconds)
            proc.send_signal(signal.SIGTERM)
            out, _ = proc.communicate(timeout=30)
    finally:
        if proc.poll() is None:
            proc.kill()
        time.sleep(0.05)
        stop.set()
        thread.join()
        server.close()
    return proc.returncode, out, server


def rows_of(log):
    out = {k: [] for k in ("tag", "command", "q", "published")}
    for seg in log["segments"]:
        for k in out:
            out[k].extend(seg["rows"][k])
    return {k: np.array(v) for k, v in out.items()}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--libfranka", type=Path, required=True)
    ap.add_argument("--eigen", type=Path, required=True)
    ap.add_argument("--work", type=Path, required=True)
    ap.add_argument("report", type=Path)
    a = ap.parse_args()
    a.work.mkdir(parents=True, exist_ok=False)
    head = subprocess.run(["git", "-C", str(a.libfranka), "rev-parse", "HEAD"],
                          capture_output=True, text=True).stdout.strip()
    report = {"libfranka": head, "mj_franka": mj_franka.__version__,
              "realtime_kernel": Path("/sys/kernel/realtime").exists()}
    check(head == "85912fe02258d8cb811d3eff1f11e52ce89e3217", f"libfranka checkout {head}")

    code, out, server = serve(build(a.libfranka, a.eigen, a.work, "echo_robot_state", False))
    print(out[-400:])
    check(code != 0 and "realtime" in out.lower() and server.counts["steps"] == 0,
          f"E0 unchanged: echo_robot_state exits {code}, realtime error reported "
          f"{'realtime' in out.lower()}, {server.counts['steps']} steps")
    report["E0_unchanged"] = {"exit": code, "realtime_error": "realtime" in out.lower()}

    code, out, server = serve(build(a.libfranka, a.eigen, a.work, "echo_robot_state", True))
    printed = out.count('"q":')
    check(code == 0 and printed > 0 and server.counts["steps"] == 0,
          f"E0 kIgnore: echo_robot_state exits {code}, {printed} states printed, "
          f"{server.counts['steps']} steps")
    report["E0_kignore"] = {"exit": code, "states_printed": printed}

    code, out, server = serve(build(a.libfranka, a.eigen, a.work, "communication_test", True))
    print(out[-900:])
    summary = "Control command success rate" in out
    equal, first = fci.replay(server.arm.log, mj_franka.models.load("fr3"))
    check(code == 0 and summary and server.counts["lost"] == 0 and equal,
          f"E0 kIgnore: communication_test exits {code}, summary printed {summary}, "
          f"{server.counts['steps']} steps, {server.counts['lost']} lost, replay "
          f"{'bitwise' if equal else first}")
    report["E0_communication_test"] = {"exit": code, "summary": summary, "replay_bitwise": equal}

    for name in ("generate_joint_position_motion", "generate_joint_velocity_motion"):
        code, out, server = serve(build(a.libfranka, a.eigen, a.work, name, True))
        print(out[-400:])
        model = mj_franka.models.load("fr3")
        joint = [seg for seg in server.arm.log["segments"] if seg["kind"] == fci.JOINT]
        results = [native(seg, model, seg.get("generator")) for seg in joint]
        same = len(joint) == 2 and all(eq for eq, _, _ in results)
        equal, first = fci.replay(server.arm.log, model)
        finished = "Finished motion" in out
        check(code == 0 and finished and server.counts["lost"] == 0 and same and equal
              and len(server.arm.log["segments"]) == 2,
              f"E3 kIgnore: {name} exits {code}, finished {finished}, "
              f"{server.counts['steps']} steps, {server.counts['lost']} lost, segments "
              f"{[(seg['kind'], seg.get('generator'), len(seg['rows']['tag'])) for seg in server.arm.log['segments']]}, "
              f"native {[r[:2] if not r[0] else True for r in results]} (at each finish "
              f"{[r[2] for r in results]}), replay "
              f"{'bitwise' if equal else first}")
        report[f"E3_{name}"] = {"exit": code, "finished": finished, "native_bitwise": same,
                                "replay_bitwise": equal,
                                "native_at_finish": [list(r[2]) if r[2] else None
                                                     for r in results]}

    for name, kind in (("generate_cartesian_pose_motion", fci.CARTESIAN_POSE),
                       ("generate_cartesian_velocity_motion", fci.CARTESIAN_VELOCITY)):
        code, out, server = serve(build(a.libfranka, a.eigen, a.work, name, True))
        print(out[-400:])
        model = mj_franka.models.load("fr3")
        segs = server.arm.log["segments"]
        kinds = [(seg["kind"], seg.get("generator"), len(seg["rows"]["tag"])) for seg in segs]
        shape = [k[:2] for k in kinds] == [(fci.JOINT, fci.POSITION), (fci.JOINT, kind)]
        results = ([native(segs[0], model, fci.POSITION), native_cartesian(segs[1], model)]
                   if shape else [])
        same = shape and all(eq for eq, _, _ in results)
        equal, first = fci.replay(server.arm.log, model)
        finished = "Finished motion" in out
        check(code == 0 and finished and server.counts["lost"] == 0 and same and equal,
              f"E4 kIgnore: {name} exits {code}, finished {finished}, "
              f"{server.counts['steps']} steps, {server.counts['lost']} lost, segments {kinds}, "
              f"native {[r[:2] if not r[0] else True for r in results]} (at each finish "
              f"{[r[2] for r in results]}), replay {'bitwise' if equal else first}")
        report[f"E4_{name}"] = {"exit": code, "finished": finished, "native_bitwise": same,
                                "replay_bitwise": equal,
                                "native_at_finish": [list(r[2]) if r[2] else None
                                                     for r in results]}

    exe = build(a.libfranka, a.eigen, a.work, "cartesian_impedance_control", True)
    code, out, server = serve(exe, seconds=5.0)
    print(out[-600:])
    rows = rows_of(server.arm.log)
    tags = rows["tag"]
    q0 = fci.Arm("fr3", record=False).state()["q"]
    drift = float(np.max(np.abs(rows["q"] - q0))) if len(tags) else float("nan")
    unshaped = bool(np.array_equal(rows["published"], rows["command"][:, :7]))
    consecutive = bool(np.all(np.diff(tags[1:]) == 1))
    equal, first = fci.replay(server.arm.log, mj_franka.models.load("fr3"))
    check(len(tags) >= 3000 and server.counts["lost"] == 0 and consecutive and unshaped
          and equal and drift <= 1e-3,
          f"E1 kIgnore: cartesian_impedance_control (exit {code} on SIGTERM), {len(tags)} "
          f"steps, {server.counts['lost']} lost, consecutive {consecutive}, published == "
          f"received {unshaped}, replay {equal}{'' if equal else f' {first}'}, max |q - q0| "
          f"{drift:.2e} rad")
    report["E1_cartesian_impedance_control"] = {"at_least_3000_steps": len(tags) >= 3000,
                                                "replay_bitwise": equal,
                                                "holds_within_1e-3": drift <= 1e-3}

    report["failures"] = failures
    a.report.write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"{len(failures)} failure(s); report: {a.report}")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
