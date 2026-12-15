"""Joint position and velocity motion generators through franky-sim, to unchanged clients
(#58, PR 5; design E3).

    python tests/test_fci_franky_sim_joint.py <report.json>

Needs Linux x86-64 and tests/requirements-fci-franky-sim.txt. Each case serves a fresh FR3 (the
packaged model, at home) in-process on loopback; each client runs in a subprocess and imports
nothing from mj_franka.

Cases (tests/fci_joint_libfranka_client.py, pylibfranka 0.21.3, unless noted):
  P   two joint position motions with libfranka's generate_joint_position_motion law (5 s each)
  P2  P again
  PR  P with the server paced to 1 ms (realtime on)
  V   one joint velocity motion with generate_joint_velocity_motion's law (2 s)
  X   first a joint position Move and a Cartesian pose Move, both under the Cartesian impedance
      controller, which the server must refuse; then one motion of P's
  T1  termination, torque: 300 zero-torque commands, then a finishing command of 0.5 N m on
      joint 7 (tests/fci_finish_libfranka_client.py)
  T2  termination, joint position: 300 commands holding the first q read, then a finishing
      command 1 mrad further on joint 7
Negative controls, each a deliberate defect in the shim that the native check must detect:
  N1  P with each position command tracked as a hold (dq_d = 0)
  N2  V with q_d advanced from the measured q, as franky-sim's own echo does, not from the last
      q_d

The native reference. A native mj_franka Motion (the robot side of mj_franka's own joint
motions: no filter and no rate limiter, since the client shaped the command already), started
from each joint segment's logged start state and stepped with the commands the server received;
the last one, a motion's finishing command, with finished set, so the native Motion also checks
that the motion ends at rest.

Declared before the first run. For P, P2, PR, V and X:
  client     exits 0; every motion completes (libfranka's Move succeeds) and the robot is Idle
             after it
  lockstep   no cycle lost; after a motion's first step, each step answers the state the step
             before it published; every step's command is the one the client sent for that
             message_id, bitwise
  segments   one joint segment per motion, each with the motion's generator
  native     each segment equals the native Motion bitwise at every step: q, dq, the applied
             torque, q_d and dq_d; the native Motion stays running (none of its limit checks
             trips) and finishes at the finishing command
  echo       every state the client read after a joint step carries the desired state the Arm
             tracked and the torque it applied, rounded to float32: q_d, dq_d, ddq_d, tau_J_d
  replay     mj_franka.fci.replay(log) bitwise
For X:
  refused    both Moves are aborted (libfranka's CommandException), and no step is taken before
             the motion that follows
For T1 and T2 (declared before their first run, with PR 5's second change: libfranka
documents the finishing command as the "last command to be executed before the motion
terminates", and the server now applies it for one period, as a native Motion does):
  sequences  the client sent 301 commands, only the last with motion_finished; the server
             received the same 301, one finishing, with the client's values bitwise; the Arm
             applied 301, each once, in order, the last being the finishing value bitwise (T1:
             the published torque; T2: q_d). Amended after run 2 (runs/20261213T232541Z-pr5-
             test), which received 302: libfranka's finishMotion repeats the finishing command
             with each state until the robot leaves Move, and the state after the finishing
             step still reads Move. So the server receives the 301 and then exactly one repeat
             of the finishing command, which arrives after the Move ended and is not applied.
  effect     T1: joint 7's velocity after the motion, as the client reads it, is above
             1e-3 rad/s (the torque acted for 1 ms; the arm then pauses, idle); T2: the q_d
             the client reads after the motion is the finishing q_c, rounded to float32
  checks     T2: the native Motion, given the same finishing command, faults on a generator
             limit (a 1 mrad step from rest is a velocity discontinuity), at that step; the
             server applies it: neither franky-sim nor the Arm checks generator limits
             (reported, a follow-up)
  replay     bitwise
Amended with #79, which adds the motion generator checks to the Arm. T2's finishing command (1 mrad
from rest: 1 rad/s in one period) is a velocity discontinuity, which the robot refuses; before
#79 the server applied it, and the old T2 declared that, as the gap. Now, for T2 only:
  sequences  the client sent the same 301; the server received them (and then only repeats of
             the finishing command); the Arm applied the 300 holds and refused the finishing
             command (logged as refused, equal to the one sent), then held: a joint segment and
             a reflex segment
  effect     libfranka raises "Motion finished commanded, but the robot is still moving!"; the
             client then reads robot mode Reflex and last_motion_errors
             ["joint_motion_generator_velocity_discontinuity"]
  checks     the native Motion, given the 301 commands, faults at the finishing one with the
             error the Arm refused it with; before it, bitwise
T1 (torque) is unchanged: the generator checks do not apply to torque commands.
Together:
  repeat     P, P2 and PR give the same trace (commands, q, dq, applied torque, load), bitwise
  detected   N1 and N2 differ from the native Motion

Run 1 (siddh, runs/20261213T230131Z-pr5-test): the pylibfranka client crashed writing its
output (a variable named like the output path); W, repeat and the negative controls passed.
Run 2 (runs/20261213T230358Z-pr5-joint): the runner looked for client.out, but numpy wrote
client.out.npz. Checks unchanged.
With the finishing command applied, run 1 (runs/20261213T232236Z-pr5-test): T1 and T2 reported
"server received 0": the runner never installed its capture of the received commands. Checks
unchanged.

PR 6 (Cartesian motion generators) changed two cases, as served Cartesian pose Moves required:
X's second Move was a Cartesian pose Move under the joint impedance controller, which is now
served; it is now one under the Cartesian impedance controller, still refused. W (franky's
examples/waypoints.py) expected its Cartesian waypoint motion to be refused; it moved to
tests/test_fci_franky_sim_cartesian.py, which checks both of its motions.

Writes the report (deterministic: steps, hashes, outcomes) and exits 1 on any failure.
"""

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
from mj_franka import fci
from mj_franka import fci_franky_sim as fs

HOST = "127.0.0.1"
HERE = Path(__file__).resolve().parent
ROWS = ("command", "q", "dq", "applied", "load")
TYPE = {"position": mj_franka.MotionType.JOINT_POSITION,
        "velocity": mj_franka.MotionType.JOINT_VELOCITY}

failures = []


def check(ok, what):
    print(("ok    " if ok else "FAIL  ") + what)
    if not ok:
        failures.append(what)
    return ok


def f32(x):
    return np.asarray(x, dtype=np.float32).astype(np.float64)


def rows_of(segments):
    out = {k: [] for k in ("tag", *ROWS)}
    for seg in segments:
        for k in out:
            out[k].extend(seg["rows"][k])
    return {k: np.array(v) for k, v in out.items()}


def digest(rows):
    h = hashlib.sha256()
    for k in ROWS:
        h.update(np.ascontiguousarray(rows[k]).tobytes())
    return h.hexdigest()


def track_as_hold(self, target_q):
    """N1's defect: a position command tracked with dq_d = 0."""
    self._tracked_state_components["tau_J_d"].set(self._time(), np.zeros(7))
    self.arm.track(target_q, np.zeros(7))


def q_d_from_measured(self, target_dq):
    """N2's defect: q_d = the measured q advanced 1 ms, as franky-sim's echo has it."""
    self._tracked_state_components["tau_J_d"].set(self._time(), np.zeros(7))
    self.arm.track(self.arm.state()["q"] + np.asarray(target_dq) * fci.DT, target_dq)


RECEIVED = []


def received(self, data):
    """Records every UDP command the server receives (wrapping the shim's handler)."""
    c = fs.UDPCommand.from_bytes(data, self.protocol)
    RECEIVED.append({"message_id": c.message_id, "q_c": np.array(c.q_c),
                     "tau_J_d": np.array(c.tau_J_d), "O_T_EE_c": np.array(c.O_T_EE_c),
                     "O_dP_EE_c": np.array(c.O_dP_EE_c),
                     "elbow_c": np.array(c.elbow_c) if c.valid_elbow else None,
                     "finished": bool(c.motion_generation_finished or c.torque_command_finished)})
    return HANDLER(self, data)


HANDLER = fs._RobotServer._handle_udp_command


def run(name, client, args, realtime=False, defect=None, fails=False):
    RECEIVED.clear()
    fs._RobotServer._handle_udp_command = received
    published = {}
    saved = {}
    if defect:
        saved = {k: getattr(fs._Robot, k) for k in defect}
        for k, v in defect.items():
            setattr(fs._Robot, k, v)
    try:
        server = fs.Server("fr3", HOST, on_publish=lambda m, s: published.__setitem__(m, s))
        stop = threading.Event()
        thread = threading.Thread(target=server.serve, kwargs={"realtime": realtime,
                                                               "stop": stop})
        thread.start()
        with tempfile.TemporaryDirectory() as tmp:
            npz = client in ("fci_joint_libfranka_client.py",
                             "fci_cartesian_libfranka_client.py")
            out = Path(tmp) / ("client.npz" if npz else "client.json")  # savez adds .npz
            t0 = time.perf_counter()
            proc = subprocess.run([sys.executable, "-I", str(HERE / client), HOST, str(out),
                                   *args], capture_output=True, text=True, timeout=600)
            wall = time.perf_counter() - t0
            stop.set()
            thread.join()
            server.close()
            got = None
            if out.exists():
                got = (json.loads(out.read_text()) if out.suffix == ".json"
                       else dict(np.load(out, allow_pickle=False)))
    finally:
        fs._RobotServer._handle_udp_command = HANDLER
        for k, v in saved.items():
            setattr(fs._Robot, k, v)
    joint = [s for s in server.arm.log["segments"] if s["kind"] == fci.JOINT]
    print(f"{name}: client exit {proc.returncode} in {wall:.1f} s, counts {server.counts}, "
          f"segments {[(s['kind'], s.get('generator')) for s in server.arm.log['segments']]}")
    if (proc.returncode or got is None) and not fails:
        print(proc.stdout[-1500:], proc.stderr[-1500:])
    if fails:  # a case that expects the client to raise: the caller checks how
        check(proc.returncode != 0, f"{name} client: raises (exit {proc.returncode})")
    else:
        check(proc.returncode == 0 and got is not None, f"{name} client: exits 0 and reports")
    return {"server": server, "published": published, "client": got, "joint": joint,
            "rows": rows_of(server.arm.log["segments"]), "received": list(RECEIVED),
            "stderr": proc.stderr}


def native(segment, model, mode, finished=True):
    """The native Motion on the segment's received commands, the last with finished set when
    finished (the motion ended on its finishing command).

    Returns (equal, first, verdict). equal: every step the native Motion took equals the
    server's bitwise (q, dq, applied torque, q_d, dq_d), and it stayed running before the last;
    first names the first difference. verdict: the native Motion's status at the last command,
    its reason, and max |dq_d| there. A generator check that faults the last command stops the
    native Motion before its physics step, so that step is not compared; the finish-at-rest
    check comes after it, so that step is."""
    data = mujoco.MjData(model)
    mujoco.mj_setState(model, data, segment["start"], fci._STATE)
    mujoco.mj_forward(model, data)
    config = mj_franka.MotionConfig(TYPE[mode])
    config.cutoff_frequency, config.limit_rate = 1000.0, False
    motion = mj_franka.Motion(fci._panda(model, "fr3", segment["upper"], True), config)
    motion.start(data)
    rows = {k: np.array(v) for k, v in segment["rows"].items()}
    last = len(rows["command"]) - 1
    verdict = None
    for k, command in enumerate(rows["command"]):
        p = motion.step(data, command[:7] if mode == "position" else command[7:],
                        finished and k == last)
        if k == last:
            verdict = (p.status.name, motion.reason, float(np.max(np.abs(np.asarray(p.dq_d)))))
            if motion.reason.startswith("joint_motion_generator_"):
                break
        elif p.status != mj_franka.MotionStatus.RUNNING:
            return False, (k, f"native {p.status.name}: {motion.reason}"), verdict
        for field, value, ref in (("q", p.q, rows["q"][k]), ("dq", p.dq, rows["dq"][k]),
                                  ("applied", p.tau, rows["applied"][k]),
                                  ("q_d", p.q_d, command[:7]), ("dq_d", p.dq_d, command[7:])):
            if not np.array_equal(np.asarray(value), ref):
                return False, (k, field), verdict
    return True, None, verdict


def native_all(r, mode):
    """native() over every joint segment: (all equal, first difference, verdicts)."""
    model = r["server"].arm.model
    verdicts = []
    for i, seg in enumerate(r["joint"]):
        equal, first, verdict = native(seg, model, mode)
        verdicts.append(verdict)
        if not equal:
            return False, (i, *first), verdicts
    return bool(r["joint"]), None if r["joint"] else "no joint segment", verdicts


def libfranka_case(name, case, realtime=False, defect=None):
    r = run(name, "fci_joint_libfranka_client.py", [json.dumps(case)], realtime, defect)
    if defect:
        return r
    c, rows, pub, mode = r["client"], r["rows"], r["published"], case["mode"]
    if c is None:
        return r
    outcomes = json.loads(str(c["outcomes"]))
    done = all(outcomes.get(f"motion{k}") == "completed" and outcomes.get(f"mode{k}") == "Idle"
               for k in range(case["motions"]))
    check(done, f"{name} motions: {outcomes}")

    tags = rows["tag"]
    sent = {int(m): c["sent"][i] for i, m in enumerate(c["message_id"])}
    motion_of = {int(m): int(k) for m, k in zip(c["message_id"], c["motion"])}
    motions = np.array([motion_of.get(int(t), -1) for t in tags])
    steps = [int(np.sum(motions == k)) for k in range(case["motions"])]
    consecutive = all(np.all(np.diff(tags[motions == k][1:]) == 1) for k in range(len(steps)))
    column = slice(0, 7) if mode == "position" else slice(7, 14)
    matched = all(int(t) in sent and np.array_equal(sent[int(t)], rows["command"][j, column])
                  for j, t in enumerate(tags))
    check(r["server"].counts["lost"] == 0 and consecutive and matched and sum(steps) == len(tags),
          f"{name} lockstep: {r['server'].counts['lost']} lost; steps per motion {steps}; "
          f"consecutive {consecutive}; commands matched {matched}")
    generators = [s.get("generator") for s in r["joint"]]
    check(len(r["server"].arm.log["segments"]) == case["motions"]
          and generators == [mode] * case["motions"],
          f"{name} segments: {len(r['server'].arm.log['segments'])}, generators {generators}")
    equal, first, verdicts = native_all(r, mode)
    finished = all(v and v[0] == "FINISHED" for v in verdicts)
    check(equal and finished, f"{name} native: Motion bitwise {equal}"
          + ("" if equal else f" (first difference {first})") + f"; at each finish {verdicts}")
    bad, checked = [], 0
    for i, m in enumerate(c["message_id"]):
        s = pub[int(m)]
        if s["_segment"] != fci.JOINT or s["_desired"] is None:
            continue
        checked += 1
        expect = dict(zip(("q_d", "dq_d", "ddq_d"), s["_desired"]), tau_J_d=s["_published"])
        for f, v in expect.items():
            if not np.array_equal(c[f][i], f32(v)):
                bad.append((int(m), f))
    check(checked > 0 and not bad, f"{name} echo: {checked} states after a joint step, "
          f"{len(bad)} mismatches" + (f", first {bad[0]}" if bad else ""))
    equal, first = fci.replay(r["server"].arm.log, r["server"].arm.model)
    check(equal, f"{name} replay: bitwise" + ("" if equal else f"; first difference {first}"))
    if case.get("refuse"):
        refused = [outcomes.get(k, "") for k in ("cartesian_impedance", "cartesian_pose")]
        first_tag = int(tags[0]) if len(tags) else -1
        check(all("CommandException" in o and "abort" in o.lower() for o in refused)
              and motion_of.get(first_tag) == 0,
              f"{name} refused: {refused}")
    return r


def termination(name, mode):
    """T1, T2: the client-issued, server-received and applied sequences of a motion whose
    finishing command differs from the command before it."""
    r = run(name, "fci_finish_libfranka_client.py", [mode])
    c = r["client"] or {"sent": [], "after": {}}
    sent = c["sent"]
    field = "tau_J_d" if mode == "torque" else "q_c"
    got = [x for x in r["received"] if x["message_id"] > 0]
    segment = r["server"].arm.log["segments"][-1]
    rows = {k: np.array(v) for k, v in segment["rows"].items()}
    applied = rows["published"] if mode == "torque" else rows["command"][:, :7]
    issued = np.array([x["value"] for x in sent])
    flags = [x["finished"] for x in sent]
    # libfranka's finishMotion repeats the finishing command with each state until the robot
    # leaves Move; the state after the finishing step still reads Move, so one repeat follows.
    repeat = got[301:]
    segments = r["server"].arm.log["segments"]
    if mode == "torque":
        same_received = (len(got) == 302 and [x["finished"] for x in got[:301]] == flags
                         and all(np.array_equal(x[field], v) for x, v in zip(got, issued))
                         and repeat[0]["finished"]
                         and np.array_equal(repeat[0][field], issued[-1]))
        same_applied = (len(applied) == 301 and np.array_equal(applied, issued)
                        and len(segments) == 1)
    else:
        # #79: the finishing command is refused, so the joint segment applied the 300 holds
        # and logged the refused one; a reflex segment follows.
        segment = segments[0]
        rows = {k: np.array(v) for k, v in segment["rows"].items()}
        applied = rows["command"][:, :7]
        refused = segment.get("refused", {})
        same_received = (len(got) >= 301 and [x["finished"] for x in got[:301]] == flags
                         and all(np.array_equal(x[field], v) for x, v in zip(got, issued))
                         and all(x["finished"] and np.array_equal(x[field], issued[-1])
                                 for x in repeat))
        same_applied = (len(applied) == 300 and np.array_equal(applied, issued[:300])
                        and np.array_equal(refused.get("command"), issued[-1])
                        and [s["kind"] for s in segments] == [fci.JOINT, fci.REFLEX])
    check(flags == [False] * 300 + [True] and same_received and same_applied,
          f"{name} sequences: client sent {len(sent)} (finishing {sum(flags)}, joint 7 "
          f"{[v[6] for v in issued[-2:]]}); server received {len(got)} (the last a repeat of "
          f"the finishing command), equal {same_received}; "
          f"applied {len(applied)}, equal and in order {same_applied}, joint 7 "
          f"{applied[-2:, 6].tolist() if len(applied) else []}")
    after = c["after"]
    if mode == "torque":
        dq7 = abs(after.get("dq", [0.0] * 7)[6])
        check(dq7 > 1e-3, f"{name} effect: joint 7 velocity after the motion {dq7:.3e} rad/s")
        result = {"dq7_after": dq7}
    else:
        expected = "joint_motion_generator_velocity_discontinuity"
        outcome = c.get("outcome", "")
        check("Motion finished commanded, but the robot is still moving!" in outcome
              and after.get("mode") == "Reflex"
              and after.get("last_motion_errors") == [expected],
              f"{name} effect: {outcome[:100]!r}; mode {after.get('mode')}, "
              f"last_motion_errors {after.get('last_motion_errors')}")
        # The native Motion on the 300 holds and the refused finishing command.
        with_refused = dict(segment)
        with_refused["rows"] = dict(segment["rows"])
        with_refused["rows"]["command"] = list(segment["rows"]["command"]) + [
            np.concatenate([issued[-1], np.zeros(7)])]
        equal, first, verdict = native(with_refused, r["server"].arm.model, "position")
        check(equal and verdict is not None and verdict[0] == "FAULT"
              and verdict[1] == refused.get("error") == expected,
              f"{name} checks: native Motion bitwise up to the finishing step "
              f"{equal}{'' if equal else f' {first}'}; there: {verdict}; the Arm refused it "
              f"with {refused.get('error')}")
        result = {"native_at_finish": list(verdict) if verdict else None,
                  "refused": refused.get("error")}
    equal, where = fci.replay(r["server"].arm.log, r["server"].arm.model)
    check(equal, f"{name} replay: {'bitwise' if equal else where}")
    return {**result, "sequences": bool(same_received and same_applied)}


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    report = {"mj_franka": mj_franka.__version__, "mujoco": mujoco.__version__, "cases": {}}
    position = {"mode": "position", "motions": 2}
    hashes = {}
    for name, realtime in (("P", False), ("P2", False), ("PR", True)):
        r = libfranka_case(name, position, realtime)
        hashes[name] = digest(r["rows"])
        report["cases"][name] = {"steps": int(len(r["rows"]["tag"])),
                                 "trace_sha256": hashes[name]}
    check(len(set(hashes.values())) == 1, f"repeat: P, P2 and PR traces {hashes}")

    r = libfranka_case("V", {"mode": "velocity", "motions": 1})
    report["cases"]["V"] = {"steps": int(len(r["rows"]["tag"])),
                            "trace_sha256": digest(r["rows"])}
    r = libfranka_case("X", {"mode": "position", "motions": 1, "refuse": True})
    report["cases"]["X"] = {"steps": int(len(r["rows"]["tag"]))}

    for name, mode in (("T1", "torque"), ("T2", "position")):
        report["cases"][name] = termination(name, mode)

    for name, case, defect in (
            ("N1", position, {"_joint_position_control": track_as_hold}),
            ("N2", {"mode": "velocity", "motions": 1},
             {"_joint_velocity_control": q_d_from_measured})):
        r = libfranka_case(name, case, defect=defect)
        segs = [s for s in r["server"].arm.log["segments"] if s["kind"] == fci.JOINT]
        r["joint"] = segs
        equal, first, _ = native_all(r, case["mode"])
        check(not equal and bool(segs), f"detected {name}: native Motion differs at {first}")
        report["cases"][name] = {"detected": not equal}

    report["failures"] = failures
    Path(sys.argv[1]).write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"{len(failures)} failure(s); report: {sys.argv[1]}")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
