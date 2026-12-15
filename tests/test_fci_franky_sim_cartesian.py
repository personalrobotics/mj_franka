"""Cartesian pose and velocity motion generators through franky-sim, to unchanged clients
(#58, PR 6).

    python tests/test_fci_franky_sim_cartesian.py <report.json>

Needs Linux x86-64 and tests/requirements-fci-franky-sim.txt. Each case serves a fresh FR3 (the
packaged model, at home) in-process on loopback; each client runs in a subprocess and imports
nothing from mj_franka. The harness (run, received commands, the native joint Motion) is
tests/test_fci_franky_sim_joint.py's.

Cases:
  CP   two Cartesian pose motions (tests/fci_cartesian_libfranka_client.py, pylibfranka 0.21.3)
  CP2  CP again
  CV   one Cartesian velocity motion
  CT   one Cartesian pose motion after setEE: NE_T_EE 10 cm along z, turned pi/6 about z
  W    franky 2.1.0's examples/waypoints.py (tests/fci_waypoints_franky_client.py): a joint
       waypoint motion, then three relative Cartesian waypoints with relative elbows
  FC   franky (tests/fci_cartesian_franky_client.py): an absolute Cartesian motion with an
       elbow, a relative one with an ee_frame offset, and a Cartesian velocity motion, each a
       Move after the one before; the server paced to 1 ms
  FX   franky 2.1.0's examples linear.py, asynchronous.py (a motion replaced by another while
       it runs) and velocity_control.py (tests/fci_franky_examples_client.py), each on its own
       connection; the server paced to 1 ms, as their wall-clock sleeps need
Negative controls, deliberate defects that the native check must detect:
  N3   CT's segment against a native CartesianMotion without the tool (no new run)
  N4   CV with the Cartesian desired state restarted from the measured pose before every
       command, as franky-sim's own trackers have it; the Arm's checks off
  N4c  N4's defect with the Arm's checks on (#79): the Arm refuses it

The native reference. A native mj_franka CartesianMotion (no filter and no rate limiter: the
client shaped the command already), with the segment's NE_T_EE, started from each Cartesian
segment's logged start state and stepped with the commands the Arm applied (each checked against
what the client sent); the last, the finishing command, with finished set. Its checks (Cartesian
velocity, acceleration and jerk, the elbow's, the inverse kinematics', the joints') all run: the
Arm does not apply them (#79), so a native check that trips is a client command a robot would
reject, and a native motion that stays running through a Move is one whose commands are
continuous by the robot's own limits, including at the Move's first command.

Declared before the first run. For CP, CP2, CV and CT:
  client     exits 0; every motion completes and the robot is Idle after it
  lockstep   no cycle lost; within a motion, consecutive steps answer consecutive states; the
             command each step applied is the one the client sent for that message_id, bitwise
  segments   one joint segment per motion, with the motion's generator
  native     each segment equals the native CartesianMotion bitwise at every step: q, dq, the
             applied torque, q_d, dq_d and O_T_EE_c; it stays running and finishes (FINISHED)
             at the finishing command; every inverse kinematics solve converged
  echo       the first state of each motion carries the start's O_T_EE_c (forward of the
             measured joints, with the tool) and zero O_dP_EE_c; every state after a Cartesian
             step carries the Arm's O_T_EE_c, O_dP_EE_c, O_ddP_EE_c, elbow_c, q_d, dq_d and
             tau_J_d, rounded to float32
  reached    pose: the last O_T_EE_c is the finishing command, bitwise, and the measured end
             effector is within 5 mm of it; velocity: the desired pose moved by the sum of the
             sent twists times 1 ms, within 1e-9 m and 1e-9 rad
  replay     mj_franka.fci.replay(log) bitwise
For CT also:
  tool       the published NE_T_EE is the tool; the start O_T_EE_c equals the tool-less one
             times the tool within 1e-12
For W:
  franky     both motions complete; the joint motion ends within 1e-2 rad of its last
             waypoint; the robot reports no error
  server     no cycle lost; two joint segments, position then cartesian_pose; the first equals
             the native Motion and the second the native CartesianMotion, bitwise, both FINISHED
  elbow      every Cartesian step's q_d[2] is its commanded elbow, bitwise; the last elbow is
             the start's q3 (as franky read it, float32) less 0.2, within 1e-4 rad
  reached    the last O_T_EE_c is the start's moved by [0.08, 0.1, -0.12] m in the end
             effector's frame, rotation unchanged, within 1e-4 m and 1e-4 rad
  replay     bitwise
For FC:
  franky     all three complete; no error
  segments   three Cartesian segments: cartesian_pose, cartesian_pose, cartesian_velocity
  native     each segment bitwise and FINISHED, as above
  start      each pose segment's first command is within 1e-6 m and 1e-6 rad of the
             O_T_EE_c published at its start
  absolute   after it, O_T_EE_c is the target (O_T_EE_c before + [0.04, 0.03, 0] m, same
             rotation) and elbow_c[0] the elbow before + 0.1, within 1e-4
  ee_frame   its last O_T_EE_c is S * F * Rz(0.3) * F^-1, S the O_T_EE_c published at its start
             and F 10 cm along x, within 1e-4
  between    reported, not gated: how far each Move's start O_T_EE_c is from the last one of
             the Move before (the arm's tracking lag when that Move ended)
  replay     bitwise
For FX:
  franky     the three examples complete; no error
  segments   position, cartesian_pose, cartesian_pose (linear.py); cartesian_pose
             (asynchronous.py: the replaced motion and its replacement share one Move);
             position, velocity, position, cartesian_velocity (velocity_control.py)
  native     every joint segment equals the native Motion, every Cartesian one the native
             CartesianMotion, bitwise, each FINISHED
  linear     the forward Move's last O_T_EE_c is its start's moved 0.2 m along the end
             effector's y, and the backward Move's its start's moved back; within 1e-4 m and
             1e-4 rad. (Amended after run 2, see below; the declared check compared the
             client's reads.)
  replay     bitwise
Together:
  repeat     CP and CP2 give the same trace (commands, q, dq, applied torque, load), bitwise
  detected   N3 and N4 differ from the native CartesianMotion
  refused    N4c: the client's Move raises "motion aborted by reflex" with exactly
             cartesian_motion_generator_acceleration_discontinuity; the Arm's error is that
             name; one reflex abort; segments [cartesian_velocity, reflex]
             (added with the amendment for #79 below)

Revised while run 1 (runs/20261213T234547Z-pr6-test) was in flight, before any of its output
was read: W's and FC's end-pose and elbow tolerances were 1e-6 m and rad (W's elbow 1e-9 rad).
franky runs libfranka's 100 Hz low-pass filter on its commands (limit_rate off), so the last
commanded pose lags its target by about tau^3 times the jerk (tau = 1.6 ms; about 3e-6 m at
franky's jerk limit times 0.1), more than 1e-6. They are 1e-4. FX was added.

Amended after run 1 (runs/20261213T234547Z-pr6-test; its other checks passed):
- FC's preempted motion is gone; FX's asynchronous.py covers preemption. The test server ran
  unpaced, so the 5 cm motion ended within the client's 0.4 s sleep and its replacement came as
  a fifth Move. A preemption by wall clock needs periods that match it: FC and FX now run
  paced, as the shim does by default.
- FC's ee_frame check was 7.98e-4 m and 5.13e-3 rad from its prediction, which had two faults.
  Its offset lay along the rotation axis, so the end effector could not swing and the check
  could not tell the offset from none: it is now along x. And its reference was the O_T_EE_c
  read before the Move, the last desired pose of the Move before. A Move starts from the
  measured pose (a native CartesianMotion's start, and what franky reads), which still lagged
  that pose by the tracking error. The reference is now the O_T_EE_c published at the Move's
  start, and the gap between Moves is reported (between).
- W's elbow was 2.7e-9 rad from the prediction: within the revised 1e-4, outside 1e-9.

Run 2 (runs/20261213T235020Z-pr6-test): FC, E4 and the rest passed; FX failed two checks.
- FX native: velocity_control.py's two JointMotions faulted the native Motion at their first
  command (joint_motion_generator_velocity_discontinuity). A shim defect: begin() republished
  the Cartesian start but not the joint one, so the Move's first state carried the last Move's
  q_d while the Arm restarted from the measured joints. franky continued from the former; the
  tracking lag between them reached the server as a 1 ms step. Fixed in the shim; check
  unchanged.
- FX linear: 4.2e-4 m and 3.2e-3 m from the client-read targets (5.2e-3 and 6.0e-3 rad). The
  same effect FC's ee_frame check showed in run 1: each Move starts at the measured pose, and
  physics pauses between Moves, so the arm's lag when a Move ends stays and a chain of relative
  Moves inherits it. The check now takes each Move's start, as FC's does; the drift the client
  sees is reported (drift).

Amended for #79 (the Arm runs the motion generator checks), after run
runs/20261215T174521Z-i79 failed "N4 client: exits 0" and passed every other check: the Arm
refused N4's first discontinuous command (cartesian_motion_generator_acceleration_discontinuity),
so the Move raised before N4 could complete. Not predicted. N4 tests the native check's
sensitivity, so it now runs with the Arm's checks off (unchanged otherwise); N4c, declared
before its first run, keeps the checks on and expects the refusal.

Writes the report (deterministic: steps, hashes, outcomes) and exits 1 on any failure.
"""

import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

import mj_franka
from mj_franka import fci
from mj_franka import fci_franky_sim as fs

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_fci_franky_sim_joint as joint  # noqa: E402  (the harness)

check, f32, failures = joint.check, joint.f32, joint.failures
CARTESIAN = (fci.CARTESIAN_POSE, fci.CARTESIAN_VELOCITY)
LAST = np.array([0.4, -0.3, 0.1, -2.3, 0.0, 2.2, 0.5])  # waypoints.py's last joint waypoint
ECHO = ("O_T_EE_c", "O_dP_EE_c", "O_ddP_EE_c", "elbow_c")


def rz(a):
    m = np.eye(4)
    m[:2, :2] = [[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]
    return m


def translate(v):
    m = np.eye(4)
    m[:3, 3] = v
    return m


TOOL = translate([0.0, 0.0, 0.1]) @ rz(math.pi / 6)


def angle(a, b):
    """The rotation angle between two poses' rotations (rad)."""
    c = (np.trace(a[:3, :3].T @ b[:3, :3]) - 1.0) / 2.0
    return float(math.acos(min(1.0, max(-1.0, c))))


def cartesian_segments(r):
    return [s for s in r["server"].arm.log["segments"] if s.get("generator") in CARTESIAN]


def native_cartesian(segment, model, ne_t_ee=None, finished=True):
    """The native CartesianMotion on the commands the segment applied, the last with finished.

    Returns (equal, first, verdict) as joint.native does: equal when every step equals the
    Arm's bitwise (q, dq, applied torque, q_d, dq_d, O_T_EE_c) and the native motion ran
    through the last; verdict its status, reason and max |dq_d| at the last command. A check
    that faults the last command before its physics step leaves that step uncompared."""
    kind = segment["generator"]
    data = mujoco.MjData(model)
    mujoco.mj_setState(model, data, segment["start"], fci._STATE)
    mujoco.mj_forward(model, data)
    pose = kind == fci.CARTESIAN_POSE
    config = mj_franka.CartesianConfig(mj_franka.CartesianType.POSE if pose
                                       else mj_franka.CartesianType.VELOCITY)
    config.cutoff_frequency, config.limit_rate = 1000.0, False
    config.NE_T_EE = np.ascontiguousarray(segment["ne_t_ee"] if ne_t_ee is None else ne_t_ee)
    motion = mj_franka.CartesianMotion(fci._panda(model, "fr3", segment["upper"], True), config)
    motion.start(data)
    log = segment["cartesian"]
    n, k, parts = len(log), 0, []
    while k < n and motion.status == mj_franka.MotionStatus.RUNNING:
        has = log[k]["elbow"] is not None
        j = k
        while j < n and (log[j]["elbow"] is not None) == has:
            j += 1
        commands = np.array([fci._matrix(x["command"]) if pose else x["command"]
                             for x in log[k:j]])
        elbows = np.array([x["elbow"] for x in log[k:j]]) if has else None
        parts.append(motion.run(data, commands, elbows, finished and j == n))
        k = j
    t = {key: np.concatenate([p[key] for p in parts]) for key in parts[0]} if parts else {}
    m = len(t.get("status", []))
    if not m:
        return False, (0, "no native step"), None
    verdict = (motion.status.name, motion.reason, float(np.max(np.abs(t["dq_d"][-1]))))
    running = int(mj_franka.MotionStatus.RUNNING)
    if m < n or np.any(t["status"][:-1] != running):
        return False, (m - 1, f"native {verdict[0]}: {verdict[1]}"), verdict
    rows = {key: np.array(v) for key, v in segment["rows"].items()}
    o_t_ee_c = np.array([x["O_T_EE_c"] for x in log])
    native_cols = t["O_T_EE_c"].transpose(0, 2, 1).reshape(m, 16)
    compared = m - 1 if motion.reason.startswith(("cartesian_motion_generator_",
                                                  "no inverse")) else m
    for field, value, ref in (("q", t["q"], rows["q"]), ("dq", t["dq"], rows["dq"]),
                              ("applied", t["tau"], rows["applied"]),
                              ("q_d", t["q_d"], rows["command"][:, :7]),
                              ("dq_d", t["dq_d"], rows["command"][:, 7:]),
                              ("O_T_EE_c", native_cols, o_t_ee_c)):
        diff = np.nonzero(np.any(value[:compared] != ref[:compared], axis=1))[0]
        if len(diff):
            return False, (int(diff[0]), field), verdict
    return True, None, verdict


def natives(segments, model):
    """native_cartesian over segments: (all equal, first difference, verdicts)."""
    verdicts = []
    for i, seg in enumerate(segments):
        equal, first, verdict = native_cartesian(seg, model)
        verdicts.append(verdict)
        if not equal:
            return False, (i, *first), verdicts
    finished = all(v and v[0] == "FINISHED" for v in verdicts)
    return bool(segments) and finished, None if segments else "no segment", verdicts


def converged(segments):
    return all(x["ik"][0] for s in segments for x in s["cartesian"])


def libfranka_case(name, case, defect=None):
    r = joint.run(name, "fci_cartesian_libfranka_client.py", [json.dumps(case)],
                  defect=defect)
    r["cartesian"] = cartesian_segments(r)
    c, rows, pub, mode = r["client"], r["rows"], r["published"], case["mode"]
    if defect or c is None:
        return r
    kind = fci.CARTESIAN_POSE if mode == "pose" else fci.CARTESIAN_VELOCITY
    outcomes = json.loads(str(c["outcomes"]))
    done = all(outcomes.get(f"motion{k}") == "completed" and outcomes.get(f"mode{k}") == "Idle"
               for k in range(case["motions"]))
    check(done, f"{name} motions: "
          f"{ {k: v for k, v in outcomes.items() if not k.startswith('after')} }")

    tags = rows["tag"]
    segs = r["cartesian"]
    sent = {int(m): c["sent"][i] for i, m in enumerate(c["message_id"])}
    motion_of = {int(m): int(k) for m, k in zip(c["message_id"], c["motion"])}
    motions = np.array([motion_of.get(int(t), -1) for t in tags])
    steps = [int(np.sum(motions == k)) for k in range(case["motions"])]
    consecutive = all(np.all(np.diff(tags[motions == k][1:]) == 1) for k in range(len(steps)))
    applied = [x["command"] for s in segs for x in s["cartesian"]]
    matched = len(applied) == len(tags) and all(
        int(t) in sent and np.array_equal(sent[int(t)], a) for t, a in zip(tags, applied))
    check(r["server"].counts["lost"] == 0 and consecutive and matched and sum(steps) == len(tags),
          f"{name} lockstep: {r['server'].counts['lost']} lost; steps per motion {steps}; "
          f"consecutive {consecutive}; commands matched {matched}")
    generators = [s.get("generator") for s in r["server"].arm.log["segments"]]
    check(generators == [kind] * case["motions"], f"{name} segments: {generators}")
    equal, first, verdicts = natives(segs, r["server"].arm.model)
    check(equal and converged(segs), f"{name} native: CartesianMotion bitwise and FINISHED "
          f"{equal}" + ("" if equal else f" (first difference {first})")
          + f"; IK converged {converged(segs)}; at each finish {verdicts}")

    bad, checked, starts = [], 0, []
    for k, seg in enumerate(segs):
        i = int(np.nonzero(c["motion"] == k)[0][0])
        starts.append(np.array_equal(c["O_T_EE_c"][i], f32(seg["O_T_EE_c"]))
                      and not np.any(c["O_dP_EE_c"][i]))
    for i, m in enumerate(c["message_id"]):
        s = pub[int(m)]
        if s["_segment"] != fci.JOINT or s["_desired"] is None:
            continue
        checked += 1
        expect = {f: s[f] for f in ECHO}
        expect.update(q_d=s["_desired"][0], dq_d=s["_desired"][1], tau_J_d=s["_published"])
        for f, v in expect.items():
            if not np.array_equal(c[f][i], f32(v)):
                bad.append((int(m), f))
    check(all(starts) and checked > 0 and not bad,
          f"{name} echo: start states {starts}; {checked} states after a Cartesian step, "
          f"{len(bad)} mismatches" + (f", first {bad[0]}" if bad else ""))

    reached = []
    for k, seg in enumerate(segs):
        log = seg["cartesian"]
        if kind == fci.CARTESIAN_POSE:
            last = np.array_equal(log[-1]["O_T_EE_c"], log[-1]["command"])
            after = np.array(outcomes[f"after{k}"]["O_T_EE"]).reshape(4, 4, order="F")
            target = fci._matrix(log[-1]["command"])
            gap = float(np.linalg.norm(after[:3, 3] - target[:3, 3]))
            reached.append(last and gap <= 5e-3)
            print(f"{name} motion {k}: measured end effector {gap:.2e} m from the last command")
        else:
            twists = np.array([x["command"] for x in log])
            start, end = fci._matrix(seg["O_T_EE_c"]), fci._matrix(log[-1]["O_T_EE_c"])
            moved = end[:3, 3] - start[:3, 3]
            want = np.sum(twists[:, :3], axis=0) * 1e-3
            turn = math.atan2(end[1, 0], end[0, 0]) - math.atan2(start[1, 0], start[0, 0])
            err = (float(np.max(np.abs(moved - want))),
                   abs(turn - float(np.sum(twists[:, 5]) * 1e-3)))
            reached.append(err[0] <= 1e-9 and err[1] <= 1e-9)
            print(f"{name} motion {k}: desired displacement error {err[0]:.2e} m, "
                  f"turn error {err[1]:.2e} rad")
    check(all(reached), f"{name} reached: {reached}")
    equal, where = fci.replay(r["server"].arm.log, r["server"].arm.model)
    check(equal, f"{name} replay: bitwise" + ("" if equal else f"; first difference {where}"))
    return r


def restart_from_measured(self, command, pose):
    """N4's defect: the Cartesian desired state restarted at the measured joints each period."""
    self.arm._rest_cartesian(self.arm.state()["q"])
    CARTESIAN_HANDLER(self, command, pose)


def restart_unchecked(self, command, pose):
    """N4: restart_from_measured with the Arm's motion generator checks off."""
    self.arm.check_commands = False
    restart_from_measured(self, command, pose)


CARTESIAN_HANDLER = fs._Robot.cartesian


def waypoints(report):
    r = joint.run("W", "fci_waypoints_franky_client.py", [])
    c = r["client"] or {}
    q = np.array(c.get("q_after_joint", [np.nan] * 7))
    error = float(np.max(np.abs(q - LAST)))
    check(c.get("joint") == "completed" and error <= 1e-2 and c.get("cartesian") == "completed"
          and c.get("has_errors") is False,
          f"W franky: joint motion {c.get('joint')}, max |q - last waypoint| {error:.2e} rad; "
          f"Cartesian motion {c.get('cartesian', '')[:80]!r}; errors {c.get('has_errors')}")
    segs = r["server"].arm.log["segments"]
    generators = [s.get("generator") for s in segs]
    model = r["server"].arm.model
    ok = generators == [fci.POSITION, fci.CARTESIAN_POSE]
    if ok:
        j_equal, j_first, j_verdict = joint.native(segs[0], model, "position")
        c_equal, c_first, c_verdicts = natives([segs[1]], model)
        j_equal = j_equal and j_verdict is not None and j_verdict[0] == "FINISHED"
    else:
        j_equal = c_equal = False
        j_first = c_first = j_verdict = c_verdicts = None
    check(r["server"].counts["lost"] == 0 and ok and j_equal and c_equal
          and converged(segs[1:]),
          f"W server: {r['server'].counts['lost']} lost; segments {generators}; joint native "
          f"{'bitwise' if j_equal else j_first} {j_verdict}; Cartesian native "
          f"{'bitwise' if c_equal else c_first} {c_verdicts}")
    if ok:
        log = segs[1]["cartesian"]
        pinned = all(x["elbow"] is None or row[2] == x["elbow"][0]
                     for x, row in zip(log, segs[1]["rows"]["command"]))
        with_elbow = sum(x["elbow"] is not None for x in log)
        e_want = float(f32(segs[1]["held"][2])) - 0.2
        e_got = log[-1]["elbow"][0] if log[-1]["elbow"] is not None else np.nan
        check(pinned and with_elbow == len(log) and abs(e_got - e_want) <= 1e-4,
              f"W elbow: {with_elbow}/{len(log)} commands with an elbow, q_d[2] pinned to it "
              f"{pinned}; last elbow {e_got!r}, start q3 - 0.2 = {e_want!r}")
        start, end = fci._matrix(segs[1]["O_T_EE_c"]), fci._matrix(log[-1]["O_T_EE_c"])
        want = start @ translate([0.08, 0.1, -0.12])
        gap = float(np.max(np.abs(end[:3, 3] - want[:3, 3])))
        turn = angle(end, start)
        check(gap <= 1e-4 and turn <= 1e-4,
              f"W reached: {gap:.2e} m from the start moved by the waypoints; rotation "
              f"{turn:.2e} rad")
    equal, where = fci.replay(r["server"].arm.log, model)
    check(equal, f"W replay: {'bitwise' if equal else where}")
    report["cases"]["W"] = {"generators": generators, "steps": int(len(r["rows"]["tag"]))}


def franky_cartesian(report):
    r = joint.run("FC", "fci_cartesian_franky_client.py", [], realtime=True)
    c = r["client"] or {"motions": []}
    moves = {m["name"]: m for m in c["motions"]}
    outcomes = {k: m["outcome"] for k, m in moves.items()}
    check(list(outcomes) == ["absolute", "tool", "velocity"]
          and all(v == "completed" for v in outcomes.values()) and c.get("has_errors") is False,
          f"FC franky: {outcomes}; errors {c.get('has_errors')}")
    segs = r["server"].arm.log["segments"]
    generators = [s.get("generator") for s in segs]
    check(generators == [fci.CARTESIAN_POSE, fci.CARTESIAN_POSE, fci.CARTESIAN_VELOCITY],
          f"FC segments: {generators}")
    model = r["server"].arm.model
    carts = cartesian_segments(r)
    equal, first, verdicts = natives(carts, model)
    check(equal and converged(carts), f"FC native: bitwise and FINISHED {equal}"
          + ("" if equal else f" (first difference {first})") + f"; at each finish {verdicts}")
    starts = []
    for s in carts:
        if s["generator"] != fci.CARTESIAN_POSE:
            continue
        a, b = fci._matrix(s["O_T_EE_c"]), fci._matrix(s["cartesian"][0]["command"])
        starts.append((float(np.max(np.abs(a[:3, 3] - b[:3, 3]))), angle(a, b)))
    check(starts and all(d <= 1e-6 and t <= 1e-6 for d, t in starts),
          f"FC start: first pose command from the start O_T_EE_c (m, rad) {starts}")
    if "absolute" in moves:
        m = moves["absolute"]
        before, after = np.array(m["before"]["O_T_EE_c"]), np.array(m["after"]["O_T_EE_c"])
        want = before.copy()
        want[:3, 3] += [0.04, 0.03, 0.0]
        gap = float(np.max(np.abs(after[:3, 3] - want[:3, 3])))
        turn = angle(after, want)
        de = abs(m["after"]["elbow_c"] - (m["before"]["elbow_c"] + 0.1))
        check(gap <= 1e-4 and turn <= 1e-4 and de <= 1e-4,
              f"FC absolute: {gap:.2e} m, {turn:.2e} rad from the target; elbow {de:.2e} rad")
    if len(carts) == 3:
        start = fci._matrix(carts[1]["O_T_EE_c"])
        end = fci._matrix(carts[1]["cartesian"][-1]["O_T_EE_c"])
        frame = translate([0.1, 0.0, 0.0])
        want = start @ frame @ rz(0.3) @ np.linalg.inv(frame)
        gap = float(np.max(np.abs(end[:3, 3] - want[:3, 3])))
        swing = float(np.linalg.norm(end[:3, 3] - start[:3, 3]))
        turn = angle(end, want)
        check(gap <= 1e-4 and turn <= 1e-4,
              f"FC ee_frame: {gap:.2e} m, {turn:.2e} rad from S F Rz(0.3) F^-1 (the end "
              f"effector swung {swing:.4f} m)")
    between = []
    for prev, seg in zip(carts, carts[1:]):
        a, b = fci._matrix(prev["cartesian"][-1]["O_T_EE_c"]), fci._matrix(seg["O_T_EE_c"])
        between.append((float(np.linalg.norm(a[:3, 3] - b[:3, 3])), angle(a, b)))
    print(f"FC between: each Move's start from the last O_T_EE_c of the Move before (m, rad) "
          f"{between}")
    equal, where = fci.replay(r["server"].arm.log, model)
    check(equal, f"FC replay: {'bitwise' if equal else where}")
    report["cases"]["FC"] = {"generators": generators, "between": between}


def all_natives(segments, model):
    """Every segment against its native reference: joint ones against Motion, Cartesian ones
    against CartesianMotion. Returns (all bitwise and FINISHED, verdicts)."""
    ok, verdicts = bool(segments), []
    for seg in segments:
        g = seg.get("generator")
        if g in CARTESIAN:
            equal, first, verdict = native_cartesian(seg, model)
        else:
            equal, first, verdict = joint.native(seg, model, g)
        verdicts.append(verdict if equal else ("differs", first, verdict))
        ok = ok and equal and verdict is not None and verdict[0] == "FINISHED"
    return ok, verdicts


def franky_examples(report):
    r = joint.run("FX", "fci_franky_examples_client.py", [], realtime=True)
    c = r["client"] or {}
    names = ("linear", "asynchronous", "velocity_control")
    check(all(c.get(n) == "completed" and c.get(f"{n}_errors") is False for n in names),
          f"FX franky: {[(n, c.get(n), c.get(n + '_errors')) for n in names]}")
    segs = r["server"].arm.log["segments"]
    generators = [s.get("generator") for s in segs]
    want = [fci.POSITION, fci.CARTESIAN_POSE, fci.CARTESIAN_POSE, fci.CARTESIAN_POSE,
            fci.POSITION, fci.VELOCITY, fci.POSITION, fci.CARTESIAN_VELOCITY]
    check(generators == want, f"FX segments: {generators}")
    model = r["server"].arm.model
    ok, verdicts = all_natives(segs, model)
    check(ok and converged(cartesian_segments(r)),
          f"FX native: bitwise and FINISHED {ok}; {verdicts}")
    if generators == want:
        errs = []
        for seg, offset in ((segs[1], translate([0.0, 0.2, 0.0])),
                            (segs[2], np.linalg.inv(translate([0.0, 0.2, 0.0])))):
            start = fci._matrix(seg["O_T_EE_c"])
            end, target = fci._matrix(seg["cartesian"][-1]["O_T_EE_c"]), start @ offset
            errs.append((float(np.max(np.abs(end[:3, 3] - target[:3, 3]))), angle(end, target)))
        check(all(d <= 1e-4 and t <= 1e-4 for d, t in errs),
              f"FX linear: each Move's end from its start moved by its offset (m, rad) {errs}")
    if all(k in c for k in ("linear_start", "linear_backward")):
        a, b = np.array(c["linear_start"]), np.array(c["linear_backward"])
        drift = (float(np.linalg.norm(a[:3, 3] - b[:3, 3])), angle(a, b))
        print(f"FX drift: linear.py's O_T_EE_c read before and after the round trip (m, rad) "
              f"{drift}")
        report["cases"]["FX_drift"] = drift
    equal, where = fci.replay(r["server"].arm.log, model)
    check(equal, f"FX replay: {'bitwise' if equal else where}")
    report["cases"]["FX"] = {"generators": generators}


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    report = {"mj_franka": mj_franka.__version__, "mujoco": mujoco.__version__, "cases": {}}
    pose = {"mode": "pose", "motions": 2}
    hashes = {}
    for name in ("CP", "CP2"):
        r = libfranka_case(name, pose)
        hashes[name] = joint.digest(r["rows"])
        report["cases"][name] = {"steps": int(len(r["rows"]["tag"])),
                                 "trace_sha256": hashes[name]}
    check(len(set(hashes.values())) == 1, f"repeat: CP and CP2 traces {hashes}")

    r = libfranka_case("CV", {"mode": "velocity", "motions": 1})
    report["cases"]["CV"] = {"steps": int(len(r["rows"]["tag"])),
                             "trace_sha256": joint.digest(r["rows"])}

    tool = fci._cols(TOOL).tolist()
    r = libfranka_case("CT", {"mode": "pose", "motions": 1, "tool": tool})
    report["cases"]["CT"] = {"steps": int(len(r["rows"]["tag"])),
                             "trace_sha256": joint.digest(r["rows"])}
    segs = r["cartesian"]
    if segs:
        arm, seg = r["server"].arm, segs[0]
        plain = mj_franka.CartesianMotion(fci._panda(arm.model, "fr3", seg["upper"], True),
                                          mj_franka.CartesianConfig())
        want = np.asarray(plain.forward(seg["held"])) @ TOOL
        err = float(np.max(np.abs(fci._matrix(seg["O_T_EE_c"]) - want)))
        published = np.array_equal(arm.state()["NE_T_EE"], fci._cols(TOOL))
        check(published and err <= 1e-12,
              f"CT tool: NE_T_EE published {published}; start O_T_EE_c {err:.1e} from the "
              f"tool-less pose times the tool")
        equal, first, _ = native_cartesian(seg, arm.model, ne_t_ee=np.eye(4))
        check(not equal, f"detected N3: native without the tool differs at {first}")
        report["cases"]["N3"] = {"detected": not equal}

    waypoints(report)
    franky_cartesian(report)
    franky_examples(report)

    r = libfranka_case("N4", {"mode": "velocity", "motions": 1},
                       defect={"cartesian": restart_unchecked})
    equal, first, _ = natives(r["cartesian"], r["server"].arm.model)
    check(not equal and bool(r["cartesian"]), f"detected N4: native differs at {first}")
    report["cases"]["N4"] = {"detected": not equal}

    error = "cartesian_motion_generator_acceleration_discontinuity"
    r = joint.run("N4c", "fci_cartesian_libfranka_client.py",
                  [json.dumps({"mode": "velocity", "motions": 1})],
                  defect={"cartesian": restart_from_measured}, fails=True)
    server = r["server"]
    kinds = [(s["kind"], s.get("generator")) for s in server.arm.log["segments"]]
    raised = "motion aborted by reflex" in r["stderr"] and f'["{error}"]' in r["stderr"]
    refused = (raised and server.arm._error == error and server.counts["reflex_aborts"] == 1
               and kinds == [(fci.JOINT, fci.CARTESIAN_VELOCITY), (fci.REFLEX, None)])
    check(refused, f"N4c refused: client raised with [{error}] {raised}; Arm error "
          f"{server.arm._error!r}; reflex aborts {server.counts['reflex_aborts']}; "
          f"segments {kinds}")
    report["cases"]["N4c"] = {"refused": refused}

    report["failures"] = failures
    Path(sys.argv[1]).write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"{len(failures)} failure(s); report: {sys.argv[1]}")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
