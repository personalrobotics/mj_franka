"""The server-neutral FCI backend core (mj_franka.fci, issue #58), from an installed wheel, on
both packaged robots. No FCI server is involved: the test plays the server's part.

    python tests/test_fci_core.py <report.json>

One session per robot, on the packaged model with a table, driven as a server would drive it.
setCollisionBehavior sets contact at 5 and the reflex at 20. Then:
1. hold 200 periods;
2. track a joint 1 sweep (q_d, dq_d) for 1000 periods;
3. torque control: a client's joint impedance law (K 600, D 50 on every joint, plus Coriolis)
   lowers joint 2's target at 0.01 rad/s onto the table, until the reflex;
4. 200 periods with the client still sending torques;
5. recover();
6. hold 300 periods;
7. lift: track joint 2 back 0.02 rad over 300 periods (amended in #112, below);
8. track joint 1 back over 1000 periods.

Declared before the first run:
  no server    importing mj_franka.fci imports no franka_sim, franky_sim or franky module
  segments     the session runs as joint, torque, reflex, joint segments, in that order
  reflex       the torque segment ends on the reflex; contact flags are raised first; after it
               the collision flags name the channel; recover() clears the flags
  ignored      every command applied during the reflex is the held position; a second session
               that sends zero torque there instead of 5 N m gives the same reflex segment,
               bitwise (amended after run 1, below); the arm's settling speed is reported
  subsequent   the final sweep tracks: |q - q_d| <= 1e-2 rad on joint 1 at its end
  replay       mj_franka.fci.replay(log) repeats every segment from its logged start state with
               JointImpedance and TorqueControl alone: every period's q, dq, applied torque and
               load equal, bitwise
  kinematics   O_T_EE (the robot model's kinematics) equals the MuJoCo flange (link7 + 0.107 m)
               composed with F_T_EE within 1e-12 m and 1e-12, at the start and at the reflex;
               m_ee is 0.76 kg (hand and fingers)
  wrench       during the press, the hand's force on the table points down (O_F_ext_hat_K
               z < 0, libfranka's sign: the robot's force on the environment is positive)
               where the reflex's wrench is largest. Amended in #58 PR 4: it was declared as
               the table's force on the hand (z > 0), mj_franka's own sign, before the fields
               took libfranka 0.21.3's documented sign; the measured magnitude is unchanged
  repeat       the report is the same, byte for byte, on a second run on the same build

Run 1 (macOS arm64): every check passed except one, declared then as "torques sent during the
reflex move nothing (|dq| <= 1e-3 rad/s for the last 100 of those periods)". The Panda gave
4.4e-3 rad/s. Diagnosis: sending 0 instead of 5 N m changed nothing, and every applied command
was the held position. The motion is the hold settling after the press: the Panda model has no
joint damping or friction, and it falls below 6e-5 rad/s after 500 periods. The check measured
settling, not whether commands were ignored, so it became "ignored" above.

Amended in #112: step 7 is new. The press leaves the hand resting on the table, and step 8 swept
it sideways from there: the fingertips started 0.09 to 0.17 mm above the table on the earlier hand
model, whose fingers sat 10 mm past their closed limit. With the fingers at their limit (#112) a
fingertip starts 1 to 5 nm above it, grazes it during the sweep (by 40 nm on the Panda), and the
Panda's sweep ended on a second reflex. The check is of recovery and tracking in free space, so
the hand now lifts clear first; the declared checks are unchanged.

Writes the report and exits 1 on any failure.
"""

import hashlib
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

from mj_franka import fci
import mj_franka

failures = []
K, D = 600.0, 50.0


def check(ok, what):
    print(("PASS " if ok else "FAIL ") + what)
    if not ok:
        failures.append(what)


def scene(robot):
    spec = mujoco.MjSpec.from_file(str(mj_franka.models.path(robot)))
    spec.worldbody.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                            size=[0.2, 0.2, 0.245], pos=[0.55, 0.0, 0.245])
    return spec.compile()


def ee_agreement(arm):
    s = arm.state()
    m, d = arm.model, arm.data
    b = m.body("link7").id
    rot = d.xmat[b].reshape(3, 3)
    o_t_f = np.eye(4)
    o_t_f[:3, :3], o_t_f[:3, 3] = rot, d.xpos[b] + 0.107 * rot[:, 2]
    mj = o_t_f @ fci._matrix(s["F_T_EE"])
    dh = fci._matrix(s["O_T_EE"])
    return max(np.abs(mj - dh).max(), 0.0)


def sweep(q0, amplitude, n):
    t = np.arange(1, n + 1) / n
    s = np.sin(np.pi * t / 2) ** 2
    ds = np.pi / 2 * np.sin(np.pi * t) / (n * 1e-3)
    q_d = q0 + np.outer(s, amplitude)
    dq_d = np.outer(ds, amplitude)
    return q_d, dq_d


def coriolis(arm):
    d = arm.data
    return d.qfrc_bias[:7] - d.qfrc_gravcomp[:7]


def session(robot, report, sent=5.0):
    model = scene(robot)
    arm = fci.Arm(robot, model=model)
    arm.set_collision_behavior([5.0] * 7, [20.0] * 7, [5.0] * 6, [20.0] * 6)
    q0 = arm.state()["q"].copy()
    start_error = ee_agreement(arm)
    tag = 0

    def step():
        nonlocal tag
        tag += 1
        return arm.step(tag)

    for _ in range(200):
        step()
    amplitude = np.array([0.2, 0, 0, 0, 0, 0, 0])
    q_d, dq_d = sweep(q0, amplitude, 1000)
    for k in range(1000):
        arm.track(q_d[k], dq_d[k])
        step()

    # The client's torque law, from the published state, as a libfranka client computes it.
    target = arm.state()["q"].copy()
    contact_before = False
    peak = (0.0, None)
    for k in range(20000):
        if k >= 500:
            target[1] += 1e-5
        s = arm.state()
        arm.torque(K * (target - s["q"]) - D * s["dq"] + coriolis(arm))
        s = step()
        if s["_reflex"]:
            break
        contact_before |= bool(np.any(s["joint_contact"]) or np.any(s["cartesian_contact"]))
        use = np.max(np.abs(s["tau_ext_hat_filtered"]))
        if use > peak[0]:
            peak = (use, s["O_F_ext_hat_K"].copy())
    reflex = arm.state()
    reflex_error = ee_agreement(arm)
    check(reflex["_reflex"], f"{robot} reflex: the torque segment ended on the reflex at period "
          f"{reflex['_period']}")
    check(contact_before, f"{robot} reflex: contact flags were raised before the reflex")
    named = [i for i, v in enumerate(np.concatenate([reflex["joint_collision"],
                                                       reflex["cartesian_collision"]])) if v]
    check(bool(named), f"{robot} reflex: collision flags name channels {named}")
    check(peak[1] is not None and peak[1][2] < 0,
          f"{robot} wrench: the hand's force on the table points down "
          f"(z {peak[1][2] if peak[1] is not None else float('nan'):.3f} N)")

    speeds = []
    for k in range(200):
        arm.torque(np.full(7, sent))  # ignored until recovery
        s = step()
        speeds.append(np.abs(s["dq"]).max())
    held = arm.log["segments"][-1]
    commands = np.array(held["rows"]["command"])
    if sent:
        check(np.all(commands[:, :7] == held["held"]) and np.all(commands[:, 7:] == 0),
              f"{robot} ignored: the {len(commands)} commands applied during the reflex are the "
              f"held position (settling: max |dq| {max(speeds[:100]):.1e}, then "
              f"{max(speeds[100:]):.1e} rad/s)")

    arm.recover()
    for _ in range(300):
        s = step()
    check(not np.any(s["joint_collision"]) and not np.any(s["cartesian_collision"])
          and not s["_reflex"], f"{robot} recover: flags cleared, holding")
    q_d, dq_d = sweep(s["q"].copy(), np.array([0, -0.02, 0, 0, 0, 0, 0]), 300)
    for k in range(300):
        arm.track(q_d[k], dq_d[k])
        s = step()
    q1 = s["q"].copy()
    q_d, dq_d = sweep(q1, -amplitude, 1000)
    for k in range(1000):
        arm.track(q_d[k], dq_d[k])
        s = step()
    error = abs(s["q"][0] - q_d[-1][0])
    check(error <= 1e-2, f"{robot} subsequent: joint 1 ends {error:.2e} rad from its target")

    kinds = [seg["kind"] for seg in arm.log["segments"]]
    check(kinds == ["joint", "torque", "reflex", "joint"], f"{robot} segments: {kinds}")
    equal, first = fci.replay(arm.log, model)
    steps = sum(len(seg["rows"]["q"]) for seg in arm.log["segments"])
    check(equal, f"{robot} replay: {steps} periods equal bitwise"
          + ("" if equal else f"; first difference: segment {first[0]}, step {first[1]}, "
             f"{first[2]}"))
    check(start_error <= 1e-12 and reflex_error <= 1e-12,
          f"{robot} kinematics: O_T_EE against MuJoCo, {start_error:.1e} at the start and "
          f"{reflex_error:.1e} at the reflex")
    check(abs(reflex["m_ee"] - 0.76) <= 1e-12, f"{robot} kinematics: m_ee {reflex['m_ee']} kg")

    h = hashlib.sha256()
    for seg in arm.log["segments"]:
        for field in ("command", "q", "dq", "applied", "load"):
            h.update(np.array(seg["rows"][field]).tobytes())
    if not sent:
        return held
    report[robot] = {"periods": steps, "segments": kinds, "reflex_period": reflex["_period"],
                     "collision": named, "trace_sha256": h.hexdigest()}
    return held


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    servers = [m for m in sys.modules if m.split(".")[0] in ("franka_sim", "franky_sim", "franky")]
    check(not servers, f"no server: modules imported {servers}")
    report = {"mj_franka": mj_franka.__version__, "mujoco": mujoco.__version__}
    for robot in ("panda", "fr3"):
        a = session(robot, report)
        b = session(robot, {}, sent=0.0)
        same = all(np.array_equal(np.array(a["rows"][f]), np.array(b["rows"][f]))
                   for f in ("command", "q", "dq", "applied", "load"))
        check(same, f"{robot} ignored: sending 0 instead of 5 N m during the reflex gives the "
              "same reflex segment, bitwise")
    report["failures"] = failures
    Path(sys.argv[1]).write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"{len(failures)} failure(s); report: {sys.argv[1]}")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
