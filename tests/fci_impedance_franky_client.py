"""The franky client for tests/test_fci_impedance.py (#80), tests/test_fci_idle_hold.py (#81) and
tests/test_fci_declared.py (#98): the robot's settings, holds, joint motions and pauses. It imports
nothing from mj_franka.

    python tests/fci_impedance_franky_client.py <host> <out.json> <case.json>

franky-control 2.1.0, with libfranka 0.21.3 (the FR3) or 0.9.2 (the Panda). The case is a list of
operations, run in order; each records "ok" or the exception it raised:
  ["collision", t, f]           setCollisionBehavior: torque thresholds t, force thresholds f
                                (lower and upper), or ["collision", t, f, lower_t, lower_f]
  ["collision_acc", lt_a, ut_a, lt, ut, lf_a, uf_a, lf, uf]
                                setCollisionBehavior with acceleration thresholds (_a) and
                                nominal ones, in franky's (libfranka's) argument order
  ["impedance", K_theta]        setJointImpedance
  ["cartesian_impedance", K_x]  setCartesianImpedance
  ["guiding", mode, elbow]      setGuidingMode
  ["k", EE_T_K]                 setK (16 values, column-major)
  ["hold", ms]                  a JointVelocityMotion of zero velocity for ms: the internal joint
                                impedance controller holds the joints the Move started at
  ["hold_contact", ms]          the hold; its end read also records cartesian_contact and
                                cartesian_collision (#131)
  ["hold_set", ms, K_theta]     the hold, started asynchronously, with setJointImpedance sent
                                while it runs, then joined
  ["joint", offsets(, factor)]  a JointMotion to the joints read now plus offsets (rad), with
                                franky's relative dynamics factor (default 1)
  ["torque_hold", ms]           a CartesianImpedanceMotion (franky's, torque control) at the
                                pose read now, stopped after ms by a TorqueStopMotion
  ["load", m, F_x_C, I]         setLoad
  ["sleep", s]                  wait s seconds of wall-clock time, sending nothing
After each hold or joint motion, the state read: q, q_d, dq, O_T_EE, EE_T_K, O_F_ext_hat_K,
K_F_ext_hat_K.
"""

import json
import sys
import time
from pathlib import Path


def numbers(x):
    if hasattr(x, "matrix"):
        x = x.matrix
    try:
        return [float(v) for v in x]
    except TypeError:
        return [float(v) for row in x for v in row]


def main():
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    host, out, case = sys.argv[1], sys.argv[2], json.loads(Path(sys.argv[3]).read_text())
    import franky as f
    import numpy as np

    robot = f.Robot(host, realtime_config=f.RealtimeConfig.Ignore)  # no realtime kernel here
    robot.recover_from_errors()
    results = []

    def attempt(call):
        try:
            call()
            return "ok"
        except Exception as e:  # franky.CommandException and the like
            return f"{type(e).__name__}: {e}"

    def read():
        s = robot.state
        # O_T_EE and EE_T_K as franky's Affine: its 4 x 4, written column-major as on the wire.
        affine = lambda a: np.array(a.matrix).T.reshape(-1).tolist()  # noqa: E731
        return {"q": numbers(s.q), "q_d": numbers(s.q_d), "dq": numbers(s.dq),
                "O_T_EE": affine(s.O_T_EE), "EE_T_K": affine(s.EE_T_K),
                "O_F_ext_hat_K": numbers(s.O_F_ext_hat_K),
                "K_F_ext_hat_K": numbers(s.K_F_ext_hat_K)}

    def hold(ms):
        return f.JointVelocityMotion(np.zeros(7), duration=f.Duration(int(ms)))

    for op in case:
        kind, args = op[0], op[1:]
        entry = {"op": kind}
        if kind == "collision":
            if len(args) == 2:
                t, force = args
                entry["result"] = attempt(lambda: robot.set_collision_behavior(t, force))
            else:
                t, force, lt, lf = args
                entry["result"] = attempt(lambda: robot.set_collision_behavior(lt, t, lf, force))
        elif kind == "collision_acc":
            entry["result"] = attempt(lambda: robot.set_collision_behavior(*args))
        elif kind == "impedance":
            entry["result"] = attempt(lambda: robot.set_joint_impedance(args[0]))
        elif kind == "cartesian_impedance":
            entry["result"] = attempt(lambda: robot.set_cartesian_impedance(args[0]))
        elif kind == "guiding":
            entry["result"] = attempt(lambda: robot.set_guiding_mode(args[0], args[1]))
        elif kind == "k":
            entry["result"] = attempt(lambda: robot.set_k(args[0]))
        elif kind == "hold":
            entry["start"] = read()
            entry["result"] = attempt(lambda: robot.move(hold(args[0])))
            entry["end"] = read()
        elif kind == "hold_contact":
            entry["start"] = read()
            entry["result"] = attempt(lambda: robot.move(hold(args[0])))
            entry["end"] = read()
            s = robot.state
            entry["end"]["cartesian_contact"] = numbers(s.cartesian_contact)
            entry["end"]["cartesian_collision"] = numbers(s.cartesian_collision)
        elif kind == "joint":
            entry["start"] = read()
            target = np.array(entry["start"]["q"]) + np.array(args[0])
            factor = args[1] if len(args) > 1 else 1.0
            entry["result"] = attempt(lambda: robot.move(
                f.JointMotion(target, relative_dynamics_factor=factor)))
            entry["end"] = read()
        elif kind == "torque_hold":
            entry["start"] = read()
            motion = f.CartesianImpedanceMotion(robot.current_pose.end_effector_pose,
                                                target_type=f.ReferenceType.Absolute)
            motion.add_reaction(f.TorqueReaction(f.Measure.REL_TIME > args[0] / 1000.0,
                                                 f.TorqueStopMotion()))
            entry["result"] = attempt(lambda: robot.move(motion))
            entry["end"] = read()
        elif kind == "load":
            entry["result"] = attempt(lambda: robot.set_load(args[0], args[1], args[2]))
        elif kind == "sleep":
            time.sleep(args[0])
            entry["result"] = "ok"
            entry["end"] = read()
        elif kind == "hold_set":
            entry["start"] = read()
            robot.move(hold(args[0]), asynchronous=True)
            time.sleep(0.2)  # the Move is running (its duration is several seconds)
            entry["set"] = attempt(lambda: robot.set_joint_impedance(args[1]))
            entry["result"] = attempt(robot.join_motion)
            entry["end"] = read()
        else:
            raise SystemExit(f"unknown operation {kind!r}")
        results.append(entry)
    Path(out).write_text(json.dumps({"results": results,
                                     "has_errors": bool(robot.has_errors)}, indent=1) + "\n")


if __name__ == "__main__":
    main()
