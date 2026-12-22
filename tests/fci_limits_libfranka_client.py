"""The pylibfranka client for tests/test_fci_franky_sim_limits.py: one motion generator Move
whose commands the test built from the robot's limits, then, if the robot refused it, recovery
and a valid Move. It imports nothing from mj_franka.

    python tests/fci_limits_libfranka_client.py <host> <out.json> <case.json>

The case gives the generator (kind) and one value per period:
- position: joint `joint`'s offset from the first q read (rad);
- velocity: joint `joint`'s velocity (rad/s);
- twist: the angular speed (rad/s) about the end effector's z axis, from the first O_T_EE read;
- torque (#134): joint `joint`'s torque (N m), the others zero, in torque control alone, sent as
  given (pylibfranka's torque control has no limiter), or with `limit_rate` shaped first as
  libfranka 0.21.3's control loop shapes it (fci_franky_sim_client.shape, no filter) against
  the state's tau_J_d.
The last command carries motion_finished. libfranka raises when the robot refuses: at the
next readOnce for a command ("motion aborted by reflex"), or from the finishing writeOnce for a
finish ("Motion finished commanded, but the robot is still moving!"). Writes what it saw.
"""

import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))  # -I leaves this file's directory out
from fci_franky_sim_client import MAX_CUTOFF, shape  # noqa: E402  (libfranka's arithmetic)

HOLD = 100  # the valid Move after recovery: hold the first q read, then finish at rest


def errors(e):
    """The names of the error bits that are set."""
    return sorted(n for n in dir(e) if not n.startswith("_") and getattr(e, n) is True)


def snapshot(state):
    return {"mode": state.robot_mode.name, "current_errors": errors(state.current_errors),
            "last_motion_errors": errors(state.last_motion_errors)}


def move(fr, robot, case):
    kind, values, joint = case["kind"], case["values"], case.get("joint", 0)
    sent = 0
    try:
        if kind == "position":
            control = robot.start_joint_position_control(fr.ControllerMode.JointImpedance)
        elif kind == "velocity":
            control = robot.start_joint_velocity_control(fr.ControllerMode.JointImpedance)
        elif kind == "torque":
            control = robot.start_torque_control()
        else:
            control = robot.start_cartesian_velocity_control(fr.ControllerMode.JointImpedance)
        q0 = axis = None
        for k, x in enumerate(values):
            state, _ = control.readOnce()
            if q0 is None:
                q0 = np.array(state.q)
                axis = np.array(state.O_T_EE).reshape(4, 4).T[:3, 2]  # column-major
            if kind == "position":
                q = q0.copy()
                q[joint] += x
                command = fr.JointPositions(q.tolist())
            elif kind == "velocity":
                dq = np.zeros(7)
                dq[joint] = x
                command = fr.JointVelocities(dq.tolist())
            elif kind == "torque":
                tau = np.zeros(7)
                tau[joint] = x
                if case.get("limit_rate"):
                    tau = shape(tau, np.array(state.tau_J_d), MAX_CUTOFF, True)
                command = fr.Torques(tau.tolist())
            else:
                command = fr.CartesianVelocities([0.0, 0.0, 0.0, *(x * axis).tolist()])
            command.motion_finished = k == len(values) - 1
            control.writeOnce(command)
            sent += 1
        return "completed", sent
    except Exception as e:  # libfranka's ControlException
        return f"{type(e).__name__}: {e}", sent


def hold(fr, robot):
    try:
        control = robot.start_joint_position_control(fr.ControllerMode.JointImpedance)
        q0 = None
        for k in range(HOLD):
            state, _ = control.readOnce()
            q0 = list(state.q) if q0 is None else q0
            command = fr.JointPositions(q0)
            command.motion_finished = k == HOLD - 1
            control.writeOnce(command)
        return "completed"
    except Exception as e:
        return f"{type(e).__name__}: {e}"


def main():
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    host, out, case = sys.argv[1], sys.argv[2], json.loads(sys.argv[3])
    import pylibfranka as fr

    robot = fr.Robot(host, fr.RealtimeConfig.kIgnore)  # no realtime kernel on the test hosts
    result = {}
    result["move"] = move(fr, robot, case)
    result["after_move"] = snapshot(robot.read_once())
    if result["after_move"]["mode"] == "Reflex":
        robot.automatic_error_recovery()
        result["after_recovery"] = snapshot(robot.read_once())
    result["next"] = hold(fr, robot)
    result["after_next"] = snapshot(robot.read_once())
    Path(out).write_text(json.dumps(result, indent=1) + "\n")


if __name__ == "__main__":
    main()
