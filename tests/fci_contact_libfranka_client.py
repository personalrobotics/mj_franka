"""The pylibfranka client for tests/test_fci_franky_sim_contact.py: a press onto the table,
the reflex, recovery, a subsequent motion and a reconnect. It imports nothing from mj_franka.

    python tests/fci_contact_libfranka_client.py <host> <out.json> <case.json>

The case gives setCollisionBehavior's four threshold arrays (lower and upper torque, lower and
upper force). The torque law is tests/fci_franky_sim_client.py's joint impedance law toward
a goal that leaves the motion's first q toward an offset at RATE, through libfranka's rate
limiter (no filter), as a robot client must send it (#134): pylibfranka 0.21.3's
start_torque_control applies no limiter, so the client applies libfranka's, against the
state's tau_J_d, to every command and to the finish (zero torque, limited). A motion runs
`steps` commands counted from the first state that moved, or until libfranka raises. Writes
what the client saw.

The goal advances by that count, one period per state read since the arm first moved, never by
the commands sent: until the first step the client may read the paused state more than once,
depending on the wall clock (tests/fci_franky_sim_client.py), and only one of those commands
is stepped (#117).
"""

import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from fci_franky_sim_client import MAX_CUTOFF, law, shape  # noqa: E402

PRESS = [0.0, 0.12, 0.0, 0.0, 0.0, 0.0, 0.0]  # joint 2 forward: the hand goes down
LIFT = [0.0, -0.15, 0.0, 0.0, 0.0, 0.0, 0.0]
AGAIN = [0.03, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
RATE = 0.01  # rad/s: the hand meets the table slowly, as tests/test_fci_core.py presses


def errors(e):
    """The names of the error bits that are set."""
    return sorted(n for n in dir(e) if not n.startswith("_") and getattr(e, n) is True)


def snapshot(fr, state):
    return {"mode": state.robot_mode.name, "current_errors": errors(state.current_errors),
            "last_motion_errors": errors(state.last_motion_errors),
            "joint_collision": list(state.joint_collision),
            "cartesian_collision": list(state.cartesian_collision)}


def motion(fr, robot, offset, steps):
    """Returns (outcome, commands sent, peak contact flag, O_F_ext_hat_K z at the end)."""
    sent, contact, fz = 0, 0.0, None
    try:
        control = robot.start_torque_control()
        start = None
        counted = 0
        while counted < steps:
            state, _ = control.readOnce()
            q, dq = np.array(state.q), np.array(state.dq)
            contact = max(contact, max(state.cartesian_contact), max(state.joint_contact))
            fz = state.O_F_ext_hat_K[2]
            if start is None:
                start, offset = q, np.array(offset)
            if counted or not np.array_equal(q, start):
                counted += 1
            goal = start + offset * min(1.0, (counted + 1) * 1e-3 * RATE / np.max(np.abs(offset)))
            tau = shape(law(q, dq, goal), np.array(state.tau_J_d), MAX_CUTOFF, True)
            control.writeOnce(fr.Torques(tau.tolist()))
            sent += 1
        state, _ = control.readOnce()
        finish = fr.Torques(shape(np.zeros(7), np.array(state.tau_J_d), MAX_CUTOFF,
                                  True).tolist())
        finish.motion_finished = True
        control.writeOnce(finish)
        return "completed", sent, contact, fz
    except Exception as e:  # libfranka's ControlException (or CommandException)
        return f"{type(e).__name__}: {e}", sent, contact, fz


def main():
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    host, out, case = sys.argv[1], sys.argv[2], json.loads(sys.argv[3])
    import pylibfranka as fr

    robot = fr.Robot(host, fr.RealtimeConfig.kIgnore)  # no realtime kernel on the test hosts
    robot.set_collision_behavior(*case["thresholds"])
    result = {}
    result["press"] = motion(fr, robot, PRESS, case["steps"])
    result["after_press"] = snapshot(fr, robot.read_once())
    if result["after_press"]["mode"] == "Reflex":
        result["before_recovery"] = motion(fr, robot, LIFT, 10)
        robot.automatic_error_recovery()
        result["after_recovery"] = snapshot(fr, robot.read_once())
    result["lift"] = motion(fr, robot, LIFT, 1500)
    del robot
    robot = fr.Robot(host, fr.RealtimeConfig.kIgnore)
    result["reconnect"] = snapshot(fr, robot.read_once())
    result["again"] = motion(fr, robot, AGAIN, 500)
    Path(out).write_text(json.dumps(result, indent=1) + "\n")


if __name__ == "__main__":
    main()
