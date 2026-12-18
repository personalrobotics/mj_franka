"""The pylibfranka client for tests/test_fci_franky_sim_cartesian_impedance.py (#96): motion
generators under the robot's internal Cartesian impedance controller (pylibfranka 0.21.3, robot
protocol v10). It imports nothing from mj_franka.

    python tests/fci_cartesian_impedance_libfranka_client.py <host> <out.json> <settings.json>

Before its Moves: set_cartesian_impedance(K_x) and set_K(EE_T_K, column-major), from
settings.json. Then, each a Move of its own, with s(t) = (1 - cos(pi t / T)) / 2:
- pose: start_cartesian_pose_control(ControllerMode.CartesianImpedance); from the first
  O_T_EE_c read, the end effector moves by s(t) [0.05, -0.04, -0.04] m and turns by s(t) 0.3 rad
  about base z, over T = 3 s;
- joint: start_joint_position_control(ControllerMode.CartesianImpedance); from the first q read,
  the joints move by s(t) [0.1, 0.1, 0, -0.15, 0, 0.1, -0.2] rad, over T = 3 s.
Both end at rest, with motion_finished. The time counts commands, t = (k + 1) ms, k counting the
states read since the arm first moved, as in tests/fci_cartesian_libfranka_client.py. Writes each
call's outcome and the robot mode after each Move.
"""

import json
import math
import sys
from pathlib import Path

import numpy as np

T = 3.0
POSE_STEP = np.array([0.05, -0.04, -0.04])
JOINT_STEP = np.array([0.1, 0.1, 0.0, -0.15, 0.0, 0.1, -0.2])


def s(t):
    return (1.0 - math.cos(math.pi * t / T)) / 2.0


def pose(p0, t):
    """p0: the first O_T_EE_c read (16, column-major); returns the command, column-major."""
    m = np.array(p0).reshape(4, 4, order="F")
    a = 0.3 * s(t)
    rz = np.array([[math.cos(a), -math.sin(a), 0.0], [math.sin(a), math.cos(a), 0.0],
                   [0.0, 0.0, 1.0]])
    out = m.copy()
    out[:3, :3] = rz @ m[:3, :3]
    out[:3, 3] = m[:3, 3] + s(t) * POSE_STEP
    return out.reshape(-1, order="F")


def main():
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    host, out = sys.argv[1], sys.argv[2]
    settings = json.loads(Path(sys.argv[3]).read_text())
    import pylibfranka as fr

    robot = fr.Robot(host, fr.RealtimeConfig.kIgnore)  # no realtime kernel on the test hosts
    result = {"calls": []}

    def attempt(name, call):
        try:
            call()
            outcome = "completed"
        except Exception as e:  # libfranka's CommandException and the like
            outcome = f"{type(e).__name__}: {e}"
        result["calls"].append({"name": name, "outcome": outcome})

    attempt("set_cartesian_impedance", lambda: robot.set_cartesian_impedance(settings["K_x"]))
    attempt("set_k", lambda: robot.set_K(settings["EE_T_K"]))

    def move(kind):
        if kind == "pose":
            control = robot.start_cartesian_pose_control(fr.ControllerMode.CartesianImpedance)
        else:
            control = robot.start_joint_position_control(fr.ControllerMode.CartesianImpedance)
        q0, p0, moved = None, None, 0
        while True:
            state, _ = control.readOnce()
            q = np.array(state.q)
            if q0 is None:
                q0, p0 = q, np.array(state.O_T_EE_c)
            if moved or not np.array_equal(q, q0):
                moved += 1
            t = min((moved + 1) * 1e-3, T)
            done = t >= T - 1e-9
            if kind == "pose":
                write = fr.CartesianPose(pose(p0, t).tolist())
            else:
                write = fr.JointPositions((q0 + s(t) * JOINT_STEP).tolist())
            write.motion_finished = done
            control.writeOnce(write)
            if done:
                break
        del control  # release the active control before reading outside it
        result[f"mode_{kind}"] = robot.read_once().robot_mode.name

    attempt("pose", lambda: move("pose"))
    attempt("joint", lambda: move("joint"))
    Path(out).write_text(json.dumps(result, indent=1) + "\n")


if __name__ == "__main__":
    main()
