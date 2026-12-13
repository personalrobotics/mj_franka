"""The pylibfranka client for tests/test_fci_franky_sim_cartesian.py: Cartesian pose and
Cartesian velocity motion generators under the internal joint impedance controller (pylibfranka
0.21.3, robot protocol v10). It imports nothing from mj_franka.

    python tests/fci_cartesian_libfranka_client.py <host> <out.npz> <case.json>

The laws, with s(t) = (1 - cos(pi t / T)) / 2:
- **pose:** from the first O_T_EE_c read, the end effector moves by s(t) [0.06, -0.04, -0.05] m
  and turns by s(t) 0.3 rad about the base z axis, over T = 4 s;
- **velocity:** the twist v(t) = (1 - cos(2 pi t / T)) / 2 [0.04, 0.03, -0.05, 0, 0, 0.25]
  (m/s, rad/s), over T = 3 s.
Both end at rest, with MotionFinished. The time counts commands, t = (k + 1) ms, k counting the
states read since the arm first moved, as in tests/fci_joint_libfranka_client.py. pylibfranka's
active control applies no filter or rate limiter and takes no elbow.

case: {"mode": "pose" | "velocity", "motions": n, "tool": optional NE_T_EE (16, column-major),
set with setEE before the first motion}. Writes every state read and every command sent.
"""

import json
import math
import sys

import numpy as np

FIELDS = ("q", "dq", "q_d", "dq_d", "tau_J_d", "O_T_EE", "O_T_EE_c", "O_T_EE_d", "O_dP_EE_c",
          "O_ddP_EE_c", "elbow_c", "elbow")
DURATION = {"pose": 4.0, "velocity": 3.0}


def s(t, T):
    return (1.0 - math.cos(math.pi * t / T)) / 2.0


def pose(p0, t):
    """p0: the first O_T_EE_c read (16, column-major); returns the command, column-major."""
    m = np.array(p0).reshape(4, 4, order="F")
    k = s(t, DURATION["pose"])
    a = 0.3 * k
    rz = np.array([[math.cos(a), -math.sin(a), 0.0], [math.sin(a), math.cos(a), 0.0],
                   [0.0, 0.0, 1.0]])
    out = m.copy()
    out[:3, :3] = rz @ m[:3, :3]
    out[:3, 3] = m[:3, 3] + k * np.array([0.06, -0.04, -0.05])
    return out.reshape(-1, order="F")


def velocity(t):
    T = DURATION["velocity"]
    return (1.0 - math.cos(2.0 * math.pi * t / T)) / 2.0 * np.array(
        [0.04, 0.03, -0.05, 0.0, 0.0, 0.25])


def main():
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    host, out, case = sys.argv[1], sys.argv[2], json.loads(sys.argv[3])
    import pylibfranka as fr

    robot = fr.Robot(host, fr.RealtimeConfig.kIgnore)  # no realtime kernel on the test hosts
    outcomes = {}
    if case.get("tool") is not None:
        robot.set_EE(case["tool"])
        outcomes["tool"] = "set"
    mode = case["mode"]
    rows = {k: [] for k in ("motion", "message_id", "sent", *FIELDS)}
    for motion in range(case["motions"]):
        if mode == "pose":
            control = robot.start_cartesian_pose_control(fr.ControllerMode.JointImpedance)
        else:
            control = robot.start_cartesian_velocity_control(fr.ControllerMode.JointImpedance)
        q0, p0, moved = None, None, 0
        while True:
            state, _ = control.readOnce()
            rows["motion"].append(motion)
            rows["message_id"].append(round(state.time.to_sec() * 1000.0))
            for f in FIELDS:
                rows[f].append(np.array(getattr(state, f), dtype=float))
            q = np.array(state.q)
            if q0 is None:
                q0, p0 = q, np.array(state.O_T_EE_c)
            if moved or not np.array_equal(q, q0):
                moved += 1
            t = (moved + 1) * 1e-3
            done = t >= DURATION[mode] - 1e-9
            if done:
                t = DURATION[mode]
            command = pose(p0, t) if mode == "pose" else velocity(t)
            rows["sent"].append(command)
            if mode == "pose":
                write = fr.CartesianPose(command.tolist())
            else:
                write = fr.CartesianVelocities(command.tolist())
            write.motion_finished = done
            control.writeOnce(write)
            if done:
                break
        del control  # release the active control before reading outside it
        outcomes[f"motion{motion}"] = "completed"
        after = robot.read_once()
        outcomes[f"mode{motion}"] = after.robot_mode.name
        outcomes[f"after{motion}"] = {f: [float(x) for x in getattr(after, f)] for f in FIELDS}
    np.savez(out, outcomes=json.dumps(outcomes),
             **{k: np.array([np.ravel(x) for x in v]) if k in FIELDS or k == "sent"
                else np.array(v) for k, v in rows.items()})


if __name__ == "__main__":
    main()
