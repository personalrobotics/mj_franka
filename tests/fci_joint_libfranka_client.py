"""The pylibfranka client for tests/test_fci_franky_sim_joint.py: joint position and velocity
motion generators under the internal joint impedance controller (pylibfranka 0.21.3, robot
protocol v10). It imports nothing from mj_franka.

    python tests/fci_joint_libfranka_client.py <host> <out.npz> <case.json>

The laws are those of libfranka 0.21.3's examples:
- **position:** generate_joint_position_motion: joints 4, 5 and 7 move by
  pi/8 (1 - cos(pi/2.5 t)) from the first q read, for 5 s.
- **velocity:** generate_joint_velocity_motion: joints 4 to 7 at
  omega = cycle omega_max/2 (1 - cos(2 pi t / time_max)), time_max 1 s, omega_max 1 rad/s,
  for 2 s.
Both end at rest, with MotionFinished. Unlike the C++ examples, which add libfranka's period,
the time counts commands: t = (k + 1) ms, where k counts the states read since the arm first
moved. libfranka's period depends on how many paused states the server published before the
first step, which depends on the wall clock. pylibfranka's active control applies no filter or
rate limiter, so the server receives the law's commands as computed.

A case runs `motions` motions of its mode. With `refuse`, it first asks for Moves the server
must refuse, and records each outcome. Writes every state read and every command sent.
"""

import json
import math
import sys

import numpy as np

FIELDS = ("q", "dq", "q_d", "dq_d", "ddq_d", "tau_J_d")
DURATION = {"position": 5.0, "velocity": 2.0}


def position(q0, t):
    delta = math.pi / 8.0 * (1 - math.cos(math.pi / 2.5 * t))
    q = np.array(q0)
    q[[3, 4, 6]] += delta
    return q


def velocity(t, time_max=1.0, omega_max=1.0):
    cycle = math.floor((-1.0) ** ((t - math.fmod(t, time_max)) / time_max))
    omega = cycle * omega_max / 2.0 * (1.0 - math.cos(2.0 * math.pi / time_max * t))
    return np.array([0.0, 0.0, 0.0, omega, omega, omega, omega])


def main():
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    host, out, case = sys.argv[1], sys.argv[2], json.loads(sys.argv[3])
    import pylibfranka as fr

    robot = fr.Robot(host, fr.RealtimeConfig.kIgnore)  # no realtime kernel on the test hosts
    outcomes = {}
    if case.get("refuse"):
        for name, start in (
                ("cartesian_impedance", lambda: robot.start_joint_position_control(
                    fr.ControllerMode.CartesianImpedance)),
                ("cartesian_pose", lambda: robot.start_cartesian_pose_control(
                    fr.ControllerMode.CartesianImpedance))):
            try:
                start()
                outcomes[name] = "started"
            except Exception as e:  # libfranka's CommandException
                outcomes[name] = f"{type(e).__name__}: {e}"

    mode = case["mode"]
    rows = {k: [] for k in ("motion", "message_id", "sent", *FIELDS)}
    for motion in range(case["motions"]):
        if mode == "position":
            control = robot.start_joint_position_control(fr.ControllerMode.JointImpedance)
        else:
            control = robot.start_joint_velocity_control(fr.ControllerMode.JointImpedance)
        q0, moved = None, 0
        while True:
            state, _ = control.readOnce()
            rows["motion"].append(motion)
            rows["message_id"].append(round(state.time.to_sec() * 1000.0))
            for f in FIELDS:
                rows[f].append(np.array(getattr(state, f), dtype=float))
            q = np.array(state.q)
            if q0 is None:
                q0 = q
            if moved or not np.array_equal(q, q0):
                moved += 1
            t = (moved + 1) * 1e-3
            done = t >= DURATION[mode] - 1e-9
            if done:
                t = DURATION[mode]
            command = position(q0, t) if mode == "position" else velocity(t)
            rows["sent"].append(command)
            if mode == "position":
                write = fr.JointPositions(command.tolist())
            else:
                write = fr.JointVelocities(command.tolist())
            write.motion_finished = done
            control.writeOnce(write)
            if done:
                break
        del control  # release the active control before reading outside it
        outcomes[f"motion{motion}"] = "completed"
        outcomes[f"mode{motion}"] = robot.read_once().robot_mode.name
    np.savez(out, outcomes=json.dumps(outcomes), **{k: np.array(v) for k, v in rows.items()})


if __name__ == "__main__":
    main()
