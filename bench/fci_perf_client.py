"""The pylibfranka client for bench/fci_perf.py (E7, #58): one motion of one workload, timed.
It imports nothing from mj_franka, so the stock server and the adapter take the same client.

    python bench/fci_perf_client.py <host> <out.npz> <workload> <seconds>

Workloads (t counts the motion's commands, 1 ms each; the motion sends seconds x 1000 commands,
the last one marked finished):
  hold       torque control: the joint impedance law of tests/fci_franky_sim_client.py
             (K, D) toward the motion's first q
  sine       torque control: the same law toward q0 + A_SINE sin(2 pi t / 4 s)
  joint      joint positions under the internal joint impedance controller:
             q0 + A_JOINT (1 - cos(2 pi t / 10 s)) / 2
  cartesian  Cartesian poses under the internal joint impedance controller: the first
             O_T_EE_c translated by (1 - cos(2 pi t / 10 s)) / 2 * D_CART

Per command it records the time readOnce returned and the time just before writeOnce
(time.perf_counter: CLOCK_MONOTONIC on Linux, the server's clock too), the state's message id
(its time in ms) and the period libfranka reports since the last read (ms).
"""

import sys
from time import perf_counter

import numpy as np

K = np.array([600.0, 600.0, 600.0, 600.0, 250.0, 150.0, 50.0])
D = np.array([50.0, 50.0, 50.0, 20.0, 20.0, 20.0, 10.0])
A_SINE = np.array([0.2, 0.2, 0.0, -0.3, 0.0, 0.3, 0.0])  # rad
A_JOINT = np.array([0.3, 0.0, 0.0, -0.3, 0.0, 0.3, 0.0])  # rad
D_CART = np.array([0.05, 0.05, -0.05])  # m


def command(fr, workload, state, start, t):
    q, dq = np.array(state.q), np.array(state.dq)
    if workload == "hold":
        return fr.Torques((K * (start - q) - D * dq).tolist())
    if workload == "sine":
        goal = start + A_SINE * np.sin(2 * np.pi * t / 4.0)
        return fr.Torques((K * (goal - q) - D * dq).tolist())
    s = (1 - np.cos(2 * np.pi * t / 10.0)) / 2
    if workload == "joint":
        return fr.JointPositions((start + A_JOINT * s).tolist())
    pose = start.copy()
    pose[12:15] += D_CART * s  # column-major: the translation is entries 12-14
    return fr.CartesianPose(pose.tolist())


def main():
    if len(sys.argv) != 5:
        sys.exit(__doc__)
    host, out, workload, seconds = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4])
    import pylibfranka as fr

    robot = fr.Robot(host, fr.RealtimeConfig.kIgnore)  # no realtime kernel on the hosts
    if workload in ("hold", "sine"):
        control = robot.start_torque_control()
    elif workload == "joint":
        control = robot.start_joint_position_control(fr.ControllerMode.JointImpedance)
    elif workload == "cartesian":
        control = robot.start_cartesian_pose_control(fr.ControllerMode.JointImpedance)
    else:
        sys.exit(f"unknown workload {workload}")
    n = round(seconds * 1000)
    read, write, message_id, period = (np.zeros(n) for _ in range(4))
    start = None
    for i in range(n):
        state, duration = control.readOnce()
        read[i] = perf_counter()
        message_id[i] = round(state.time.to_sec() * 1000.0)
        period[i] = duration.to_sec() * 1000.0
        if start is None:
            start = np.array(state.O_T_EE_c if workload == "cartesian" else state.q)
        c = command(fr, workload, state, start, (i + 1) * 1e-3)
        c.motion_finished = i == n - 1
        write[i] = perf_counter()
        control.writeOnce(c)
    del control
    mode = robot.read_once().robot_mode.name
    np.savez(out, read=read, write=write, message_id=message_id, period=period,
             mode=np.array(mode))


if __name__ == "__main__":
    main()
