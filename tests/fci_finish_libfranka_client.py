"""The pylibfranka client for tests/test_fci_franky_sim_joint.py's termination cases: a motion
whose finishing command differs from the command before it. It imports nothing from mj_franka.

    python tests/fci_finish_libfranka_client.py <host> <out.json> <torque|position>

300 commands that hold (zero torque; or the first q read), then the finishing command
(motion_finished set), which differs on joint 7: 0.5 N m; or +1 mrad. Then one read outside
the motion. Writes every command sent, the motion's outcome (libfranka raises if the robot
refuses the finishing command, #79) and that read.
"""

import json
import sys
from pathlib import Path


def main():
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    host, out, mode = sys.argv[1], sys.argv[2], sys.argv[3]
    import pylibfranka as fr

    robot = fr.Robot(host, fr.RealtimeConfig.kIgnore)  # no realtime kernel on the test hosts
    if mode == "torque":
        control = robot.start_torque_control()
    else:
        control = robot.start_joint_position_control(fr.ControllerMode.JointImpedance)
    sent, outcome = [], "completed"
    try:
        run(fr, control, mode, sent)
    except Exception as e:  # libfranka's ControlException
        outcome = f"{type(e).__name__}: {e}"
    del control
    after = robot.read_once()
    Path(out).write_text(json.dumps({
        "sent": sent, "outcome": outcome,
        "after": {"mode": after.robot_mode.name, "q": list(after.q), "dq": list(after.dq),
                  "q_d": list(after.q_d),
                  "last_motion_errors": sorted(
                      n for n in dir(after.last_motion_errors)
                      if not n.startswith("_") and getattr(after.last_motion_errors, n) is True)}}
    ) + "\n")


def run(fr, control, mode, sent):
    q0 = None
    for k in range(301):
        state, _ = control.readOnce()
        if q0 is None:
            q0 = list(state.q)
        last = k == 300
        if mode == "torque":
            value = [0.0] * 7
            if last:
                value[6] = 0.5
            command = fr.Torques(value)
        else:
            value = list(q0)
            if last:
                value[6] += 1e-3
            command = fr.JointPositions(value)
        command.motion_finished = last
        sent.append({"message_id": round(state.time.to_sec() * 1000.0), "value": value,
                     "finished": last})
        control.writeOnce(command)


if __name__ == "__main__":
    main()
