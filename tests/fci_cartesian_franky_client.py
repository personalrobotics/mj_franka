"""A franky client for tests/test_fci_franky_sim_cartesian.py: consecutive Cartesian Moves, an
end-effector frame offset, a velocity motion and a preempted motion (franky-control 2.1.0). It
imports nothing from mj_franka.

    python tests/fci_cartesian_franky_client.py <host> <out.json>

At relative_dynamics_factor 0.1 (as franky's examples/waypoints.py), each a Move of its own
unless noted:
- absolute: a CartesianMotion to the pose 4 cm along base x and 3 cm along base y from the
  O_T_EE_c read before it, same orientation, with the elbow (q3) 0.1 rad above elbow_c;
- tool: a relative CartesianMotion turning 0.3 rad about z, with ee_frame 10 cm along the end
  effector's z: the end effector swings about a point 10 cm beyond it;
- velocity: a CartesianVelocityMotion at [0, -0.03, 0.02] m/s and 0.1 rad/s about base z,
  held 1 s;
- preempt: a relative CartesianMotion 5 cm down (along the end effector's z), started
  asynchronously, replaced after 0.4 s (wall clock) by one 3 cm along the end effector's x.
Writes, per motion, its outcome and the state before and after it: O_T_EE_c (4 x 4), the
elbow_c q3, q and q_d.
"""

import json
import math
import sys
import time
from pathlib import Path


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    host, out = sys.argv[1], sys.argv[2]
    import numpy as np
    from franky import (Affine, CartesianMotion, CartesianVelocityMotion, Duration, ElbowState,
                        RealtimeConfig, ReferenceType, Robot, RobotPose, RobotVelocity, Twist)

    robot = Robot(host, realtime_config=RealtimeConfig.Ignore)
    robot.recover_from_errors()
    robot.relative_dynamics_factor = 0.1
    result = {"motions": []}

    def snapshot():
        s = robot.state
        return {"O_T_EE_c": np.asarray(s.O_T_EE_c.matrix).tolist(),
                "elbow_c": float(s.elbow_c.joint_3_pos),
                "q": [float(x) for x in s.q], "q_d": [float(x) for x in s.q_d]}

    def move(name, make, then=None):
        before = snapshot()
        entry = {"name": name, "before": before}
        try:
            motion = make(before)
            if then is None:
                robot.move(motion)
            else:
                robot.move(motion, asynchronous=True)
                time.sleep(then[0])
                robot.move(then[1](before))
            entry["outcome"] = "completed"
        except Exception as e:  # franky's ControlException and the like
            entry["outcome"] = f"{type(e).__name__}: {e}"
        entry["after"] = snapshot()
        result["motions"].append(entry)

    def absolute(before):
        target = np.array(before["O_T_EE_c"])
        target[:3, 3] += [0.04, 0.03, 0.0]
        return CartesianMotion(RobotPose(Affine(target), ElbowState(before["elbow_c"] + 0.1)),
                               ReferenceType.Absolute)

    def tool(before):
        half = 0.15
        turn = Affine([0.0, 0.0, 0.0], [0.0, 0.0, math.sin(half), math.cos(half)])
        return CartesianMotion(RobotPose(turn), ReferenceType.Relative,
                               ee_frame=Affine([0.0, 0.0, 0.1]))

    def velocity(before):
        return CartesianVelocityMotion(
            RobotVelocity(Twist([0.0, -0.03, 0.02], [0.0, 0.0, 0.1])), duration=Duration(1000))

    move("absolute", absolute)
    move("tool", tool)
    move("velocity", velocity)
    move("preempt", lambda b: CartesianMotion(Affine([0.0, 0.0, 0.05]), ReferenceType.Relative),
         then=(0.4, lambda b: CartesianMotion(Affine([0.03, 0.0, 0.0]),
                                              ReferenceType.Relative)))
    result["has_errors"] = bool(robot.has_errors)
    Path(out).write_text(json.dumps(result, indent=1) + "\n")


if __name__ == "__main__":
    main()
