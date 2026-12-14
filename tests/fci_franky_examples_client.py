"""A franky client for tests/test_fci_franky_sim_cartesian.py: franky 2.1.0's examples
linear.py, asynchronous.py and velocity_control.py (tag v2.1.0, b999fd0), each unchanged but for
the host and RealtimeConfig.Ignore (no realtime kernel on the test hosts), run in that order on
one connection. It imports nothing from mj_franka.

    python tests/fci_franky_examples_client.py <host> <out.json>

- linear.py: a JointMotion to [0, 0, 0, -2.2, 0, 2.2, 0.7], then a relative CartesianMotion
  0.2 m along the end effector's y, then its inverse, at relative_dynamics_factor 0.1;
- asynchronous.py: at 0.05, a relative CartesianMotion 0.2 m along x, started asynchronously,
  and after 0.5 s (wall clock) another, also asynchronous, then join_motion;
- velocity_control.py: at (0.1, 0.05, 0.05), a JointMotion to the same start, a
  JointVelocityMotion at 0.05 rad/s held 3 s, the JointMotion again, and a
  CartesianVelocityMotion at [0.03, 0.03, 0.03] m/s and [0.03, 0.03, 0.03] rad/s held 3 s,
  with the example's 1 s sleeps.
Writes, per example, its outcome, and O_T_EE_c (4 x 4) after each of linear.py's motions.
"""

import json
import sys
import time
from pathlib import Path


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    host, out = sys.argv[1], sys.argv[2]
    import numpy as np
    from franky import (Affine, CartesianMotion, CartesianVelocityMotion, Duration,
                        JointMotion, JointVelocityMotion, RealtimeConfig, ReferenceType,
                        RelativeDynamicsFactor, Robot, Twist)

    result = {}

    def pose(robot):
        return np.asarray(robot.state.O_T_EE_c.matrix).tolist()

    def linear():
        robot = Robot(host, realtime_config=RealtimeConfig.Ignore)
        robot.recover_from_errors()
        robot.relative_dynamics_factor = 0.1
        robot.move(JointMotion([0.0, 0.0, 0.0, -2.2, 0.0, 2.2, 0.7]))
        result["linear_start"] = pose(robot)
        target = Affine([0.0, 0.2, 0.0])
        motion_forward = CartesianMotion(target, reference_type=ReferenceType.Relative)
        robot.move(motion_forward)
        result["linear_forward"] = pose(robot)
        motion_backward = CartesianMotion(target.inverse, reference_type=ReferenceType.Relative)
        robot.move(motion_backward)
        result["linear_backward"] = pose(robot)
        return robot

    def asynchronous():
        robot = Robot(host, realtime_config=RealtimeConfig.Ignore)
        robot.relative_dynamics_factor = 0.05
        motion1 = CartesianMotion(Affine([0.2, 0.0, 0.0]), ReferenceType.Relative)
        robot.move(motion1, asynchronous=True)
        time.sleep(0.5)
        motion2 = CartesianMotion(Affine([0.2, 0.0, 0.0]), ReferenceType.Relative)
        robot.move(motion2, asynchronous=True)
        robot.join_motion()
        return robot

    def velocity_control():
        robot = Robot(host, realtime_config=RealtimeConfig.Ignore)
        robot.recover_from_errors()
        robot.relative_dynamics_factor = RelativeDynamicsFactor(0.1, 0.05, 0.05)
        robot.move(JointMotion([0.0, 0.0, 0.0, -2.2, 0.0, 2.2, 0.7]))
        time.sleep(1.0)
        robot.move(JointVelocityMotion([0.05] * 7, duration=Duration(3000)))
        time.sleep(1.0)
        robot.move(JointMotion([0.0, 0.0, 0.0, -2.2, 0.0, 2.2, 0.7]))
        time.sleep(1.0)
        robot.move(CartesianVelocityMotion(
            Twist(linear_velocity=[0.03, 0.03, 0.03], angular_velocity=[0.03, 0.03, 0.03]),
            duration=Duration(3000)))
        return robot

    for name, example in (("linear", linear), ("asynchronous", asynchronous),
                          ("velocity_control", velocity_control)):
        robot = None
        try:
            robot = example()
            result[name] = "completed"
        except Exception as e:  # franky's ControlException and the like
            result[name] = f"{type(e).__name__}: {e}"
        result[f"{name}_errors"] = bool(robot.has_errors) if robot is not None else None
        del robot  # one connection at a time
    Path(out).write_text(json.dumps(result, indent=1) + "\n")


if __name__ == "__main__":
    main()
