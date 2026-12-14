"""A franky client for tests/test_fci_franky_sim_cartesian.py: franky 2.1.0's examples/waypoints.py
(tag v2.1.0, b999fd0), unchanged but for the host and RealtimeConfig.Ignore (no realtime kernel
on the test hosts). It imports nothing from mj_franka.

    python tests/fci_waypoints_franky_client.py <host> <out.json>

The example's two motions, at relative_dynamics_factor 0.1:
- a JointWaypointMotion through three joint waypoints, in franky's joint motion generator;
- a CartesianWaypointMotion of three relative waypoints (in the end effector's frame), the first
  with ElbowState(-0.2) and the others ElbowState(0.0): relative elbows, so q3 ends 0.2 rad
  lower, in franky's Cartesian pose motion generator.
Writes each motion's outcome, the joints after each, and whether the robot reports errors.
"""

import json
import sys
from pathlib import Path

WAYPOINTS = [[0.0, 0.0, 0.0, -2.2, 0.0, 2.2, 0.7],
             [0.2, -0.1, 0.3, -2.0, 0.1, 1.9, 0.6],
             [0.4, -0.3, 0.1, -2.3, 0.0, 2.2, 0.5]]


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    host, out = sys.argv[1], sys.argv[2]
    from franky import (Affine, CartesianWaypoint, CartesianWaypointMotion, ElbowState,
                        JointWaypoint, JointWaypointMotion, RealtimeConfig, ReferenceType, Robot,
                        RobotPose)

    robot = Robot(host, realtime_config=RealtimeConfig.Ignore)
    robot.recover_from_errors()
    robot.relative_dynamics_factor = 0.1
    result = {}

    joint_motion = JointWaypointMotion([JointWaypoint(w) for w in WAYPOINTS])
    try:
        robot.move(joint_motion)
        result["joint"] = "completed"
    except Exception as e:  # franky's ControlException and the like
        result["joint"] = f"{type(e).__name__}: {e}"
    result["q_after_joint"] = [float(x) for x in robot.current_joint_state.position]

    wp_motion = CartesianWaypointMotion([
        CartesianWaypoint(RobotPose(Affine([0.0, 0.0, -0.12]), ElbowState(-0.2)),
                          ReferenceType.Relative),
        CartesianWaypoint(RobotPose(Affine([0.08, 0.0, 0.0]), ElbowState(0.0)),
                          ReferenceType.Relative),
        CartesianWaypoint(RobotPose(Affine([0.0, 0.1, 0.0]), ElbowState(0.0)),
                          ReferenceType.Relative),
    ])
    try:
        robot.move(wp_motion)
        result["cartesian"] = "completed"
    except Exception as e:
        result["cartesian"] = f"{type(e).__name__}: {e}"
    result["q_end"] = [float(x) for x in robot.current_joint_state.position]
    result["has_errors"] = bool(robot.has_errors)
    Path(out).write_text(json.dumps(result, indent=1) + "\n")


if __name__ == "__main__":
    main()
