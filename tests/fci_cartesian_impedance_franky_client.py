"""The franky client for tests/test_fci_franky_sim_cartesian_impedance.py (#96): motion
generators under the robot's internal Cartesian impedance controller (franky-control 2.1.0, with
libfranka 0.21.3 on the FR3 or 0.9.2 on the Panda). It imports nothing from mj_franka.

    python tests/fci_cartesian_impedance_franky_client.py <host> <out.json> <settings.json>

Robot(..., controller_mode=CartesianImpedance), relative_dynamics_factor 0.1. Before its Moves:
setCartesianImpedance(K_x) and setK(EE_T_K, column-major), from settings.json. Then, each a Move
of its own:
- pose: a relative CartesianMotion (franky's: in the end effector's frame) of 4 cm along x and
  -3 cm along z, turning 0.2 rad about z;
- joint: a JointMotion to the joints read now plus [0.1, -0.1, 0, -0.1, 0, 0.1, 0.1] rad;
- velocity: a CartesianVelocityMotion at [0, 0.03, 0.02] m/s and -0.1 rad/s about base z, held
  1 s.
Writes each call's outcome and whether the robot reports an error.
"""

import json
import sys
from pathlib import Path


def main():
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    host, out = sys.argv[1], sys.argv[2]
    settings = json.loads(Path(sys.argv[3]).read_text())
    import math

    import numpy as np
    from franky import (Affine, CartesianMotion, CartesianVelocityMotion, ControllerMode,
                        Duration, JointMotion, RealtimeConfig, ReferenceType, Robot, RobotPose,
                        RobotVelocity, Twist)

    robot = Robot(host, realtime_config=RealtimeConfig.Ignore,
                  controller_mode=ControllerMode.CartesianImpedance)
    robot.recover_from_errors()
    robot.relative_dynamics_factor = 0.1
    result = {"calls": []}

    def attempt(name, call):
        try:
            call()
            outcome = "completed"
        except Exception as e:  # franky's ControlException, CommandException and the like
            outcome = f"{type(e).__name__}: {e}"
        result["calls"].append({"name": name, "outcome": outcome})

    attempt("set_cartesian_impedance", lambda: robot.set_cartesian_impedance(settings["K_x"]))
    attempt("set_k", lambda: robot.set_k(settings["EE_T_K"]))

    half = 0.1
    turn = [0.0, 0.0, math.sin(half), math.cos(half)]
    attempt("pose", lambda: robot.move(CartesianMotion(
        RobotPose(Affine([0.04, 0.0, -0.03], turn)), ReferenceType.Relative)))
    q = np.array(robot.state.q)
    attempt("joint", lambda: robot.move(JointMotion(
        q + np.array([0.1, -0.1, 0.0, -0.1, 0.0, 0.1, 0.1]))))
    attempt("velocity", lambda: robot.move(CartesianVelocityMotion(
        RobotVelocity(Twist([0.0, 0.03, 0.02], [0.0, 0.0, -0.1])), duration=Duration(1000))))
    result["has_errors"] = bool(robot.has_errors)
    Path(out).write_text(json.dumps(result, indent=1) + "\n")


if __name__ == "__main__":
    main()
