"""The franky client for tests/test_fci_franky_sim_contact.py: franky reacting to a contact
force, as franky's own examples/reaction.py does. It imports nothing from mj_franka.

    python tests/fci_contact_franky_client.py <host> <out.json>

franky-control 2.1.0 (libfranka 0.21.3). Its Robot sets collision thresholds of 20 N m and
30 N. A Cartesian impedance motion (franky's, in torque control) heads 6 cm down (base frame) from
where the hand is, its target eased with franky's 1.5 s filter. Two reactions watch it:
- **Force:** Measure.FORCE_Z < -5 N, the condition franky's reaction example uses for a blocked
  downward motion.
- **Time:** after 3 s.
Either one hands over to a TorqueStopMotion. Then a second impedance motion lifts the hand
5 cm, stopped after 1.5 s. Writes which reactions fired, the force they saw, and the end state.
"""

import json
import sys
from pathlib import Path


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    host, out = sys.argv[1], sys.argv[2]
    import franky as f

    robot = f.Robot(host, realtime_config=f.RealtimeConfig.Ignore)  # no realtime kernel here
    robot.recover_from_errors()
    fired = []

    def watch(name):
        def callback(state, rel_time, abs_time):
            fired.append({"reaction": name, "rel_time": rel_time.to_sec(),
                          "O_F_ext_hat_K": [float(x) for x in state.O_F_ext_hat_K]})
        return callback

    def world(dz):  # a Relative target is in the end effector's frame, whose z points down
        pose = robot.current_pose.end_effector_pose
        return f.Affine(pose.translation + [0.0, 0.0, dz], pose.quaternion)

    # The target eases down (time constant 1.5 s): the hand meets the table at about 2.5 cm/s.
    down = f.CartesianImpedanceMotion(world(-0.06), target_type=f.ReferenceType.Absolute,
                                      translational_stiffness=300.0,
                                      filters=f.ImpedanceFilterParams(target_pose_time_constant=1.5))
    force = f.TorqueReaction(f.Measure.FORCE_Z < -5.0, f.TorqueStopMotion())
    force.register_callback(watch("force"))
    timeout = f.TorqueReaction(f.Measure.REL_TIME > 3.0, f.TorqueStopMotion())
    timeout.register_callback(watch("time"))
    down.add_reaction(force)
    down.add_reaction(timeout)
    result = {"z_start": float(robot.current_pose.end_effector_pose.translation[2])}
    try:
        robot.move(down)
        result["down"] = "completed"
    except Exception as e:  # franky.ControlException and the like
        result["down"] = f"{type(e).__name__}: {e}"
    result["z_after_down"] = float(robot.current_pose.end_effector_pose.translation[2])

    up = f.CartesianImpedanceMotion(world(0.05), target_type=f.ReferenceType.Absolute,
                                    translational_stiffness=300.0)
    up.add_reaction(f.TorqueReaction(f.Measure.REL_TIME > 1.5, f.TorqueStopMotion()))
    try:
        robot.move(up)
        result["up"] = "completed"
    except Exception as e:
        result["up"] = f"{type(e).__name__}: {e}"
    state = robot.state
    result.update(fired=fired, has_errors=bool(robot.has_errors),
                  z_end=float(robot.current_pose.end_effector_pose.translation[2]),
                  fz_end=float(state.O_F_ext_hat_K[2]))
    Path(out).write_text(json.dumps(result, indent=1) + "\n")


if __name__ == "__main__":
    main()
