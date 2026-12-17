"""The franky client for tests/test_fci_franky_sim_panda.py's identity checks (#24): the robot
model a libfranka 0.9.2 client downloads from the server, evaluated at the joint states the test
gives. It imports nothing from mj_franka.

    python tests/fci_identity_franky_client.py <host> <out.json> <states.json>

franky-control 2.1.0+libfranka.0.9.2. states.json holds {"q": [[7]...], "dq": [[7]...]}. For
each, libfranka's Model (franky's robot.model) gives the poses and zero Jacobians of joints 1 to
7, the flange and the end effector, with the F_T_EE and EE_T_K the robot published; the mass
matrix and the Coriolis and gravity torques, with the end effector's totals (m_total,
F_x_Ctotal, I_total) libfranka computed from the published state. Writes them at full
precision, with the state they came from and franky's own joint limits for the robot.
"""

import json
import sys
from pathlib import Path

import numpy as np


def limit(x):
    """franky's limit object, as a value or a list of values."""
    x = getattr(x, "max", x)
    try:
        return float(x)
    except TypeError:
        return [float(v) for v in x]


def main():
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    host, out, states = sys.argv[1], sys.argv[2], json.loads(Path(sys.argv[3]).read_text())
    import franky as f

    robot = f.Robot(host, realtime_config=f.RealtimeConfig.Ignore)  # no realtime kernel here
    model, s = robot.model, robot.state
    I_total, m_total = np.asarray(s.I_total), float(s.m_total)
    F_x_Ctotal = np.asarray(s.F_x_Ctotal)
    F_T_EE, EE_T_K = s.F_T_EE, s.EE_T_K
    frames = [getattr(f.Frame, n) for n in
              ("Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6", "Joint7", "Flange",
               "EndEffector")]
    result = {"state": {"q": list(s.q), "m_ee": s.m_ee, "F_x_Cee": list(s.F_x_Cee),
                        "I_ee": list(np.asarray(s.I_ee).ravel(order="F")), "m_total": m_total,
                        "F_x_Ctotal": F_x_Ctotal.tolist(),
                        "I_total": I_total.ravel(order="F").tolist(),
                        "O_T_EE": np.asarray(s.O_T_EE.matrix).tolist(),
                        "F_T_EE": np.asarray(F_T_EE.matrix).tolist(),
                        "pose_EE_now": np.asarray(model.pose(f.Frame.EndEffector, s).matrix)
                        .tolist()},
              "limits": {n: limit(getattr(robot, n)) for n in
                         ("joint_velocity_limit", "joint_acceleration_limit",
                          "rotation_velocity_limit", "translation_velocity_limit")},
              "samples": []}
    for q, dq in zip(states["q"], states["dq"]):
        q, dq = np.array(q), np.array(dq)
        result["samples"].append({
            "pose": [np.asarray(model.pose(fr, q, F_T_EE, EE_T_K).matrix).tolist()
                     for fr in frames],
            "zero_jacobian": [np.asarray(model.zero_jacobian(fr, q, F_T_EE, EE_T_K)).tolist()
                              for fr in frames],
            "mass": np.asarray(model.mass(q, I_total, m_total, F_x_Ctotal)).tolist(),
            "coriolis": np.asarray(model.coriolis(q, dq, I_total, m_total, F_x_Ctotal))
            .ravel().tolist(),
            "gravity": np.asarray(model.gravity(q, m_total, F_x_Ctotal, [0.0, 0.0, -9.81]))
            .ravel().tolist()})
    Path(out).write_text(json.dumps(result) + "\n")


if __name__ == "__main__":
    main()
