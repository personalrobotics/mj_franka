"""The pylibfranka client for tests/test_fci_franky_sim_load.py: setLoad accepted, refused as
invalid, refused during a motion, then a held motion under the load and a clear. It imports
nothing from mj_franka.

    python tests/fci_load_libfranka_client.py <host> <out.json> <case.json>

The case gives L1 (m_load, F_x_Cload, I_load column-major) and an invalid load. Writes what the
client saw: the states read around each setLoad (q, tau_J, the load and end-effector fields and
libfranka's totals) and each outcome.
"""

import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from fci_franky_sim_client import law  # noqa: E402


def fields(state):
    return {k: np.asarray(getattr(state, k), dtype=float).tolist() for k in (
        "q", "tau_J", "m_ee", "F_x_Cee", "I_ee", "m_load", "F_x_Cload", "I_load", "m_total",
        "F_x_Ctotal", "I_total")}


def attempt(robot, load):
    try:
        robot.set_load(*load)
        return "accepted"
    except Exception as e:  # libfranka's CommandException
        return f"{type(e).__name__}: {e}"


def hold(fr, robot, steps, load=None):
    """A torque motion holding the first q read; with load, setLoad is tried at its 10th
    command. Returns (outcome, setLoad's outcome)."""
    during = None
    try:
        control = robot.start_torque_control()
        goal = None
        for k in range(steps):
            state, _ = control.readOnce()
            q, dq = np.array(state.q), np.array(state.dq)
            goal = q if goal is None else goal
            if load is not None and k == 10:
                during = attempt(robot, load)
            control.writeOnce(fr.Torques(law(q, dq, goal).tolist()))
        control.readOnce()
        finish = fr.Torques([0.0] * 7)
        finish.motion_finished = True
        control.writeOnce(finish)
        return "completed", during
    except Exception as e:
        return f"{type(e).__name__}: {e}", during


def main():
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    host, out, case = sys.argv[1], sys.argv[2], json.loads(sys.argv[3])
    import pylibfranka as fr

    robot = fr.Robot(host, fr.RealtimeConfig.kIgnore)
    result = {"before": fields(robot.read_once())}
    result["set_L1"] = attempt(robot, case["L1"])
    result["after_L1"] = fields(robot.read_once())
    result["set_invalid"] = attempt(robot, case["invalid"])
    result["after_invalid"] = fields(robot.read_once())
    result["motion"] = hold(fr, robot, 300, load=case["L2"])
    result["after_motion"] = fields(robot.read_once())
    result["set_clear"] = attempt(robot, case["clear"])
    result["after_clear"] = fields(robot.read_once())
    Path(out).write_text(json.dumps(result, indent=1) + "\n")


if __name__ == "__main__":
    main()
