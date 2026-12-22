"""The pylibfranka client for tests/test_fci_feedback.py: it records every RobotState field it
reads, per state, through a joint position motion, then a torque press onto the table, with
an offset and rotated end effector. It imports nothing from mj_franka.

    python tests/fci_feedback_libfranka_client.py <host> <out.json> <case.json>

The case gives setCollisionBehavior's four threshold arrays, setEE's NE_T_EE (column-major
16), the press's step count, and the joint states (model_q, model_dq) at which the client then
queries libfranka's Model, after the state read once the press ends. If the press ended in a
reflex, the client first recovers (automaticErrorRecovery) and lifts the hand off the table with
the same raised cosine on joint 2 ("again"). Writes <out.json> (the field layout, the mode and error
events, and how each motion ended) and <out.json>.bin: one float64 row per state read, in the
layout's order, beginning with the state's time in ms (libfranka sets it from the message ID);
the JSON's phase lists each row's motion (idle, swing or press).
tests/fci_libfranka092_client.cpp's feedback mode writes the same files for libfranka 0.9.2.
"""

import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from fci_franky_sim_client import MAX_CUTOFF, law, shape  # noqa: E402

# Every RobotState field pylibfranka 0.21.3 exposes with a numeric value, and its size; time,
# robot_mode and the error bits are kept apart. The Panda's client writes the same list.
FIELDS = (
    ("O_T_EE", 16), ("O_T_EE_d", 16), ("F_T_EE", 16), ("F_T_NE", 16), ("NE_T_EE", 16),
    ("EE_T_K", 16), ("m_ee", 1), ("I_ee", 9), ("F_x_Cee", 3), ("m_load", 1), ("I_load", 9),
    ("F_x_Cload", 3), ("m_total", 1), ("I_total", 9), ("F_x_Ctotal", 3), ("elbow", 2),
    ("elbow_d", 2), ("elbow_c", 2), ("delbow_c", 2), ("ddelbow_c", 2), ("tau_J", 7),
    ("tau_J_d", 7), ("dtau_J", 7), ("q", 7), ("q_d", 7), ("dq", 7), ("dq_d", 7), ("ddq_d", 7),
    ("joint_contact", 7), ("cartesian_contact", 6), ("joint_collision", 7),
    ("cartesian_collision", 6), ("tau_ext_hat_filtered", 7), ("O_F_ext_hat_K", 6),
    ("K_F_ext_hat_K", 6), ("O_dP_EE_d", 6), ("O_ddP_O", 3), ("O_T_EE_c", 16),
    ("O_dP_EE_c", 6), ("O_ddP_EE_c", 6), ("theta", 7), ("dtheta", 7),
    ("control_command_success_rate", 1),
)
SWING = [0.05, 0.0, 0.0, 0.0, 0.0, 0.0, 0.05]  # rad: joints 1 and 7, which do not lower the hand
SWING_MS = 400  # a raised cosine over 400 ms, then 100 ms at the goal; the time counts
# states read since the arm first moved, as tests/fci_joint_libfranka_client.py's does
LIFT = [0.0, -0.05, 0.0, 0.0, 0.0, 0.0, 0.0]  # rad: joint 2 back, the hand up off the table
PRESS = [0.0, 0.12, 0.0, 0.0, 0.0, 0.0, 0.0]  # joint 2 forward: the hand goes down
RATE = 0.01  # rad/s, as tests/fci_contact_libfranka_client.py presses


def errors(e):
    return sorted(n for n in dir(e) if not n.startswith("_") and getattr(e, n) is True)


class Recorder:
    def __init__(self):
        self.rows, self.phases, self.events, self.last = [], [], [], None

    def __call__(self, state, phase):
        ms = round(state.time.to_sec() * 1000)
        row = [float(ms)]
        for name, size in FIELDS:
            v = getattr(state, name)
            row.extend([float(v)] if size == 1 else [float(x) for x in v])
        self.rows.append(row)
        self.phases.append(phase)
        event = [state.robot_mode.name, errors(state.current_errors),
                 errors(state.last_motion_errors)]
        if event != self.last:
            self.events.append({"time_ms": ms, "phase": phase, "mode": event[0],
                                "current_errors": event[1], "last_motion_errors": event[2]})
            self.last = event


def swing(fr, robot, rec, phase="swing", amplitude=SWING):
    try:
        control = robot.start_joint_position_control(fr.ControllerMode.JointImpedance)
        start, q0, moved = None, None, 0
        while True:
            state, _ = control.readOnce()
            rec(state, phase)
            q = np.array(state.q)
            if start is None:
                start, q0 = np.array(state.q_d), q
            if moved or not np.array_equal(q, q0):
                moved += 1
            t = min(moved + 1, SWING_MS)  # ms, counting states since the arm first moved
            goal = start + np.array(amplitude) * 0.5 * (1 - np.cos(np.pi * t / SWING_MS))
            command = fr.JointPositions(goal.tolist())
            if moved + 1 >= SWING_MS + 100:
                command.motion_finished = True
                control.writeOnce(command)
                return "completed"
            control.writeOnce(command)
    except Exception as e:  # libfranka's ControlException (or CommandException)
        return f"{type(e).__name__}: {e}"


def press(fr, robot, rec, steps):
    try:
        control = robot.start_torque_control()
        start, counted = None, 0
        while counted < steps:
            state, _ = control.readOnce()
            rec(state, "press")
            q, dq = np.array(state.q), np.array(state.dq)
            if start is None:
                start = q
            if counted or not np.array_equal(q, start):
                counted += 1
            offset = np.array(PRESS)
            goal = start + offset * min(1.0, (counted + 1) * 1e-3 * RATE / np.max(np.abs(offset)))
            # libfranka's rate limiter (no filter), as a robot client must send it (#134):
            # pylibfranka 0.21.3's start_torque_control applies none, so the client does.
            tau = shape(law(q, dq, goal), np.array(state.tau_J_d), MAX_CUTOFF, True)
            control.writeOnce(fr.Torques(tau.tolist()))
        state, _ = control.readOnce()
        rec(state, "press")
        finish = fr.Torques(shape(np.zeros(7), np.array(state.tau_J_d), MAX_CUTOFF,
                                  True).tolist())
        finish.motion_finished = True
        control.writeOnce(finish)
        return "completed"
    except Exception as e:
        return f"{type(e).__name__}: {e}"


def model_queries(robot, state, qs, dqs):
    """libfranka's Model at the state read after the press, then at each sample's q and dq in
    that state: mass, Coriolis, gravity and the end effector's zero Jacobian, with the state's
    end effector totals and O_ddP_O."""
    model = robot.load_model()
    out = []
    for q, dq in [(None, None), *zip(qs, dqs)]:
        if q is not None:
            state.q, state.dq = q, dq
        out.append({"q": list(state.q), "dq": list(state.dq), "mass": list(model.mass(state)),
                    "coriolis": list(model.coriolis(state)),
                    "gravity": list(model.gravity(state)),
                    "zero_jacobian": list(model.zero_jacobian(state))})
    return {"m_total": state.m_total, "F_x_Ctotal": list(state.F_x_Ctotal),
            "I_total": list(state.I_total), "O_ddP_O": list(state.O_ddP_O),
            "F_T_EE": list(state.F_T_EE), "samples": out}


def main():
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    host, out, case = sys.argv[1], Path(sys.argv[2]), json.loads(sys.argv[3])
    import pylibfranka as fr

    robot = fr.Robot(host, fr.RealtimeConfig.kIgnore)  # no realtime kernel on the test hosts
    robot.set_collision_behavior(*case["thresholds"])
    robot.set_EE(case["NE_T_EE"])
    rec = Recorder()
    rec(robot.read_once(), "idle")
    result = {"fields": FIELDS, "swing": swing(fr, robot, rec)}
    result["press"] = press(fr, robot, rec, case["steps"])
    after = robot.read_once()
    rec(after, "idle")
    if after.robot_mode.name == "Reflex":  # recover, then the swing again
        robot.automatic_error_recovery()
        rec(robot.read_once(), "idle")
        result["again"] = swing(fr, robot, rec, "again", LIFT)
        after = robot.read_once()
        rec(after, "idle")
    result["events"], result["phase"] = rec.events, rec.phases
    result["model"] = model_queries(robot, after, case["model_q"], case["model_dq"])
    np.array(rec.rows, dtype="<f8").tofile(f"{out}.bin")
    out.write_text(json.dumps(result, indent=1) + "\n")


if __name__ == "__main__":
    main()
