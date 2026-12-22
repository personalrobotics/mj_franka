"""The libfranka client for tests/test_fci_franky_sim.py: pylibfranka 0.21.3 (libfranka 0.21.3,
robot protocol v10) in torque control. It imports nothing from mj_franka.

    python tests/fci_franky_sim_client.py <host> <out.npz> <case.json>

For each entry of the case's offsets, one torque motion: a joint impedance law toward the
motion's first measured q plus the offset, reached over the case's ramp (periods counted from
the first state that moved, so the torque starts and changes within the robot's torque rate,
#134; 0: at once), optionally shaped as libfranka's control loop shapes
torques (its low-pass filter, then its rate limiter, both against the echoed tau_J_d). The law
reads only the state, never a cycle count or the time, so its output does not depend on which
state starts the motion.

How long a motion runs. Until the arm moves, the client may read the paused state more than
once: libfranka returns the newest state on the socket, and how many paused states the server
published before the first step depends on the wall clock. So the client counts `steps`
commands from the first state whose q differs from the motion's first q; the server then steps
1 + steps times. A zero-torque case does not move the arm and counts every command instead.

With jitter, each command waits a random 0..jitter s first. Writes every state read and every
torque sent.

The law and the shaping are also imported by the test, for the native reference.
"""

import json
import sys
import time

import numpy as np

K = np.array([600.0, 600.0, 600.0, 600.0, 250.0, 150.0, 50.0])
D = np.array([50.0, 50.0, 50.0, 20.0, 20.0, 20.0, 10.0])
DELTA_T = 1e-3  # libfranka's kDeltaT
MAX_TORQUE_RATE = 1000.0 - 1e-3  # libfranka's kMaxTorqueRate (1000 - kLimitEps)
MAX_CUTOFF = 1000.0  # libfranka's kMaxCutoffFrequency: at or above it, no filter


def law(q, dq, goal, zero=False):
    if zero:
        return np.zeros(7)
    return K * (goal - q) - D * dq


def target(start, offset, counted, ramp):
    """The goal: start + offset, reached linearly over ramp periods (0: at once)."""
    f = 1.0 if not ramp else min(1.0, (counted + 1) / ramp)
    return start + np.asarray(offset, dtype=float) * f


def shape(tau, tau_J_d, cutoff, limit_rate):
    """libfranka 0.21.3's ControlLoop<Torques>::createControlCommand, after the callback."""
    out = np.array(tau, dtype=float)
    if cutoff < MAX_CUTOFF:
        gain = DELTA_T / (DELTA_T + (1.0 / (2.0 * np.pi * cutoff)))
        out = gain * out + (1 - gain) * tau_J_d
    if limit_rate:
        rate = np.minimum(np.maximum((out - tau_J_d) / DELTA_T, -MAX_TORQUE_RATE),
                          MAX_TORQUE_RATE)
        out = tau_J_d + rate * DELTA_T
    return out


FIELDS = ("q", "dq", "tau_J", "tau_J_d", "O_T_EE", "tau_ext_hat_filtered", "O_F_ext_hat_K")


def main():
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    host, out, case = sys.argv[1], sys.argv[2], json.loads(sys.argv[3])
    import pylibfranka as fr

    robot = fr.Robot(host, fr.RealtimeConfig.kIgnore)  # no realtime kernel on the test hosts
    rng = np.random.default_rng(case.get("seed", 0))
    rows = {k: [] for k in ("motion", "message_id", "sent", *FIELDS)}

    def read(control, motion):
        state, _ = control.readOnce()
        rows["motion"].append(motion)
        rows["message_id"].append(round(state.time.to_sec() * 1000.0))
        for f in FIELDS:
            rows[f].append(np.array(getattr(state, f), dtype=float))
        return state

    for motion, offset in enumerate(case["offsets"]):
        control = robot.start_torque_control()
        start = None
        counted = 0
        while counted < case["steps"]:
            state = read(control, motion)
            q, dq = np.array(state.q), np.array(state.dq)
            if start is None:
                start = q
            if counted or case.get("zero", False) or not np.array_equal(q, start):
                counted += 1
            goal = target(start, offset, counted, case.get("ramp", 0))
            tau = shape(law(q, dq, goal, case.get("zero", False)), np.array(state.tau_J_d),
                        case["cutoff"], case["limit_rate"])
            rows["sent"].append(tau)
            if case.get("jitter"):
                time.sleep(rng.uniform(0.0, case["jitter"]))
            control.writeOnce(fr.Torques(tau.tolist()))
        read(control, motion)
        rows["sent"].append(np.zeros(7))  # the last read is answered by the finish: zero torque
        finish = fr.Torques([0.0] * 7)
        finish.motion_finished = True
        control.writeOnce(finish)
    np.savez(out, **{k: np.array(v) for k, v in rows.items()})


if __name__ == "__main__":
    main()
