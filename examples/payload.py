"""A payload set with libfranka's setLoad, carried by the simulated arm (#94).

    python examples/payload.py [--robot panda|fr3]

Needs only the installed package. An FCI backend Arm (mj_franka.fci) holds still; setLoad adds
a 1.2 kg payload 6 cm beyond the flange and off its axis; the measured joint torque tau_J then
also holds the payload's weight. The change equals J_F^T [f; r x f]: the flange Jacobian, the
payload's weight f, and its moment arm r from the flange. Clearing the load (mass 0) restores
the arm's model itself. Exits 1 if either check fails.

The payload is not the end effector: the hand (or a mounted tool) is published as m_ee, F_x_Cee
and I_ee, the payload as m_load, F_x_Cload and I_load, and each is counted once (docs/fci.md,
"Loads").
"""

import argparse
import sys

import mujoco
import numpy as np

from mj_franka import fci

M_LOAD = 1.2                                     # kg
F_X_CLOAD = np.array([0.03, -0.02, 0.06])        # m, flange to its centre of mass, flange frame
I_LOAD = np.diag([0.004, 0.006, 0.008]).flatten(order="F")  # kg m^2 about it, column-major


def weight_torque(model, data):
    """J_F^T [f; r x f] at the arm's joints: the torque that holds the payload's weight."""
    link7 = model.body("link7").id
    rot, pos = data.xmat[link7].reshape(3, 3), data.xpos[link7]
    flange = pos + rot @ [0.0, 0.0, 0.107]  # libfranka's flange frame: 0.107 m along link7's z
    jacp, jacr = np.zeros((3, model.nv)), np.zeros((3, model.nv))
    mujoco.mj_jac(model, data, jacp, jacr, flange, link7)
    f = -M_LOAD * model.opt.gravity
    r = rot @ F_X_CLOAD
    return (jacp.T @ f + jacr.T @ np.cross(r, f))[:7]


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--robot", choices=("panda", "fr3"), default="fr3")
    robot = parser.parse_args().robot
    arm = fci.Arm(robot)
    base = arm.model
    for _ in range(100):
        arm.step()
    before = arm.state()["tau_J"].copy()
    arm.set_load(M_LOAD, F_X_CLOAD, I_LOAD)
    for _ in range(100):
        arm.step()
    s = arm.state()
    expect = weight_torque(arm.model, arm.data)
    error = float(np.max(np.abs(s["tau_J"] - before - expect)))
    print(f"{robot}: setLoad {s['m_load']} kg at {s['F_x_Cload'].tolist()} m; the hand stays "
          f"m_ee {s['m_ee']:.4f} kg")
    print(f"  tau_J change {np.round(s['tau_J'] - before, 4).tolist()} N m")
    print(f"  J_F^T [f; r x f] {np.round(expect, 4).tolist()} N m (difference {error:.1e})")
    arm.set_load(0.0, np.zeros(3), np.zeros(9))
    restored = arm.model is base
    print(f"  cleared: the arm's own model again {restored}")
    ok = error <= 1e-9 and restored
    print("ok" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
