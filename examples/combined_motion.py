"""A motion generator and an external torque law in one motion (docs/motion.md, "With an external
torque"; issue #97): libfranka's joint_impedance_control example in native MuJoCo.

    python examples/combined_motion.py [--robot panda|fr3]

Each case is a motion with an external torque, with libfranka's defaults (100 Hz cutoff, the rate
limiters on) and mj_franka.hardware.JointImpedanceLaw (the example's gains, toward the desired
joints q_d the generator makes) plus Coriolis, with no feedforward:
  circle    libfranka's example: from its q_goal, a Cartesian pose motion that moves the end
            effector around a 5 cm circle in the y-z plane, accelerating to 0.25 m/s over 2 s,
            for 20 s, then slowing for 2 s, ended by the generator (franka::MotionFinished)
  position  examples/joint_motion.py's position motion from home, with the same law
The law damps toward zero velocity (-D dq), as libfranka's does, so the arm lags q_d while it
moves: most on joint 7, whose stiffness is lowest. examples/downstream/combined_motion.cpp runs
the same cases in C++; tests/test_combined_motion.py checks that the two agree bitwise. Prints
one line per case; exits 1 unless each finishes.
"""

import argparse
import math
import sys

import mujoco
import numpy as np

import mj_franka
from mj_franka import hardware

# libfranka's joint_impedance_control: its start, and its circle.
Q_GOAL = np.array([0, -math.pi / 4, 0, -3 * math.pi / 4, 0, math.pi / 2, math.pi / 4])
RADIUS, MAX_SPEED, ACCELERATION_TIME, RUN_TIME = 0.05, 0.25, 2.0, 20.0
AMPLITUDE = [0.3, 0.2, 0.0, -0.25, 0.0, 0.2, 0.3]  # examples/joint_motion.py's position case
MOVE, HOLD = 1500, 1000


def circle(initial):
    """The example's pose callback, period by period from the initial pose (4 x 4), until it
    returns franka::MotionFinished: the last row. Scalar arithmetic, as the example's."""
    out = []
    time = speed = angle = 0.0
    k = 0
    while True:
        period = 0.0 if k == 0 else 0.001
        time += period
        if speed < MAX_SPEED and time < RUN_TIME:
            speed += period * abs(MAX_SPEED / ACCELERATION_TIME)
        if speed > 0.0 and time > RUN_TIME:
            speed -= period * abs(MAX_SPEED / ACCELERATION_TIME)
        speed = min(max(speed, 0.0), MAX_SPEED)
        angle += period * speed / abs(RADIUS)
        if angle > 2 * math.pi:
            angle -= 2 * math.pi
        pose = initial.copy()
        pose[1, 3] += RADIUS * (1 - math.cos(angle))
        pose[2, 3] += RADIUS * math.sin(angle)
        out.append(pose)
        if time >= RUN_TIME + ACCELERATION_TIME:
            return np.array(out)
        k += 1


def position_commands(q0):
    """examples/joint_motion.py's position motion, in scalar arithmetic."""
    rows = []
    for k in range(1, MOVE + HOLD + 1):
        s = math.sin(math.pi * min(k, MOVE) / MOVE / 2)
        rows.append([q0[j] + s * s * AMPLITUDE[j] for j in range(7)])
    return np.array(rows)


def world(robot, q=None):
    """The packaged robot at home, or at joints q."""
    model = mj_franka.models.load(robot)
    panda = mj_franka.Panda(model, mj_franka.models.config(robot))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    if q is not None:
        data.qpos[:7] = q
    mujoco.mj_forward(model, data)
    return panda, data


def run(robot, case):
    """One case: (the motion, its trace)."""
    law = hardware.JointImpedanceLaw()
    if case == "circle":
        panda, data = world(robot, Q_GOAL)
        config = mj_franka.CartesianConfig(mj_franka.CartesianType.POSE)
        config.external_torque = True
        motion = mj_franka.CartesianMotion(panda, config, law)
        motion.start(data)
        poses = circle(motion.forward(data.qpos[:7].copy()))
        trace = motion.run(data, poses, None, mj_franka.MotionFinish.GENERATOR,
                           np.zeros((len(poses), 7)))
    else:
        panda, data = world(robot)
        config = mj_franka.MotionConfig(mj_franka.MotionType.JOINT_POSITION)
        config.external_torque = True
        motion = mj_franka.Motion(panda, config, law)
        motion.start(data)
        commands = position_commands(data.qpos[:7].copy())
        trace = motion.run(data, commands, mj_franka.MotionFinish.GENERATOR,
                           np.zeros((len(commands), 7)))
    return motion, trace


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--robot", choices=["panda", "fr3"], default="panda")
    args = ap.parse_args()
    ok = True
    for case in ("circle", "position"):
        motion, trace = run(args.robot, case)
        done = motion.status == mj_franka.MotionStatus.FINISHED
        reason = "" if done else f": {motion.reason}"
        print(f"{args.robot} {case}: {len(trace['q'])} periods, {motion.status.name.lower()}"
              f"{reason}; max |q_d - q| {np.abs(trace['q_d'] - trace['q']).max():.4f} rad")
        ok = ok and done
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
