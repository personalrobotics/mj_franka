"""Move one arm joint in simulation and print what was commanded and what the joint did.

    python -m mj_franka.quickstart                 # the Panda
    python -m mj_franka.quickstart --robot fr3     # the FR3: the same API, its own model and limits

Headless: the packaged robot model, no viewer, no robot. Each 10 ms tick sends one joint target
to the production controller, which ramps to it over 10 physics steps of 1 ms on your MjData.
"""

import argparse
import math

import mujoco

import mj_franka

ROBOT = "panda"  # the robot profile (mj_franka.models.ROBOTS)
JOINT = 4  # the joint to move, 1-7
DELTA = 0.3  # rad, added to the joint's home position
MOVE = 1.0  # s, a smooth (cosine) ramp to the new position
HOLD = 0.5  # s, then hold it
NAMES = {"panda": "Panda", "fr3": "FR3"}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--robot", choices=mj_franka.models.ROBOTS, default=ROBOT)
    robot = ap.parse_args(argv).robot
    model = mj_franka.models.load(robot)
    panda = mj_franka.Panda(model, mj_franka.models.config(robot))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    arm = [model.joint(f"joint{j}").qposadr[0] for j in range(1, 8)]
    home = data.qpos[arm].copy()

    controller = mj_franka.Controller(panda)
    controller.reset(home)  # the controller starts holding where the arm is
    tick = panda.config.tick
    moving, total = round(MOVE / tick), round((MOVE + HOLD) / tick)
    print(f"{robot}: joint {JOINT} from {home[JOINT - 1]:+.4f} rad by {DELTA:+.4f} rad over "
          f"{MOVE:.1f} s, then held {HOLD:.1f} s")
    print(f"one target per {tick * 1000:.0f} ms tick, {panda.config.substeps} physics steps of "
          f"{model.opt.timestep * 1000:.0f} ms each")
    print(f"{'t [s]':>6} {'commanded [rad]':>16} {'measured [rad]':>15} {'limit use':>10}")
    target, worst, reflex = home.copy(), 0.0, False
    for k in range(total):
        s = min(1.0, (k + 1) / moving)
        target[JOINT - 1] = home[JOINT - 1] + DELTA * (1.0 - math.cos(math.pi * s)) / 2.0
        result = controller.tick(data, target)  # 10 physics steps, then mj_forward
        use = controller.limit_use(data)  # > 1 would exceed one of the robot's limits
        worst, reflex = max(worst, use), reflex or result.reflex
        if (k + 1) % 10 == 0:
            print(f"{data.time:6.2f} {target[JOINT - 1]:16.4f} {data.qpos[arm[JOINT - 1]]:15.4f} "
                  f"{use:10.3f}")
        if result.reflex:
            break
    error = data.qpos[arm[JOINT - 1]] - target[JOINT - 1]
    print(f"final error {error:+.4f} rad; worst limit use {worst:.3f}; reflex: "
          f"{'stopped the arm' if reflex else 'none'}")

    # The same move as one step: its first tick asks for the whole change in 10 ms.
    step = mj_franka.Controller(panda)
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    step.reset(home)
    jump = home.copy()
    jump[JOINT - 1] += DELTA
    step.tick(data, jump)
    print(f"as a single step, the first tick's limit use is {step.limit_use(data):.1f}: "
          f"over 1 exceeds a {NAMES[robot]} limit (docs/contract.md)")
    return 1 if reflex or worst > 1.0 else 0


if __name__ == "__main__":
    raise SystemExit(main())
