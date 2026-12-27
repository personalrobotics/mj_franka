"""The scene and candidates of README.md's "Evaluate multiple futures": a fixed sphere between the
hand and a goal, and 25 arcs past it. Illustrative code, outside the public API and its
compatibility guarantees (docs/semver_policy.md); it ships in the wheel so the README's program
runs from an installed package:

    from mj_franka.examples.sphere_reaches import OFFSETS, reaches, scene

    panda, data, goal = scene()                 # the Panda at home, the sphere in the way
    ...                                         # a controller, its pool and its checkpoint
    targets = reaches(controller.pose(data), goal)

Only candidate generation lives here; the rollout, scoring and selection stay in your program.
examples/scoring.py uses the same scene and candidates.
"""

import mujoco
import numpy as np

import mj_franka as mjf

OFFSETS = np.linspace(-0.3, 0.3, 25)  # m: each arc's bulge, down (negative) or up


def scene():
    """(panda, data, goal): the sphere scene with the sphere moved between the hand and its goal
    (center [0.55, 0.2, 0.45] m, half-size 0.15 m), the Panda's public profile and its data at
    the home keyframe, forwarded. goal is the task's 3-vector, m in the base frame."""
    task = mjf.SphereTask()
    task.center, task.half = [0.55, 0.2, 0.45], 0.15
    model = mjf.sphere_scene(task)
    panda = mjf.Panda(model, mjf.models.config("panda"))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    return panda, data, np.array(task.goal())


def reaches(pose, goal, offsets=OFFSETS, periods=3500):
    """Cartesian targets, len(offsets) x periods x 4 x 4: from pose's position to goal, each an
    arc that bulges in z by its offset (m) at its middle. Its parameter advances uniformly, one
    target per 1 ms period, at a nominal average speed of 10 cm/s along the arc (its length over
    the time to traverse it; the speed varies along the arc), and then holds the goal. A wider arc
    is longer, so it is still on its way when the 3.5 s horizon ends. The orientation stays
    pose's."""
    start = pose[:3, 3]
    targets = np.tile(pose, (len(offsets), periods, 1, 1))
    for i, b in enumerate(offsets):
        def arc(s, b=b):
            return start + s * (goal - start) + np.sin(np.pi * s) * [0, 0, b]
        points = arc(np.linspace(0, 1, 201)[:, None])
        length = np.linalg.norm(np.diff(points, axis=0), axis=1).sum()   # m, along the arc
        # 1e-4 m of length per 1 ms; an arc of no length (pose at the goal) holds the goal
        s = np.minimum(np.arange(1, periods + 1) * 1e-4 / max(length, 1e-12), 1)
        targets[i, :, :3, 3] = arc(s[:, None])
    return targets
