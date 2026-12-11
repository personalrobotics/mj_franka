"""The sphere scene of SphereMpc (docs/mpc.md): the C++ library's sphere_scene, in Python.

    task = mj_franka.SphereTask()
    model = mj_franka.sphere_scene(task)
    mpc = mj_franka.SphereMpc(mj_franka.Panda(model, mj_franka.models.config("panda")))
"""

import mujoco

from . import models
from ._core import SphereTask


def sphere_scene(task=None, robot="panda"):
    """The packaged robot with the task's soft sphere (contact time constant 50 ms, friction 0.1,
    taking precedence over the arm's own contact parameters), compiled. The same model as the C++
    mj_franka::sphere_scene."""
    task = SphereTask() if task is None else task
    spec = mujoco.MjSpec.from_file(str(models.path(robot)))
    g = spec.worldbody.add_geom(name="sphere", type=mujoco.mjtGeom.mjGEOM_SPHERE,
                                size=[task.radius, 0, 0], pos=list(task.center),
                                rgba=[0.85, 0.35, 0.25, 1])
    g.contype, g.conaffinity = 1, 2  # the arm's collision geoms: contype 2, conaffinity 1
    g.priority = 1
    g.solref = [0.05, 1.0]
    g.friction = [0.1, 0.005, 0.0001]
    return spec.compile()
