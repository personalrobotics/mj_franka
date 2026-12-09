"""The robot models that ship with mj_franka, by robot profile.

    model = mj_franka.models.load("panda")      # a headless scene: the arm on a floor
    panda = mj_franka.Panda(model, mj_franka.models.config("panda"))

The Panda (Franka Emika Panda, FER, with its hand) is MuJoCo Menagerie's model with collision
geometry only, the controller's joint servos and finger force motors, and gravity compensation;
panda/NOTICE says what was changed and panda/LICENSE how it is licensed. The FR3 is #17.
"""

from pathlib import Path

import mujoco

from .._core import Config

ROBOTS = ("panda",)


def _check(robot):
    if robot not in ROBOTS:
        raise ValueError(f"unknown robot {robot!r}; the packaged robots are {ROBOTS}")


def path(robot="panda"):
    """The robot's MJCF file, with its meshes beside it (for C++ or a scene of your own)."""
    _check(robot)
    return Path(__file__).with_name(robot) / f"{robot}.xml"


def load(robot="panda"):
    """The robot's packaged scene, compiled: the arm at the world origin on a floor, 1 ms physics
    steps, and the keyframe "home"."""
    return mujoco.MjModel.from_xml_path(str(path(robot)))


def config(robot="panda"):
    """The controller configuration of the robot's profile, as the real robot runs it: the model
    elements it drives, one target per 10 ms tick interpolated over 10 physics steps of 1 ms, the
    collision reflex and the limit monitor (docs/contract.md)."""
    _check(robot)
    return Config.panda()
