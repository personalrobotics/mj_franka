"""The robot models that ship with mj_franka, by robot profile.

    model = mj_franka.models.load("panda")      # a headless scene: the arm on a floor
    panda = mj_franka.Panda(model, mj_franka.models.config("panda"))

Two robots, each with the Franka Hand, through the same API:
  - "panda": the Franka Emika Panda (FER), MuJoCo Menagerie's model with collision geometry
    only, the controller's joint servos and finger force motors, and gravity compensation;
  - "fr3": the Franka Research 3 (the original revision), Menagerie's franka_fr3 with its
    identified joint friction, the same hand, servos and scene (docs/fr3.md).
<robot>/NOTICE says what was changed and <robot>/LICENSE how it is licensed.
"""

from pathlib import Path

import mujoco

from .._core import Config

ROBOTS = ("panda", "fr3")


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
    return mujoco.MjModel.from_xml_path(str(path(robot)))  # path() checks the name


def config(robot="panda"):
    """The controller configuration of the robot's profile, as the real robot runs it: the model
    elements it drives, one target per 10 ms tick interpolated over 10 physics steps of 1 ms, the
    collision reflex and the robot's limit monitor (docs/contract.md, docs/fr3.md)."""
    _check(robot)
    return Config.panda() if robot == "panda" else Config.fr3()
