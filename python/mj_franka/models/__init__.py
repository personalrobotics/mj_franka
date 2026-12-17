"""The robot models that ship with mj_franka, by robot profile.

    model = mj_franka.models.load("panda")      # a headless scene: the arm on a floor
    panda = mj_franka.Panda(model, mj_franka.models.config("panda"))

    spec = mj_franka.models.spec("panda")       # the same scene as a mujoco.MjSpec, to edit
    spec.joint("joint2").frictionloss = 0.18    # illustrative value only
    model = spec.compile()

Two robots, each with the Franka Hand, through the same API:
  - "panda": the Franka Emika Panda (FER), MuJoCo Menagerie's model with collision geometry
    only, the controller's joint servos and finger force motors, and gravity compensation;
  - "fr3": the Franka Research 3 (the original revision), Menagerie's franka_fr3 with its
    identified joint friction, the same hand, servos and scene (docs/fr3.md).
<robot>/NOTICE says what was changed and <robot>/LICENSE how it is licensed.

Each robot also comes without the hand and with visual geometry (docs/api.md, "Models"):
  - hand=False: the bare arm (nq = nu = 7), a site "flange" at libfranka's flange frame to
    mount a tool on, and no floor (the scene brings its own surface);
  - visual=True: Menagerie's visual meshes in geom group 2, with contype and conaffinity 0,
    for rendering; the dynamics are the same.
"""

from pathlib import Path

import mujoco

from .._core import Config

ROBOTS = ("panda", "fr3")


def _check(robot):
    if robot not in ROBOTS:
        raise ValueError(f"unknown robot {robot!r}; the packaged robots are {ROBOTS}")


def path(robot="panda", hand=True, visual=False):
    """The robot's MJCF file, with its meshes beside it (for C++ or a scene of your own).
    hand=False: the arm without the Franka Hand, with a site "flange" and no floor; visual=True:
    with Menagerie's visual geometry (group 2, no contact)."""
    _check(robot)
    suffix = ("" if hand else "_flange") + ("_visual" if visual else "")
    return Path(__file__).with_name(robot) / f"{robot}{suffix}.xml"


def load(robot="panda", hand=True, visual=False):
    """The robot's packaged scene, compiled: the arm at the world origin, 1 ms physics steps, and
    the keyframe "home"; with the hand, on a floor. hand and visual as for path()."""
    return mujoco.MjModel.from_xml_path(str(path(robot, hand, visual)))  # path() checks the name


def spec(robot="panda", hand=True, visual=False):
    """The robot's packaged scene as a new mujoco.MjSpec, to edit before compiling (MuJoCo's
    model editing API). Each call parses the file afresh, so specs are independent of each other
    and of the packaged files; the meshes resolve from the package. spec(...).compile() is
    load(...), bitwise. hand and visual as for path()."""
    return mujoco.MjSpec.from_file(str(path(robot, hand, visual)))  # path() checks the name


def config(robot="panda", hand=True):
    """The controller configuration of the robot's profile, as the real robot runs it: the model
    elements it drives, one target per 10 ms tick interpolated over 10 physics steps of 1 ms, the
    collision reflex and the robot's limit monitor (docs/contract.md, docs/fr3.md).
    hand=False pairs with the hand-less model: no finger motors, and the reflex's wrench
    estimate at the site "flange" instead of "grasp"."""
    _check(robot)
    c = Config.panda() if robot == "panda" else Config.fr3()
    if not hand:
        c.fingers = ["", ""]
        c.reflex_site = "flange"
    return c


def links(robot="panda", hand=True):
    """The names of the robot's bodies, base first: the FR3's "base" (no geometry), link0 to
    link7, then, with the hand, hand, left_finger and right_finger. The same with visual=True."""
    _check(robot)
    return (("base",) if robot == "fr3" else ()) + tuple(f"link{i}" for i in range(8)) + (
        ("hand", "left_finger", "right_finger") if hand else ())
