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

import hashlib
import os
import tempfile
from importlib import metadata
from pathlib import Path

import mujoco

from .._core import Config, model_id
from . import _calibration
from ._calibration import CalibrationError as CalibrationError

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


def load(robot="panda", hand=True, visual=False, *, calibration=None):
    """The robot's packaged scene, compiled: the arm at the world origin, 1 ms physics steps, and
    the keyframe "home"; with the hand, on a floor. hand and visual as for path(). calibration:
    a lab's measured parameters (a mapping, or a .json or .yaml file) to replace the packaged
    ones; load(..., calibration=c) is spec(..., calibration=c).compile()."""
    if calibration is None:
        return mujoco.MjModel.from_xml_path(str(path(robot, hand, visual)))  # path() checks it
    return spec(robot, hand, visual, calibration=calibration).compile()


def spec(robot="panda", hand=True, visual=False, *, calibration=None):
    """The robot's packaged scene as a new mujoco.MjSpec, to edit before compiling (MuJoCo's
    model editing API). Each call parses the file afresh, so specs are independent of each other
    and of the packaged files; the meshes resolve from the package. spec(...).compile() is
    load(...), bitwise. hand and visual as for path(). calibration: as for load(), applied to
    the new spec; a calibration that cannot be applied raises CalibrationError naming every
    refused field, and nothing is changed."""
    s = mujoco.MjSpec.from_file(str(path(robot, hand, visual)))  # path() checks the name
    if calibration is not None:
        _calibrate(s, robot, hand, calibration)
    return s


def _calibrate(s, robot, hand, calibration):
    data, source = _calibration.read(calibration)
    valid = _calibration.validate(data, robot, hand, s, baseline_id(robot))
    return valid, source, _calibration.apply(s, valid)


def baseline_id(robot="panda"):
    """The identity of the robot's packaged calibratable parameters (joint damping, frictionloss
    and armature; link masses, centers of mass and inertias), the same for every variant: a
    calibration states it as base_model, and is refused by a package whose parameters differ."""
    return _calibration.baseline_id(robot, mujoco.MjSpec.from_file(str(path(robot))))


def calibration_report(robot="panda", hand=True, visual=False, *, calibration):
    """What a calibration changes in a variant, as a dict that json.dumps(..., sort_keys=True)
    writes the same every time: the schema, robot, variant, baseline_id, the packaged file's
    sha256, the source file's name and sha256 (None for a mapping), the sha256 of the validated
    calibration, every change (target, field, before, after, units), the mj_franka and MuJoCo
    versions, and the compiled model's model_id as 16 hex digits."""
    s = mujoco.MjSpec.from_file(str(path(robot, hand, visual)))
    valid, source, changes = _calibrate(s, robot, hand, calibration)
    return {
        "schema_version": _calibration.SCHEMA_VERSION,
        "robot": robot,
        "variant": {"hand": hand, "visual": visual},
        "baseline_id": baseline_id(robot),
        "packaged_sha256": hashlib.sha256(path(robot, hand, visual).read_bytes()).hexdigest(),
        "source": source,
        "calibration_sha256": _calibration.digest(valid),
        "changes": changes,
        "versions": {"mj_franka": metadata.version("mj_franka"), "mujoco": mujoco.__version__},
        "model_id": f"{model_id(s.compile()):016x}",
    }


def export(file, robot="panda", hand=True, visual=False, *, calibration=None):
    """Write the compiled variant, calibrated or not, as a MuJoCo binary model (.mjb) for C++:
    mj_loadModel(file, NULL) gives the model this package compiles, bitwise, with the same
    model_id (MJCF from MjSpec.to_xml keeps 6 digits and would not). The file is replaced
    atomically: on failure the old one stays. Returns the path."""
    file = Path(file)
    model = load(robot, hand, visual, calibration=calibration)
    fd, tmp = tempfile.mkstemp(dir=file.parent, prefix=f".{file.name}.", suffix=".tmp")
    os.close(fd)
    try:
        mujoco.mj_saveModel(model, tmp, None)
        os.replace(tmp, file)
    except BaseException:
        os.unlink(tmp)
        raise
    return file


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
