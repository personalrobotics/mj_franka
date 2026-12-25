"""The sprung-plate task of docs/plate.md (#104): its scene, controller configuration, approach
and press, candidate family and objective. Illustrative code, outside the public API and its
compatibility guarantees (docs/semver_policy.md); it ships in the wheel so that the plate
programs run from an installed package:

    from mj_franka.examples import plate

    home, model, data, control = plate.setup("panda")   # or "fr3": the profile's name alone
    pressed, record = plate.press(control, data)        # #29's approach and press, into contact
    pool = mf.make_pool(control, workers=8)
    targets = plate.candidates(pressed["target"][-1], 0, plate.DELTAS)
    batch = pool.rollout(control.capture(data), targets, trace=["load"])
    best = batch.select(plate.force_error(batch))

examples/plate_slide.py plans on the batch API, examples/plate_mpc.py through mf.Mpc, and
examples/downstream/plate_mpc.cpp is the same task in C++. The planning loops stay in those
programs; only the task lives here.
"""

import mujoco
import numpy as np

import mj_franka as mf

ROBOTS = ("panda", "fr3")

# The scene (docs/plate.md, "The scene").
TOOL_RADIUS, TOOL_OFFSET = 0.01, 0.03  # m: the tool sphere; its center below the hand's EE
GAP = 0.03            # m: from the tool to the plate's surface at home
TILT = np.radians(5)  # the plate's surface rises along +x
PLATE_STIFFNESS, PLATE_DAMPING, PLATE_MASS = 2000.0, 40.0, 2.0  # N/m, N s/m, kg: along x
FORBIDDEN = ["link5", "link6", "hand", "left_finger", "right_finger"]  # may not touch the plate
# #29's contact: frictionless (condim 1), with the packaged arm's solver parameters.
CONTACT = dict(condim=1, solref=[0.004, 1.0], solimp=[0.99, 0.999, 0.0005, 0.5, 2.0])

# The controller: #29's gains (docs/impedance.md), in the base frame; D = 2 sqrt(K).
K_TRANSLATION, K_ROTATION = [600.0, 600.0, 150.0], [10.0] * 3  # N/m, N m/rad

# The task.
WANT = 10.0           # N: the vertical contact force to hold
SPEED = 0.05          # m/s along +x
LENGTH = 0.15         # m: the run ends when the tool has passed this far from home
STANDOFF, PRESS_SPEED = 0.005, 0.002  # #29: approach to 5 mm above touching, press at 2 mm/s
APPROACH, SETTLE = 1000, 3000         # periods

# The candidate family.
HORIZON = 500         # periods per candidate
BLEND = 200           # periods over which a candidate reaches its height change
DELTAS = np.linspace(-0.06, 0.09, 31)          # m, + is down: 5 mm apart
REFUSE_DELTAS = np.linspace(0.10, 0.15, 11)    # m: a family that only presses too hard

DT = 1e-3


def config():
    """The controller's configuration: #29's gains, with the end effector at the tool's center."""
    c = mf.ImpedanceConfig()
    c.stiffness, c.damping = mf.compliance_gains(K_TRANSLATION, K_ROTATION)
    tool = np.eye(4)
    tool[2, 3] = TOOL_OFFSET
    c.NE_T_EE = tool
    return c


def home_pose(robot):
    """The end effector (the tool's center) at home, on the packaged model."""
    m = mf.models.load(robot)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    mujoco.mj_forward(m, d)
    return mf.CartesianImpedance(mf.Panda(m, mf.models.config(robot)), config()).pose(d)


def scene(robot, home):
    """The packaged arm with the tool on link7 and the sprung, tilted plate."""
    spec = mf.models.spec(robot)
    # The tool: its own massless body on link7 (the flange, 0.107 m, then the hand's 0.1034 m to
    # its EE, then TOOL_OFFSET), so the arm's dynamics are the packaged ones. Only the plate
    # collides with it.
    tool = spec.body("link7").add_body(name="tool", pos=[0, 0, 0.107 + 0.1034 + TOOL_OFFSET])
    tool.add_geom(name="tool", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[TOOL_RADIUS, 0, 0],
                  density=0, contype=4, conaffinity=0, **CONTACT)
    # The plate: its surface GAP below the tool at home, tilted about the y axis through the
    # point under the tool, from 15 cm behind it to 35 cm ahead. It slides along world x on a
    # spring: the joint's axis is in the plate's tilted frame.
    x0, top = home[0, 3], home[2, 3] - TOOL_RADIUS - GAP
    q = np.zeros(4)
    mujoco.mju_axisAngle2Quat(q, [0, 1, 0], -TILT)
    plate = spec.worldbody.add_body(name="plate", pos=[x0, 0.0, top], quat=q)
    plate.add_joint(name="plate_x", type=mujoco.mjtJoint.mjJNT_SLIDE,
                    axis=[np.cos(TILT), 0.0, -np.sin(TILT)],
                    stiffness=PLATE_STIFFNESS, damping=PLATE_DAMPING)
    plate.add_geom(name="plate", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.25, 0.15, 0.01],
                   pos=[0.1, 0.0, -0.01], mass=PLATE_MASS, contype=1, conaffinity=2 | 4,
                   **CONTACT)
    for key in spec.keys:  # the plate starts at its spring's rest
        key.qpos = list(key.qpos) + [0.0]
    return spec.compile()


def slide_x(j):
    """The slide's x offset at period j after it starts: the speed ramps up over BLEND."""
    t, ramp = np.asarray(j, float) * DT, BLEND * DT
    return np.where(t < ramp, SPEED * t * t / (2 * ramp), SPEED * (t - ramp / 2))


def press_targets(T0, past):
    """#29's protocol: approach, settle, then press to `past` beyond the touching height."""
    k = np.arange(1, APPROACH + 1)
    reach = GAP - STANDOFF
    approach = reach * np.sin(np.pi / 2 * k / APPROACH) ** 2
    n = int(round((GAP + past - reach) / PRESS_SPEED / DT))
    press = np.minimum(reach + PRESS_SPEED * DT * np.arange(1, n + 1), GAP + past)
    depth = np.concatenate([approach, np.full(SETTLE, reach), press])
    targets = np.tile(T0, (len(depth), 1, 1))
    targets[:, 2, 3] = T0[2, 3] - depth
    return targets


def candidates(r0, j, deltas):
    """The candidate family: from the last target r0, at slide period j, one plan per height
    change. Each continues the slide and blends to its height with a smoothstep."""
    s = np.arange(1, HORIZON + 1)
    blend = np.minimum(s / BLEND, 1.0)
    blend = blend * blend * (3 - 2 * blend)
    targets = np.tile(r0, (len(deltas), HORIZON, 1, 1))
    targets[:, :, 0, 3] = r0[0, 3] + slide_x(j + s) - slide_x(j)
    targets[:, :, 2, 3] = r0[2, 3] - deltas[:, None] * blend[None, :]
    return targets


def force_error(batch):
    """The objective: per candidate, the RMS error of the vertical contact force over the
    periods it ran, N. The force is the reflex's wrench estimate along +z (load[9])."""
    fz = batch.series("load")[..., 9]
    err = np.where(batch.valid, (fz - WANT) ** 2, 0.0).sum(1)
    return np.sqrt(err / np.maximum(batch.periods, 1))


def setup(robot):
    """(home, model, data, control): the scene for robot ("panda" or "fr3"), its data at the
    home keyframe, and a started controller with the profile's reflex enabled."""
    home = home_pose(robot)
    model = scene(robot, home)
    panda = mf.Panda(model, mf.models.config(robot))  # the profile, reflex enabled
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    control = mf.CartesianImpedance(panda, config())
    control.start(data)
    return home, model, data, control


def press(control, data):
    """Approach and press to the depth the controller's z stiffness predicts for WANT."""
    rows = control.run(data, press_targets(control.pose(data), WANT / K_TRANSLATION[2]))
    fz = rows["load"][:, 9]
    first = int(np.argmax(fz > 0))
    return rows, {"periods": len(fz), "status": control.status.name.lower(),
                  "first_contact_s": first * DT, "first_force": float(fz[first]),
                  "peak_force": float(fz.max()), "end_force": float(fz[-1]),
                  "peak_reflex_use": float(rows["reflex_use"].max())}
