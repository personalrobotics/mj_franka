"""A rigid pusher mounted on the bare arm's flange: its frames, its mass, gravity compensation,
an off-axis contact's wrench, and a press replayed from a checkpoint in contact (#74).

    python examples/mounted_tool.py [--robot panda|fr3] [--out report.json]

Needs only the installed package. The same code runs both arms; only --robot changes. Prints each
check and exits 1 if any fails. --out writes the checks and the run's tick counts as JSON.

Where things are set (scene()):
- the tool's geometry: a cylinder on a body attached to link7 at the flange site;
- its inertial properties: the body's explicit mass, center of mass and inertia (the geom adds
  none);
- its gravity compensation: the body's gravcomp=1, as every robot body has;
- the reflex's wrench reference point: the config's reflex_site, here the site "wrench_ref".

The tool is the end effector, not a payload. libfranka keeps the two apart:
- **The end effector** (here, the pusher): its mass, center of mass and inertia are configured on
  the robot (Desk), which publishes them as m_ee, F_x_Cee (flange frame) and I_ee (about the
  center of mass) and includes them in its model. In MuJoCo they are the tool body's explicit
  inertial properties, and gravcomp=1 compensates the tool's weight, as the robot compensates
  its configured end effector. --out reports these three values as a server would serve them.
- **An additional payload**, such as an object the tool holds: set with setLoad (m_load,
  F_x_Cload, I_load), which libfranka says "is not for setting end effector parameters".
  m_total, F_x_Ctotal and I_total combine the two. Here a payload would be a body in the scene
  (behind an FCI server, mj_franka.fci.Arm.set_load serves setLoad: docs/fci.md, "Loads"); this
  example has none (m_load = 0).

Three frames, as libfranka names them:
- F, the mechanical flange: the packaged site "flange", 0.107 m along link7's z axis;
- the TCP (libfranka's EE, F_T_EE): the site "tcp", offset from F and rotated;
- the wrench reference point (libfranka's K): the site "wrench_ref", at the tip face's center.
  The reflex's wrench estimate is taken about this point, in world axes (O_F_ext_hat_K).
A site marks a frame; the tool body is what moves rigidly with the arm.

Checks, declared before the first run:
  flange       at home and 4 seeded joint configurations, the flange pose relative to link0
               equals Franka's published kinematics (the modified DH table, then 0.107 m to the
               flange): position within 1e-6 m, orientation within 1e-6 rad (Menagerie's
               rounded constants)
  tcp          the TCP and wrench_ref poses equal the flange pose composed with the supplied
               transforms: position within 1e-12 m, orientation within 1e-12 rad
  bare         the arm has no hand body, no finger joints or motors, no equality: nq = nu = 7
  inertia      the tool body's mass, center of mass and inertia are the declared ones, exactly;
               the model's total mass is the bare arm's plus the tool's (to 1e-12 kg), so the tool
               is counted once
  gravcomp     the generalized gravity compensation the tool adds equals J_com^T m g at the
               declared center of mass, within 1e-12 N m; holding home for 200 ticks leaves every
               joint within 1e-6 rad of home and commands no torque (actuator force plus
               feedforward, within 1e-9 N m); without gravcomp, the commanded torque is the
               tool's J_com^T m g, within 1e-9 N m (amended after run 1, below)
  contact      creeping joint 2 brings the tip face onto a sphere fixed 8 mm off the tool axis
               within 200 ticks, without a reflex
  wrench       at every tick of the press, the reflex's wrench estimate at wrench_ref equals the
               wrench of MuJoCo's contact forces on the tool about wrench_ref (force within 1e-9 N,
               moment within 1e-9 N m); the contact is off the axis by more than 5 mm and the
               moment is more than 1e-3 N m
  replay       from the checkpoint in contact: the press continued without restoring, the press
               after a restore, and the press again after a lift from the same checkpoint are
               bitwise equal (world state and controller); the press ends pushing harder than the
               checkpoint and the lift ends out of contact
  refused      restoring the checkpoint into a heavier pusher, the bare flange, or the hand model
               raises ValueError

Run 1 (macOS arm64, both arms): flange, bare, inertia, contact, wrench and replay passed. Three
checks failed, as declared; each was amended, and run 1's output is in the pull request:
- tcp: 3.0e-8 rad (Panda) against 1e-12. The harness measured angles as arccos((tr R - 1) / 2),
  which cannot resolve angles below about 1e-8 rad. It now uses atan2 of the rotation's sine and
  cosine; flange's 6.3e-8 rad came from the same floor.
- gravcomp: the negative control was the wrong oracle. Without the tool's gravcomp the arm did
  not sag (0 rad): the controller's Coriolis feedforward, qfrc_bias - qfrc_gravcomp, carries any
  weight gravcomp leaves out. What gravcomp decides is where the tool's weight is counted. With
  it, the commanded torque at rest is 0, as on a robot whose configured end effector includes
  the tool; without it, the commanded torque holds the tool, as when the tool's mass is not
  configured. (A robot's external torque estimate would also show that unconfigured weight;
  mj_franka's reads constraint forces only, so it does not.) The check now compares the
  commanded torque.
- refused: the harness built the bare flange's controller with the tool's reflex site, which it
  does not have, and stopped with a ValueError before the restore.
"""

import argparse
import json
import math
import os
import sys

import mujoco
import numpy as np

import mj_franka
from mj_franka import models

# The tool, in the flange frame F: a cylinder 3 cm across, 8 cm long, from the flange out.
RADIUS, LENGTH = 0.015, 0.08
MASS = 0.35                                   # kg
COM = np.array([0.002, -0.001, 0.045])        # m, in F
INERTIA = np.array([4.5e-4, 4.6e-4, 5.0e-5])  # kg m^2, principal, axes along F's
# The TCP: 1 cm off the axis at the tip, turned 30 degrees about z, then 15 degrees about x.
TCP_POS = np.array([0.01, 0.0, LENGTH])
WRENCH_POS = np.array([0.0, 0.0, LENGTH])     # the tip face's center, oriented as F
OFFSET, GAP, BUMP = 0.008, 0.002, 0.01        # the sphere: off the axis, below the tip, radius
CREEP, PRESS, LIFT, RAMP, HOLD = 1e-4, 0.008, -0.004, 100, 100  # rad, rad, rad, ticks, ticks


def rot(axis, angle):
    c, s = math.cos(angle), math.sin(angle)
    i, j = [(1, 2), (2, 0), (0, 1)][axis]
    r = np.eye(3)
    r[i, i], r[i, j], r[j, i], r[j, j] = c, -s, s, c
    return r


TCP_ROT = rot(2, math.radians(30)) @ rot(0, math.radians(15))


def quat(r):
    q = np.empty(4)
    mujoco.mju_mat2Quat(q, r.flatten())
    return q


def scene(robot, mass=MASS, gravcomp=1, bump=None, tool=True):
    """The bare arm with the pusher (or none), and the sphere at bump (world), if given."""
    spec = mujoco.MjSpec.from_file(str(models.path(robot, hand=False)))
    if tool:
        flange = spec.site("flange")
        body = spec.body("link7").add_body(
            name="pusher", pos=flange.pos, quat=flange.quat, gravcomp=gravcomp,
            explicitinertial=True, mass=mass, ipos=COM, inertia=INERTIA)
        # contype 2 meets the arm's conaffinity 3, and conaffinity 1 the scene's default contype
        # 1: it touches the scene and the arm, except link7 (its parent).
        body.add_geom(name="pusher", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                      size=[RADIUS, LENGTH / 2, 0], pos=[0, 0, LENGTH / 2], contype=2,
                      conaffinity=1)
        body.add_site(name="tcp", pos=TCP_POS, quat=quat(TCP_ROT), size=[0.002] * 3)
        body.add_site(name="wrench_ref", pos=WRENCH_POS, size=[0.002] * 3)
    if bump is not None:
        spec.worldbody.add_geom(name="bump", type=mujoco.mjtGeom.mjGEOM_SPHERE,
                                size=[BUMP, 0, 0], pos=bump)
    return spec.compile()


def config(robot):
    c = models.config(robot, hand=False)  # no finger motors; the reflex at "flange"
    c.reflex_site = "wrench_ref"         # ... moved to the wrench reference point
    return c


def pose(data, site):
    s = data.site(site)
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = s.xmat.reshape(3, 3), s.xpos
    return t


def frame(r, p):
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = r, p
    return t


def dh(q):
    """Franka's published kinematics (modified DH, Craig), link0 to the flange F."""
    rows = [(0, 0.333, 0), (0, 0, -math.pi / 2), (0, 0.316, math.pi / 2),
            (0.0825, 0, math.pi / 2), (-0.0825, 0.384, -math.pi / 2), (0, 0, math.pi / 2),
            (0.088, 0, math.pi / 2)]
    t = np.eye(4)
    for (a, d, alpha), theta in zip(rows, q):
        t = t @ frame(rot(0, alpha), [a, 0, 0]) @ frame(rot(2, theta), [0, 0, 0]) \
            @ frame(np.eye(3), [0, 0, d])
    return t @ frame(np.eye(3), [0, 0, 0.107])


def angle(r):
    """The rotation angle of r, accurate near 0 (arccos of the trace is not)."""
    sine = np.linalg.norm([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]]) / 2
    return float(np.arctan2(sine, (np.trace(r) - 1) / 2))


def wrench_of_contacts(model, data, body, point):
    """The force and moment MuJoCo's contacts apply to body, about point, in world axes."""
    force, moment, f6 = np.zeros(3), np.zeros(3), np.zeros(6)
    for i in range(data.ncon):
        c = data.contact[i]
        b1, b2 = model.geom_bodyid[c.geom1], model.geom_bodyid[c.geom2]
        if body not in (b1, b2):
            continue
        mujoco.mj_contactForce(model, data, i, f6)
        f = c.frame.reshape(3, 3).T @ f6[:3]  # the force on geom2, in world axes
        if b1 == body:
            f = -f
        force += f
        moment += np.cross(c.pos - point, f)
    return force, moment


failures = []


def check(ok, name, detail):
    print(("ok    " if ok else "FAIL  ") + f"{name}: {detail}")
    if not ok:
        failures.append(name)
    return bool(ok)


def state(model, data, controller):
    out = np.empty(mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_INTEGRATION))
    mujoco.mj_getState(model, data, out, mujoco.mjtState.mjSTATE_INTEGRATION)
    return out.tobytes() + controller.save().tobytes()


def ramp(start, delta, n=RAMP, hold=HOLD):
    out = np.repeat(start[None, :], n + hold, axis=0)
    for k in range(n):
        out[k, 1] += delta * (1 - math.cos(math.pi * (k + 1) / n)) / 2
    out[n:, 1] += delta
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--robot", choices=("panda", "fr3"), default="panda")
    parser.add_argument("--out")
    args = parser.parse_args()
    robot = args.robot
    report = {"robot": robot, "mj_franka": mj_franka.__version__, "mujoco": mujoco.__version__}
    print(f"{robot}: a {MASS} kg pusher on the bare arm; reflex site {config(robot).reflex_site}")

    # ---- the frames, against the published kinematics and the supplied transforms ----
    model = scene(robot)
    data = mujoco.MjData(model)
    home = model.key("home").qpos.copy()
    rng = np.random.default_rng(0)
    lo, hi = model.jnt_range[:7].T
    configs = [home] + [lo + (hi - lo) * rng.uniform(0.1, 0.9, 7) for _ in range(4)]
    dp = dr = tp = tr = 0.0
    tcp_f = frame(TCP_ROT, TCP_POS)
    ref_f = frame(np.eye(3), WRENCH_POS)
    for q in configs:
        data.qpos[:] = q
        mujoco.mj_kinematics(model, data)
        base = np.linalg.inv(frame(data.body("link0").xmat.reshape(3, 3), data.body("link0").xpos))
        f = pose(data, "flange")
        e = np.linalg.inv(dh(q)) @ base @ f
        dp, dr = max(dp, np.linalg.norm(e[:3, 3])), max(dr, angle(e[:3, :3]))
        for site, x in (("tcp", tcp_f), ("wrench_ref", ref_f)):
            e = np.linalg.inv(f @ x) @ pose(data, site)
            tp, tr = max(tp, np.linalg.norm(e[:3, 3])), max(tr, angle(e[:3, :3]))
    checks = {}
    checks["flange"] = check(dp <= 1e-6 and dr <= 1e-6, "flange",
                             f"vs Franka's DH at {len(configs)} configurations: "
                             f"{dp:.1e} m, {dr:.1e} rad")
    checks["tcp"] = check(tp <= 1e-12 and tr <= 1e-12, "tcp",
                          f"tcp and wrench_ref vs flange composed with the supplied transforms: "
                          f"{tp:.1e} m, {tr:.1e} rad")

    # ---- the bare arm, and the tool's inertia counted once ----
    bare = scene(robot, tool=False)
    names = {model.body(i).name for i in range(model.nbody)}
    checks["bare"] = check(
        model.nq == model.nu == 7 and model.neq == 0
        and not names & {"hand", "left_finger", "right_finger"}, "bare",
        f"nq {model.nq}, nu {model.nu}, equalities {model.neq}, bodies "
        f"{sorted(names - {'world'})}")
    b = model.body("pusher").id
    exact = (model.body_mass[b] == MASS and np.array_equal(model.body_ipos[b], COM)
             and np.array_equal(model.body_inertia[b], INERTIA))
    extra = float(np.sum(model.body_mass) - np.sum(bare.body_mass))
    checks["inertia"] = check(exact and abs(extra - MASS) <= 1e-12, "inertia",
                              f"tool body as declared, exactly: {exact}; model mass - bare arm "
                              f"mass = {extra:.12f} kg")
    # The end-effector parameters a server would publish for this tool. The tool body's frame is
    # F, so its center of mass is already in F; I_ee is column-major, about the center of mass.
    rot = np.empty(9)
    mujoco.mju_quat2Mat(rot, model.body_iquat[b])
    rot = rot.reshape(3, 3)
    i_ee = rot @ np.diag(model.body_inertia[b]) @ rot.T
    report["end_effector"] = {"m_ee": float(model.body_mass[b]),
                              "F_x_Cee": model.body_ipos[b].tolist(),
                              "I_ee": i_ee.flatten(order="F").tolist()}
    report["payload"] = {"m_load": 0.0}
    print(f"      end effector (m_ee, F_x_Cee, I_ee): {model.body_mass[b]} kg at "
          f"{model.body_ipos[b].tolist()} m, principal {model.body_inertia[b].tolist()} kg m^2; "
          f"payload (setLoad's m_load): none")

    # ---- gravity compensation: the oracle J_com^T m g, a static hold, and without it ----
    data.qpos[:] = home
    mujoco.mj_forward(model, data)
    bd = mujoco.MjData(bare)
    bd.qpos[:] = home
    mujoco.mj_forward(bare, bd)
    jac = np.zeros((3, model.nv))
    com = data.xpos[b] + data.xmat[b].reshape(3, 3) @ COM
    mujoco.mj_jac(model, data, jac, None, com, b)
    expect = jac.T @ (-MASS * model.opt.gravity)
    gerr = float(np.max(np.abs(data.qfrc_gravcomp - bd.qfrc_gravcomp - expect)))

    def hold(m):
        """Hold home for 200 ticks: the largest joint error, and the commanded torque (the
        actuator force plus the feedforward, the torque libfranka's callback would return)."""
        p = mj_franka.Panda(m, config(robot))
        d, c = mujoco.MjData(m), mj_franka.Controller(p)
        mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
        mujoco.mj_forward(m, d)
        c.reset(home)
        for _ in range(200):
            c.tick(d, home)
            c.limit_use(d)
        return float(np.max(np.abs(d.qpos[:7] - home))), d.qfrc_actuator[:7] + d.qfrc_applied[:7]

    held, torque = hold(model)
    _, without = hold(scene(robot, gravcomp=0))
    werr = float(np.max(np.abs(without - expect[:7])))
    checks["gravcomp"] = check(
        gerr <= 1e-12 and held <= 1e-6 and np.max(np.abs(torque)) <= 1e-9 and werr <= 1e-9,
        "gravcomp", f"added compensation vs J_com^T m g {gerr:.1e} N m; home held within "
        f"{held:.1e} rad commanding {np.max(np.abs(torque)):.1e} N m; without gravcomp the "
        f"command holds the tool: vs J_com^T m g {werr:.1e} N m")

    # ---- the off-axis contact: a sphere under the tip face, 8 mm off the tool axis ----
    data.qpos[:] = home
    mujoco.mj_kinematics(model, data)
    ref = pose(data, "wrench_ref")
    axis, side = ref[:3, 2], ref[:3, 0]  # the tool's axis (out of the tip) and F's x axis
    model = scene(robot, bump=ref[:3, 3] + OFFSET * side + (GAP + BUMP) * axis)
    panda = mj_franka.Panda(model, config(robot))
    bump = model.geom("bump").id
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    controller = mj_franka.Controller(panda)
    q = home.copy()
    controller.reset(q)

    def touching(d):
        return any(bump in (c.geom1, c.geom2) for c in d.contact[:d.ncon])

    ticks, reflex = 0, False
    while not touching(data) and ticks < 200 and not reflex:
        q[1] += CREEP
        reflex = controller.tick(data, q).reflex
        controller.limit_use(data)
        ticks += 1
    for _ in range(50):
        reflex |= controller.tick(data, q).reflex
        controller.limit_use(data)
    report["contact_ticks"] = ticks
    checks["contact"] = check(touching(data) and not reflex, "contact",
                              f"after {ticks} creeping ticks (+{CREEP} rad each on joint 2) and "
                              f"50 settling; reflex {reflex}")
    cp = mj_franka.Checkpoint.capture(panda, data, controller)
    start_force = np.linalg.norm(wrench_of_contacts(model, data, b, data.site("wrench_ref").xpos)[0])

    def run(d, c, targets, compare=False):
        """Tick targets; with compare, check the reflex's wrench against the contacts' each
        tick, at the physics step it was estimated at (before the tick's mj_forward)."""
        worst, lateral, moment, stopped = [0.0, 0.0], 0.0, 0.0, False
        for t in targets:
            result = c.tick(d, t, False)
            stopped |= result.reflex
            if compare:
                p = d.site("wrench_ref").xpos
                f, m = wrench_of_contacts(model, d, b, p)
                est = np.asarray(result.load)[7:]
                worst = [max(worst[0], float(np.max(np.abs(est[:3] - f)))),
                         max(worst[1], float(np.max(np.abs(est[3:] - m))))]
                for i in range(d.ncon):
                    r = d.contact[i].pos - p
                    lateral = max(lateral, float(np.linalg.norm(r - (r @ axis) * axis)))
                moment = max(moment, float(np.linalg.norm(m)))
            mujoco.mj_forward(model, d)
            c.limit_use(d)
        return worst, lateral, moment, stopped

    press = ramp(q, PRESS)
    worst, lateral, moment, stopped = run(data, controller, press, compare=True)
    continued = state(model, data, controller)
    end_force = np.linalg.norm(wrench_of_contacts(model, data, b, data.site("wrench_ref").xpos)[0])
    checks["wrench"] = check(
        worst[0] <= 1e-9 and worst[1] <= 1e-9 and lateral > 5e-3 and moment > 1e-3 and not stopped,
        "wrench", f"estimate at wrench_ref vs the contact forces, over {len(press)} ticks: force "
        f"{worst[0]:.1e} N, moment {worst[1]:.1e} N m; contact {lateral * 1e3:.1f} mm off the "
        f"axis, moment up to {moment:.3f} N m; reflex {stopped}")

    def from_cp(targets):
        d, c = mujoco.MjData(model), mj_franka.Controller(panda)
        cp.restore(panda, d, c)
        run(d, c, targets)
        return d, c

    d, c = from_cp(press)
    again = state(model, d, c)
    d, c = from_cp(ramp(q, LIFT))
    lifted = not touching(d)
    d, c = from_cp(press)
    after_lift = state(model, d, c)
    checks["replay"] = check(
        continued == again == after_lift and end_force > start_force and lifted, "replay",
        f"press continued == restored == after a lift: {continued == again == after_lift}; "
        f"contact force {start_force:.2f} N at the checkpoint, {end_force:.2f} N pressed; "
        f"lift leaves contact {lifted}")

    refused = []
    for what, other, cfg in (
            ("a heavier pusher", scene(robot, mass=MASS + 0.1), config(robot)),
            ("the bare flange", scene(robot, tool=False), models.config(robot, hand=False)),
            ("the hand model", models.load(robot), models.config(robot))):
        p = mj_franka.Panda(other, cfg)
        try:
            cp.restore(p, mujoco.MjData(other), mj_franka.Controller(p))
            refused.append(f"{what}: restored")
        except ValueError as e:
            refused.append(f"{what}: refused ({str(e).split(' (')[0]})")
    checks["refused"] = check(all(": restored" not in r for r in refused), "refused",
                              "; ".join(refused))

    report["checks"] = checks
    report["failures"] = failures
    if args.out:
        tmp = args.out + ".tmp"
        with open(tmp, "w") as fh:
            json.dump(report, fh, indent=1, sort_keys=True)
            fh.write("\n")
        os.replace(tmp, args.out)
    print(f"{len(failures)} failure(s)")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
