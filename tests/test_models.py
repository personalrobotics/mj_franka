"""The packaged models' variants, from the installed package: without the hand, and with visual
geometry (#74, #75; docs/api.md, "Models").

    python tests/test_models.py <report.json>

For each robot (mj_franka.models.ROBOTS), declared before the first run:
  hand-less  models.load(robot, hand=False): nq = nv = nu = 7; no hand or finger bodies, no
             equality, no floor; a site "flange" on link7 at (0, 0, 0.107), oriented as link7;
             models.links(robot, hand) names every body but the world, in order, for both models
  same arm   the hand-less model's link0-link7, joint1-7 and actuator1-7 equal the hand model's,
             bitwise: body pose, mass, inertia and gravcomp; joint range, armature, damping and
             frictionloss; actuator gains, biases, ranges; each link's collision geoms (type,
             size, contype, conaffinity, friction, solref, solimp)
  flange     at home and four seeded joint configurations, the flange site's world position
             equals the hand model's hand body's within 1e-12 m, and its orientation the hand's
             turned back by +45 degrees about z (the hand mounts at -45 degrees) within 1e-12
             (amended after run 1, below)
  config     Panda(hand-less model, models.config(robot, hand=False)) validates, and with
             models.config(robot) raises ValueError (no finger motors); the hand-less config has
             no fingers and its reflex site is "flange"
  self       (#110, added before its first run) with the hand, joint 4 0.075 rad above its
             lower limit and the rest at home: the folded arm brings the hand and fingers into
             link0 and link1, so the model has robot-robot contacts, hand-link1 among them, the
             deepest at least 30 mm; the same model with the robot geoms' conaffinity set back to
             1 (before 0.4) has none
  visual     for each of the two models and its visual variant: the same nq, nv, nu, nbody and
             mass; every added geom is a mesh in group 2 with contype and conaffinity 0; the
             other geoms equal, in order. A press (joint 2 down 0.15 rad over 1 s) through
             Controller, onto a box added with MjSpec 4 cm below the grasp or flange site: qpos,
             qvel, ctrl and every contact (bodies, position, frame, distance) equal bitwise at
             every tick, and at least one tick has contact with the box
  render     where an OpenGL context is available: a 96 x 96 render (groups 0-2, the default)
             of the visual model differs from the plain model's in more than 5% of its pixels
             (the plain model's collision geometry is group 3, hidden), and the two are the
             same with the arm's visual geometry hidden (group 2 off); otherwise reported as
             skipped, not passed. With --require-render (the Linux CI job, software OpenGL
             through Mesa's EGL), no OpenGL context is a failure, not a skip; a skip on GitHub
             Actions is also a ::warning::.
  segment    (#91, declared before its first gating run) a 192 x 192 segmentation render from
             the same camera, default groups: the visual model's group-2 geoms cover at least
             3% of the image, and every body with a visual geom shows at least one pixel; the
             plain model shows no geom of the robot. Measured on macOS (Apple GL), before:
             6.1-7.0% at 96 x 96 and the fingers 4-5 pixels each, so 192 x 192 for the bodies
             and about half the coverage as the bound: a renderer's rasterization differs at
             edges, while a hidden, empty or missing mesh drops a body or most of the coverage.
Run 1 (macOS arm64), amended, the failures kept in the record:
  - flange: the orientation against the hand's frame was 1.6e-8 off, both robots (position 0).
    The oracle was wrong: Menagerie writes the hand's mounting quaternion to 7 digits
    (0.9238795 0 0 -0.3826834), so -45 degrees holds to about 5e-8, not 1e-12. Amended: the
    flange's orientation equals link7's within 1e-15 (its definition), and the hand's turned
    back within 1e-7 (the quaternion's precision).
  - links: the FR3 has a body "base" (no geometry) above link0, which links() left out. Fixed
    in links().
  - FR3 visual: Menagerie's FR3 link0 has no <inertial>, so its visual meshes gave it 2.82 kg
    and an inertia, and the press differed. A defect of the variant, fixed in the generators:
    the visual class is massless (mass and density 0) in every visual variant.
The report holds each press's digest (qpos, qvel, contacts per tick), and each render's
outcome; two runs on one host write it byte for byte. Renders are written beside it as PPM.
Exits 1 on any failure.
"""

import hashlib
import json
import os
import subprocess
import sys
from pathlib import Path

import mj_franka
import mujoco
import numpy as np
from mj_franka import models

failures = []


def check(ok, what):
    print(("PASS " if ok else "FAIL ") + what)
    if not ok:
        failures.append(what)


def bodies(m):
    return [m.body(i).name for i in range(1, m.nbody)]


def link_geoms(m, body):
    b = m.body(body).id
    return [g for g in range(m.ngeom) if m.geom_bodyid[g] == b and m.geom_group[g] != 2]


def geom_tuple(m, g):
    return (int(m.geom_type[g]), m.geom_size[g].tobytes(), int(m.geom_contype[g]),
            int(m.geom_conaffinity[g]), m.geom_friction[g].tobytes(),
            m.geom_solref[g].tobytes(), m.geom_solimp[g].tobytes(), m.geom_pos[g].tobytes(),
            m.geom_quat[g].tobytes(), int(m.geom_dataid[g] >= 0))


def same_arm(a, b):
    """Where the arm's elements of models a and b differ (names)."""
    out = []
    for i in range(8):
        n = f"link{i}"
        x, y = a.body(n), b.body(n)
        for f in ("pos", "quat", "mass", "inertia", "ipos", "iquat"):
            if getattr(x, f).tobytes() != getattr(y, f).tobytes():
                out.append(f"{n}.{f}")
        if a.body_gravcomp[x.id] != b.body_gravcomp[y.id]:
            out.append(f"{n}.gravcomp")
        if [geom_tuple(a, g) for g in link_geoms(a, n)] != [geom_tuple(b, g)
                                                            for g in link_geoms(b, n)]:
            out.append(f"{n} geoms")
    for i in range(1, 8):
        x, y = a.joint(f"joint{i}"), b.joint(f"joint{i}")
        for f in ("range", "armature", "damping", "frictionloss"):
            if getattr(x, f).tobytes() != getattr(y, f).tobytes():
                out.append(f"joint{i}.{f}")
        x, y = a.actuator(f"actuator{i}"), b.actuator(f"actuator{i}")
        for f in ("gainprm", "biasprm", "ctrlrange", "forcerange", "trnid"):
            if getattr(x, f).tobytes() != getattr(y, f).tobytes():
                out.append(f"actuator{i}.{f}")
    return out


def quat_mul(a, b):
    out = np.zeros(4)
    mujoco.mju_mulQuat(out, a, b)
    return out


def robot_contacts(m, q):
    """{(body, body): deepest distance} over the contacts between two robot bodies at qpos q."""
    d = mujoco.MjData(m)
    d.qpos[:] = q
    mujoco.mj_forward(m, d)
    out = {}
    for c in d.contact[: d.ncon]:
        pair = tuple(sorted(m.body(m.geom_bodyid[g]).name for g in c.geom))
        if "world" not in pair:
            out[pair] = min(out.get(pair, 0.0), float(c.dist))
    return out


def self_collision(robot, r):
    """Joint 4 0.075 rad above its lower limit, the rest at home: the hand meets the base."""
    m = models.load(robot)
    q = m.key("home").qpos.copy()
    q[3] = m.jnt_range[3, 0] + 0.075
    new = robot_contacts(m, q)
    for g in range(m.ngeom):
        if m.geom_contype[g]:
            m.geom_conaffinity[g] = 1
    old = robot_contacts(m, q)
    deepest = min(new.values(), default=0.0)
    check(("hand", "link1") in new and deepest <= -0.03 and not old,
          f"{robot} self-collision: folded elbow, robot-robot contacts {sorted(new)}, deepest "
          f"{deepest * 1e3:.1f} mm; with conaffinity 1: {sorted(old) or 'none'}")
    r["self_collision"] = {"pairs": ["-".join(p) for p in sorted(new)],
                           "deepest_mm": round(deepest * 1e3, 1)}


def flange_check(robot, hand_m, bare_m):
    rng = np.random.default_rng(0)
    lo, hi = hand_m.jnt_range[:7, 0], hand_m.jnt_range[:7, 1]
    configs = [hand_m.key("home").qpos[:7]] + [rng.uniform(lo, hi) for _ in range(4)]
    dh, db = mujoco.MjData(hand_m), mujoco.MjData(bare_m)
    turn = np.array([np.cos(np.pi / 8), 0, 0, np.sin(np.pi / 8)])  # +45 deg about z
    worst_p = worst_r = worst_7 = 0.0
    for q in configs:
        dh.qpos[:7] = db.qpos[:7] = q
        mujoco.mj_kinematics(hand_m, dh)
        mujoco.mj_kinematics(bare_m, db)
        hand = hand_m.body("hand").id
        site = bare_m.site("flange").id
        worst_p = max(worst_p, float(np.max(np.abs(db.site_xpos[site] - dh.xpos[hand]))))
        flange = np.zeros(4)
        mujoco.mju_mat2Quat(flange, db.site_xmat[site])
        want = quat_mul(dh.xquat[hand], turn)
        worst_r = max(worst_r, float(min(np.max(np.abs(flange - want)),
                                         np.max(np.abs(flange + want)))))
        worst_7 = max(worst_7, float(np.max(np.abs(db.site_xmat[site]
                                                   - db.xmat[bare_m.body("link7").id]))))
    check(worst_p <= 1e-12 and worst_7 <= 1e-15 and worst_r <= 1e-7,
          f"{robot} flange: at 5 configurations, position {worst_p:.1e} m from the hand's; "
          f"orientation {worst_7:.1e} from link7's, {worst_r:.1e} from the hand's frame turned "
          "back 45 degrees")


def with_box(path, site):
    """The model at path with a box added 4 cm below the site at home."""
    m = mujoco.MjModel.from_xml_path(str(path))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    mujoco.mj_forward(m, d)
    top = d.site(site).xpos.copy()
    spec = mujoco.MjSpec.from_file(str(path))
    body = spec.worldbody.add_body(name="box", pos=[top[0], top[1], top[2] - 0.04 - 0.02])
    body.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.15, 0.15, 0.02])
    return spec.compile()


def press(m, config):
    panda = mj_franka.Panda(m, config)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    mujoco.mj_forward(m, d)
    home = d.qpos[:7].copy()
    controller = mj_franka.Controller(panda)
    controller.reset(home)
    box = m.body("box").id
    rows, touched = [], 0
    for k in range(100):
        target = home.copy()
        target[1] += 0.15 * (1 - np.cos(np.pi * min(1.0, (k + 1) / 100))) / 2
        result = controller.tick(d, target)
        contacts = []
        for c in d.contact[:d.ncon]:
            b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            touched += int(box in (b1, b2))
            contacts.append((m.body(b1).name, m.body(b2).name, c.pos.tobytes(),
                             c.frame.tobytes(), float(c.dist)))
        rows.append((d.qpos.tobytes(), d.qvel.tobytes(), d.ctrl.tobytes(), contacts))
        if result.reflex:
            break
    return rows, touched, len(rows)


def digest(rows):
    h = hashlib.sha256()
    for q, v, u, contacts in rows:
        h.update(q + v + u)
        for b1, b2, p, f, dist in contacts:
            h.update(f"{b1}|{b2}|{dist!r}".encode() + p + f)
    return h.hexdigest()


def render(m, groups=(1, 1, 1), size=96, segmentation=False):
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    mujoco.mj_forward(m, d)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = (0.3, 0.0, 0.4)
    cam.distance, cam.azimuth, cam.elevation = 1.8, 135.0, -20.0
    opt = mujoco.MjvOption()
    opt.geomgroup[:3] = groups
    with mujoco.Renderer(m, size, size) as r:
        if segmentation:
            r.enable_segmentation_rendering()
        r.update_scene(d, camera=cam, scene_option=opt)
        return r.render().copy()


# MUJOCO_GL's backend imported first: mujoco's own import swallows its ImportError (#91), and
# that error is the reason to report (on a hosted Linux runner without libEGL: "PyOpenGL found
# no EGL library to bind to").
PROBE = ("import importlib, os; gl = os.environ.get('MUJOCO_GL'); "
         "gl and importlib.import_module('mujoco.' + gl); "
         "import mujoco; m = mujoco.MjModel.from_xml_string('<mujoco/>'); "
         "r = mujoco.Renderer(m, 8, 8); r.update_scene(mujoco.MjData(m)); r.render()")


def can_render():
    """Whether this host has an OpenGL context: tried in a child process, because without one
    the renderer can abort the process instead of raising (Linux without a display)."""
    r = subprocess.run([sys.executable, "-I", "-c", PROBE], capture_output=True, text=True,
                       timeout=120, check=False)
    return r.returncode == 0, (r.stderr.strip().splitlines() or [f"exit {r.returncode}"])[-1]


def write_ppm(path, img):
    path.write_bytes(b"P6 %d %d 255\n" % (img.shape[1], img.shape[0]) + img.tobytes())


def segment(m):
    """The segmentation render's geom ids (-1 where no geom)."""
    s = render(m, size=192, segmentation=True)
    return np.where(s[..., 1] == mujoco.mjtObj.mjOBJ_GEOM, s[..., 0], -1)


def main():
    args = sys.argv[1:]
    require = "--require-render" in args
    if require:
        args.remove("--require-render")
    if len(args) != 1:
        sys.exit(__doc__)
    out = Path(args[0])
    report = {}
    gl, why = can_render()
    if not gl and require:
        check(False, f"render: --require-render, and no OpenGL context: {why}")
    elif not gl:
        print(f"SKIP render (no OpenGL context): {why}")
        if os.environ.get("GITHUB_ACTIONS") == "true":
            print(f"::warning title=Visual-model render check skipped (#91)::{why}")
    for robot in models.ROBOTS:
        r = report[robot] = {}
        hand_m, bare_m = models.load(robot), models.load(robot, hand=False)
        names = set(bodies(bare_m))
        check(bare_m.nq == bare_m.nv == bare_m.nu == 7 and bare_m.neq == 0
              and not names & {"hand", "left_finger", "right_finger"}
              and all(bare_m.geom(g).name != "floor" for g in range(bare_m.ngeom)),
              f"{robot} hand-less: nq {bare_m.nq}, nv {bare_m.nv}, nu {bare_m.nu}, "
              f"neq {bare_m.neq}, no hand, fingers or floor")
        s = bare_m.site("flange")
        check(bare_m.body(s.bodyid[0]).name == "link7"
              and s.pos.tolist() == [0.0, 0.0, 0.107] and s.quat.tolist() == [1.0, 0, 0, 0],
              f"{robot} hand-less: site flange on link7 at {s.pos.tolist()}, quat "
              f"{s.quat.tolist()}")
        check(tuple(bodies(hand_m)) == models.links(robot)
              and tuple(bodies(bare_m)) == models.links(robot, hand=False),
              f"{robot} links: {models.links(robot, hand=False)} (+ the hand's three)")
        diff = same_arm(hand_m, bare_m)
        check(not diff, f"{robot} same arm: {diff or 'bodies, joints, actuators, geoms equal'}")
        flange_check(robot, hand_m, bare_m)

        c = models.config(robot, hand=False)
        try:
            mj_franka.Panda(bare_m, c)
            ok = True
        except ValueError as e:
            ok = False
            print(e)
        try:
            mj_franka.Panda(bare_m, models.config(robot))
            refused = False
        except ValueError:
            refused = True
        check(ok and refused and list(c.fingers) == ["", ""] and c.reflex_site == "flange",
              f"{robot} config: the hand-less config validates, the hand config is refused")
        self_collision(robot, r)

        for hand in (True, False):
            kind = "hand" if hand else "flange"
            plain = models.load(robot, hand=hand)
            vis = models.load(robot, hand=hand, visual=True)
            plain_geoms = [geom_tuple(plain, g) for g in range(plain.ngeom)]
            vis_geoms = [geom_tuple(vis, g) for g in range(vis.ngeom) if vis.geom_group[g] != 2]
            added = [g for g in range(vis.ngeom) if vis.geom_group[g] == 2]
            check((plain.nq, plain.nv, plain.nu, plain.nbody) == (vis.nq, vis.nv, vis.nu,
                                                                     vis.nbody)
                  and np.array_equal(plain.body_mass, vis.body_mass)
                  and plain_geoms == vis_geoms and len(added) == vis.ngeom - plain.ngeom > 0
                  and all(vis.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH
                          and vis.geom_contype[g] == vis.geom_conaffinity[g] == 0
                          for g in added),
                  f"{robot} {kind} visual: {len(added)} visual geoms, group 2, no contact; "
                  "the rest equal")
            site = "grasp" if hand else "flange"
            config = models.config(robot, hand=hand)
            a = press(with_box(models.path(robot, hand), site), config)
            b = press(with_box(models.path(robot, hand, visual=True), site), config)
            check(a[0] == b[0] and a[1] > 0,
                  f"{robot} {kind} visual press: {a[2]} ticks, {a[1]} box contacts, bitwise "
                  f"equal: {a[0] == b[0]}")
            r[f"{kind}_press"] = {"ticks": a[2], "box_contacts": a[1], "digest": digest(a[0])}

            if not gl:
                r[f"{kind}_render"] = r[f"{kind}_segment"] = "skipped"
                continue
            vis.geom_group[added] = 4  # planted defect: the visual geoms out of the default groups
            img_v, img_p = render(vis), render(plain)
            img_v0 = render(vis, groups=(1, 1, 0))
            frac = float(np.mean(np.any(img_v != img_p, axis=2)))
            check(frac > 0.05 and np.array_equal(img_v0, img_p),
                  f"{robot} {kind} render: the visual model differs in {frac:.1%} of pixels; "
                  "with group 2 hidden it equals the plain model's")
            r[f"{kind}_render"] = "pass" if frac > 0.05 else "fail"

            seg_v, seg_p = segment(vis), segment(plain)
            on = seg_v[np.isin(seg_v, added)]
            cover = on.size / seg_v.size
            shown = set(vis.geom_bodyid[on].tolist())
            missing = [vis.body(b).name for b in sorted(set(vis.geom_bodyid[added].tolist()))
                       if b not in shown]
            pixels = np.bincount(vis.geom_bodyid[on], minlength=vis.nbody)
            fewest = min(((int(pixels[b]), vis.body(b).name) for b in shown),
                         default=(0, "none"))
            robot_p = int(np.isin(seg_p, np.flatnonzero(plain.geom_bodyid > 0)).sum())
            check(cover >= 0.03 and not missing and robot_p == 0,
                  f"{robot} {kind} segment: visual geoms cover {cover:.2%} (>= 3%), "
                  f"{len(shown)} bodies shown, missing {missing or 'none'}, fewest pixels "
                  f"{fewest[0]} ({fewest[1]}); the plain model shows {robot_p} robot pixels")
            r[f"{kind}_segment"] = "pass" if cover >= 0.03 and not missing and robot_p == 0 \
                else "fail"
            write_ppm(out.with_name(f"{out.stem}-{robot}-{kind}-visual.ppm"), img_v)
            write_ppm(out.with_name(f"{out.stem}-{robot}-{kind}-plain.ppm"), img_p)
    out.write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"{len(failures)} failure(s); wrote {out}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
