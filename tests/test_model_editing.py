"""Editing the packaged models with MuJoCo's MjSpec (#119; docs/api.md, "Models"), from the
installed package.

    python tests/test_model_editing.py <report.json> [--cpp DIR] [--baseline FILE]

For each robot (mj_franka.models.ROBOTS) and variant (hand/bare x headless/visual: 8 models),
declared before the first run:
  baseline   each variant's identity and behaviour are recorded: the sha256 of its mj_saveModel
             bytes, mj_franka.model_id, a free motion's digest (joint 2's target ramps 0.001 rad
             per tick for 100 ticks from home, then holds for 100) and a press's digest (the
             same ramp onto a box 4 cm below the grasp or flange site, qpos, qvel, ctrl and
             every contact per tick); the press touches the box. With --baseline FILE (an
             earlier report, same platform and build), every recorded value equals FILE's
  spec       models.spec(robot, hand, visual).compile() equals models.load(robot, hand, visual):
             the same mj_saveModel bytes and model_id
  isolation  with joint2's frictionloss set to 0.25 in one spec: the edit compiles (dof
             frictionloss 0.25) and changes the free motion; a second spec, and models.load
             afterwards, still compile to the baseline bytes; every packaged file's sha256 is
             unchanged; a spec compiles with the working directory elsewhere (meshes resolve
             from the package)
  cpp        with --cpp DIR (examples/downstream/spec_edit's outputs, spec-edit-<robot>.bin and
             .txt, for the hand, headless model with frictionloss 0.25): the same edit through
             models.spec gives the same model_id and the same qpos at every tick, bitwise
  edits      (stage 2, added before its first run) one edit of each kind, through models.spec, on
             the compiled model against the unedited one, with "changed" the MjModel arrays that
             differ (bitwise):
             visual     a visual mesh scaled by 1.05 (visual variant): changed only geom_*,
                        mesh_* and bvh_* arrays, and only in the visual geoms' and meshes' rows;
                        stat.meaninertia and meanmass unchanged; the press bitwise the same
                        (qpos, qvel, ctrl, contacts); model_id differs
             collision  the finger box the unedited press touches 1.1 times larger, and on the
                        FR3 link5's first piece scaled by 1.05: changed only geom_*, mesh_* and bvh_*
                        arrays, geom_size among them; no body_*, dof_*, jnt_* or actuator_*
                        array changed (every body's mass, COM and inertia, link0 included), nor
                        stat.meaninertia and meanmass; the finger box changes the press
             dynamics   link3's mass times 1.05: changed body_mass, and only arrays of its
                        inertial (body_mass, body_ipos, body_iquat, body_inertia,
                        body_sameframe) or MuJoCo derives from it at compile time
                        (body_subtreemass, body_invweight0, dof_invweight0, dof_M0,
                        dof_length, actuator_acc0); no geom_*, mesh_*, jnt_*, exclude_* or
                        other actuator_* array changed; joint2's frictionloss 0.3: changed
                        dof_frictionloss alone
Amended after the edits' run 1 (macOS arm64), the failure kept in the record: the collision edit
was the left finger's first box, which the press never touches (only the right finger's
fingertip box does, on both arms), so it could not change the press; its arrays were as
declared. The edited box is now the one the unedited press touches, found from its contacts.
The report holds every recorded value; two runs on one host write it byte for byte. Exits 1 on
any failure.
"""

import argparse
import hashlib
import json
import os
import re
import sys
import tempfile
from pathlib import Path

import mj_franka
import mujoco
import numpy as np
from mj_franka import models

VARIANTS = [(hand, visual) for hand in (True, False) for visual in (False, True)]
FRICTION = 0.25  # joint2's frictionloss in the edit, here and in examples/downstream/spec_edit
failures = []


def check(ok, what):
    print(("PASS " if ok else "FAIL ") + what)
    if not ok:
        failures.append(what)


def name(robot, hand, visual):
    return f"{robot}{'' if hand else '_flange'}{'_visual' if visual else ''}"


def mjb(m):
    buf = np.zeros(mujoco.mj_sizeModel(m), dtype=np.uint8)
    mujoco.mj_saveModel(m, None, buf)
    return buf.tobytes()


def ramp(m, config, box=None):
    """Joint 2's target ramps 0.001 rad per tick for 100 ticks from home, then holds for 100.
    Returns the rows (qpos, qvel, ctrl, contacts) and how many ticks touched the box."""
    panda = mj_franka.Panda(m, config)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    mujoco.mj_forward(m, d)
    q = d.qpos[:7].copy()
    controller = mj_franka.Controller(panda)
    controller.reset(q)
    rows, touched = [], 0
    for k in range(200):
        if k < 100:
            q[1] += 0.001
        result = controller.tick(d, q)
        contacts = []
        for c in d.contact[:d.ncon]:
            b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            touched += int(box is not None and box in (b1, b2))
            contacts.append((m.body(b1).name, m.body(b2).name, c.pos.tobytes(),
                             c.frame.tobytes(), float(c.dist)))
        rows.append((d.qpos.tobytes(), d.qvel.tobytes(), d.ctrl.tobytes(), contacts))
        if result.reflex:
            break
    return rows, touched


def digest(rows):
    h = hashlib.sha256()
    for q, v, u, contacts in rows:
        h.update(q + v + u)
        for b1, b2, p, f, dist in contacts:
            h.update(f"{b1}|{b2}|{dist!r}".encode() + p + f)
    return h.hexdigest()


def with_box(spec, site):
    """The spec's model with a box added 4 cm below the site at home."""
    m = spec.copy().compile()
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    mujoco.mj_forward(m, d)
    top = d.site(site).xpos.copy()
    body = spec.worldbody.add_body(name="box", pos=[top[0], top[1], top[2] - 0.04 - 0.02])
    body.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.15, 0.15, 0.02])
    return spec.compile()


INERTIAL = {"body_mass", "body_ipos", "body_iquat", "body_inertia", "body_sameframe"}
DERIVED = {"body_subtreemass", "body_invweight0", "dof_invweight0", "dof_M0", "dof_length",
           "actuator_acc0"}
GEOMETRY = ("geom_", "mesh_", "bvh_")


def changed(a, b):
    """The MjModel arrays that differ between a and b, bitwise."""
    names = [n for n in dir(a) if not n.startswith("_") and isinstance(getattr(a, n), np.ndarray)]
    return sorted(n for n in names if getattr(a, n).shape != getattr(b, n).shape
                  or not np.array_equal(getattr(a, n), getattr(b, n), equal_nan=True))


def same_stat(a, b):
    return a.stat.meaninertia == b.stat.meaninertia and a.stat.meanmass == b.stat.meanmass


def edits(robot, report):
    """Stage 2's independence checks: one edit of each kind against the unedited model."""
    config = models.config(robot)
    out = report.setdefault("edits", {})

    def press(spec):
        m = with_box(spec, "grasp")
        return digest(ramp(m, config, box=m.body("box").id)[0])

    # Visual: a visual mesh scaled (visual variant).
    base = models.load(robot, visual=True)
    spec = models.spec(robot, visual=True)
    geom = [g for g in spec.geoms if g.classname.name == "visual"][3]
    spec.mesh(geom.meshname).scale = spec.mesh(geom.meshname).scale * 1.05
    m = spec.compile()
    c = changed(base, m)
    visual_geoms = np.flatnonzero((base.geom_contype == 0) & (base.geom_conaffinity == 0))
    other = np.setdiff1d(np.arange(base.ngeom), visual_geoms)
    rows_ok = all(np.array_equal(getattr(base, n)[other], getattr(m, n)[other])
                  for n in c if n.startswith("geom_"))
    collision_meshes = set(base.geom_dataid[other][base.geom_type[other] == mujoco.mjtGeom.mjGEOM_MESH])
    mesh_ok = m.mesh(geom.meshname).id not in collision_meshes
    same_press = press(models.spec(robot, visual=True)) == press(_scaled(robot, geom.meshname))
    check(c and all(n.startswith(GEOMETRY) for n in c) and rows_ok and mesh_ok
          and same_stat(base, m) and same_press
          and mj_franka.model_id(m) != mj_franka.model_id(base),
          f"edits {robot} visual: mesh {geom.meshname} x1.05 changed {c}, visual rows only; "
          f"the press the same; model_id differs")
    out[f"{robot}_visual"] = c

    # Collision: the finger box the unedited press touches, larger; on the FR3, a link5 piece
    # scaled.
    base = models.load(robot)
    body, k = touched_geom(robot)
    cases = [(f"{body} box {k} x1.1", lambda s: setattr(s.body(body).geoms[k], "size",
                                                       s.body(body).geoms[k].size * 1.1))]
    if robot == "fr3":
        cases.append(("link5 piece 0 x1.05", lambda s: setattr(s.mesh("link5_coll_0"), "scale",
                                                               s.mesh("link5_coll_0").scale * 1.05)))
    for what, edit in cases:
        spec = models.spec(robot)
        edit(spec)
        m = spec.compile()
        c = changed(base, m)
        ok = ("geom_size" in c and all(n.startswith(GEOMETRY) for n in c) and same_stat(base, m))
        if what.endswith("x1.1"):
            pressed = models.spec(robot)
            edit(pressed)
            ok = ok and press(pressed) != press(models.spec(robot))
        check(ok, f"edits {robot} collision: {what} changed {c}; no body, dof, joint or actuator "
                  f"array" + ("; the press changed" if what.endswith("x1.1") else ""))
        out[f"{robot}_collision_{what}"] = c

    # Dynamics: link3's mass; joint2's frictionloss.
    spec = models.spec(robot)
    spec.body("link3").mass = spec.body("link3").mass * 1.05
    m = spec.compile()
    c = changed(base, m)
    check("body_mass" in c and set(c) <= INERTIAL | DERIVED,
          f"edits {robot} dynamics: link3 mass x1.05 changed {c}: its inertial and what MuJoCo "
          f"derives from it")
    out[f"{robot}_dynamics_link3_mass"] = c
    spec = models.spec(robot)
    spec.joint("joint2").frictionloss = 0.3
    c = changed(base, spec.compile())
    check(c == ["dof_frictionloss"], f"edits {robot} dynamics: joint2 frictionloss changed {c}")
    out[f"{robot}_dynamics_joint2_frictionloss"] = c


def touched_geom(robot):
    """(body, index among its geoms) of the robot geom the unedited press first touches the box
    with."""
    m = with_box(models.spec(robot), "grasp")
    panda = mj_franka.Panda(m, models.config(robot))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    mujoco.mj_forward(m, d)
    q = d.qpos[:7].copy()
    controller = mj_franka.Controller(panda)
    controller.reset(q)
    box = m.body("box").id
    for k in range(200):
        if k < 100:
            q[1] += 0.001
        result = controller.tick(d, q)
        for c in d.contact[:d.ncon]:
            for g, other in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
                if m.geom_bodyid[other] == box:
                    b = m.geom_bodyid[g]
                    return m.body(b).name, int(g - m.body_geomadr[b])
        if result.reflex:
            break
    raise AssertionError(f"{robot}: the press never touches the box")


def _scaled(robot, mesh):
    spec = models.spec(robot, visual=True)
    spec.mesh(mesh).scale = spec.mesh(mesh).scale * 1.05
    return spec


def package_digests():
    root = Path(models.__file__).parent
    return {str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted(root.rglob("*")) if p.is_file() and "__pycache__" not in p.parts}


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("report")
    ap.add_argument("--cpp", help="the directory with spec_edit's outputs")
    ap.add_argument("--baseline", help="an earlier report to compare with")
    args = ap.parse_args()
    out = Path(args.report).resolve()
    before = package_digests()
    report = {"mujoco": mujoco.__version__, "mj_franka": mj_franka.__version__, "variants": {}}

    for robot in models.ROBOTS:
        for hand, visual in VARIANTS:
            n = name(robot, hand, visual)
            config = models.config(robot, hand)
            loaded = models.load(robot, hand, visual)
            compiled = models.spec(robot, hand, visual).compile()
            rows, _ = ramp(loaded, config)
            box_model = with_box(models.spec(robot, hand, visual), "grasp" if hand else "flange")
            pressed, touched = ramp(box_model, config, box=box_model.body("box").id)
            v = {"mjb_sha256": hashlib.sha256(mjb(loaded)).hexdigest(),
                 "model_id": f"{mj_franka.model_id(loaded):016x}",
                 "free_ticks": len(rows), "free": digest(rows),
                 "press_ticks": len(pressed), "press": digest(pressed),
                 "press_touched": touched}
            report["variants"][n] = v
            check(touched > 0, f"baseline {n}: the press touches the box ({touched} contacts)")
            check(mjb(compiled) == mjb(loaded)
                  and mj_franka.model_id(compiled) == mj_franka.model_id(loaded),
                  f"spec {n}: spec().compile() equals load(), model_id {v['model_id']}")

            edited = models.spec(robot, hand, visual)
            other = models.spec(robot, hand, visual)
            edited.joint("joint2").frictionloss = FRICTION
            e = edited.compile()
            erows, _ = ramp(e, config)
            dof = e.joint("joint2").dofadr[0]
            check(e.dof_frictionloss[dof] == FRICTION and digest(erows) != v["free"],
                  f"isolation {n}: the edit compiles (frictionloss {float(e.dof_frictionloss[dof])}, "
                  f"baseline {float(loaded.dof_frictionloss[dof])}) and changes the free motion")
            check(mjb(other.compile()) == mjb(loaded)
                  and mjb(models.load(robot, hand, visual)) == mjb(loaded),
                  f"isolation {n}: another spec and a later load() are unchanged")
            v["edited"] = {"model_id": f"{mj_franka.model_id(e):016x}", "free": digest(erows)}

    for robot in models.ROBOTS:
        edits(robot, report)

    cwd = os.getcwd()
    with tempfile.TemporaryDirectory() as elsewhere:
        os.chdir(elsewhere)
        try:
            ok = all(mjb(models.spec(r).compile()) == mjb(models.load(r)) for r in models.ROBOTS)
        finally:
            os.chdir(cwd)
    check(ok, "isolation: specs compile with the working directory elsewhere")
    check(package_digests() == before,
          f"isolation: the {len(before)} packaged files are unchanged")

    if args.cpp:
        for robot in models.ROBOTS:
            cdir = Path(args.cpp)
            text = (cdir / f"spec-edit-{robot}.txt").read_text()
            cpp_id = re.search(r"model_id ([0-9a-f]{16})", text).group(1)
            cpp_q = (cdir / f"spec-edit-{robot}.bin").read_bytes()
            spec = models.spec(robot)
            spec.joint("joint2").frictionloss = FRICTION
            m = spec.compile()
            rows, _ = ramp(m, models.config(robot))
            py_q = b"".join(r[0] for r in rows)
            check(cpp_id == f"{mj_franka.model_id(m):016x}" and cpp_q == py_q,
                  f"cpp {robot}: spec_edit's model_id {cpp_id} and {len(cpp_q) // 8 // m.nq} "
                  f"ticks of qpos equal models.spec's ({len(rows)} ticks), bitwise")
            report[f"cpp_{robot}"] = {"model_id": cpp_id,
                                      "qpos_sha256": hashlib.sha256(cpp_q).hexdigest()}

    if args.baseline:
        base = json.loads(Path(args.baseline).read_text())["variants"]
        for n, v in report["variants"].items():
            diff = sorted(k for k in v if k != "edited" and base.get(n, {}).get(k) != v[k])
            check(not diff, f"baseline {n}: equals {args.baseline}" +
                  (f"; differs in {diff}" if diff else ""))

    out.write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"{len(failures)} failure(s); wrote {out}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
