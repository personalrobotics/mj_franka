"""Editing the packaged models with MuJoCo's MjSpec (#119; docs/api.md, "Models"), from the
installed package.

    python tests/test_model_editing.py <report.json> [--cpp DIR] [--baseline FILE]
                                       [--other-python PY]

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
  calibration (stage 3, declared before its first run) models.load/spec(..., calibration=...),
             on each robot; C is joint2's damping 0.5, frictionloss 0.25 and armature 0.7, link3's
             mass x1.05, com moved 5 mm in y and inertia x1.1, and the hand's inertia replaced
             by a non-diagonal tensor:
             observables  damping alone: at home with a fixed qvel, qfrc_damper of joint 2 is
                          exactly -0.5 qvel (replaced, not added to the FR3's 0.21) and every
                          other dof's equals the packaged model's; frictionloss alone: the free
                          motion differs from the packaged one, and every tick joint 2's dof
                          friction row has |efc_force| <= 0.25; link3's mass alone: at home at
                          rest, the change in qfrc_bias is J_com^T dm (-g) and in the mass matrix
                          dm J_com^T J_com (J_com link3's center-of-mass Jacobian), within 1e-10;
                          (#112, declared before its first run) the finger drive: both finger
                          joints' damping 500 and armature 2.0 compile to those dof values, and
                          an empty hand driven by the controller (grasp_force 60, 30 N per finger)
                          closes at 30/500 m/s mid-travel, within 1%
             tensor       the compiled body_inertia and body_iquat of link3 and the hand
                          reproduce C's tensors within 1e-15 (absolute)
             equivalence  C as a mapping, a .json file, a .yaml file (PyYAML) and through
                          export()'s .mjb compile to the same bytes and model_id as the same
                          values set directly on a spec, on the 4 hand variants and, without
                          the hand's entry, on the 4 bare ones too; an empty calibration (no
                          joints, no links) compiles to the packaged bytes
             report       calibration_report is the same twice, as sorted JSON; its model_id is
                          the calibrated model's, its changes name every field of C, each with
                          the packaged compiled value before (within 1e-15), and the mapping, JSON and YAML give the same
                          calibration_sha256; the files' source sha256 is the file's
             refusals     each raises CalibrationError whose message names the field: another
                          robot, another base_model, schema_version 2, a missing base_model, an
                          unknown top-level key, joint, link or field, a key repeated in JSON
                          and in YAML, YAML's 1e-06 (a string in YAML 1.1), a bool, a null,
                          NaN, infinity, a com of 2 numbers, a negative damping, a mass of 0, a
                          tensor not positive definite, one breaking the triangle inequality, a
                          hand link on hand=False; (#112) a finger joint on hand=False, a finger
                          field on one finger only, and different values on the two
             export       export() over an existing file with a refused calibration leaves the
                          file's bytes and no other file in its directory
             checkpoint   on C's model with the press box (reflex off, amended): a checkpoint at the first tick in
                          contact, restored, runs continuation A, then B (joint 2 pressing 0.05
                          rad further), then A again: A twice bitwise the same, B different;
                          the packaged model's checkpoint is refused (ValueError)
             cpp          with --cpp DIR, spec_edit on export()'s .mjb of joint2 frictionloss 0.25
                          (spec-edit-<robot>-mjb.bin and .txt) has the same model_id and qpos as
                          the MjSpec edit and models.load(calibration=...), bitwise
  tool       (declared before its first run) a tool given entirely by geometry keeps the mass MuJoCo
             infers from it, on all 8 variants: a body on link7 with one cylinder (radius 1 cm,
             half-length 5 cm, centred 5 cm along z), first with MuJoCo's default density 1000
             kg/m^3 and no mass, then with geom mass 0.1 kg and no <inertial>, compiles with mass
             rho pi r^2 2h (resp. 0.1), center of mass (0, 0, 0.05) and the cylinder's tensor
             (I_zz = m r^2 / 2, I_xx = I_yy = m (3 r^2 + (2h)^2) / 12), within 1e-12 relative;
             link7's own mass is unchanged and its subtree mass grows by the tool's. Guards the
             packaged compiler settings: inertiafromgeom="false" once made such a tool massless
  identity   (#220, declared before its first run; docs/design/model_identity.md) model_id does
             not depend on where the model's files are, and still tells every model change apart.
             The oracle throughout: a path-only change gives equal ids, and a tick checkpoint
             captured on one model (20 ticks at home) restores on the other and continues (joint
             2 ramping 0.02 rad over 50 ticks) with qpos bitwise equal to the uninterrupted run;
             a content change gives different ids and the restore is refused ("the checkpoint is
             of another model").
             paths        each of the 8 variants from the package, from copies of the models'
                          directory at a short and a long path, by a path relative to the
                          working directory, from this checkout's python/mj_franka/models, and
                          from its export()ed .mjb moved to another directory: one model_id
                          (their paths buffers differ); the 4 headless variants restore from the
                          short copy on the long one
             calibration  C (as in stage 3) from the package and set directly on the long copy:
                          same; against the packaged model, and against C with joint2's
                          frictionloss 0.26: differ; calibration_report's model_id is the
                          exported .mjb's, moved elsewhere
             tool         the pusher (0.1 kg) on the bare arm from the package and from the long
                          copy: same; 0.1 kg against 0.2 kg, and against no tool: differ
             geometry     the floor's size, a visual mesh scaled 1.05, the first mesh file
                          replaced by the second's content under its own name, a geom renamed:
                          differ; the first mesh file renamed with the XML following: same
             options      solver iterations + 1, impratio x2: differ
             texture      a 2x2 PNG on the floor: the same image at two paths: same; another
                          image under the same file name: differ
             cpp          with --cpp DIR, spec_edit's model_id for the exported .mjb equals the
                          same edit on the long copy
             install      with --other-python PY (another installation of the same mj_franka):
                          its 8 variants' and both calibrated models' ids equal this one's
             The build-time guard (src/model.cpp: every mjModel field named *path* excluded,
             every excluded name existing) is a static_assert, not checked here.
Amended after the edits' run 1 (macOS arm64), the failure kept in the record: the collision edit
was the left finger's first box, which the press never touches (only the right finger's
fingertip box does, on both arms), so it could not change the press; its arrays were as
declared. The edited box is now the one the unedited press touches, found from its contacts.
Amended after the calibration checks' run 1 (macOS arm64), the failure kept in the record: the
press trips the collision reflex on its first tick in contact (tick 69 or 71), so the checkpoint
held a stopped arm and the continuation raised; the checkpoint check now runs with the reflex off
(config.reflex = False, as tests/test_self_collision.py's continuations), so the arm stays in
contact through A, B and A. Nothing else changed.
The report holds every recorded value; two runs on one host write it byte for byte. Exits 1 on
any failure.
"""

import argparse
import hashlib
import json
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import zlib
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


def cal(robot, hand=True):
    """C, the calibration the stage 3 checks apply (see the docstring)."""
    s = models.spec(robot)
    link3 = s.body("link3")
    c = {"schema_version": 1, "robot": robot, "base_model": models.baseline_id(robot),
         "joints": {"joint2": {"damping": 0.5, "frictionloss": FRICTION, "armature": 0.7}},
         "links": {"link3": {"mass": float(link3.mass) * 1.05,
                             "com": [float(link3.ipos[0]), float(link3.ipos[1]) + 0.005,
                                     float(link3.ipos[2])],
                             "inertia": [float(v) * 1.1 for v in link3.fullinertia]}}}
    if hand:
        c["links"]["hand"] = {"inertia": [0.0025, 0.0020, 0.0018, 0.0001, -0.00005, 0.00002]}
    return c


def direct(robot, hand, visual, c, s=None):
    """C's values set directly on a spec (default models.spec's) with MuJoCo's API."""
    s = models.spec(robot, hand, visual) if s is None else s
    j = s.joint("joint2")
    v = c["joints"]["joint2"]
    j.damping = [v["damping"], *list(j.damping)[1:]]
    j.frictionloss, j.armature = v["frictionloss"], v["armature"]
    for name, fields in c["links"].items():
        b = s.body(name)
        if "mass" in fields:
            b.mass = fields["mass"]
        if "com" in fields:
            b.ipos = fields["com"]
        if "inertia" in fields:
            b.fullinertia, b.inertia, b.iquat = fields["inertia"], [0, 0, 0], [1, 0, 0, 0]
    return s


def tensor(m, body):
    b = m.body(body).id
    r = np.zeros(9)
    mujoco.mju_quat2Mat(r, m.body_iquat[b])
    r = r.reshape(3, 3)
    return r @ np.diag(m.body_inertia[b]) @ r.T


def refused(robot, c, field, hand=True, text=None, suffix=".json"):
    """(ok, message): c (or the file text) is refused with a message naming field."""
    try:
        if text is not None:
            with tempfile.TemporaryDirectory() as tmp:
                f = Path(tmp) / f"c{suffix}"
                f.write_text(text)
                models.load(robot, hand, calibration=f)
        else:
            models.load(robot, hand, calibration=c)
    except models.CalibrationError as e:
        return field in str(e), str(e)
    return False, "accepted"


def calibration(robot, report, cpp):
    import yaml

    out = report.setdefault("calibration", {})[robot] = {}
    config = models.config(robot)
    base = models.load(robot)
    bid = models.baseline_id(robot)
    head = {"schema_version": 1, "robot": robot, "base_model": bid}
    dof = base.joint("joint2").dofadr[0]

    # Observables.
    m = models.load(robot, calibration={**head, "joints": {"joint2": {"damping": 0.5}}})
    v = np.linspace(0.1, 0.7, base.nv)
    damper = []
    for model in (base, m):
        d = mujoco.MjData(model)
        mujoco.mj_resetDataKeyframe(model, d, model.key("home").id)
        d.qvel[:] = v
        mujoco.mj_forward(model, d)
        damper.append(d.qfrc_damper.copy())
    others = np.arange(base.nv) != dof
    check(damper[1][dof] == -0.5 * v[dof]
          and np.array_equal(damper[1][others], damper[0][others]),
          f"calibration {robot} observables: damping 0.5 gives qfrc_damper {damper[1][dof]!r} = "
          f"-0.5 qvel (packaged {float(base.dof_damping[dof])}: {damper[0][dof]!r}); others the same")

    m = models.load(robot, calibration={**head, "joints": {"joint2": {"frictionloss": FRICTION}}})
    panda = mj_franka.Panda(m, config)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    mujoco.mj_forward(m, d)
    q = d.qpos[:7].copy()
    controller = mj_franka.Controller(panda)
    controller.reset(q)
    rows, peak, bounded = [], 0.0, True
    for k in range(200):
        if k < 100:
            q[1] += 0.001
        controller.tick(d, q)
        rows.append((d.qpos.tobytes(), d.qvel.tobytes(), d.ctrl.tobytes(), []))
        row = [i for i in range(d.nefc) if d.efc_type[i] == mujoco.mjtConstraint.mjCNSTR_FRICTION_DOF
               and d.efc_id[i] == dof]
        bounded &= len(row) == 1 and abs(d.efc_force[row[0]]) <= FRICTION
        peak = max([peak] + [abs(float(d.efc_force[i])) for i in row])
    free = digest(ramp(base, config)[0])
    check(bounded and digest(rows) != free,
          f"calibration {robot} observables: frictionloss {FRICTION}: joint 2's friction row "
          f"bounded every tick (peak |force| {peak:.6g} N m), the free motion changed")
    out["friction_peak"] = peak

    dm = float(base.body_mass[base.body("link3").id]) * 0.05
    m = models.load(robot, calibration={**head, "links": {"link3": {
        "mass": float(base.body_mass[base.body("link3").id]) + dm}}})
    bias, mass = [], []
    for model in (base, m):
        d = mujoco.MjData(model)
        mujoco.mj_resetDataKeyframe(model, d, model.key("home").id)
        mujoco.mj_forward(model, d)
        bias.append(d.qfrc_bias.copy())
        M = np.zeros((model.nv, model.nv))
        mujoco.mj_fullM(model, d, M)
        mass.append(M)
    jac = np.zeros((3, m.nv))
    mujoco.mj_jacBodyCom(m, d, jac, None, m.body("link3").id)
    e_bias = float(np.abs(bias[1] - bias[0] - jac.T @ (dm * -m.opt.gravity)).max())
    e_mass = float(np.abs(mass[1] - mass[0] - dm * jac.T @ jac).max())
    check(e_bias <= 1e-10 and e_mass <= 1e-10,
          f"calibration {robot} observables: link3 mass +{dm:.4g} kg: qfrc_bias and the mass "
          f"matrix change by J^T dm (-g) and dm J^T J (errors {e_bias:.2g}, {e_mass:.2g})")
    out["mass_errors"] = [e_bias, e_mass]

    fingers = ("finger_joint1", "finger_joint2")
    m = models.load(robot, calibration={**head, "joints": {
        n: {"damping": 500.0, "armature": 2.0} for n in fingers}})
    dofs = [m.joint(n).dofadr[0] for n in fingers]
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    controller = mj_franka.Controller(mj_franka.Panda(m, config))
    q = d.qpos[:7].copy()
    controller.reset(q)
    speeds = []
    while d.qpos[m.joint("finger_joint1").qposadr[0]] > 0.005:
        controller.tick(d, q)
        if 0.01 < d.qpos[m.joint("finger_joint1").qposadr[0]] < 0.03:
            speeds.append(-float(d.qvel[dofs[0]]))
    speed = float(np.median(speeds))
    check(all(m.dof_damping[i] == 500.0 and m.dof_armature[i] == 2.0 for i in dofs)
          and abs(speed - 30.0 / 500.0) <= 0.01 * 30.0 / 500.0,
          f"calibration {robot} observables: finger damping 500 and armature 2.0 compiled; an "
          f"empty hand closes at {speed * 1e3:.4f} mm/s (30 N / 500 N s/m = 60 mm/s)")
    out["finger_speed"] = speed

    # Tensor and equivalence.
    c = cal(robot)
    m = models.load(robot, calibration=c)
    err = 0.0
    for body in ("link3", "hand"):
        xx, yy, zz, xy, xz, yz = c["links"][body]["inertia"]
        err = max(err, float(np.abs(tensor(m, body) - np.array(
            [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])).max()))
    check(err <= 1e-15, f"calibration {robot} tensor: link3's and the hand's compiled inertia "
                        f"reproduce the calibration's (error {err:.2g})")
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        files = {}
        for hand in (True, False):
            ch = cal(robot, hand)
            js, ym = tmp / f"c{hand}.json", tmp / f"c{hand}.yaml"
            js.write_text(json.dumps(ch, indent=1))
            ym.write_text(yaml.safe_dump(ch))
            files[hand] = (js, ym)
            for visual in (False, True):
                n = name(robot, hand, visual)
                want = direct(robot, hand, visual, ch).compile()
                mjbf = models.export(tmp / f"{n}.mjb", robot, hand, visual, calibration=ch)
                got = [models.load(robot, hand, visual, calibration=ch),
                       models.spec(robot, hand, visual, calibration=js).compile(),
                       models.load(robot, hand, visual, calibration=ym),
                       mujoco.MjModel.from_binary_path(str(mjbf))]
                check(all(mjb(g) == mjb(want) and mj_franka.model_id(g) == mj_franka.model_id(want)
                          for g in got),
                      f"calibration {n} equivalence: mapping, JSON, YAML and .mjb equal the "
                      f"direct spec edit, model_id {mj_franka.model_id(want):016x}")
                out[f"{n}_model_id"] = f"{mj_franka.model_id(want):016x}"
        empty = models.load(robot, calibration=head)
        check(mjb(empty) == mjb(base), f"calibration {robot} equivalence: an empty calibration "
                                       f"compiles to the packaged bytes")

        # Report.
        js, ym = files[True]
        r1 = json.dumps(models.calibration_report(robot, calibration=c), sort_keys=True)
        r2 = json.dumps(models.calibration_report(robot, calibration=c), sort_keys=True)
        rep = json.loads(r1)
        rj = models.calibration_report(robot, calibration=js)
        ry = models.calibration_report(robot, calibration=ym)
        fields = sorted(f"{x['target']}.{x['field']}" for x in rep["changes"])
        want_fields = sorted([f"joints.joint2.{f}" for f in c["joints"]["joint2"]]
                             + [f"links.{b}.{f}" for b in c["links"] for f in c["links"][b]])
        def packaged(target, field):
            kind, n = target.split(".")
            if kind == "joints":
                return float(getattr(base, f"dof_{field}")[base.joint(n).dofadr[0]])
            b = base.body(n).id
            if field == "mass":
                return float(base.body_mass[b])
            if field == "com":
                return base.body_ipos[b]
            t = tensor(base, n)
            return np.array([t[0, 0], t[1, 1], t[2, 2], t[0, 1], t[0, 2], t[1, 2]])

        before_ok = all(np.abs(np.asarray(x["before"]) - packaged(x["target"], x["field"])).max()
                        <= 1e-15 for x in rep["changes"])
        check(r1 == r2 and rep["model_id"] == f"{mj_franka.model_id(m):016x}"
              and fields == want_fields and before_ok
              and rep["baseline_id"] == bid and rep["source"] is None
              and rj["calibration_sha256"] == ry["calibration_sha256"] == rep["calibration_sha256"]
              and rj["source"]["sha256"] == hashlib.sha256(js.read_bytes()).hexdigest()
              and ry["source"]["sha256"] == hashlib.sha256(ym.read_bytes()).hexdigest(),
              f"calibration {robot} report: deterministic, model_id {rep['model_id']}, changes "
              f"{fields}, one calibration_sha256 for mapping, JSON and YAML")
        out["report"] = {k: rep[k] for k in ("baseline_id", "calibration_sha256", "changes",
                                             "model_id", "packaged_sha256")}

        # Export keeps the old file on a refused calibration.
        target = tmp / "keep" / "model.mjb"
        target.parent.mkdir()
        models.export(target, robot)
        old = target.read_bytes()
        try:
            models.export(target, robot, calibration={**head, "robot": "other"})
            raised = False
        except models.CalibrationError:
            raised = True
        check(raised and target.read_bytes() == old
              and [p.name for p in target.parent.iterdir()] == ["model.mjb"],
              f"calibration {robot} export: a refused calibration leaves the file as it was")

    # Refusals.
    other = "fr3" if robot == "panda" else "panda"
    j2 = lambda **f: {**head, "joints": {"joint2": f}}
    l3 = lambda **f: {**head, "links": {"link3": f}}
    dup_json = (f'{{"schema_version": 1, "robot": "{robot}", "base_model": "{bid}", "joints": '
                '{"joint2": {"damping": 0.1, "damping": 0.2}}}')
    dup_yaml = (f"schema_version: 1\nrobot: {robot}\nbase_model: {bid}\njoints:\n"
                f"  joint2: {{damping: 0.1}}\n  joint2: {{damping: 0.2}}\n")
    yaml_str = (f"schema_version: 1\nrobot: {robot}\nbase_model: {bid}\njoints:\n"
                f"  joint2: {{damping: 1e-06}}\n")
    cases = [
        ("another robot", {**head, "robot": other}, "robot", {}),
        ("another base_model", {**head, "base_model": f"{robot}-0"}, "base_model", {}),
        ("schema_version 2", {**head, "schema_version": 2}, "schema_version", {}),
        ("missing base_model", {"schema_version": 1, "robot": robot}, "base_model", {}),
        ("unknown top-level key", {**head, "payload": 1}, "payload", {}),
        ("unknown joint", {**head, "joints": {"joint8": {"damping": 1.0}}}, "joints.joint8", {}),
        ("unknown link", {**head, "links": {"link0": {"mass": 1.0}}}, "links.link0", {}),
        ("unknown field", j2(stiffness=1.0), "joints.joint2.stiffness", {}),
        ("repeated key, JSON", None, "damping", {"text": dup_json}),
        ("repeated key, YAML", None, "joint2", {"text": dup_yaml, "suffix": ".yaml"}),
        ("YAML 1e-06", None, "joints.joint2.damping", {"text": yaml_str, "suffix": ".yaml"}),
        ("a bool", j2(damping=True), "joints.joint2.damping", {}),
        ("a null", j2(frictionloss=None), "joints.joint2.frictionloss", {}),
        ("NaN", j2(armature=float("nan")), "joints.joint2.armature", {}),
        ("infinity", l3(mass=float("inf")), "links.link3.mass", {}),
        ("a com of 2", l3(com=[0.0, 0.0]), "links.link3.com", {}),
        ("negative damping", j2(damping=-0.1), "joints.joint2.damping", {}),
        ("mass 0", l3(mass=0.0), "links.link3.mass", {}),
        ("not positive definite", l3(inertia=[0.01, 0.01, 0.01, 0.02, 0.0, 0.0]),
         "links.link3.inertia", {}),
        ("triangle inequality", l3(inertia=[0.01, 0.01, 0.03, 0.0, 0.0, 0.0]),
         "links.link3.inertia", {}),
        ("hand link on hand=False", {**head, "links": {"hand": {"mass": 1.0}}}, "links.hand",
         {"hand": False}),
        ("finger joint on hand=False", {**head, "joints": {"finger_joint1": {"damping": 1.0}}},
         "joints.finger_joint1", {"hand": False}),
        ("one finger only", {**head, "joints": {"finger_joint1": {"armature": 2.0}}},
         "joints.finger_joint1/2.armature", {}),
        ("two finger values", {**head, "joints": {"finger_joint1": {"damping": 500.0},
                                                  "finger_joint2": {"damping": 600.0}}},
         "joints.finger_joint1/2.damping", {}),
    ]
    reasons = {}
    for what, c_, field, kw in cases:
        ok, why = refused(robot, c_, field, **kw)
        check(ok, f"calibration {robot} refusal, {what}: {why}")
        reasons[what] = why
    out["refusals"] = reasons

    # Checkpoint: A, B, A on the calibrated model in contact; the packaged model's refused.
    pressing = models.config(robot)
    pressing.reflex = False

    def start(spec):
        model = with_box(spec, "grasp")
        panda = mj_franka.Panda(model, pressing)
        d = mujoco.MjData(model)
        mujoco.mj_resetDataKeyframe(model, d, model.key("home").id)
        mujoco.mj_forward(model, d)
        q = d.qpos[:7].copy()
        controller = mj_franka.Controller(panda)
        controller.reset(q)
        return model, panda, d, controller, q

    model, panda, d, controller, q = start(models.spec(robot, calibration=c))
    box = model.body("box").id
    cp = None
    for k in range(100):
        q[1] += 0.001
        controller.tick(d, q)
        if any(box in (model.geom_bodyid[x.geom1], model.geom_bodyid[x.geom2])
               for x in d.contact[:d.ncon]):
            cp, split = mj_franka.Checkpoint.capture(panda, d, controller), k + 1
            break

    def run(extra):
        d2, c2 = mujoco.MjData(model), mj_franka.Controller(panda)
        cp.restore(panda, d2, c2)
        target = q.copy()
        h = hashlib.sha256()
        for k in range(60):
            if k < 50:
                target[1] += 0.001 + extra / 50
            c2.tick(d2, target)
            h.update(d2.qpos.tobytes() + d2.qvel.tobytes() + d2.ctrl.tobytes()
                     + c2.save().tobytes())
        return h.hexdigest()

    if cp is None:
        check(False, f"calibration {robot} checkpoint: the press never touched the box")
        return
    a1, b, a2 = run(0.0), run(0.05), run(0.0)
    _, p_panda, p_d, p_controller, _ = start(models.spec(robot))
    try:
        mj_franka.Checkpoint.capture(p_panda, p_d, p_controller).restore(
            panda, mujoco.MjData(model), mj_franka.Controller(panda))
        why = "accepted"
    except ValueError as e:
        why = str(e)
    check(a1 == a2 and b != a1 and why != "accepted",
          f"calibration {robot} checkpoint: in contact from tick {split}, A/B/A restores give "
          f"A twice the same ({a1 == a2}), B different ({b != a1}); the packaged model's "
          f"checkpoint refused ({why})")
    out["checkpoint"] = {"split_tick": split, "a": a1, "b": b}

    if cpp:
        cdir = Path(cpp)
        text = (cdir / f"spec-edit-{robot}-mjb.txt").read_text()
        cpp_id = re.search(r"model_id ([0-9a-f]{16})", text).group(1)
        cpp_q = (cdir / f"spec-edit-{robot}-mjb.bin").read_bytes()
        xml_q = (cdir / f"spec-edit-{robot}.bin").read_bytes()
        m = models.load(robot, calibration={**head, "joints": {"joint2": {"frictionloss": FRICTION}}})
        py_q = b"".join(r[0] for r in ramp(m, config)[0])
        check(cpp_id == f"{mj_franka.model_id(m):016x}" and cpp_q == py_q == xml_q,
              f"calibration {robot} cpp: spec_edit on the exported .mjb, model_id {cpp_id}, "
              f"equals models.load(calibration=...) and the C++ mjSpec edit, bitwise")
        out["cpp"] = {"model_id": cpp_id, "qpos_sha256": hashlib.sha256(cpp_q).hexdigest()}


def tool(robot, hand, visual):
    """The geometry-only tool checks (see the docstring) on one variant."""
    r, h = 0.01, 0.05
    base = models.load(robot, hand, visual)
    oks, masses = [], []
    for mass in (None, 0.1):
        spec = models.spec(robot, hand, visual)
        body = spec.body("link7").add_body(name="tool", pos=[0, 0, 0.2], gravcomp=1)
        kw = {} if mass is None else {"mass": mass}
        body.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[r, h, 0], pos=[0, 0, h],
                      contype=0, conaffinity=0, **kw)
        m = spec.compile()
        b = m.body("tool").id
        want = 1000.0 * np.pi * r * r * 2 * h if mass is None else mass
        izz, ixx = want * r * r / 2, want * (3 * r * r + (2 * h) ** 2) / 12
        t = tensor(m, "tool")
        link7 = m.body("link7").id
        ok = (abs(m.body_mass[b] - want) <= 1e-12 * want
              and np.allclose(m.body_ipos[b], [0, 0, h], rtol=0, atol=1e-15)
              and np.allclose(t, np.diag([ixx, ixx, izz]), rtol=1e-12, atol=0)
              and m.body_mass[link7] == base.body_mass[link7]
              and abs(m.body_subtreemass[link7] - base.body_subtreemass[link7] - want)
              <= 1e-12 * m.body_subtreemass[link7])
        oks.append(bool(ok))
        masses.append(float(m.body_mass[b]))
    n = name(robot, hand, visual)
    check(all(oks), f"tool {n}: a geometry-only tool keeps its inferred mass ({masses[0]:.6g} kg "
                    f"from density, {masses[1]:.6g} kg from geom mass), center and tensor; link7 "
                    f"unchanged, its subtree heavier by the tool")
    return masses


IDENTITY_TICKS = 20, 50  # held at home before the checkpoint; joint 2 ramping 0.02 rad after
SOURCE_MODELS = Path(__file__).resolve().parents[1] / "python" / "mj_franka" / "models"
OTHER_INSTALL = """
import json, sys
import mj_franka
from mj_franka import models
cals = json.loads(sys.argv[1])
out = {"package": str(models.path("panda").parent.parent)}
for r in models.ROBOTS:
    for h in (True, False):
        for v in (False, True):
            n = r + ("" if h else "_flange") + ("_visual" if v else "")
            out[n] = f"{mj_franka.model_id(models.load(r, h, v)):016x}"
    out[r + "_calibrated"] = f"{mj_franka.model_id(models.load(r, calibration=cals[r])):016x}"
print(json.dumps(out))
"""


def png(path, rgb):
    """A 2x2 RGB PNG of one colour, written with the standard library."""
    raw = b"".join(b"\x00" + bytes(rgb) * 2 for _ in range(2))

    def chunk(kind, data):
        return (struct.pack(">I", len(data)) + kind + data
                + struct.pack(">I", zlib.crc32(kind + data)))
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", 2, 2, 8, 2, 0, 0, 0))
                     + chunk(b"IDAT", zlib.compress(raw)) + chunk(b"IEND", b""))


def hex_id(m):
    return f"{mj_franka.model_id(m):016x}"


def across(a, b, robot, hand=True):
    """A tick checkpoint captured on model a, restored on model b (each with its own Panda), then
    joint 2's target ramping on both: "accepted" with whether b's qpos equals a's uninterrupted
    run at every tick, bitwise, or "refused" with the ValueError's message."""
    config = models.config(robot, hand)
    runs = []
    for m in (a, b):
        panda = mj_franka.Panda(m, config)
        d = mujoco.MjData(m)
        mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
        mujoco.mj_forward(m, d)
        c = mj_franka.Controller(panda)
        c.reset(d.qpos[:7].copy())
        runs.append((panda, d, c))
    (pa, da, ca), (pb, db, cb) = runs
    q = da.qpos[:7].copy()
    for _ in range(IDENTITY_TICKS[0]):
        ca.tick(da, q)
    cp = mj_franka.Checkpoint.capture(pa, da, ca)
    try:
        cp.restore(pb, db, cb)
    except ValueError as e:
        return {"restore": "refused", "message": str(e)}
    same = True
    for k in range(IDENTITY_TICKS[1]):
        target = q.copy()
        target[1] += 0.02 * (k + 1) / IDENTITY_TICKS[1]
        ca.tick(da, target), cb.tick(db, target)
        same = same and da.qpos.tobytes() == db.qpos.tobytes()
    return {"restore": "accepted", "bitwise": same}


def first_mesh_file(xml):
    return re.search(r'<mesh [^>]*file="([^"]+)"', xml.read_text()).group(1)


def with_texture(spec, image):
    """The spec with a texture from the PNG file image on its floor geom."""
    tex = spec.add_texture(name="floor_tex", type=mujoco.mjtTexture.mjTEXTURE_2D, file=str(image))
    spec.add_material(name="floor_mat").textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = tex.name
    spec.geom("floor").material = "floor_mat"
    return spec.compile()


def identity(report, cpp, other_python):
    """The identity stage (#220; see the docstring)."""
    out = report.setdefault("identity", {})
    pkg = models.path("panda").parent.parent
    tmp = Path(tempfile.mkdtemp(prefix="mjf-identity-"))
    try:
        copies = {"short": tmp / "a",
                  "long": tmp / "b" / ("at-a-much-longer-path-" * 3) / "deeper" / "models"}
        for d in copies.values():
            shutil.copytree(pkg, d, ignore=shutil.ignore_patterns("*.py", "__pycache__"))
        cals = {r: cal(r) for r in models.ROBOTS}
        # I1, I7 (Python), I8: one id per variant wherever it is loaded; restore across them.
        out["variants"] = {}
        for robot in models.ROBOTS:
            for hand, visual in VARIANTS:
                n = name(robot, hand, visual)
                rel = models.path(robot, hand, visual).relative_to(pkg)
                loads = {"package": models.load(robot, hand, visual)}
                for k, d in copies.items():
                    loads[k] = mujoco.MjModel.from_xml_path(str(d / rel))
                cwd = os.getcwd()
                os.chdir(tmp)
                try:
                    loads["relative"] = mujoco.MjModel.from_xml_path(str(Path("a") / rel))
                finally:
                    os.chdir(cwd)
                if SOURCE_MODELS.is_dir():
                    loads["source tree"] = mujoco.MjModel.from_xml_path(str(SOURCE_MODELS / rel))
                (tmp / "export").mkdir(exist_ok=True)
                exported = models.export(tmp / "export" / f"{n}.mjb", robot, hand, visual)
                moved = tmp / "moved" / "elsewhere" / exported.name
                moved.parent.mkdir(parents=True, exist_ok=True)
                exported.rename(moved)
                loads[".mjb moved"] = mujoco.MjModel.from_binary_path(str(moved))
                ids = {k: hex_id(m) for k, m in loads.items()}
                paths = {k: int(m.npaths) for k, m in loads.items()}
                check(len(set(ids.values())) == 1 and len(set(paths.values())) > 1,
                      f"identity {n}: one model_id {ids['package']} from {sorted(ids)} "
                      f"(paths buffers of {sorted(set(paths.values()))} chars)")
                v = {"model_id": ids["package"], "loads": sorted(ids)}
                if visual is False:
                    v["across"] = across(loads["short"], loads["long"], robot, hand)
                    check(v["across"] == {"restore": "accepted", "bitwise": True},
                          f"identity {n}: a checkpoint from the short copy restores on the long "
                          f"one and continues bitwise ({v['across']})")
                out["variants"][n] = v

        # Path-only changes: equal ids, the restore accepted and bitwise.
        # Content changes: different ids, the restore refused.
        cases = out["cases"] = {}

        def case(what, robot, a, b, want, hand=True):
            ia, ib = hex_id(a), hex_id(b)
            r = across(a, b, robot, hand)
            if want == "same":
                ok = ia == ib and r == {"restore": "accepted", "bitwise": True}
            else:
                ok = (ia != ib and r["restore"] == "refused"
                      and "the checkpoint is of another model" in r["message"])
            check(ok, f"identity {robot} {what}: want {want}; ids {ia} {ib}; {r}")
            cases[f"{robot} {what}"] = {"want": want, "a": ia, "b": ib, **r}

        for robot in models.ROBOTS:
            c = cals[robot]
            xml = models.path(robot).relative_to(pkg)
            base = models.load(robot)
            # I3: calibration.
            calibrated = models.load(robot, calibration=c)
            on_copy = direct(robot, True, False, c,
                             mujoco.MjSpec.from_file(str(copies["long"] / xml))).compile()
            case("calibration, from the package and set on the long copy", robot, calibrated,
                 on_copy, "same")
            case("calibration against the packaged model", robot, base, calibrated, "differ")
            other = json.loads(json.dumps(c))
            other["joints"]["joint2"]["frictionloss"] = FRICTION + 0.01
            case("two calibrations", robot, calibrated, models.load(robot, calibration=other),
                 "differ")
            report_id = models.calibration_report(robot, calibration=c)["model_id"]
            exported = models.export(tmp / f"{robot}-calibrated.mjb", robot, calibration=c)
            moved = tmp / "moved" / f"{robot}-calibrated.mjb"
            exported.rename(moved)
            check(report_id == hex_id(mujoco.MjModel.from_binary_path(str(moved)))
                  == hex_id(on_copy),
                  f"identity {robot} calibration: calibration_report's model_id {report_id} is the "
                  f"exported .mjb's, moved elsewhere, and the long copy's")

            # I4: tools and payloads, on the bare arm.
            def tooled(d, mass):
                s = mujoco.MjSpec.from_file(str(d / models.path(robot, hand=False).relative_to(pkg)))
                fl = s.site("flange")
                t = s.body("link7").add_body(name="pusher", pos=fl.pos, quat=fl.quat, gravcomp=1)
                t.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.01, 0.05, 0],
                           pos=[0, 0, 0.05], mass=mass)
                t.add_site(name="tip", pos=[0, 0, 0.1])
                return s.compile()
            case("tool of 0.1 kg, from two directories", robot, tooled(pkg, 0.1),
                 tooled(copies["long"], 0.1), "same", hand=False)
            case("tool of 0.1 kg against 0.2 kg", robot, tooled(pkg, 0.1), tooled(pkg, 0.2),
                 "differ", hand=False)
            case("tool against none", robot, models.load(robot, hand=False), tooled(pkg, 0.1),
                 "differ", hand=False)

            # I5: geometry.
            s = models.spec(robot)
            s.geom("floor").size = [0, 0, 0.06]
            case("floor geom size", robot, base, s.compile(), "differ")
            s = models.spec(robot, visual=True)
            g = [g for g in s.geoms if g.classname.name == "visual"][3]
            s.mesh(g.meshname).scale = s.mesh(g.meshname).scale * 1.05
            case("visual mesh scaled 1.05", robot, models.load(robot, visual=True), s.compile(),
                 "differ")
            mesh = first_mesh_file(pkg / xml)
            assets = (pkg / xml).parent / "assets"
            second = re.findall(r'<mesh [^>]*file="([^"]+)"', (pkg / xml).read_text())[1]
            alt = tmp / "content" / "models"
            shutil.copytree(copies["short"], alt)
            (alt / xml).parent.joinpath("assets", mesh).write_bytes((assets / second).read_bytes())
            case(f"{mesh} replaced by {second}'s content under its name", robot, base,
                 mujoco.MjModel.from_xml_path(str(alt / xml)), "differ")
            ren = tmp / "renamed" / "models"
            shutil.copytree(copies["short"], ren)
            (ren / xml).parent.joinpath("assets", mesh).rename(
                (ren / xml).parent.joinpath("assets", "renamed-" + mesh))
            (ren / xml).write_text((ren / xml).read_text().replace(f'file="{mesh}"',
                                                                   f'file="renamed-{mesh}"'))
            case(f"{mesh} renamed, the same content", robot, base,
                 mujoco.MjModel.from_xml_path(str(ren / xml)), "same")
            shutil.rmtree(alt.parent), shutil.rmtree(ren.parent)
            s = models.spec(robot)
            s.geom("floor").name = "ground"
            case("a geom renamed", robot, base, s.compile(), "differ")

            # I6: solver options.
            s = models.spec(robot)
            s.option.iterations += 1
            case("solver iterations + 1", robot, base, s.compile(), "differ")
            s = models.spec(robot)
            s.option.impratio *= 2
            case("impratio x2", robot, base, s.compile(), "differ")

            # I9: a texture on the floor.
            for sub, rgb in (("t", (200, 10, 10)), ("t-at-a-longer-path", (200, 10, 10)),
                             ("u", (10, 200, 10))):
                png(tmp / "tex" / sub / "floor.png", rgb)
            tex = {k: with_texture(models.spec(robot), tmp / "tex" / k / "floor.png")
                   for k in ("t", "t-at-a-longer-path", "u")}
            check(all(m.ntexdata == 12 for m in tex.values()),
                  f"identity {robot} texture: decoded into tex_data (2x2 RGB)")
            case("texture, the same image at two paths", robot, tex["t"],
                 tex["t-at-a-longer-path"], "same")
            case("texture, another image under the same name", robot, tex["t"], tex["u"],
                 "differ")

        # I7 (C++): spec_edit's .mjb, exported from the installed package, against the same
        # calibration set on the long copy.
        if cpp:
            for robot in models.ROBOTS:
                text = (Path(cpp) / f"spec-edit-{robot}-mjb.txt").read_text()
                cpp_id = re.search(r"model_id ([0-9a-f]{16})", text).group(1)
                s = mujoco.MjSpec.from_file(str(copies["long"] / models.path(robot).relative_to(pkg)))
                s.joint("joint2").frictionloss = FRICTION
                check(cpp_id == hex_id(s.compile()),
                      f"identity {robot} cpp: spec_edit's model_id {cpp_id} of the exported .mjb "
                      f"equals the same edit on the long copy")
                out[f"cpp_{robot}"] = cpp_id

        # I2: another installation.
        if other_python:
            run = subprocess.run([other_python, "-I", "-c", OTHER_INSTALL, json.dumps(cals)],
                                 check=True, capture_output=True, text=True)
            theirs = json.loads(run.stdout)
            mine = {n: v["model_id"] for n, v in out["variants"].items()}
            mine.update({f"{r}_calibrated": hex_id(models.load(r, calibration=cals[r]))
                         for r in models.ROBOTS})
            diff = sorted(k for k in mine if theirs.get(k) != mine[k])
            check(theirs["package"] != str(pkg) and not diff,
                  f"identity: another installation ({theirs['package']}) gives the same "
                  f"{len(mine)} model_ids" + (f"; differs in {diff}" if diff else ""))
            out["other_installation"] = not diff
    finally:
        shutil.rmtree(tmp)


def package_digests():
    root = Path(models.__file__).parent
    return {str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted(root.rglob("*")) if p.is_file() and "__pycache__" not in p.parts}


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("report")
    ap.add_argument("--cpp", help="the directory with spec_edit's outputs")
    ap.add_argument("--baseline", help="an earlier report to compare with")
    ap.add_argument("--other-python",
                    help="the python of another installation of the same mj_franka (identity)")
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
            report.setdefault("tool", {})[n] = tool(robot, hand, visual)

    for robot in models.ROBOTS:
        edits(robot, report)
    for robot in models.ROBOTS:
        calibration(robot, report, args.cpp)
    identity(report, args.cpp, args.other_python)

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
