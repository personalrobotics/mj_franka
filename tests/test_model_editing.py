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

import mujoco
import numpy as np

import mj_franka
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
