"""Throwaway reproduction for #220 (docs/design/model_identity.md): not a test, not packaged.

    python bench/i220_identity_repro.py emit OUT/<install>   # once per installation (venv)
    python bench/i220_identity_repro.py compare PROTO OUT    # after every emit, any venv

emit, run by one installation's Python:
  - loads every packaged variant from the package itself, from two copies of the package's
    models/ directory at paths of different lengths, from two copies at paths of equal length,
    and by a path relative to the working directory; records mj_franka.model_id for each;
  - locates each differing mjModel field between the shortest and the longest copy (every
    MJMODEL_SIZES and MJMODEL_POINTERS entry of the installed mjxmacro.h), and checks that
    replacing the directory prefix in the equal-length copies' mj_saveModel bytes makes them
    byte-identical;
  - captures a checkpoint on the panda and fr3 loaded from one copy and restores it on the
    same variant loaded from the other: refused today. Then it moves the same world and
    controller blocks across with Checkpoint.from_state, runs 50 ticks on both, and compares
    qpos bitwise, to show the refusal is spurious;
  - exports .mjb files for the compare step: each variant, a calibration, a tool with two
    payload masses, a changed geom size, a scaled mesh, two solver options, a renamed geom,
    and a mesh whose content changed at the same file name.
compare runs PROTO (bench/i220_identity_proto.cpp) on every exported .mjb and every scene
file, and writes the current and proposed ids side by side with the oracle each case must meet.
"""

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

VARIANTS = [(r, h, v) for r in ("panda", "fr3") for h in (True, False) for v in (False, True)]


def vname(r, h, v):
    return r + ("" if h else "_flange") + ("_visual" if v else "")


def fields(mujoco):
    """(sizes, pointers) as the installed mjxmacro.h lists them."""
    text = (Path(mujoco.__file__).parent / "include/mujoco/mjxmacro.h").read_text()
    sizes = re.findall(r"X\( (n\w+) \)", text)
    ptrs = re.findall(r"X(?:NV)?\s*\(\s*\w+,\s*(\w+),\s*\w+,", text[text.index("MJMODEL_POINTERS_BODY"):])
    return sizes, ptrs


def model_bytes(mujoco, m):
    import numpy as np
    buf = np.zeros(mujoco.mj_sizeModel(m), np.uint8)
    mujoco.mj_saveModel(m, None, buf)
    return buf.tobytes()


def field_diff(mujoco, a, b):
    sizes, ptrs = fields(mujoco)
    out = []
    for n in sizes + ptrs:
        if not hasattr(a, n):
            continue
        x, y = getattr(a, n), getattr(b, n)
        xb = x.tobytes() if hasattr(x, "tobytes") else repr(x).encode()
        yb = y.tobytes() if hasattr(y, "tobytes") else repr(y).encode()
        if xb != yb:
            out.append(n)
    return out


def png(path, rgb):
    """A 2x2 RGB PNG of one colour, with the standard library only."""
    raw = b"".join(b"\x00" + bytes(rgb) * 2 for _ in range(2))

    def chunk(t, d):
        return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d))
    path.write_bytes(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", 2, 2, 8, 2, 0, 0, 0))
                     + chunk(b"IDAT", zlib.compress(raw)) + chunk(b"IEND", b""))


TEX_SCENE = """<mujoco model="tex">
  <compiler texturedir="tex"/>
  <asset>
    <texture name="t" type="2d" file="{file}"/>
    <material name="m" texture="t"/>
  </asset>
  <worldbody><geom type="plane" size="1 1 0.1" material="m"/></worldbody>
</mujoco>
"""


def emit(out):
    import mujoco
    import numpy as np

    import mj_franka
    from mj_franka import models

    out = Path(out).resolve()
    out.mkdir(parents=True)
    pkg = Path(models.__file__).parent
    root = Path(tempfile.mkdtemp(prefix="i220-", dir=out))
    copies = {"short": root / "s", "long": root / ("long_" + "x" * 60) / "deeper" / "models",
              "eq_a": root / "eq_aaaa", "eq_b": root / "eq_bbbb"}
    for d in copies.values():
        shutil.copytree(pkg, d, ignore=shutil.ignore_patterns("*.py", "__pycache__"))
    rep = {"python": sys.executable, "mujoco": mujoco.__version__,
           "mj_franka": mj_franka.__version__ if hasattr(mj_franka, "__version__") else None,
           "package": str(pkg), "ids": {}, "fields": {}, "prefix_swap": {}, "checkpoint": {}}

    for r, h, v in VARIANTS:
        n = vname(r, h, v)
        rel = models.path(r, h, v)
        ms = {"package": models.load(r, h, v)}
        for k, d in copies.items():
            ms[k] = mujoco.MjModel.from_xml_path(str(d / rel.relative_to(pkg)))
        cwd = os.getcwd()
        os.chdir(copies["short"].parent)
        ms["relative"] = mujoco.MjModel.from_xml_path(str(Path("s") / rel.relative_to(pkg)))
        os.chdir(cwd)
        rep["ids"][n] = {k: f"{mj_franka.model_id(m):016x}" for k, m in ms.items()}
        rep["ids"][n]["npaths"] = {k: int(m.npaths) for k, m in ms.items()}
        rep["fields"][n] = field_diff(mujoco, ms["short"], ms["long"])
        a, b = model_bytes(mujoco, ms["eq_a"]), model_bytes(mujoco, ms["eq_b"])
        swapped = a.replace(str(copies["eq_a"]).encode(), str(copies["eq_b"]).encode())
        rep["prefix_swap"][n] = {"equal_length": len(a) == len(b), "differ_before": a != b,
                                 "identical_after": swapped == b,
                                 "differing_bytes_before": sum(x != y for x, y in zip(a, b))}
        ex = out / "mjb"
        ex.mkdir(exist_ok=True)
        mujoco.mj_saveModel(ms["package"], str(ex / f"{n}.mjb"), None)

    # cross-directory checkpoint restore, both arms with the hand
    for r in ("panda", "fr3"):
        a = mujoco.MjModel.from_xml_path(str(copies["short"] / models.path(r).relative_to(pkg)))
        b = mujoco.MjModel.from_xml_path(str(copies["long"] / models.path(r).relative_to(pkg)))
        pa, pb = mj_franka.Panda(a, models.config(r)), mj_franka.Panda(b, models.config(r))
        runs = []
        for m, p in ((a, pa), (b, pb)):
            d = mujoco.MjData(m)
            mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
            mujoco.mj_forward(m, d)
            c = mj_franka.Controller(p)
            c.reset(d.qpos[:7].copy())
            runs.append((m, p, d, c))
        (ma, pa, da, ca), (mb, pb, db, cb) = runs
        q = da.qpos[:7].copy()
        for _ in range(20):
            ca.tick(da, q)
        cp = mj_franka.Checkpoint.capture(pa, da, ca)
        res = {"model_id_a": f"{pa.model_id:016x}" if hasattr(pa, "model_id") else None,
               "checkpoint_model_id": f"{cp.model_id:016x}", "compatible_b": cp.compatible(pb)}
        try:
            cp.restore(pb, db, cb)
            res["restore_b"] = "accepted"
        except ValueError as e:
            res["restore_b"] = f"ValueError: {e}"
        # the same blocks, moved across without the identity check
        moved = mj_franka.Checkpoint.from_state(pb, cp.world, cp.controller)
        moved.restore(pb, db, cb)
        cp.restore(pa, da, ca)
        q2 = q.copy()
        rows_a, rows_b = [], []
        for k in range(50):
            q2[1] = q[1] + 0.02 * (k + 1) / 50
            ca.tick(da, q2), cb.tick(db, q2)
            rows_a.append(da.qpos.copy()), rows_b.append(db.qpos.copy())
        ha = hashlib.sha256(np.stack(rows_a).tobytes()).hexdigest()
        hb = hashlib.sha256(np.stack(rows_b).tobytes()).hexdigest()
        res.update({"qpos_sha256_a": ha, "qpos_sha256_b": hb, "bitwise_equal": ha == hb})
        rep["checkpoint"][r] = res

    # content cases, exported as .mjb for the prototype
    cases = out / "cases"
    cases.mkdir()

    def save(name, m):
        mujoco.mj_saveModel(m, str(cases / f"{name}.mjb"), None)

    for r in ("panda", "fr3"):
        save(f"{r}-base", models.load(r))
        s = models.spec(r)
        link3 = s.body("link3")
        c = {"schema_version": 1, "robot": r, "base_model": models.baseline_id(r),
             "joints": {"joint2": {"damping": 0.5, "frictionloss": 0.25, "armature": 0.7}},
             "links": {"link3": {"mass": float(link3.mass) * 1.05,
                                 "com": [float(link3.ipos[0]), float(link3.ipos[1]) + 0.005,
                                         float(link3.ipos[2])],
                                 "inertia": [float(x) * 1.1 for x in link3.fullinertia]}}}
        save(f"{r}-calibrated", models.load(r, calibration=c))
        c2 = json.loads(json.dumps(c))
        c2["joints"]["joint2"]["frictionloss"] = 0.26
        save(f"{r}-calibrated-other", models.load(r, calibration=c2))
        for mass in (0.1, 0.2):
            s = mujoco.MjSpec.from_file(str(models.path(r, hand=False)))
            fl = s.site("flange")
            tool = s.body("link7").add_body(name="pusher", pos=fl.pos, quat=fl.quat, gravcomp=1)
            tool.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.01, 0.05, 0],
                          pos=[0, 0, 0.05], mass=mass)
            tool.add_site(name="tip", pos=[0, 0, 0.1])
            save(f"{r}-tool-{mass}", s.compile())
        s = models.spec(r, hand=False)
        save(f"{r}_flange-base", s.compile())
        s = models.spec(r)
        s.worldbody.geoms[0].size = [0, 0, 0.06]  # the floor plane's grid spacing
        save(f"{r}-floor-size", s.compile())
        save(f"{r}_visual-base", models.load(r, visual=True))
        s = models.spec(r, visual=True)
        mesh = s.meshes[-1]
        mesh.scale = mesh.scale * 1.05
        save(f"{r}-mesh-scaled", s.compile())
        s = models.spec(r)
        s.option.iterations = s.option.iterations + 1
        save(f"{r}-iterations", s.compile())
        s = models.spec(r)
        s.option.timestep = 0.0005
        save(f"{r}-timestep", s.compile())
        s = models.spec(r)
        s.worldbody.geoms[0].name = "ground"  # the floor
        save(f"{r}-renamed-geom", s.compile())

    # mesh content changed at the same file name; mesh file renamed with the same content
    alt = root / "alt"
    shutil.copytree(copies["short"], alt)
    a0 = alt / "panda/assets/link0.stl"
    a0.write_bytes((copies["short"] / "panda/assets/link1.stl").read_bytes())
    save("panda-mesh-content", mujoco.MjModel.from_xml_path(str(alt / "panda/panda.xml")))
    ren = root / "renamed"
    shutil.copytree(copies["short"], ren)
    (ren / "panda/assets/link0.stl").rename(ren / "panda/assets/base_link.stl")
    x = ren / "panda/panda.xml"
    x.write_text(x.read_text().replace('file="link0.stl"', 'file="base_link.stl"'))
    save("panda-mesh-file-renamed", mujoco.MjModel.from_xml_path(str(x)))

    # a texture: the same image at two paths, and another image at the same name
    for k, (sub, rgb) in enumerate((("t1", (200, 10, 10)), ("t2_longer_dir", (200, 10, 10)),
                                     ("t3", (10, 200, 10)))):
        d = root / "tex" / sub
        (d / "tex").mkdir(parents=True)
        png(d / "tex/img.png", rgb)
        (d / "scene.xml").write_text(TEX_SCENE.format(file="img.png"))
        m = mujoco.MjModel.from_xml_path(str(d / "scene.xml"))
        rep.setdefault("texture", {})[sub] = {"ntexdata": int(m.ntexdata),
                                              "model_id": f"{mj_franka.model_id(m):016x}"}
        save(f"tex-{sub}", m)

    (out / "emit.json").write_text(json.dumps(rep, indent=1, sort_keys=True) + "\n")
    print(json.dumps({k: rep[k] for k in ("checkpoint", "fields")}, indent=1))


# (case, other, oracle): "same" ids must be equal, "differ" must not
ORACLES = [
    ("tex-t1", "tex-t2_longer_dir", "same", "texture: the same image at another path"),
    ("tex-t1", "tex-t3", "differ", "texture: another image at the same file name"),
    ("panda-base", "panda-mesh-content", "differ", "mesh: other content at the same file name"),
    ("panda-base", "panda-mesh-file-renamed", "same", "mesh: same content, file renamed"),
]
for _r in ("panda", "fr3"):
    ORACLES += [
        (f"{_r}-base", f"{_r}-calibrated", "differ", f"{_r}: calibration"),
        (f"{_r}-calibrated", f"{_r}-calibrated-other", "differ", f"{_r}: two calibrations"),
        (f"{_r}-tool-0.1", f"{_r}-tool-0.2", "differ", f"{_r}: tool payload mass"),
        (f"{_r}_flange-base", f"{_r}-tool-0.1", "differ", f"{_r}: a tool against none"),
        (f"{_r}-base", f"{_r}-floor-size", "differ", f"{_r}: geom size"),
        (f"{_r}_visual-base", f"{_r}-mesh-scaled", "differ", f"{_r}: mesh scale (visual variant)"),
        (f"{_r}-base", f"{_r}-iterations", "differ", f"{_r}: solver iterations"),
        (f"{_r}-base", f"{_r}-timestep", "differ", f"{_r}: timestep"),
        (f"{_r}-base", f"{_r}-renamed-geom", "differ", f"{_r}: a geom's name"),
    ]


def proto(exe, files):
    out = subprocess.run([exe, *map(str, files)], check=True, capture_output=True, text=True)
    return {Path(line.split()[3]): line.split()[:3] for line in out.stdout.splitlines()}


def compare(exe, out):
    out = Path(out).resolve()
    installs = sorted(p.parent for p in out.glob("*/emit.json"))
    rep = {"installs": [str(p) for p in installs], "variants": {}, "cases": {}, "oracles": []}
    # every variant: the exported .mjb of each install, and the scene files of every copy
    for r, h, v in VARIANTS:
        n = vname(r, h, v)
        files = [i / "mjb" / f"{n}.mjb" for i in installs]
        for i in installs:
            em = json.loads((i / "emit.json").read_text())
            pkg = Path(em["package"])
            rel = Path(r) / f"{n}.xml"
            files.append(pkg / rel)
            for d in sorted((i).glob("i220-*/*")):
                if d.name in ("s", "eq_aaaa", "eq_bbbb"):
                    files.append(d / rel)
            files += sorted(i.glob(f"i220-*/long_*/deeper/models/{rel}"))
        ids = proto(exe, files)
        rep["variants"][n] = {str(f): {"current": c, "proposed": p, "npaths": int(k)}
                              for f, (c, p, k) in ids.items()}
        cur = {c for c, _, _ in ids.values()}
        prop = {p for _, p, _ in ids.values()}
        rep["variants"][n + ":summary"] = {"files": len(ids), "distinct_current": len(cur),
                                           "distinct_proposed": len(prop)}
    for i in installs:
        ids = proto(exe, sorted((i / "cases").glob("*.mjb")))
        rep["cases"][i.name] = {f.stem: {"current": c, "proposed": p} for f, (c, p, _) in ids.items()}
    ok = True
    for a, b, want, what in ORACLES:
        for inst, ids in rep["cases"].items():
            same = ids[a]["proposed"] == ids[b]["proposed"]
            good = same == (want == "same")
            ok &= good
            rep["oracles"].append({"install": inst, "case": what, "want": want,
                                   "proposed_equal": same,
                                   "current_equal": ids[a]["current"] == ids[b]["current"],
                                   "pass": good})
    # every case's proposed id agrees across installations
    names = set.intersection(*(set(v) for v in rep["cases"].values()))
    cross = {n: len({rep["cases"][i][n]["proposed"] for i in rep["cases"]}) == 1 for n in sorted(names)}
    cross_cur = {n: len({rep["cases"][i][n]["current"] for i in rep["cases"]}) == 1 for n in sorted(names)}
    rep["cross_install_proposed_equal"] = cross
    rep["cross_install_current_equal"] = cross_cur
    ok &= all(cross.values())
    ok &= all(s["distinct_proposed"] == 1 for k, s in rep["variants"].items() if k.endswith(":summary"))
    rep["pass"] = ok
    (out / "compare.json").write_text(json.dumps(rep, indent=1, sort_keys=True) + "\n")
    for k, s in rep["variants"].items():
        if k.endswith(":summary"):
            print(k, s)
    for o in rep["oracles"]:
        print(("PASS" if o["pass"] else "FAIL"), o["install"], o["case"], "want", o["want"],
              "proposed_equal", o["proposed_equal"], "current_equal", o["current_equal"])
    print("cross-install proposed equal:", all(cross.values()), " current equal:",
          sum(cross_cur.values()), "/", len(cross_cur))
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    if sys.argv[1] == "emit":
        emit(sys.argv[2])
    else:
        sys.exit(compare(sys.argv[2], sys.argv[3]))
