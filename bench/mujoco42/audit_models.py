"""#154: audit what each engine compiles from the same model sources (bench/mujoco42/PROTOCOL.md).

    python -I audit_models.py dump <models> <corpus> <out.npz>     # in each engine
    python -I audit_models.py compare <A.npz> <B.npz> <out.json>

dump compiles, with this Python's MuJoCo: the packaged Panda and FR3 (with the hand), each with
#105's contact sphere, the sphere MPC's scene (sphere_scene), and the Push-T scene
(build_pusht.py), and stores every numeric mjModel field and option. compare reports, per model,
the sizes that differ, the fields present in one engine only, and for fields of equal shape the
largest absolute difference. Nothing is loaded across engines; the dumps are plain arrays.
"""

import json
import sys
from pathlib import Path

import numpy as np


def fields(m):
    import mujoco  # noqa: F401
    out = {}
    for k in dir(m):
        if k.startswith("_"):
            continue
        try:
            v = getattr(m, k)
        except Exception:  # noqa: BLE001
            continue
        if callable(v):
            continue
        if isinstance(v, np.ndarray) and v.dtype.kind in "fiub":
            out[k] = v
        elif isinstance(v, (int, float, np.integer, np.floating)) and not isinstance(v, bool):
            out[k] = np.asarray(v)
    for name in ("opt", "vis", "stat"):
        o = getattr(m, name)
        for k in dir(o):
            if k.startswith("_"):
                continue
            try:
                v = np.asarray(getattr(o, k))
            except Exception:  # noqa: BLE001
                continue
            if v.dtype.kind in "fiub":
                out[f"{name}.{k}"] = v
    return out


def dump(models, corpus, out):
    import mj_franka
    import mujoco

    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import build_pusht

    built = {}
    for robot in ("panda", "fr3"):
        xml = str(Path(models) / robot / f"{robot}.xml")
        spec = mujoco.MjSpec.from_file(xml)
        built[robot] = spec.compile()
        m0, d0 = built[robot], mujoco.MjData(built[robot])
        mujoco.mj_resetDataKeyframe(m0, d0, mujoco.mj_name2id(m0, mujoco.mjtObj.mjOBJ_KEY, "home"))
        mujoco.mj_forward(m0, d0)
        cfg = mj_franka.Config.panda() if robot == "panda" else mj_franka.Config.fr3()
        T0 = np.asarray(mj_franka.CartesianImpedance(mj_franka.Panda(m0, cfg)).forward(d0.qpos[:7].copy()))
        g = spec.worldbody.add_geom()
        g.type, g.size[0] = mujoco.mjtGeom.mjGEOM_SPHERE, 0.05
        g.pos = [T0[0, 3] + 0.20, T0[1, 3], T0[2, 3]]
        g.contype, g.conaffinity = 1, 2
        built[f"{robot}_contact"] = spec.compile()
        built[f"{robot}_sphere_mpc"] = mj_franka.sphere_scene(mj_franka.SphereTask(), robot)
    built["pusht"] = build_pusht.build(corpus)
    arrays = {}
    for name, m in built.items():
        if m is None:
            continue
        for k, v in fields(m).items():
            arrays[f"{name}/{k}"] = v
    arrays["__mujoco__"] = np.frombuffer(mujoco.__version__.encode(), np.uint8)
    np.savez_compressed(out, **arrays)
    print(f"{len(built)} models, {len(arrays)} arrays, mujoco {mujoco.__version__}")


def compare(fa, fb, out):
    a, b = np.load(fa), np.load(fb)
    models = sorted({k.split("/")[0] for k in a.files if "/" in k} | {k.split("/")[0] for k in b.files if "/" in k})
    res = {"A": bytes(a["__mujoco__"]).decode(), "B": bytes(b["__mujoco__"]).decode(), "models": {}}
    for mname in models:
        ka = {k.split("/", 1)[1] for k in a.files if k.startswith(mname + "/")}
        kb = {k.split("/", 1)[1] for k in b.files if k.startswith(mname + "/")}
        r = {"only_A": sorted(ka - kb), "only_B": sorted(kb - ka), "sizes": {}, "shape": {}, "values": {}}
        for k in sorted(ka & kb):
            va, vb = a[f"{mname}/{k}"], b[f"{mname}/{k}"]
            if va.shape != vb.shape:
                r["shape"][k] = [list(va.shape), list(vb.shape)]
            elif not np.array_equal(va, vb, equal_nan=True):
                if va.ndim == 0 and k.startswith("n"):
                    r["sizes"][k] = [va.item(), vb.item()]
                else:
                    d = np.abs(va.astype(float) - vb.astype(float))
                    r["values"][k] = {"max_abs": float(np.nanmax(d)), "count": int((d != 0).sum()),
                                      "of": int(d.size)}
        res["models"][mname] = r
    Path(out).write_text(json.dumps(res, indent=1) + "\n")
    for mname, r in res["models"].items():
        print(f"{mname}: sizes {r['sizes']}; shape {list(r['shape'])[:8]}; values {list(r['values'])[:10]}; "
              f"only A {len(r['only_A'])}, only B {len(r['only_B'])}")


if __name__ == "__main__":
    if sys.argv[1] == "dump":
        dump(*sys.argv[2:5])
    else:
        compare(*sys.argv[2:5])
