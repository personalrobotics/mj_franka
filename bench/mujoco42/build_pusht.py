"""Compile #154's Push-T scene from its exported sources, in whichever MuJoCo this Python has.

    python -I build_pusht.py <corpus> [<out.mjb>]

Repeats ssrobot's compile_world (ssrobot/mujoco/_compose.py, as mj_pusht a9f2d91 pins it): the
robot MJCF from file, the scene closure from its bytes, attached at a new world frame with no
prefix, a contact exclude per recorded body pair, discardvisual if the scene was compiled
collidable-only. Writes the compiled model as <out.mjb> (default <corpus>/scene-<mujoco>.mjb) for
this engine's own native consumer, and prints its sha256. Nothing here reads another engine's MJB.
"""

import hashlib
import json
import sys
from pathlib import Path

import mujoco
import numpy as np


def build(corpus):
    corpus = Path(corpus)
    src = json.loads((corpus / "sources.json").read_text())
    spec = mujoco.MjSpec.from_file(str(corpus / "robot" / src["robot"]))
    closure = corpus / "closure"
    read = lambda kind, names: {n: (closure / kind / n).read_bytes() for n in names}  # noqa: E731
    child = mujoco.MjSpec.from_string((closure / "scene.xml").read_bytes().decode(),
                                      include=read("includes", src["includes"]),
                                      assets=read("assets", src["assets"]))
    for body in child.worldbody.bodies:
        if not body.name:
            raise ValueError("every top-level scene body needs a name")
    spec.attach(child, frame=spec.worldbody.add_frame(), prefix="")
    for first, second in src["excludes"]:
        e = spec.add_exclude()
        e.bodyname1, e.bodyname2 = first, second
    if src["collidable_only"]:
        spec.compiler.discardvisual = True
    return spec.compile()


if __name__ == "__main__":
    corpus = Path(sys.argv[1])
    out = Path(sys.argv[2]) if len(sys.argv) > 2 else corpus / f"scene-{mujoco.__version__}.mjb"
    m = build(corpus)
    buf = np.zeros(mujoco.mj_sizeModel(m), dtype=np.uint8)
    mujoco.mj_saveModel(m, None, buf)
    out.write_bytes(buf.tobytes())
    print(json.dumps({"mujoco": mujoco.__version__, "mjb": str(out),
                      "sha256": hashlib.sha256(buf.tobytes()).hexdigest(),
                      "nq": m.nq, "nv": m.nv, "nu": m.nu, "ngeom": m.ngeom, "nbody": m.nbody}))
