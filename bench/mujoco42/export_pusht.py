"""Export #154's Push-T corpus from mj_pusht, in mj_pusht's own environment (MuJoCo 3.14.0).

    cd <mj_pusht> && uv run --frozen python <this> <plan.npz> <out>

From the plan's scene as mj_pusht builds it (pusht.PushEnv), this writes:
- robot/, closure/ and sources.json: the sources ssrobot compiles the scene from (the robot MJCF and
  its assets, the scene closure's XML, includes and assets, the contact excludes). build_pusht.py
  compiles them in any engine as ssrobot's compile_world does; here it must give the scene's
  compiled model byte for byte (checked). Each engine compiles its own model from these identical
  sources; no compiled model crosses engines.
- the plan's saved joint targets replayed open loop, as mj_pusht replays them (arm_scene.ArmReplay:
  mj_franka's controller, one tick per call), and at each action boundary k (every action_ticks):
  physics.f64  per action: time, qpos, qvel, ctrl at the boundary (the engine-independent state;
               the solver warmstart is left out and each engine derives the rest by mj_forward)
  controller.f64 per action: the controller's 36 scalars there (mj_franka's, engine-independent)
  targets.f64  per action: its action_ticks joint targets (x 7)
- items.txt: "nq nv nu ticks n", then "<kind> <action>" per action, where the kind is declared in
  bench/mujoco42/PROTOCOL.md: "free" if no physics step of the action has a tool-T contact,
  "contact" if every tick of it has one, else "mixed" (unused by the timing units).
- corpus.json: identities (mj_pusht commit and cleanliness, plan sha256, mujoco, mj_franka, model
  sha256) and per-action contact counts.
Exits 1 if the scene does not round-trip, if the model has state this corpus does not carry, or if
the replay stops before the plan's end.
"""

import hashlib
import json
import platform
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path.cwd()))  # mj_pusht's modules, from its checkout

import mj_franka  # noqa: E402
import mujoco  # noqa: E402
import numpy as np
import ssrobot.mujoco._compose as compose

import arm_scene
from plans import read_plan
from pusht import PushEnv, render_handle, model_bytes

plan_path, out = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve()
if out.exists():
    sys.exit(f"{out} exists")

# Record the inputs of ssrobot's compile_world (the robot MJCF file, the scene closure's bytes, the
# contact excludes and the collidable-only flag) and keep the call whose model is the scene's.
calls = []
real_compile = compose.compile_world


def _record(model_path, scene, *, excludes=(), path="model", collidable_only=False):
    model, kinds = real_compile(model_path, scene, excludes=excludes, path=path,
                                collidable_only=collidable_only)
    calls.append({"model_path": Path(model_path), "scene": scene, "excludes": list(excludes),
                  "collidable_only": collidable_only, "mjb": model_bytes(model)})
    return model, kinds


compose.compile_world = _record
for mod in list(sys.modules.values()):  # modules that imported the name before the patch
    if getattr(mod, "compile_world", None) is real_compile:
        mod.compile_world = _record

plan = read_plan(plan_path)
out.mkdir(parents=True)
with PushEnv(plan) as env:  # its package directory, which holds the robot MJCF, exists only here
    model = render_handle(env.ctx).model
    scene_mjb = model_bytes(model)
    hits = [c for c in calls if c["mjb"] == scene_mjb]
    if not hits:
        sys.exit(f"none of the {len(calls)} compile_world calls gave the scene's model")
    c = hits[0]
    shutil.copytree(c["model_path"].parent, out / "robot")
    sc = c["scene"]
    (out / "closure").mkdir()
    (out / "closure" / "scene.xml").write_bytes(sc.xml)
    for kind in ("includes", "assets"):
        for name, data in dict(getattr(sc, kind)).items():
            f = out / "closure" / kind / name
            f.parent.mkdir(parents=True, exist_ok=True)
            f.write_bytes(data)
    (out / "sources.json").write_text(json.dumps({
        "robot": c["model_path"].name,
        "includes": sorted(dict(sc.includes)), "assets": sorted(dict(sc.assets)),
        "excludes": c["excludes"], "collidable_only": c["collidable_only"]}, indent=1) + "\n")
compose.compile_world = real_compile
sys.path.insert(0, str(Path(__file__).resolve().parent))
import build_pusht  # noqa: E402

again = build_pusht.build(out)
if model_bytes(again) != scene_mjb:
    sys.exit("build_pusht does not rebuild the scene's model byte for byte")
m = again
for name, n in (("na", m.na), ("nmocap", m.nmocap), ("neq", m.neq), ("nuserdata", m.nuserdata),
                ("nplugin", m.nplugin)):
    if n:
        sys.exit(f"the corpus carries no {name} state, and the scene has {n}")

tool = m.geom("tool").id
tee_bodies = {m.body(b).id for b in range(m.nbody) if m.body(b).name.startswith("tee")}
tee_geom = np.array([int(m.geom_bodyid[g]) in tee_bodies for g in range(m.ngeom)])

with tempfile.TemporaryDirectory() as d:
    arm_scene.export(plan, d)
    rep = arm_scene.ArmReplay(d)
    if model_bytes(rep.model) != scene_mjb:
        sys.exit("ArmReplay's model is not the scene's")
    q = plan.joint_targets
    z = np.load(plan_path)
    A = int(z["action_ticks"])
    n = len(q) // A
    rows = {"physics": [], "controller": [], "targets": []}
    counts = []
    step_contact = [0]

    def watch(model, data):
        c = data.contact
        k = data.ncon
        if k:
            g1, g2 = c.geom1[:k], c.geom2[:k]
            step_contact[0] += bool(np.any(((g1 == tool) & tee_geom[g2]) | ((g2 == tool) & tee_geom[g1])))
        return True

    for a in range(n):
        dd = rep.data
        rows["physics"].append(np.concatenate([[dd.time], dd.qpos, dd.qvel, dd.ctrl]))
        rows["controller"].append(np.asarray(rep.controller.save(), dtype=float))
        rows["targets"].append(np.asarray(q[a * A:(a + 1) * A], dtype=float))
        steps, ticks_in = 0, 0
        for t in range(A):
            step_contact[0] = 0
            if not rep.tick(q[a * A + t], watch):
                sys.exit(f"the replay stopped at action {a}, tick {t}")
            steps += step_contact[0]
            ticks_in += step_contact[0] > 0
        counts.append({"action": a, "contact_steps": steps, "contact_ticks": ticks_in})

kinds = ["free" if c["contact_steps"] == 0 else "contact" if c["contact_ticks"] == A else "mixed"
         for c in counts]
for k in rows:
    np.ascontiguousarray(np.stack(rows[k]), dtype="<f8").tofile(out / f"{k}.f64")
(out / "items.txt").write_text(f"{m.nq} {m.nv} {m.nu} {A} {n}\n" +
                               "".join(f"{k} {i}\n" for i, k in enumerate(kinds)))
root_mj = Path.cwd()
git = lambda *a: subprocess.run(["git", "-C", str(root_mj), *a], capture_output=True, text=True).stdout.strip()  # noqa: E731
meta = {
    "mj_pusht_commit": git("rev-parse", "HEAD"), "mj_pusht_dirty": bool(git("status", "--porcelain")),
    "plan": str(plan_path), "plan_sha256": hashlib.sha256(plan_path.read_bytes()).hexdigest(),
    "mujoco": mujoco.__version__, "mj_franka": mj_franka.__version__, "host": platform.node(),
    "machine": platform.machine(), "scene_mjb_sha256": hashlib.sha256(scene_mjb).hexdigest(),
    "sources_sha256": {str(p.relative_to(out)): hashlib.sha256(p.read_bytes()).hexdigest()
                       for p in sorted(out.rglob("*")) if p.is_file() and p.parts[len(out.parts)] in ("robot", "closure")},
    # The planner state (arm_scene.ArmReplay.state()): tcp x, y, then x, y, yaw per T, in board px.
    "planner": {"scale": float(rep.scale), "center": np.asarray(rep.center, float).tolist(),
                "tcp_site": "tcp",
                "tees": [{"qadr": [int(i) for i in qa], "dofadr": [int(i) for i in va],
                          "p0": np.asarray(p0, float).tolist(), "yaw0": float(y0)}
                         for qa, va, (p0, y0) in rep.tee_joints]},
    "goal": np.asarray(z["goal"], float).tolist(), "start": np.asarray(z["start"], float).tolist(),
    "task_pose_epsilon": np.asarray(z["task_pose_epsilon"], float).tolist(),
    "plan_goal_scale": float(z["plan_goal_scale"]),
    "action_ticks": A, "actions": n, "kinds": {k: kinds.count(k) for k in ("free", "contact", "mixed")},
    "per_action": [dict(c, kind=k) for c, k in zip(counts, kinds)],
}
(out / "corpus.json").write_text(json.dumps(meta, indent=1) + "\n")
print(json.dumps({k: meta[k] for k in ("mj_pusht_commit", "mj_pusht_dirty", "plan_sha256", "mujoco",
                                        "scene_mjb_sha256", "kinds")}))
