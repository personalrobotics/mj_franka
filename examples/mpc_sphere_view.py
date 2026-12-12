"""See examples/mpc_sphere.py's run in the browser: the arm keeps moving while it plans
(docs/mpc.md, issues #38, #52). Simulation.

    pip install "mj-franka[viewer]"                          # ssmjviser, Python 3.11+
    python examples/mpc_sphere_view.py                       # runs the demo with each robot,
                                                             # then serves them: a Robot control
                                                             # switches between the Panda and FR3
    python examples/mpc_sphere_view.py --robot fr3           # only the FR3
    python examples/mpc_sphere_view.py --run run.json        # a saved run (and its run.npz)
    python examples/mpc_sphere_view.py --run a.json --run b.json   # saved runs, one per robot
    python examples/mpc_sphere_view.py --speed 0.25          # slower than real time

Everything drawn comes from the run's log and traces; nothing is simulated here. The solid arm is
the executed motion, at the run's own 1 ms ticks. When a decision's plan is delivered, the view
shows every candidate it scored, from the predicted state at its handoff tick: a thin trail of the
tool's realized path, colored by behavior (stop, slide, touch, clear), with a marker where its
contact began or where it stopped; translucent arms for one candidate of each behavior; and the
selected future drawn thick. A black dot marks the predicted start of the plan until it switches;
a purple dot is the target the arm is following; the black trail is the executed tool path since
planning began. The next decision's futures replace them when it is delivered.
"""

import argparse
import hashlib
import json
import os
import re
import shutil
import sys
import time
import urllib.request
from pathlib import Path

import mujoco
import numpy as np

import mj_franka as mf

sys.path.insert(0, str(Path(__file__).resolve().parent))
import mpc_sphere as demo  # noqa: E402

from mj_viser import MujocoViewer  # noqa: E402  the viewer extra

# The arm's appearance: MuJoCo Menagerie's model with its visual meshes, at the commit the packaged
# model was derived from (tools/make_panda_model.py, tools/make_fr3_model.py: the same pins and
# digests), fetched once and cached. The FR3 wears the Panda source's Franka Hand, as the packaged
# FR3 does. Display only: it has the packaged model's bodies and joints, and simulates nothing.
MENAGERIE = {  # robot: (Menagerie directory, its XML, commit, digest)
    "panda": ("franka_emika_panda", "panda.xml", "feadf76d42f8a2162426f7d226a3b539556b3bf5",
              "750a61ea427dc31948e54af2e28b0ba752713e5bb21d9f0041e99518b8ff8c3d"),
    "fr3": ("franka_fr3", "fr3.xml", "526cc497b73413ecd990200b926be9357c6e6b26",
            "84a92f27e8b849bcb93950131948c58872a86ed4a89e83b43e4e62b83be0e5ea"),
}
CACHE = Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache")) / "mj_franka"

COLOR = {"stop": (220, 50, 40), "slide": (235, 160, 20), "touch": (150, 130, 110),
         "clear": (40, 120, 220)}
SELECTED = (30, 170, 70)
TARGET, PREDICTED, TRAIL = (120, 60, 200), (20, 20, 20), (20, 20, 20)
FPS = 20
APPROACH = 3500  # ticks: the reach to the start and the hold, before the first handoff


def _sha256(data):
    return hashlib.sha256(data).hexdigest()


def _digest(d, xml):
    names = set(re.findall(r'file="([^"]+)"', (d / xml).read_text()))
    files = [xml, "LICENSE", *sorted(f"assets/{n}" for n in names)]
    return _sha256("".join(f"{f} {_sha256((d / f).read_bytes())}\n" for f in files).encode())


def menagerie(robot):
    """The pinned Menagerie model, from the cache or fetched (about 33 MB each) and
    digest-checked. Returns its directory and XML file name."""
    folder, xml, commit, pin = MENAGERIE[robot]
    cache = CACHE / f"menagerie-{robot}-{commit[:7]}"
    if (cache / xml).exists() and _digest(cache, xml) == pin:
        return cache, xml
    part = cache.with_name(cache.name + ".part")
    shutil.rmtree(part, ignore_errors=True)
    raw = f"https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/{commit}/{folder}"

    def get(rel):
        with urllib.request.urlopen(f"{raw}/{rel}", timeout=120) as response:
            data = response.read()
        (part / rel).parent.mkdir(parents=True, exist_ok=True)
        (part / rel).write_bytes(data)
        return data

    print(f"fetching the {robot} visual meshes (Menagerie {commit[:7]}) into {cache}")
    names = sorted(set(re.findall(r'file="([^"]+)"', get(xml).decode())))
    for rel in ["LICENSE", *(f"assets/{n}" for n in names)]:
        get(rel)
    if _digest(part, xml) != pin:
        raise RuntimeError(f"Menagerie {robot} digest {_digest(part, xml)} does not match the pin")
    shutil.rmtree(cache, ignore_errors=True)
    part.replace(cache)
    return cache, xml


def _menagerie_spec(robot, physics):
    d, xml = menagerie(robot)
    spec = mujoco.MjSpec.from_file(str(d / xml))
    if robot == "panda":
        return spec
    # The FR3 as tools/make_fr3_model.py composes it: the Panda's names, and the Panda source's
    # Franka Hand (with its visual meshes) on link7, in the hand body's own frame.
    for element in (*spec.actuators, *spec.keys):  # display only: nothing drives it
        spec.delete(element)
    for element in (*spec.bodies, *spec.joints, *spec.geoms, *spec.sites):
        if element.name.startswith("fr3_"):
            element.name = element.name[len("fr3_"):]
    for exclude in spec.excludes:
        exclude.bodyname1 = exclude.bodyname1.removeprefix("fr3_")
        exclude.bodyname2 = exclude.bodyname2.removeprefix("fr3_")
    link7 = spec.body("link7")
    spec.delete(spec.site("attachment_site"))
    source = _menagerie_spec("panda", physics)
    for element in (*source.actuators, *source.tendons, *source.equalities, *source.keys):
        source.delete(element)
    hand = source.body("hand")
    link7.add_frame().attach_body(hand, "hand:", "")  # prefixed: both files have "black"
    for element in (*spec.bodies, *spec.joints, *spec.geoms, *spec.sites):
        if element.name.startswith("hand:"):  # the packaged names; materials keep the prefix
            element.name = element.name[len("hand:"):]
    spec.add_key(name="home", qpos=physics.key("home").qpos)
    return spec


def _scene_spec(physics, robot, visual):
    """The robot for display with the demo's sphere (and, for Menagerie's model, a floor)."""
    if not visual:  # the packaged model: collision geometry (group 3) and its own floor
        spec = mujoco.MjSpec.from_file(str(mf.models.path(robot)))
    else:
        spec = _menagerie_spec(robot, physics)
        floor = physics.geom("floor")
        spec.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=floor.size,
                                pos=floor.pos, rgba=[0.82, 0.82, 0.84, 1], contype=0,
                                conaffinity=0)
    sphere = physics.geom("sphere")
    spec.worldbody.add_geom(name="sphere", type=mujoco.mjtGeom.mjGEOM_SPHERE,
                            size=sphere.size, pos=sphere.pos, rgba=sphere.rgba,
                            contype=0, conaffinity=0)
    return spec


def _check_joints(model, physics, prefix=""):
    names = [physics.joint(j).name for j in range(physics.njnt)]
    shown = [model.joint(prefix + n).qposadr[0] for n in names]  # raises if one is missing
    if shown != list(range(shown[0], shown[0] + physics.nq)):
        raise RuntimeError(f"the display model's joints {names} are not the packaged model's")
    return shown[0]


def visual_scene(physics, robot="panda"):
    """Menagerie's arm with the demo's sphere and floor, for display. Its joints must be the
    packaged model's (physics), so the traces pose it."""
    model = _scene_spec(physics, robot, True).compile()
    if _check_joints(model, physics) != 0 or model.nq != physics.nq:
        raise RuntimeError("the display model has joints the packaged model does not")
    return model


GROUPS = {"panda": (2, 3), "fr3": (4, 5)}  # each robot's (visual, collision) geom groups


def display_scene(robots, visual=True):
    """One model holding every robot in robots, for one viewer: the first as visual_scene builds
    it, each other attached at the origin under the prefix "<robot>/", with its geoms moved to its
    own groups (GROUPS) so that the viewer shows one robot at a time. Returns the model and, per
    robot, its first qpos index and its geom group."""
    physics = {r: mf.sphere_scene(robot=r) for r in robots}
    spec = _scene_spec(physics[robots[0]], robots[0], visual)
    for key in list(spec.keys):
        spec.delete(key)
    for r in robots[1:]:
        child = _scene_spec(physics[r], r, visual)
        for element in (*child.keys, *child.actuators, *child.tendons, *child.equalities,
                        *child.excludes, *child.pairs):  # display only: nothing drives it
            child.delete(element)
        spec.worldbody.add_frame().attach_body(child.worldbody.first_body(), f"{r}/", "")
    model = spec.compile()
    shown = 2 if visual else 3
    owner = {}  # body -> robot
    for b in range(1, model.nbody):
        name = model.body(b).name
        owner[b] = next((r for r in robots[1:] if name.startswith(f"{r}/")), robots[0])
    for g in range(model.ngeom):
        b = model.geom_bodyid[g]
        if b and model.geom_group[g] in (2, 3):
            model.geom_group[g] = GROUPS[owner[b]][model.geom_group[g] - 2]
    if not visual:  # the packaged collision geometry, light gray
        for r in robots:
            model.geom_rgba[model.geom_group == GROUPS[r][1]] = (0.86, 0.87, 0.9, 1.0)
    robot_view = {}
    for i, r in enumerate(robots):
        adr = _check_joints(model, physics[r], "" if i == 0 else f"{r}/")
        robot_view[r] = (adr, GROUPS[r][shown - 2])
    return model, robot_view, physics


class Ghost:
    """A translucent copy of the arm's meshes in one geom group, posed from joint positions."""

    def __init__(self, scene, model, name, rgb, group, opacity=0.22):
        self.model, self.data = model, mujoco.MjData(model)
        mujoco.mj_resetDataKeyframe(model, self.data, model.key("home").id)
        link1 = model.body("link1").id
        self.bodies = [b for b in range(1, model.nbody) if self._below(b, link1)]
        self.frames = {}
        for b in self.bodies:
            frame = scene.add_frame(f"/ghosts/{name}/b{b}", show_axes=False)
            for g in np.flatnonzero((model.geom_bodyid == b) & (model.geom_group == group)):
                path, pose = f"/ghosts/{name}/b{b}/g{g}", dict(position=model.geom_pos[g],
                                                                wxyz=model.geom_quat[g])
                if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
                    mesh = model.geom_dataid[g]
                    v0, nv = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
                    f0, nf = model.mesh_faceadr[mesh], model.mesh_facenum[mesh]
                    scene.add_mesh_simple(path, model.mesh_vert[v0:v0 + nv],
                                          model.mesh_face[f0:f0 + nf], color=rgb,
                                          opacity=opacity, side="double", cast_shadow=False,
                                          receive_shadow=False, **pose)
                elif model.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX:
                    scene.add_box(path, color=rgb, dimensions=2 * model.geom_size[g],
                                  opacity=opacity, cast_shadow=False, receive_shadow=False,
                                  **pose)
            self.frames[b] = frame
        self.hide()

    def _below(self, b, root):
        while b > 0 and b != root:
            b = self.model.body_parentid[b]
        return b == root

    def show(self, q):
        self.data.qpos[:7] = q
        mujoco.mj_kinematics(self.model, self.data)
        for b, frame in self.frames.items():
            frame.position, frame.wxyz = self.data.xpos[b], self.data.xquat[b]
            frame.visible = True

    def hide(self):
        for frame in self.frames.values():
            frame.visible = False


def representatives(decision):
    """One candidate per behavior: the selected one for its own, else the best-scoring (stops:
    the most direct)."""
    out = {}
    for c in sorted(decision["candidates"],
                    key=lambda c: (abs(c["offset"]) if c["behavior"] == "stop" else 0.0,
                                   c["score"])):
        out.setdefault(c["behavior"], c["id"])
    sel = decision["selected"]
    if sel is not None:
        out[decision["candidates"][sel]["behavior"]] = sel
    return out


def ghost_period(c, trace, center):
    """Where a candidate's ghost stands: its stop, its contact's middle, else where its tool passes
    the sphere."""
    n = c["periods"]
    touching = np.flatnonzero(trace[:n, 11] == 1.0)
    if c["behavior"] == "stop":
        return n - 1
    if len(touching):
        return int(touching[0] + touching[-1]) // 2
    return int(np.argmin(np.linalg.norm(trace[:n, 8:10] - center[:2], axis=1)))


def shown_at(d):
    """The tick a decision's futures appear: its delivery (on the wall clock, its handoff)."""
    return d["delivered"] if d["delivered"] > d["snapshot"] else d["handoff"]


NAMES = {"panda": "Panda", "fr3": "FR3"}


class Player:
    """Plays saved runs ({robot: (log, arrays)}) in one viewer. With more than one, a Robot
    control switches between them; the new robot's run starts from its beginning."""

    def __init__(self, runs, port, visual=True, speed=1.0):
        self.runs, self.speed = runs, speed
        self.robots = list(runs)
        scenes = {json.dumps(log["scene"]) for log, _ in runs.values()}
        if len(scenes) != 1:
            raise ValueError("the runs are of different scenes")
        try:
            self.model, self.view, physics = display_scene(self.robots, visual)
            self.visual = visual
        except (OSError, RuntimeError) as e:  # offline, or a changed download
            if not visual:
                raise
            print(f"drawing the collision geometry instead of the visual model: {e}")
            self.model, self.view, physics = display_scene(self.robots, False)
            self.visual = False
        group = 2 if self.visual else 3
        self.ghost_models = {r: visual_scene(physics[r], r) if self.visual else physics[r]
                             for r in self.robots}
        self.ghost_group = group
        self.data = mujoco.MjData(self.model)
        for r, (adr, _) in self.view.items():  # each robot at its packaged home
            self.data.qpos[adr:adr + physics[r].nq] = physics[r].key("home").qpos
        mujoco.mj_forward(self.model, self.data)
        self.viewer = MujocoViewer(self.model, port=port, label="mj_franka: MPC around a sphere",
                                   show_visibility=False)
        self.requested = self.robots[0]
        self._select(self.robots[0])

    def _select(self, robot):
        self.robot = robot
        self.log, run = self.runs[robot]
        self.ticks, self.generation = run["ticks"], run["generation"]
        self.flags, self.target, self.traces = run["flags"], run["target"], run["traces"]
        self.center = np.array(self.log["scene"]["center"])

    def _show(self, robot):
        for ghosts in getattr(self, "ghost_sets", {}).values():
            for g in ghosts.values():
                g.hide()
        self.viewer.set_visible_groups(geoms={0, self.view[robot][1]})
        self.ghosts = self.ghost_sets[robot]

    def open(self):
        url = self.viewer.open()
        self.viewer.set_hud("decision", "mj_franka: MPC around a sphere (simulation)", "top-left")
        camera = self.viewer.server.initial_camera
        camera.position = self.center + np.array([0.95, -0.05, 0.5])  # in front of the robot
        camera.look_at = self.center + np.array([-0.2, 0.0, 0.02])
        camera.fov = np.radians(45.0)
        scene = self.viewer.server.scene
        goal = np.array(self.log["scene"]["goal"])
        scene.add_icosphere("/goal", 0.015, SELECTED, position=goal)
        scene.add_label("/goal_label", "goal", position=goal - [0, 0, 0.03], anchor="top-center")
        self.ghost_sets = {r: {b: Ghost(scene, self.ghost_models[r], f"{r}/{b}", COLOR[b],
                                        self.ghost_group) for b in COLOR}
                           for r in self.robots}
        self.marker = scene.add_icosphere("/target", 0.011, TARGET, position=(0, 0, 0))
        self.predicted = scene.add_icosphere("/predicted", 0.012, PREDICTED, position=(0, 0, 0),
                                             visible=False)
        if len(self.robots) > 1:
            choice = self.viewer.server.gui.add_dropdown(
                "Robot", options=tuple(NAMES[r] for r in self.robots),
                initial_value=NAMES[self.robot])

            @choice.on_update
            def _(_event):
                self.requested = next(r for r in self.robots if NAMES[r] == choice.value)
        self._show(self.robot)
        return url

    def pose(self, q):
        adr = self.view[self.robot][0]
        self.data.qpos[adr:adr + 7] = q
        self.viewer.update(self.data)

    def candidates(self, n):
        """Draw decision n's scored futures; returns each one's trail (its marker and label are
        the trail's children, removed with it)."""
        scene, d, trace = self.viewer.server.scene, self.log["decisions"][n], self.traces[n]
        handles, reps = {}, representatives(d)
        for c in d["candidates"]:
            p = trace[c["id"], :c["periods"], 8:11][::20]
            if len(p) < 2:
                continue
            chosen = c["id"] == d["selected"]
            color = SELECTED if chosen else COLOR[c["behavior"]]
            segments = np.stack([p[:-1], p[1:]], axis=1)
            handles[c["id"]] = scene.add_line_segments(
                f"/futures/{c['id']}", segments, color, thickness=0.009 if chosen else 0.003)
            touching = np.flatnonzero(trace[c["id"], :c["periods"], 11] == 1.0)
            mark = (p[-1] if c["behavior"] == "stop" else
                    trace[c["id"], touching[0], 8:11] if len(touching) else None)
            if mark is not None:
                scene.add_icosphere(f"/futures/{c['id']}/mark", 0.008, COLOR[c["behavior"]],
                                    position=mark)
            if c["id"] in reps.values() or chosen:
                text = c["behavior"] + (" (selected)" if chosen else "")
                scene.add_label(f"/futures/{c['id']}/label", text, position=p[-1] + [0, 0, 0.02])
        for behavior, i in reps.items():
            c = d["candidates"][i]
            self.ghosts[behavior].show(trace[i, ghost_period(c, trace[i], self.center), 1:8])
        return handles

    def clear(self, handles):
        for h in handles.values():
            h.remove()
        for g in self.ghosts.values():
            g.hide()

    def frames(self, fps=FPS):
        """Show the run one frame at a time: after each change, yield how long it stays (s)."""
        stride = max(1, int(round(1000 / fps * self.speed)))
        decisions = self.log["decisions"]
        scene = self.viewer.server.scene
        handles, trail, trail_handle = {}, [], None
        status, plan, next_n = "approach to the start (1.5 s reach, 2 s hold)", "", 0
        for k in range(0, len(self.ticks), stride):
            if self.requested != self.robot:  # the Robot control changed: stop here
                break
            window = range(k, min(k + stride, len(self.ticks)))
            while next_n < len(decisions) and shown_at(decisions[next_n]) <= window[-1]:
                d = decisions[next_n]
                self.clear(handles)
                handles = self.candidates(next_n) if d["selected"] is not None else {}
                tail = {"switched": f"switches at {d['handoff']}",
                        "late": f"LATE for {d['handoff']}: refused",
                        "invalid": f"INVALID at {d['handoff']}: not the predicted state",
                        "no_winner": "every candidate rejected",
                        "pending": "still pending at the end"}[d["outcome"]]
                status = (f"decision {d['decision']}: snapshot {d['snapshot']}, "
                          f"delivered {shown_at(d)}  |  {tail}")
                if d["selected"] is not None and d["outcome"] == "switched":
                    self.predicted.position = self.traces[next_n][d["selected"], 0, 8:11]
                    self.predicted.visible = True
                next_n += 1
            for t in window:
                if self.flags[t] & mf.MPC_SWITCH:
                    self.predicted.visible = False
                    plan = f"executing plan {int(self.generation[t])} (from {t})"
            last = window[-1]
            held = ("  |  targets ran out: holding the last"
                    if self.flags[last] & mf.MPC_EXHAUSTED else "")
            line = "  |  ".join(x for x in (f"{NAMES[self.robot]}: tick {last} ({self.speed:g}x)",
                                            status, plan + held) if x)
            self.viewer.set_hud("decision", line, "top-left")
            self.marker.position = self.target[last]
            if last >= APPROACH:  # the executed path once planning starts, not the approach
                trail.append(self.ticks[last, 8:11].copy())
            if len(trail) >= 2:
                if trail_handle is not None:
                    trail_handle.remove()
                p = np.array(trail)
                trail_handle = scene.add_line_segments("/executed", np.stack([p[:-1], p[1:]], 1),
                                                       TRAIL, thickness=0.004)
            self.pose(self.ticks[last, 1:8])
            yield len(window) / 1000 / self.speed
        self.clear(handles)
        if trail_handle is not None:
            trail_handle.remove()
        self.predicted.visible = False
        if self.requested != self.robot:
            return
        self.viewer.set_hud("decision", f"{NAMES[self.robot]}: {self.log['status']} the goal at "
                            f"tick {len(self.ticks)}", "top-left")
        yield 2.0

    def play(self, loop):
        while True:
            for hold in self.frames():
                time.sleep(hold)
            if self.requested != self.robot:
                self._select(self.requested)
                self._show(self.robot)
                continue
            if not loop:
                return


def load(path):
    """A run written by mpc_sphere.py --out: its log and its arrays (.npz beside it)."""
    log = json.loads(path.read_text())
    with np.load(path.with_suffix(".npz")) as z:
        run = {k: z[k] for k in z.files}
    return log, run


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--run", type=Path, action="append",
                    help="a log from mpc_sphere.py --out (with its .npz); repeat for one per robot")
    ap.add_argument("--robot", choices=mf.models.ROBOTS, action="append",
                    help="without --run: run the demo for this robot (repeatable; default: all)")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--speed", type=float, default=1.0, help="playback speed (1: real time)")
    ap.add_argument("--once", action="store_true", help="play once and exit (default: loop)")
    ap.add_argument("--collision", action="store_true",
                    help="draw the packaged collision geometry, not Menagerie's visual model")
    args = ap.parse_args()
    if args.run is None:
        args.run = []
        for robot in args.robot or mf.models.ROBOTS:
            path = Path(f"mpc_sphere_run_{robot}.json")
            print(f"running the demo with the {NAMES[robot]}")
            if demo.main(["--robot", robot, "--out", str(path)]) != 0:
                return 1
            args.run.append(path)
    runs = {}
    for path in args.run:
        log, run = load(path)
        runs[log.get("robot", "panda")] = (log, run)  # runs saved before --robot: the Panda's
    player = Player(runs, args.port, visual=not args.collision, speed=args.speed)
    print("Open", player.open())
    player.play(loop=not args.once)
    return 0


if __name__ == "__main__":
    sys.exit(main())
