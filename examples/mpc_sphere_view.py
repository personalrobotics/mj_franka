"""See examples/mpc_sphere.py's decisions in the browser (docs/mpc.md, issue #38). Simulation.

    pip install "mj-franka[viewer] @ git+https://github.com/personalrobotics/mj_franka"  # ssmjviser
    python examples/mpc_sphere_view.py               # runs the demo, then serves the viewer
    python examples/mpc_sphere_view.py --run run.json   # a saved run (and its run.npz)

Everything drawn comes from the run's log and its scored traces; nothing is simulated here. The
solid arm is the executed motion. At each decision the view holds while it shows every candidate
the batch scored: a thin trail of the tool's realized path, colored and labelled by behavior (stop,
slide, touch, clear), with a marker where its contact began or where it stopped; translucent arms
for one candidate of each behavior; and the selected future drawn thick. Then the solid arm follows
the selected prefix in real time, and the candidates fan out again from where it ends.
"""

import argparse
import json
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import mpc_sphere as demo  # noqa: E402

from mj_viser import MujocoViewer  # noqa: E402  the viewer extra

COLOR = {"stop": (220, 50, 40), "slide": (235, 160, 20), "touch": (150, 130, 110),
         "clear": (40, 120, 220)}
SELECTED = (30, 170, 70)
FPS = 20  # 50 periods a frame: every prefix ends on its last period
HOLD_FIRST, HOLD = 4.0, 1.2  # s at the first decision, and at the others


class Ghost:
    """A translucent copy of the arm's visual meshes, posed from a joint configuration."""

    def __init__(self, scene, model, name, rgb, opacity=0.22):
        self.model, self.data = model, mujoco.MjData(model)
        mujoco.mj_resetDataKeyframe(model, self.data, model.key("home").id)
        link1 = model.body("link1").id
        self.bodies = [b for b in range(1, model.nbody) if self._below(b, link1)]
        self.frames = {}
        for b in self.bodies:
            frame = scene.add_frame(f"/ghosts/{name}/b{b}", show_axes=False)
            for g in np.flatnonzero(model.geom_bodyid == b):  # the collision geoms, as drawn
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
    """Where a candidate's ghost stands: its stop, its contact episode's middle, else where its tool
    passes the sphere."""
    n = c["periods"]
    if c["behavior"] == "stop":
        return n - 1
    if "contact" in c:
        return (c["contact"]["first"] + c["contact"]["last"]) // 2
    return int(np.argmin(np.linalg.norm(trace[:n, 8:10] - center[:2], axis=1)))


class Player:
    def __init__(self, log, traces, port):
        self.log, self.traces = log, traces
        self.model = demo.scene()
        # The packaged Panda has collision geometry only (group 3), which is what touches the
        # sphere; draw it, light gray.
        arm = (self.model.geom_group == 3)
        self.model.geom_rgba[arm] = (0.86, 0.87, 0.9, 1.0)
        self.data = mujoco.MjData(self.model)
        mujoco.mj_resetDataKeyframe(self.model, self.data, self.model.key("home").id)
        self.viewer = MujocoViewer(self.model, port=port, label="mj_franka: MPC around a sphere",
                                   show_visibility=False)
        self.center = np.array(log["scene"]["center"])

    def open(self):
        url = self.viewer.open()
        self.viewer.set_visible_groups(geoms={0, 3})
        self.viewer.set_hud("decision", "mj_franka: MPC around a sphere (simulation)", "top-left")
        camera = self.viewer.server.initial_camera
        camera.position = self.center + np.array([0.95, -0.05, 0.5])  # in front of the robot
        camera.look_at = self.center + np.array([-0.2, 0.0, 0.02])
        camera.fov = np.radians(45.0)
        scene = self.viewer.server.scene
        goal = np.array(self.log["scene"]["goal"])
        scene.add_icosphere("/goal", 0.015, SELECTED, position=goal)
        scene.add_label("/goal_label", "goal", position=goal - [0, 0, 0.03], anchor="top-center")
        self.ghosts = {b: Ghost(scene, self.model, b, COLOR[b]) for b in COLOR}
        return url

    def pose(self, q):
        self.data.qpos[:7] = q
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
            mark = (p[-1] if c["behavior"] == "stop" else
                    np.array(c["contact"]["point"]) if "contact" in c else None)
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

    def frames(self, fps=FPS):
        """Show the run one frame at a time: after each change, yield how long it stays (s)."""
        decisions = self.log["decisions"]
        self.pose(self.traces[0][decisions[0]["selected"], 0, 1:8])
        stride = int(round(1 / fps / demo.DT))
        for n, d in enumerate(decisions):
            count = {b: sum(c["behavior"] == b for c in d["candidates"]) for b in COLOR}
            sel = d["candidates"][d["selected"]]
            self.viewer.set_hud("decision", (
                f"decision {n}: {len(d['candidates'])} futures scored in "
                f"{d['planning_ms']:.0f} ms  |  " +
                ", ".join(f"{v} {k}" for k, v in count.items() if v) +
                f"  |  selected: {sel['behavior']}"), "top-left")
            handles = self.candidates(n)
            yield HOLD_FIRST if n == 0 else HOLD
            for i, h in handles.items():
                if i != d["selected"]:
                    h.remove()
            for g in self.ghosts.values():
                g.hide()
            executed = np.array(d["executed"]["q"])
            for k in range(stride - 1, len(executed), stride):  # the selected prefix, real time
                self.pose(executed[k])
                yield stride * demo.DT
            handles[d["selected"]].remove()
        self.viewer.set_hud("decision", "goal reached", "top-left")
        yield 2.0

    def play(self, loop):
        while True:
            for hold in self.frames():
                time.sleep(hold)
            if not loop:
                return

def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--run", type=Path, help="a log from mpc_sphere.py --out (with its .npz)")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--once", action="store_true", help="play once and exit (default: loop)")
    args = ap.parse_args()
    if args.run is None:
        args.run = Path("mpc_sphere_run.json")
        if demo.main(["--out", str(args.run)]) != 0:
            return 1
    log = json.loads(args.run.read_text())
    npz = np.load(args.run.with_suffix(".npz"))
    traces = [npz[f"arr_{i}"] for i in range(len(npz.files))]
    player = Player(log, traces, args.port)
    print("Open", player.open())
    player.play(loop=not args.once)
    return 0


if __name__ == "__main__":
    sys.exit(main())
