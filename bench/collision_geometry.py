"""Collision geometry from Franka's description, qualified per link (#114,
docs/design/collision_geometry.md, which defines every quantity and tolerance used here).

    python bench/collision_geometry.py poses --out DIR
    python bench/collision_geometry.py links --robot R --out DIR [--only NAME ...]
    python bench/collision_geometry.py probes --robot R --links DIR --out DIR
    python bench/collision_geometry.py grasp --out J
    python bench/collision_geometry.py survey --robot R --variant V --poses P --out J [--hand 0|1]

poses writes the frozen pose sets (S0-S4) of both arms as .npy, with their SHA-256 in
poses.json. S3 needs reference distances, so it is computed here too, from the reference only.

links writes, for each mesh of the arm (link0-7, and the hand), the single hull's and every
CoACD candidate's pieces (STL, in the link frame) and their link-level metrics: excess and
missing material against Franka's collision triangles, sampled and certified, and the upstream
discrepancy against Franka's visual mesh.

The study's own dependencies (CoACD, trimesh, FCL, pycollada, scipy, networkx, rtree) are not
mj_franka's: bench/collision_geometry-requirements.txt pins them.
"""

import argparse
import functools
import hashlib
import io
import json
import os
import sys
import tarfile
import time
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import make_panda_model as panda_tool  # noqa: E402  (the pin and its digest)

TAR = ROOT / ".cache" / f"franka_description-{panda_tool.FRANKA_DESCRIPTION}.tar.gz"
PACKAGED = ROOT / "python" / "mj_franka" / "models"
FRANKA = {"panda": "fer", "fr3": "fr3"}
LINKS = [f"link{i}" for i in range(8)]
EDGE = 0.001                # subdivision edge, m
COVER = EDGE / np.sqrt(3)   # every surface point is within this of a sample
TOL_EXCESS, TOL_MISSING, EPS = 0.005, 0.002, 0.001
KS = (2, 3, 4, 6, 8, 12)
THRESHOLDS = (0.2, 0.1, 0.05)


def log(*a):
    print(time.strftime("%H:%M:%S"), *a, flush=True)


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


# ---------------------------------------------------------------- reference geometry


@functools.cache
def members():
    if not TAR.exists() or sha256(TAR) != panda_tool.FRANKA_DESCRIPTION_SHA256:
        panda_tool.srdf_pairs()  # fetches and checks the pinned tarball
    with tarfile.open(TAR) as t:
        return {m.name.split("/", 1)[1]: t.extractfile(m).read()
                for m in t.getmembers() if m.isfile() and m.name.split("/", 1)[1].startswith("meshes/")}


def load(rel, kind):
    import trimesh
    return trimesh.load(io.BytesIO(members()[rel]), file_type=kind, force="mesh", process=True)


def finger_boxes():
    """Franka's finger collision boxes (franka_hand.xacro), left finger frame: (centre, R, half sizes)."""
    def rx(a):
        c, s = np.cos(a), np.sin(a)
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    return [((0, 18.5e-3, 11e-3), np.eye(3), (11e-3, 7.5e-3, 10e-3)),          # screw mount
            ((0, 6.8e-3, 2.2e-3), np.eye(3), (11e-3, 4.4e-3, 1.9e-3)),          # carriage sledge
            ((0, 15.9e-3, 28.35e-3), rx(np.pi / 6), (8.75e-3, 3.5e-3, 11.75e-3)),  # diagonal finger
            ((0, 7.58e-3, 45.25e-3), np.eye(3), (8.75e-3, 7.6e-3, 9.25e-3))]    # rubber tip


def reference(robot, name):
    """Franka's collision triangles for a link or the hand, in the body frame."""
    if name == "hand":
        return load("meshes/robot_ee/franka_hand_white/collision/hand.stl", "stl")
    return load(f"meshes/robots/{FRANKA[robot]}/collision/{name}.stl", "stl")


def visual(robot, name):
    if name == "hand":
        return load("meshes/robot_ee/franka_hand_white/visual/hand.dae", "dae")
    if name == "finger":
        return load("meshes/robot_ee/franka_hand_white/visual/finger.dae", "dae")
    return load(f"meshes/robots/{FRANKA[robot]}/visual/{name}.dae", "dae")


# ---------------------------------------------------------------- measurement primitives


def samples(mesh):
    """Vertices of the mesh subdivided until every edge is at most EDGE."""
    import trimesh
    v, _ = trimesh.remesh.subdivide_to_size(mesh.vertices, mesh.faces, max_edge=EDGE)
    return np.unique(v, axis=0)


def winding(mesh, pts, chunk=4096):
    """Generalized winding number of mesh at pts (Van Oosterom and Strackee's solid angle)."""
    tri = mesh.vertices[mesh.faces]
    out = np.empty(len(pts))
    for s in range(0, len(pts), chunk):
        p = pts[s:s + chunk, None, None, :]
        a, b, c = (tri[None, :, k, :] - p[:, :, 0, :] for k in range(3))
        la, lb, lc = (np.linalg.norm(x, axis=-1) for x in (a, b, c))
        det = np.einsum("ijk,ijk->ij", a, np.cross(b, c))
        div = (la * lb * lc + np.einsum("ijk,ijk->ij", a, b) * lc
               + np.einsum("ijk,ijk->ij", a, c) * lb + np.einsum("ijk,ijk->ij", b, c) * la)
        out[s:s + chunk] = (2 * np.arctan2(det, div)).sum(1) / (4 * np.pi)
    return out


def inside_mesh(mesh, pts):
    lo, hi = mesh.bounds
    box = np.all((pts >= lo - 1e-9) & (pts <= hi + 1e-9), axis=1)
    out = np.zeros(len(pts), bool)
    if box.any():
        out[box] = winding(mesh, pts[box]) >= 0.5
    return out


def hull(points):
    import trimesh
    return trimesh.convex.convex_hull(np.asarray(points))


def inside_pieces(hulls, pts, tol=1e-9):
    out = np.zeros(len(pts), bool)
    for h in hulls:
        eq = h.face_normals, -np.einsum("ij,ij->i", h.face_normals, h.vertices[h.faces[:, 0]])
        out |= np.all(pts @ eq[0].T + eq[1] <= tol, axis=1)
    return out


def surface_distance(mesh, pts, chunk=2000):
    """Exact distance from pts to the mesh's triangles, in chunks (trimesh bounds its memory)."""
    import trimesh
    out = np.zeros(len(pts))
    s = 0
    while s < len(pts):
        try:
            _, out[s:s + chunk], _ = trimesh.proximity.closest_point(mesh, pts[s:s + chunk])
            s += chunk
        except MemoryError:
            if chunk == 1:
                raise
            chunk = max(1, chunk // 4)
    return out


def compare(ref, hulls):
    """Excess and missing material of the pieces' union against ref, sampled (m)."""
    import trimesh
    hs = np.vstack([samples(h) for h in hulls])
    out_ref = ~inside_mesh(ref, hs)
    excess = surface_distance(ref, hs[out_ref])
    rs = samples(ref)
    out_h = ~inside_pieces(hulls, rs, tol=1e-7)
    union = trimesh.util.concatenate(hulls)
    missing = surface_distance(union, rs[out_h]) if out_h.any() else np.zeros(0)
    return {"excess_sampled_mm": round(float(excess.max(initial=0)) * 1e3, 2),
            "excess_certified_mm": round((float(excess.max(initial=0)) + float(COVER)) * 1e3, 2),
            "missing_sampled_mm": round(float(missing.max(initial=0)) * 1e3, 2),
            "missing_certified_mm": round((float(missing.max(initial=0)) + float(COVER)) * 1e3, 2)
            if out_h.any() else 0.0,
            "samples": [int(len(hs)), int(len(rs))]}


def upstream(ref, vis):
    """R against V: the collision surface's distance from the visual surface; V against R: the
    visual surface outside the collision mesh (both sampled, m)."""
    rs = samples(ref)
    r_to_v = surface_distance(vis, rs)
    vs = vis.vertices if len(vis.vertices) > 200000 else samples(vis)
    vout = ~inside_mesh(ref, vs)
    v_to_r = surface_distance(ref, vs[vout])
    return {"collision_to_visual_max_mm": round(float(r_to_v.max()) * 1e3, 2),
            "collision_to_visual_p95_mm": round(float(np.percentile(r_to_v, 95)) * 1e3, 2),
            "visual_outside_collision_max_mm": round(float(v_to_r.max(initial=0)) * 1e3, 2)}


def mujoco_hull_check(pieces):
    """Each piece's Qhull vertex count equals MuJoCo's compiled hull's."""
    spec = mujoco.MjSpec()
    for i, p in enumerate(pieces):
        spec.add_mesh(name=f"p{i}", uservert=p.vertices.ravel().tolist(),
                      userface=p.faces.ravel().tolist())
        spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH, meshname=f"p{i}")
    m = spec.compile()
    ok = True
    for i, p in enumerate(pieces):
        g = m.mesh_graph[m.mesh_graphadr[i]:]
        ok &= int(g[0]) == len(hull(p.vertices).vertices)
    return bool(ok)


# ---------------------------------------------------------------- per-link candidates


def candidates(ref, extra=None):
    """The protocol's candidates, or (extra) only the extended sweep's: labels kN (threshold
    0.02, at most N pieces) and tT (threshold T, uncapped)."""
    import coacd
    coacd.set_log_level("error")
    cm = coacd.Mesh(ref.vertices, ref.faces)
    if extra:
        for label in extra:
            if label.startswith("k"):
                parts = coacd.run_coacd(cm, threshold=0.02, max_convex_hull=int(label[1:]), seed=0)
            else:
                parts = coacd.run_coacd(cm, threshold=float(label[1:]), seed=0)
            yield label, [hull(v) for v, _ in parts]
        return
    yield "hull", [hull(ref.vertices)]
    for k in KS:
        parts = coacd.run_coacd(cm, threshold=0.02, max_convex_hull=k, seed=0)
        yield f"k{k}", [hull(v) for v, _ in parts]
    for t in THRESHOLDS:
        parts = coacd.run_coacd(cm, threshold=t, seed=0)
        yield f"t{t}", [hull(v) for v, _ in parts]


def links(args):
    import trimesh
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    names = args.only or LINKS + ["hand"]
    res = {}
    path = out / f"links-{args.robot}{'-' + '-'.join(args.only) if args.only else ''}{'-extra' if args.extra else ''}.json"
    if path.exists():
        res = json.loads(path.read_text())
    for name in names:
        ref = reference(args.robot, name)
        rec = {"reference": {"tris": len(ref.faces), "watertight": bool(ref.is_watertight)},
               "upstream": upstream(ref, visual(args.robot, name)), "candidates": {}}
        log(args.robot, name, "upstream", rec["upstream"])
        for label, pieces in candidates(ref, args.extra):
            d = out / args.robot / name / label
            d.mkdir(parents=True, exist_ok=True)
            for i, p in enumerate(pieces):
                p.export(d / f"{i}.stl")
            m = compare(ref, pieces)
            m.update(pieces=len(pieces), hull_vertices=[len(p.vertices) for p in pieces],
                     mujoco_hull_check=mujoco_hull_check(pieces))
            m["pass"] = bool(m["excess_certified_mm"] <= TOL_EXCESS * 1e3
                             and m["missing_certified_mm"] <= TOL_MISSING * 1e3)
            rec["candidates"][label] = m
            log(args.robot, name, label, m)
        res[name] = rec
        tmp = path.with_suffix(".tmp")
        tmp.write_text(json.dumps(res, indent=1))
        tmp.replace(path)
    del trimesh


# ---------------------------------------------------------------- bodies and poses


BODIES = LINKS + ["hand", "left_finger", "right_finger"]


def box_mesh(centre, rot, half):
    import trimesh
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = rot, centre
    return trimesh.creation.box(extents=2 * np.asarray(half), transform=t)


@functools.cache
def finger_reference():
    import trimesh
    return trimesh.util.concatenate([box_mesh(*b) for b in finger_boxes()])


def body_reference(robot, body):
    return finger_reference() if body.endswith("finger") else reference(robot, body)


def body_visual(robot, body):
    return visual(robot, "finger" if body.endswith("finger") else body)


@functools.cache
def packaged(robot, hand=True, vis=False):
    return mujoco.MjModel.from_xml_path(
        str(PACKAGED / robot / f"{robot}{'' if hand else '_flange'}{'_visual' if vis else ''}.xml"))


def eligible(m):
    """Robot body pairs MuJoCo may collide: not parent and child; (excluded pairs) apart."""
    names = [b for b in BODIES if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, b) >= 0]
    ex = {int(x) for x in m.exclude_signature}
    ok, excluded = [], []
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            ia, ib = m.body(a).id, m.body(b).id
            if m.body_parentid[ia] == ib or m.body_parentid[ib] == ia:
                continue
            if (min(ia, ib) << 16) + max(ia, ib) in ex:
                excluded.append((a, b))
            else:
                ok.append((a, b))
    return ok, excluded


def pose_sets(robot):
    m = packaged(robot)
    lo, hi = m.jnt_range[:7, 0], m.jnt_range[:7, 1]
    home = m.key("home").qpos
    out = {}
    rng = np.random.default_rng(0)
    out["S0"] = np.array([np.r_[rng.uniform(lo, hi), home[7]] for _ in range(4000)])
    g6, g7 = np.linspace(lo[5], hi[5], 61), np.linspace(lo[6], hi[6], 121)
    out["grid"] = np.array([np.r_[home[:5], a, b, home[7]] for a in g6 for b in g7])
    rng = np.random.default_rng(114001)
    out["S1"] = np.array([np.r_[rng.uniform(lo, hi), rng.uniform(0, 0.04)] for _ in range(20000)])
    rng = np.random.default_rng(114002)
    s2 = []
    for _ in range(5000):
        q = rng.uniform(lo, hi)
        q[3] = rng.uniform(lo[3], lo[3] + 0.3)
        s2.append(np.r_[q, rng.uniform(0, 0.04)])
    out["S2"] = np.array(s2)
    rng = np.random.default_rng(114003)
    out["S3pool"] = np.array([np.r_[rng.uniform(lo, hi), rng.uniform(0, 0.04)] for _ in range(20000)])
    out["S4"] = np.array([np.r_[home[:7], w] for w in (0.0, 0.01, 0.02, 0.03, 0.04)])
    return out


# ---------------------------------------------------------------- reference distances


class Scene:
    """Per process: the reference, visual and MuJoCo shapes of one robot, placed per pose."""

    def __init__(self, robot, model=None, hand=True, visuals=True):
        import fcl
        self.fcl = fcl
        self.robot, self.hand = robot, hand
        self.m = model if model is not None else packaged(robot, hand)
        self.d = mujoco.MjData(self.m)
        self.mv = packaged(robot, hand, vis=True)  # Menagerie visual geoms (group 2)
        self.dv = mujoco.MjData(self.mv)
        self.bodies = [b for b in BODIES if mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, b) >= 0]
        self.pairs, self.excluded = eligible(self.m)
        self.ref = {b: body_reference(robot, b) for b in self.bodies}
        self.refs = {b: samples(self.ref[b]) for b in self.bodies}
        self.ref_bvh = {b: self.bvh(self.ref[b]) for b in self.bodies}
        self.vis = {}
        if visuals:
            self.vis = {b: self.bvh(body_visual(robot, b)) for b in self.bodies}
            self.mvis = {b: [self.bvh_geom(self.mv, g) for g in range(self.mv.ngeom)
                             if self.mv.geom_bodyid[g] == self.mv.body(b).id and self.mv.geom_group[g] == 2
                             and self.mv.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH] for b in self.bodies}
        self.geoms = {b: [g for g in range(self.m.ngeom) if self.m.geom_bodyid[g] == self.m.body(b).id
                          and (self.m.geom_contype[g] or self.m.geom_conaffinity[g])] for b in self.bodies}

    def bvh(self, mesh):
        b = self.fcl.BVHModel()
        b.beginModel(len(mesh.vertices), len(mesh.faces))
        b.addSubModel(np.asarray(mesh.vertices, float), np.asarray(mesh.faces, np.int32))
        b.endModel()
        return b

    def bvh_geom(self, m, g):
        k = m.geom_dataid[g]
        v = m.mesh_vert[m.mesh_vertadr[k]:m.mesh_vertadr[k] + m.mesh_vertnum[k]].astype(float)
        f = m.mesh_face[m.mesh_faceadr[k]:m.mesh_faceadr[k] + m.mesh_facenum[k]].astype(np.int32)
        b = self.fcl.BVHModel()
        b.beginModel(len(v), len(f))
        b.addSubModel(v, f)
        b.endModel()
        return g, b

    def set(self, q):
        for m, d in ((self.m, self.d), (self.mv, self.dv)):
            d.qpos[:] = m.key("home").qpos
            d.qpos[:7] = q[:7]
            if m.nq > 7:
                d.qpos[7:9] = q[7]
            mujoco.mj_kinematics(m, d)

    def pose(self, b, d=None, m=None):
        m, d = (m or self.m), (d if d is not None else self.d)
        i = m.body(b).id
        return d.xmat[i].reshape(3, 3).copy(), d.xpos[i].copy()

    def obj(self, geom, R, p):
        return self.fcl.CollisionObject(geom, self.fcl.Transform(R, p))

    def d_ref(self, a, b):
        """Reference signed distance (m): FCL distance apart; minus the deeper one-sided
        penetration of the 1 mm samples when the triangles overlap."""
        Ra, pa = self.pose(a)
        Rb, pb = self.pose(b)
        oa, ob = self.obj(self.ref_bvh[a], Ra, pa), self.obj(self.ref_bvh[b], Rb, pb)
        if not self.fcl.collide(oa, ob, self.fcl.CollisionRequest(), self.fcl.CollisionResult()):
            return float(self.fcl.distance(oa, ob, self.fcl.DistanceRequest(), self.fcl.DistanceResult()))
        depth = 0.0
        for (x, Rx, px), (y, Ry, py) in (((a, Ra, pa), (b, Rb, pb)), ((b, Rb, pb), (a, Ra, pa))):
            pts = (self.refs[x] @ Rx.T + px - py) @ Ry      # x's samples in y's frame
            inside = inside_mesh(self.ref[y], pts)
            if inside.any():
                depth = max(depth, float(surface_distance(self.ref[y], pts[inside]).max()))
        return -depth

    def d_mujoco(self, a, b):
        ft = np.zeros(6)
        return min(mujoco.mj_geomDistance(self.m, self.d, x, y, 0.05, ft)
                   for x in self.geoms[a] for y in self.geoms[b])

    def d_visual(self, a, b, menagerie):
        objs = []
        for body in (a, b):
            if menagerie:
                objs.append([self.obj(bv, self.dv.geom_xmat[g].reshape(3, 3).copy(), self.dv.geom_xpos[g].copy())
                             for g, bv in self.mvis[body]])
            else:
                objs.append([self.obj(self.vis[body], *self.pose(body))])
        best = 1.0
        for x in objs[0]:
            for y in objs[1]:
                if self.fcl.collide(x, y, self.fcl.CollisionRequest(), self.fcl.CollisionResult()):
                    return 0.0
                best = min(best, self.fcl.distance(x, y, self.fcl.DistanceRequest(), self.fcl.DistanceResult()))
        return float(best)


def near_contact(robot, pool):
    sc = Scene(robot, visuals=False)
    keep, last = [], time.time()
    for i, q in enumerate(pool):
        sc.set(q)
        if any(-0.005 <= sc.d_ref(a, b) <= 0.010 for a, b in sc.pairs):
            keep.append(i)
        if time.time() - last > 120 or i + 1 == len(pool):  # a progress line at least every 2 min
            log(robot, "S3 pool worker", os.getpid(), i + 1, len(pool), "kept", len(keep))
            last = time.time()
    return pool[keep]


def _near(args):
    robot, chunk = args
    return near_contact(robot, chunk)


def poses(args):
    from concurrent.futures import ProcessPoolExecutor
    members()  # fetch and check the pinned tarball once, before the workers
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    manifest = {}
    for robot in FRANKA:
        sets = pose_sets(robot)
        pool = sets.pop("S3pool")
        chunks = np.array_split(pool, args.workers)
        with ProcessPoolExecutor(args.workers) as ex:
            sets["S3"] = np.vstack(list(ex.map(_near, [(robot, c) for c in chunks])))
        for name, arr in sets.items():
            f = out / f"{robot}-{name}.npy"
            np.save(f, arr)
            manifest[f.name] = {"shape": list(arr.shape), "sha256": sha256(f)}
            log(f.name, arr.shape)
    (out / "poses.json").write_text(json.dumps(manifest, indent=1) + "\n")


# ---------------------------------------------------------------- variants


def pieces_of(links_dir, robot, name, label):
    import trimesh
    d = Path(links_dir) / robot / name / label
    files = sorted(d.glob("*.stl"), key=lambda f: int(f.stem))
    if not files:
        raise SystemExit(f"{d}: no pieces")
    return [trimesh.load(f, force="mesh") for f in files]


def build(robot, hand, selection, links_dir, table=False):
    """The packaged model with the collision shapes of the bodies in selection replaced:
    body -> "packaged", a candidate label in links_dir, or (fingers) "franka" for Franka's boxes.
    Bits, classes, exclusions and physics parameters are the packaged ones."""
    spec = mujoco.MjSpec.from_file(str(PACKAGED / robot / f"{robot}{'' if hand else '_flange'}.xml"))
    coll = spec.find_default("collision")
    for body, label in selection.items():
        targets = ["left_finger", "right_finger"] if body == "fingers" else [body]
        if label == "packaged" or not all(spec.body(t) for t in targets):
            continue
        for t in targets:
            for g in [g for g in spec.geoms if g.parent.name == t and (g.contype or g.conaffinity)]:
                spec.delete(g)
            if body == "fingers":
                if label != "franka":
                    raise SystemExit(f"fingers: {label}")
                for i, (c, R, h) in enumerate(finger_boxes()):
                    q = np.zeros(4)
                    mujoco.mju_mat2Quat(q, np.asarray(R, float).ravel())
                    spec.body(t).add_geom(coll, name=f"{t}_box{i}", type=mujoco.mjtGeom.mjGEOM_BOX,
                                          size=list(h), pos=list(c), quat=list(q))
            else:
                for i, pc in enumerate(pieces_of(links_dir, robot, body, label)):
                    name = f"{t}_{label}_{i}"
                    spec.add_mesh(name=name, uservert=pc.vertices.ravel().tolist(),
                                  userface=pc.faces.ravel().tolist())
                    spec.body(t).add_geom(coll, name=name, type=mujoco.mjtGeom.mjGEOM_MESH, meshname=name)
    if table:  # bench/self_collision.py's table scene
        spec.worldbody.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                                size=[0.2, 0.2, 0.245], pos=[0.55, 0, 0.245])
    return spec.compile()


VARIANTS = {
    "A": {},
    "B": {**{b: "hull" for b in LINKS + ["hand"]}, "fingers": "franka"},
    "E": {**{b: "t0.2" for b in LINKS + ["hand"]}, "fingers": "franka"},
}


def selection_of(args):
    if args.variant in VARIANTS:
        return VARIANTS[args.variant]
    sel = json.loads(Path(args.selection).read_text())[args.robot]
    return sel[args.variant] if args.variant in sel else sel


# ---------------------------------------------------------------- survey


def _survey(job):
    robot, hand, selection, links_dir, qs, start = job
    m = build(robot, hand, selection, links_dir)
    sc = Scene(robot, model=m, hand=hand)
    rows, excl = [], []
    for i, q in enumerate(qs):
        sc.set(q)
        for a, b in sc.pairs:
            dh = sc.d_mujoco(a, b)
            dr = sc.d_ref(a, b)
            if dh < 0 or dr < EPS:
                rows.append([start + i, f"{a}-{b}", dh, dr, sc.d_visual(a, b, False), sc.d_visual(a, b, True)])
        for a, b in sc.excluded:
            dh = sc.d_mujoco(a, b)
            if dh < 0:
                excl.append([start + i, f"{a}-{b}", dh, sc.d_visual(a, b, False)])
    return rows, excl


def survey(args):
    from concurrent.futures import ProcessPoolExecutor
    members()
    out = Path(args.out)
    if out.exists():
        raise SystemExit(f"{out} exists")
    sel = selection_of(args)
    hand = bool(args.hand)
    qs = np.load(args.poses)
    chunks = np.array_split(np.arange(len(qs)), args.workers * 4)
    jobs = [(args.robot, hand, sel, args.links, qs[c], int(c[0])) for c in chunks if len(c)]
    rows, excl, t0 = [], [], time.time()
    with ProcessPoolExecutor(args.workers) as ex:
        for k, (r, e) in enumerate(ex.map(_survey, jobs)):
            rows += r
            excl += e
            log(f"{args.robot} {args.variant} {'hand' if hand else 'bare'} {Path(args.poses).name}: "
                f"chunk {k + 1}/{len(jobs)}, {time.time() - t0:.0f} s")
    m = build(args.robot, hand, sel, args.links)
    res = {"robot": args.robot, "variant": args.variant, "hand": hand, "selection": sel,
           "poses": Path(args.poses).name, "poses_sha256": sha256(args.poses), "n": len(qs),
           "geoms": int(sum(1 for g in range(m.ngeom) if m.geom_contype[g] or m.geom_conaffinity[g])),
           "columns": ["pose", "pair", "d_mujoco", "d_reference", "d_franka_visual", "d_menagerie_visual"],
           "rows": rows, "excluded_columns": ["pose", "pair", "d_mujoco", "d_franka_visual"],
           "excluded_rows": excl, "summary": classify(rows)}
    tmp = out.with_suffix(".tmp")
    tmp.write_text(json.dumps(res) + "\n")
    tmp.replace(out)
    log(json.dumps(res["summary"]))


def classify(rows):
    s = {"false": 0, "false_strict": 0, "missed": 0, "missed_strict": 0, "ambiguous": 0,
         "historical_false": 0, "franka_visual_false": 0, "contacts": 0, "by_pair": {},
         "worst_false_mm": 0.0, "worst_missed_depth_mm": 0.0}
    for pose, pair, dh, dr, dv, dvm in rows:
        c = s["by_pair"].setdefault(pair, {"contacts": 0, "false": 0, "false_strict": 0, "missed": 0,
                                           "missed_strict": 0, "historical_false": 0})
        if dh < 0:
            s["contacts"] += 1
            c["contacts"] += 1
            if dr > TOL_EXCESS:
                s["false"] += 1
                c["false"] += 1
            if dr > EPS:
                s["false_strict"] += 1
                c["false_strict"] += 1
                s["worst_false_mm"] = max(s["worst_false_mm"], dr * 1e3)
            if dvm > 0:
                s["historical_false"] += 1
                c["historical_false"] += 1
            if dv > 0:
                s["franka_visual_false"] += 1
        else:
            if dr < -TOL_MISSING:
                s["missed"] += 1
                c["missed"] += 1
            if dr < -EPS:
                s["missed_strict"] += 1
                c["missed_strict"] += 1
                s["worst_missed_depth_mm"] = max(s["worst_missed_depth_mm"], -dr * 1e3)
        if (dh < 0) != (dr < 0) and abs(dr) <= (TOL_EXCESS if dh < 0 else TOL_MISSING) and abs(dr) > EPS:
            s["ambiguous"] += 0  # inside the bands, counted by the strict classes above
    return s


# ---------------------------------------------------------------- probes and grasp


def probe_centres(ref, hull_mesh):
    import trimesh
    rng = np.random.default_rng(114010)
    pts, faces = trimesh.sample.sample_surface(ref, 2000, seed=114010)
    normals = ref.face_normals[faces]
    rs = samples(ref)
    deep = rs[surface_distance(hull_mesh, rs) > 0.001]
    rec = np.zeros((0, 3))
    if len(deep):
        idx = np.random.default_rng(114011).choice(len(deep), min(500, len(deep)), replace=False)
        rec = deep[idx]
        _, _, tri = trimesh.proximity.closest_point(ref, rec)
        pts, normals = np.vstack([pts, rec]), np.vstack([normals, ref.face_normals[tri]])
    del rng
    return pts, normals, len(rec)


def probes(args):
    members()
    res = {}
    out = Path(args.out)
    sel = json.loads(Path(args.selection).read_text())[args.robot]["D"] if args.selection else None
    for name in LINKS + ["hand"]:
        ref = reference(args.robot, name)
        pts, normals, n_rec = probe_centres(ref, hull(ref.vertices))
        labels = sorted({"hull", (sel or {}).get(name, "hull")} | set(args.labels or []))
        res[name] = {"probes": len(pts), "recess_probes": n_rec}
        for label in labels:
            pieces = pieces_of(args.links, args.robot, name, label)
            spec = mujoco.MjSpec()
            for i, pc in enumerate(pieces):
                spec.add_mesh(name=f"p{i}", uservert=pc.vertices.ravel().tolist(), userface=pc.faces.ravel().tolist())
                spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH, meshname=f"p{i}")
            mocap = spec.worldbody.add_body(name="probe", mocap=True)
            mocap.add_geom(name="probe", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.005, 0, 0])
            m = spec.compile()
            d = mujoco.MjData(m)
            s_id = m.geom("probe").id
            ft = np.zeros(6)
            stats = {}
            for r in (0.005, 0.025):
                for delta in (0.0, 0.003):
                    c = pts + normals * (r + delta)
                    keep = ~inside_mesh(ref, c)
                    c = c[keep]
                    dref = surface_distance(ref, c) - r
                    m.geom_size[s_id, 0] = r
                    dh = np.empty(len(c))
                    for j, x in enumerate(c):
                        d.mocap_pos[0] = x  # a world-body geom would not move (geom_pos is static)
                        mujoco.mj_kinematics(m, d)
                        dh[j] = min(mujoco.mj_geomDistance(m, d, s_id, g, 0.1, ft) for g in range(len(pieces)))
                    e = dh - dref
                    stats[f"r{int(r * 1e3)}_d{int(delta * 1e3)}"] = {
                        "n": int(len(c)), "excess_err_max_mm": round(float(max(-e.min(), 0)) * 1e3, 2),
                        "missing_err_max_mm": round(float(max(e.max(), 0)) * 1e3, 2)}
            ok = all(v["excess_err_max_mm"] <= TOL_EXCESS * 1e3 and v["missing_err_max_mm"] <= TOL_MISSING * 1e3
                     for v in stats.values())
            res[name][label] = {"stats": stats, "pass": ok}
            log(args.robot, name, label, "probe pass" if ok else "probe FAIL", stats)
    tmp = out.with_suffix(".tmp")
    tmp.write_text(json.dumps(res, indent=1) + "\n")
    tmp.replace(out)


def grasp(args):
    """Pad-to-pad distance at finger joint positions q (gripper width 2q): packaged fingers,
    Franka's boxes, and Franka's visual finger (FCL)."""
    import fcl
    members()
    out = {}
    for robot in FRANKA:
        for label, sel in (("packaged", {}), ("franka_boxes", {"fingers": "franka"})):
            m = build(robot, True, sel, None)
            d = mujoco.MjData(m)
            gl = [g for g in range(m.ngeom) if m.geom_bodyid[g] == m.body("left_finger").id and m.geom_contype[g]]
            gr = [g for g in range(m.ngeom) if m.geom_bodyid[g] == m.body("right_finger").id and m.geom_contype[g]]
            ft = np.zeros(6)
            row = {}
            for q in (0.0, 0.01, 0.02, 0.03, 0.04):
                d.qpos[:] = m.key("home").qpos
                d.qpos[7:9] = q
                mujoco.mj_kinematics(m, d)
                row[f"{q * 1e3:.0f}"] = round(min(mujoco.mj_geomDistance(m, d, a, b, 0.2, ft)
                                                  for a in gl for b in gr) * 1e3, 2)
            out[f"{robot}/{label}"] = row
        sc = Scene(robot, visuals=True)
        row = {}
        for q in (0.0, 0.01, 0.02, 0.03, 0.04):
            sc.set(np.r_[sc.m.key("home").qpos[:7], q])
            x = sc.obj(sc.vis["left_finger"], *sc.pose("left_finger"))
            y = sc.obj(sc.vis["right_finger"], *sc.pose("right_finger"))
            row[f"{q * 1e3:.0f}"] = round(float(fcl.distance(x, y, fcl.DistanceRequest(), fcl.DistanceResult())) * 1e3, 2)
        out[f"{robot}/franka_visual"] = row
    tip = finger_boxes()[3]
    out["franka_tip_box"] = {"inner_face_y_mm": round((tip[0][1] - tip[2][1]) * 1e3, 2),
                             "z_range_mm": [round((tip[0][2] - tip[2][2]) * 1e3, 2), round((tip[0][2] + tip[2][2]) * 1e3, 2)]}
    Path(args.out).write_text(json.dumps(out, indent=1) + "\n")
    print(json.dumps(out, indent=1))


# ---------------------------------------------------------------- cost


def cost_variants(robot):
    """A, B, D, and for each link D changes, B with only that link as D has it."""
    sel = json.loads((ROOT / "bench" / "collision_geometry-selection.json").read_text())[robot]["D"]
    out = {"A": {}, "B": VARIANTS["B"], "D": sel}
    for body, label in sel.items():
        if body != "fingers" and label != "hull":
            out[f"B+{body}"] = {**VARIANTS["B"], body: label}
    return out


def cost(args):
    """#106's paired protocol: per round every (scene, variant), the variants in an order rotated
    per round; full steps as in bench/self_collision.py, mj_kinematics + mj_collision at the
    positions A's rollout visits (geometry cost apart from trajectory changes), and a Pool batch's
    latency. One process (pin it with taskset)."""
    sys.path.insert(0, str(ROOT / "bench"))
    import mj_franka
    import self_collision as sc_bench
    from mujoco import rollout
    members()
    out = Path(args.out)
    if out.exists():
        raise SystemExit(f"{out} exists")
    cases = {}
    for hand in (True, False):
        for scene in ("floor", "table"):
            key = f"{args.robot}/{'hand' if hand else 'bare'}/{scene}"
            names, models = [], []
            for name, sel in cost_variants(args.robot).items():
                if not hand and set(sel) <= {"hand", "fingers"} and name.startswith("B+"):
                    continue
                spec_m = build(args.robot, hand, sel, args.links, table=scene == "table")
                names.append(name)
                models.append(spec_m)
            init, ctrl = sc_bench.workload(models[0])
            trajs = [rollout.rollout(m, mujoco.MjData(m), init, ctrl)[0] for m in models]
            qpos = trajs[0][:, :, 1:1 + models[0].nq].reshape(-1, models[0].nq)[::10]
            cases[key] = {"names": names, "models": models, "init": init, "ctrl": ctrl, "qpos": qpos,
                          "equal_to_A": {n: bool(np.array_equal(trajs[0], t)) for n, t in zip(names, trajs)},
                          "geoms": {n: int(sum(1 for g in range(m.ngeom) if m.geom_contype[g] or m.geom_conaffinity[g]))
                                    for n, m in zip(names, models)},
                          "step": {n: [] for n in names}, "collision": {n: [] for n in names},
                          "pool": {n: [] for n in names}}
            log(key, "variants", names, "equal to A", cases[key]["equal_to_A"])
    for r in range(args.rounds):
        for key, c in cases.items():
            k = len(c["names"])
            for i in [(j + r) % k for j in range(k)]:
                n, m = c["names"][i], c["models"][i]
                d = mujoco.MjData(m)
                ts = []
                for _ in range(1 + sc_bench.REPS):
                    t0 = time.perf_counter()
                    rollout.rollout(m, d, c["init"], c["ctrl"])
                    ts.append(time.perf_counter() - t0)
                c["step"][n].append(float(np.median(ts[1:])) / (sc_bench.N * sc_bench.T))
                ts = []
                for _ in range(1 + sc_bench.REPS):
                    t0 = time.perf_counter()
                    for q in c["qpos"]:
                        d.qpos[:] = q
                        mujoco.mj_kinematics(m, d)
                        mujoco.mj_collision(m, d)
                    ts.append(time.perf_counter() - t0)
                c["collision"][n].append(float(np.median(ts[1:])) / len(c["qpos"]))
                if key.endswith("/floor"):
                    hand = "/hand/" in key
                    panda = mj_franka.Panda(m, mj_franka.models.config(args.robot, hand=hand))
                    d0 = mujoco.MjData(m)
                    mujoco.mj_resetDataKeyframe(m, d0, m.key("home").id)
                    mujoco.mj_forward(m, d0)
                    ctl = mj_franka.Controller(panda)
                    ctl.reset(d0.qpos[:7].copy())
                    cp = mj_franka.Checkpoint.capture(panda, d0, ctl)
                    tk = np.arange(100) * 0.001
                    tg = np.ascontiguousarray([[d0.qpos[:7] + 0.3 * np.sin(2 * np.pi * 0.5 * t + b + np.arange(7))
                                                for t in tk] for b in np.linspace(0, np.pi, 32)])
                    pool = mj_franka.Pool(panda, workers=16)
                    ts = []
                    for _ in range(1 + sc_bench.REPS):
                        t0 = time.perf_counter()
                        pool.rollout(cp, tg, np.full(32, 100, np.int32))
                        ts.append(time.perf_counter() - t0)
                    c["pool"][n].append(float(np.median(ts[1:])))
        log(f"round {r + 1}/{args.rounds} load {os.getloadavg()[0]:.2f}")
    res = {"robot": args.robot, "rounds": args.rounds, "mujoco": mujoco.__version__, "cases": {}}
    for key, c in cases.items():
        rec = {"equal_to_A": c["equal_to_A"], "geoms": c["geoms"], "positions": len(c["qpos"])}
        for what in ("step", "collision", "pool"):
            if not c[what][c["names"][0]]:
                continue
            a = np.array(c[what]["A"])
            rec[what] = {n: {"median_us" if what != "pool" else "median_ms":
                             float(np.median(v)) * (1e6 if what != "pool" else 1e3),
                             "over_A": sc_bench.boot(np.array(v) / a)} for n, v in c[what].items()}
        res["cases"][key] = rec
        log(key, json.dumps({w: {n: round(x["over_A"][0], 3) for n, x in rec[w].items()}
                             for w in ("step", "collision", "pool") if w in rec}))
    tmp = out.with_suffix(".tmp")
    tmp.write_text(json.dumps(res, indent=1) + "\n")
    tmp.replace(out)


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("poses")
    p.add_argument("--out", required=True)
    p.add_argument("--workers", type=int, default=8)
    p = sub.add_parser("links")
    p.add_argument("--robot", choices=FRANKA, required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--only", nargs="*")
    p.add_argument("--extra", nargs="*", help="extended sweep labels only (disclosed in the design doc)")
    p = sub.add_parser("survey")
    p.add_argument("--robot", choices=FRANKA, required=True)
    p.add_argument("--variant", required=True)
    p.add_argument("--selection")
    p.add_argument("--links")
    p.add_argument("--poses", required=True)
    p.add_argument("--hand", type=int, default=1)
    p.add_argument("--workers", type=int, default=8)
    p.add_argument("--out", required=True)
    p = sub.add_parser("probes")
    p.add_argument("--robot", choices=FRANKA, required=True)
    p.add_argument("--links", required=True)
    p.add_argument("--selection")
    p.add_argument("--labels", nargs="*")
    p.add_argument("--out", required=True)
    p = sub.add_parser("cost")
    p.add_argument("--robot", choices=FRANKA, required=True)
    p.add_argument("--links", required=True)
    p.add_argument("--rounds", type=int, default=30)
    p.add_argument("--out", required=True)
    p = sub.add_parser("grasp")
    p.add_argument("--out", required=True)
    args = ap.parse_args()
    {"links": links, "poses": poses, "survey": survey, "probes": probes, "grasp": grasp, "cost": cost}[args.cmd](args)


if __name__ == "__main__":
    main()
