"""Phase 2 of #115: the Panda and FR3 rigid-body dynamics against reference models, by the protocol
in docs/design/official_dynamics.md ("Phase 2 protocol", fixed before any candidate was run).

    python bench/official_dynamics_eval.py provenance --out J
    python bench/official_dynamics_eval.py panda --out J
    python bench/official_dynamics_eval.py fr3 --out J
    python bench/official_dynamics_eval.py report --provenance J --panda J --fr3 J --doc D

provenance checks the franka-rs Panda reference (model_reference_fer.json): its states regenerate,
its conventions agree with Pinocchio's, and its mass matrix carries no reflected rotor inertia.
panda evaluates candidates P1, P2, P3, P3p and the negative control against it. fr3 evaluates F1
and F2 against libfranka 0.21.3's RobotModel, replicated in Pinocchio from test/fr3.urdf.

Inputs are fetched once into .cache and refused unless their SHA-256 is pinned here. The franka-rs
repository is read as data; none of its code is run. Every output is plain-type JSON, the same
bytes on every run. Dependencies: bench/official_dynamics-requirements.txt.
"""

import argparse
import itertools
import json
import re
import sys
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
import pinocchio as pin

sys.path.insert(0, str(Path(__file__).resolve().parent))
import official_dynamics as inv  # noqa: E402  (pins, yaml reader, rotations, plain JSON)

ROOT = inv.ROOT
CACHE = ROOT / ".cache"
FRANKA_RS = "43fe3d1fe24681cecfd1b1bfdd1d9a7c4a5cf9ee"
FRANKA_RS_RAW = f"https://raw.githubusercontent.com/BarisYazici/franka-rs/{FRANKA_RS}"
FRANKA_RS_FILES = {
    "LICENSE": "4378390edea9443020a29891f6966a61377c8b11bb28f83ea7bbe8cb23e3ab81",
    "crates/franka-rs/tests/data/model_reference_fer.json":
        "c67b22eee40cf77e30eea0ef08a7902a315566925bb65e55916216bb7463f841",
    "crates/franka-rs/tests/data/fer.urdf": "150b25c810bce23e1956a9427c391b7ffd2d54bb115be2ba71b7a00a461de3bb",
    "crates/franka-rs/tests/fer_model_conformance/fixture.rs":
        "a3a198df690e30890e3a5585372deffb3f0f9b0b18bfe2dce5f86028e74b5d51",
    "crates/franka-rs/src/model/so_backend/mod.rs": "6eb487df797ffaa8fe926339d56e95804977eb4188e3af268a22f38c4103c57d",
    "crates/franka-rs/src/model/so_backend/symbols.rs": "0b11beef89aaf6d6bc7de4df9ec631a3d37ee31bad0eda400775845a7c4bc575",
    "docs/book/src/reference/model.md": "9cd6a10be25df73d4fa15c5d642e9cb1dedd50d6a832795ae4d21b4f4d7f13cd",
    "tools/fer-model-fit/README.md": "98e91d2aacdc4edd016581c3e14cfbe469c17609821a8314dcdffbae064ec1c6",
    "tools/fer-model-fit/src/fer.rs": "b7aaaa6cb9b1141ebf08416ebc36ccde2f0c17fa50107298fa35ec531fcbb749",
    "tools/fer-model-fit/src/fit.rs": "41a9c91019cd499ab12f5f1ce1efd07165fbcebcf184fadde528f09012cd484c",
    "tools/fer-model-fit/src/fixture.rs": "042fefaf9a205cb183687f37a94ebe53664fca738520551a458f6a86d408d6bb",
    "tools/fer-model-fit/src/main.rs": "6717f946a7f51ddd5d3032059bd72a8dc500630acbf3eab9d37485303a2f5b33",
}
LIBFRANKA_FILES = {  # (tag, path): sha256
    ("0.9.2", "src/libfcimodels.h"): "b01db38b705a9482e8fc3a4b8dc7dd1e6244021e4286ccfa40ca6494c13cd19e",
    ("0.9.2", "src/model_library.cpp"): "06287c6196048e0642d7c45e45c45afde87bfa42c768bcb03d1cc11d3774bf4c",
    ("0.9.2", "src/model.cpp"): "bcc6c15476dbb5c41bb968b761405c0e5b478fccfb4e70abe0296881adbb50ad",
    ("0.9.2", "include/franka/model.h"): "b7b210105c6bad71bf022d8aed02715340db776f75926540d7c50c23083524a2",
    ("0.21.3", "src/robot_model.cpp"): "3f1930291b13afa6e31bafb1d6586f7e3e7f7c78834cd568a0cc2e0590bf0496",
    ("0.21.3", "src/robot_model.h"): "5b0a395292f53daaca774e61ec24a053f59c3587363650f8d516879318e7221a",
    ("0.21.3", "src/model.cpp"): "d045202429ca6e28ee38c3d7464d46390f1abf62ae35c454ad75d6bd0c96d3a5",
}
EFFORT = np.array([87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0])
G_EARTH = np.array([0.0, 0.0, -9.81])
TAU_FRACTION = 0.1
PANDA_SEED, PANDA_DRAWS = 115, 4
FR3_SEED, FR3_PER_KIND = 1150, 1000
EPS_PROJECT = 1e-6  # kg m^2, the projection margin
TOL = {  # Panda "agrees with the reference" (protocol), rigid-only, held-out states
    "M_rel_worst": 0.05, "g_abs_worst": 1.0, "g_rel_worst": 0.05, "c_abs_worst": 0.5,
    "c_rel_worst": 0.10, "c_rel_floor": 0.1, "ddq_rel_p95": 0.10, "ddq_rel_worst": 0.25}
# F1 is whatever FR3 is packaged; its results changed with the model (git history keeps both).
F1_NOTE = ("2026-12-16: the packaged FR3 now takes franka_description 2.9.0 robots/fr3/inertials.yaml "
           "exactly for link1-7 (tools/make_fr3_model.py, #115), so F1 is that model. The earlier F1, "
           "with Menagerie's 6-digit inertials, is recorded in commit 5f9ac49.")
FR3_TOL = {"M_abs": 1e-10, "g_abs": 1e-9, "c_abs": 1e-9, "ddq_rel": 1e-8,
           "rounding_rel": 1e-5, "rounding_ddq_rel": 1e-3}
IU = np.triu_indices(7)


def fetch(url, path, digest):
    if not path.exists() or inv.sha256(path.read_bytes()) != digest:
        print(f"fetching {url}", file=sys.stderr)
        with urllib.request.urlopen(url, timeout=120) as response:
            data = response.read()
        if inv.sha256(data) != digest:
            raise SystemExit(f"{url}: digest {inv.sha256(data)}, pinned {digest}")
        path.parent.mkdir(parents=True, exist_ok=True)
        part = path.with_name(path.name + ".part")
        part.write_bytes(data)
        part.replace(path)
    data = path.read_bytes()
    if inv.sha256(data) != digest:
        raise SystemExit(f"{path}: digest {inv.sha256(data)}, pinned {digest}")
    return data


def franka_rs(rel):
    return fetch(f"{FRANKA_RS_RAW}/{rel}", CACHE / f"franka-rs-{FRANKA_RS}" / rel, FRANKA_RS_FILES[rel])


def libfranka(tag, rel):
    return fetch(f"https://raw.githubusercontent.com/frankarobotics/libfranka/{tag}/{rel}",
                 CACHE / f"libfranka-{tag}" / rel, LIBFRANKA_FILES[(tag, rel)])


def input_digests():
    out = {f"franka-rs/{r}": inv.sha256(franka_rs(r)) for r in FRANKA_RS_FILES}
    out.update({f"libfranka-{t}/{r}": inv.sha256(libfranka(t, r)) for t, r in LIBFRANKA_FILES})
    return out


# ---------------------------------------------------------------- the Panda reference


def reference():
    d = json.loads(franka_rs("crates/franka-rs/tests/data/model_reference_fer.json"))
    cfg = d["load_configs"][0]
    if cfg["name"] != "no_load" or cfg["m_total"] != 0.0 or any(cfg["I_total"]) or any(cfg["F_x_Ctotal"]):
        raise SystemExit("load_configs[0] is not the zero load")
    if d["meta"]["gravity_earth"] != G_EARTH.tolist():
        raise SystemExit("gravity_earth")
    S = d["samples"]
    for s in S:
        if s["cases"][0]["config"] != 0:
            raise SystemExit("case order")
    ref = {
        "q": np.array([s["q"] for s in S]), "dq": np.array([s["dq"] for s in S]),
        "kind": [s["kind"] for s in S],
        "M": np.array([np.array(s["cases"][0]["mass"]).reshape(7, 7, order="F") for s in S]),
        "g": np.array([s["cases"][0]["gravity"] for s in S]),
        "g_alt": np.array([s["cases"][0]["gravity_alt"] for s in S]),
        "c": np.array([s["cases"][0]["coriolis"] for s in S]),
        "flange": np.array([np.array(s["cases"][0]["pose"][7 * 16:8 * 16]).reshape(4, 4, order="F") for s in S]),
    }
    if d["meta"]["frames"][7] != "Flange" or len(S) != 40:
        raise SystemExit("fixture layout")
    return d, ref


class SplitMix64:
    """tools/fer-model-fit/src/fixture.rs:16-41."""
    MASK = (1 << 64) - 1

    def __init__(self, seed):
        self.s = seed

    def unit(self):
        self.s = (self.s + 0x9E3779B97F4A7C15) & self.MASK
        z = self.s
        z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & self.MASK
        z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & self.MASK
        return ((z ^ (z >> 31)) >> 11) * (1.0 / (1 << 53))


def urdf_model(text):
    m = pin.buildModelFromXML(text)
    if m.nq != 7 or m.nv != 7 or np.any(m.armature != 0):
        raise SystemExit("unexpected Pinocchio model")
    return m


def pin_terms(model, q, dq, gravity=G_EARTH):
    """libfranka RobotModel at zero load (robot_model.cpp:110-200): M, g, C dq, and RNEA - g."""
    data = model.createData()
    M = pin.crba(model, data, q).copy()
    M = np.triu(M) + np.triu(M, 1).T
    model.gravity.linear = np.asarray(gravity, float)
    g = pin.computeGeneralizedGravity(model, data, q).copy()
    C = pin.computeCoriolisMatrix(model, data, q, dq).copy()
    rnea = pin.rnea(model, data, q, dq, np.zeros(7)).copy()
    model.gravity.linear = G_EARTH
    return M, g, C @ dq, rnea - g


def provenance(args):
    d, ref = reference()
    # The random states regenerate from splitmix64 (fixture.rs:99-119).
    meta = d["meta"]
    rng, dqmax = SplitMix64(meta["rng_seed"]), [2.175] * 4 + [2.61] * 3
    regen = True
    for k in range(8, 40):
        q, dq = [], []
        for j in range(7):
            q.append(meta["q_min"][j] + (meta["q_max"][j] - meta["q_min"][j]) * rng.unit())
            dq.append(-dqmax[j] + 2 * dqmax[j] * rng.unit())
        regen &= q == ref["q"][k].tolist() and dq == ref["dq"][k].tolist()
    # fer.urdf through Pinocchio against the reference (franka-rs's own claim).
    model = urdf_model(franka_rs("crates/franka-rs/tests/data/fer.urdf").decode())
    err = {k: 0.0 for k in ("M", "g", "g_alt", "c", "flange_pose")}
    data = model.createData()
    for k in range(40):
        q, dq = ref["q"][k], ref["dq"][k]
        M, g, c, _ = pin_terms(model, q, dq)
        _, ga, _, _ = pin_terms(model, q, dq, meta["gravity_earth_alt"])
        err["M"] = max(err["M"], np.abs(M - ref["M"][k]).max())
        err["g"] = max(err["g"], np.abs(g - ref["g"][k]).max())
        err["g_alt"] = max(err["g_alt"], np.abs(ga - ref["g_alt"][k]).max())
        err["c"] = max(err["c"], np.abs(c - ref["c"][k]).max())
        pin.framesForwardKinematics(model, data, q)
        T = data.oMf[model.getFrameId("link8")].homogeneous
        err["flange_pose"] = max(err["flange_pose"], np.abs(T - ref["flange"][k]).max())
    # The flange poses against franka_description 2.9.0's fer kinematics, independently.
    files = inv.tar_members()
    kin = inv.yaml_tree(files["robots/fer/kinematics.yaml"].decode(), "robots/fer/kinematics.yaml")
    def fk(q):
        T = np.eye(4)
        for i in range(1, 9):
            k = kin[f"joint{i}"]["kinematic"]
            T = T @ inv.pose([inv.num(k[c]) for c in "xyz"],
                             inv.rpy_matrix(inv.num(k["roll"]), inv.num(k["pitch"]), inv.num(k["yaw"])))
            if i < 8:
                c, s = np.cos(q[i - 1]), np.sin(q[i - 1])
                T = T @ inv.pose([0, 0, 0], np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]))
        return T
    fd_pose = max(np.abs(fk(ref["q"][k]) - ref["flange"][k]).max() for k in range(40))

    # Rotor inertia: fit M (28 entries) and g with 70 link parameters plus 7 armature columns.
    Y, A, y = [], [], []
    for k in range(40):
        q = ref["q"][k]
        model.gravity.linear = np.zeros(3)
        cols = np.stack([pin.computeJointTorqueRegressor(model, data, q, np.zeros(7), np.eye(7)[j]).copy()
                         for j in range(7)], 1)
        for i, j in zip(*IU):
            Y.append(cols[i, j]), A.append(np.eye(7)[i] if i == j else np.zeros(7)), y.append(ref["M"][k][i, j])
        model.gravity.linear = G_EARTH
        G = pin.computeJointTorqueRegressor(model, data, q, np.zeros(7), np.zeros(7)).copy()
        for i in range(7):
            Y.append(G[i]), A.append(np.zeros(7)), y.append(ref["g"][k][i])
    Y, A, y = np.array(Y), np.array(A), np.array(y)
    X = np.hstack([Y, A])

    def rank(Z):
        s = np.linalg.svd(Z / np.maximum(np.linalg.norm(Z, axis=0), 1e-300), compute_uv=False)
        return int((s > 1e-10 * s[0]).sum())
    sol = np.linalg.lstsq(X, y, rcond=1e-12)[0]
    separable = []
    for k in range(7):
        others, col = np.delete(X, 70 + k, axis=1), X[:, 70 + k]
        c = np.linalg.lstsq(others, col, rcond=1e-12)[0]
        separable.append(float(np.linalg.norm(others @ c - col) / np.linalg.norm(col)))
    dyn = inv.yaml_tree(files["robots/fer/dynamics.yaml"].decode(), "robots/fer/dynamics.yaml")
    reflected = np.array([inv.num(dyn[f"joint{i}"]["dynamic"]["motor_inertia"])
                          * inv.num(dyn[f"joint{i}"]["dynamic"]["gear_ratio"]) ** 2 for i in range(1, 8)])
    forced = np.linalg.lstsq(Y, y - A @ reflected, rcond=1e-12)[0]
    res = {
        "franka_rs_commit": FRANKA_RS, "inputs": input_digests(),
        "fixture_meta": meta, "states": {"count": 40, "kinds": {k: ref["kind"].count(k) for k in sorted(set(ref["kind"]))},
                                         "random_regenerated_bit_for_bit": regen},
        "fer_urdf_vs_reference_max_abs": err,
        "flange_pose_franka_description_2_9_0_vs_reference_max_abs": fd_pose,
        "rotor_inertia": {
            "M_diag_min_over_states": ref["M"][:, range(7), range(7)].min(0),
            "reflected_motor_inertia_times_gear_ratio_squared": reflected,
            "regressor_rank_links": rank(Y), "regressor_rank_links_plus_armature": rank(X),
            "armature_column_residual_vs_others": separable,
            "armature_estimate_min_norm": sol[70:], "fit_residual_max": float(np.abs(X @ sol - y).max()),
            "residual_with_reflected_armature_forced": float(np.abs(Y @ forced - (y - A @ reflected)).max())},
        "prior_is_packaged_panda": prior_matches_packaged(),
        "fit_state_overlap": "the 32 random fixture states are the first 32 of the 200 the fit drew "
                             "(same splitmix64 seed, main.rs:34-38,92,295); the 8 fixed states are shared",
    }
    write(args.out, res)


def prior_matches_packaged():
    """fer-model-fit's prior (src/fer.rs:57-95) against the packaged Panda's <inertial> elements."""
    text = franka_rs("tools/fer-model-fit/src/fer.rs").decode()
    block = text[text.index("FRANKA_DESCRIPTION_INERTIALS"):]
    block = block[block.index("= [") + 3:block.index("];")]
    nums = [float(x) for x in re.findall(r"-?\d+\.?\d*(?:e-?\d+)?", block)]
    if len(nums) != 70:
        raise SystemExit(f"fer.rs prior: {len(nums)} numbers")
    root = ET.parse(inv.PACKAGED / "panda" / "panda.xml").getroot()
    same = True
    for i in range(7):
        b = next(x for x in root.iter("body") if x.get("name") == f"link{i + 1}")
        e = b.find("inertial")
        xx, yy, zz, xy, xz, yz = map(float, e.get("fullinertia").split())
        packaged = [float(e.get("mass")), *map(float, e.get("pos").split()), xx, xy, xz, yy, yz, zz]
        same &= packaged == nums[10 * i:10 * i + 10]
    return same


# ---------------------------------------------------------------- candidates


def mj_spec(path, gravcomp=0.0):
    spec = mujoco.MjSpec.from_file(str(path))
    for b in spec.bodies:
        b.gravcomp = gravcomp
    return spec


def set_inertials(spec, inertials):
    for name, (mass, com, I) in inertials.items():
        b = spec.body(name)
        b.mass, b.ipos, b.explicitinertial = float(mass), np.asarray(com, float), True
        b.fullinertia = np.asarray(inv.entries(I), float)
        b.inertia, b.iquat = np.zeros(3), np.array([1.0, 0.0, 0.0, 0.0])  # fullinertia alone
    return spec


def mj_terms(m, q, dq, gravity=G_EARTH):
    """Rigid M (fullM - armature) on the arm DOF, armature, g and C dq (protocol P1)."""
    m.opt.gravity[:] = gravity
    d = mujoco.MjData(m)
    d.qpos[:7], d.qvel[:] = q, 0
    mujoco.mj_forward(m, d)
    full = np.zeros((m.nv, m.nv))
    mujoco.mj_fullM(m, d, full)
    arm = m.dof_armature[:7].copy()
    M = full[:7, :7] - np.diag(arm)
    g = d.qfrc_bias[:7].copy()
    d.qvel[:7] = dq
    mujoco.mj_forward(m, d)
    c = d.qfrc_bias[:7] - g
    m.opt.gravity[:] = G_EARTH
    return M, arm, g, c


def mj_gravcomp_effect(path, q):
    """qfrc_bias with gravcomp as packaged against gravcomp 0, at the same state."""
    out = 0.0
    a, b = mujoco.MjModel.from_xml_path(str(path)), mj_spec(path).compile()
    for qq in q:
        da, db = mujoco.MjData(a), mujoco.MjData(b)
        da.qpos[:7] = db.qpos[:7] = qq
        mujoco.mj_forward(a, da)
        mujoco.mj_forward(b, db)
        out = max(out, float(np.abs(da.qfrc_bias - db.qfrc_bias).max()))
    return out


def project(I, eps=EPS_PROJECT):
    """Frobenius projection of a symmetric tensor onto {l_i >= eps, l_i + l_j - l_k >= eps}: the
    set is spectral (permutation invariant, convex), so the eigenvectors stay and the eigenvalues
    are projected in R^3, by enumerating active sets."""
    lam, Q = np.linalg.eigh(I)
    cons = [np.eye(3)[i] for i in range(3)]
    cons += [np.array(v, float) for v in ([1, 1, -1], [1, -1, 1], [-1, 1, 1])]
    feasible = lambda x: all(c @ x >= eps - 1e-15 for c in cons)  # noqa: E731
    best = lam if feasible(lam) else None
    if best is None:
        for r in (1, 2, 3):
            for act in itertools.combinations(range(6), r):
                Aa = np.array([cons[i] for i in act])
                if np.linalg.matrix_rank(Aa) < r:
                    continue
                x = lam + Aa.T @ np.linalg.solve(Aa @ Aa.T, eps - Aa @ lam)
                if feasible(x) and (best is None or np.linalg.norm(x - lam) < np.linalg.norm(best - lam)):
                    best = x
    P = Q @ np.diag(best) @ Q.T
    return (P + P.T) / 2, lam, best


def pseudo_inertia_min(mass, com, I):
    """Smallest eigenvalue of the pseudo-inertia (Wensing, Kim and Slotine 2018) about the COM
    frame origin: J = [[tr(I)/2 E - I, 0], [0, m]] there; PSD iff a real body."""
    S = np.trace(I) / 2 * np.eye(3) - I
    return float(min(np.linalg.eigvalsh(S).min(), mass))


def feasibility(mass, com, I):
    lam = np.linalg.eigvalsh(I)
    return {"mass": mass, "mass_positive": mass > 0, "principal": lam,
            "positive_definite": bool(lam.min() > 0),
            "triangle": bool(all(lam[i] + lam[j] >= lam[k] for i, j, k in ((0, 1, 2), (0, 2, 1), (1, 2, 0)))),
            "pseudo_inertia_min_eigenvalue": pseudo_inertia_min(mass, com, I)}


def fer_inertials():
    files = inv.tar_members()
    y = inv.yaml_tree(files["robots/fer/inertials.yaml"].decode(), "robots/fer/inertials.yaml")
    return {f"link{i}": inv.franka_inertial(y[f"link{i}"]) for i in range(8)}


def franka_rs_inertials():
    root = ET.fromstring(franka_rs("crates/franka-rs/tests/data/fer.urdf"))
    out = {}
    for i in range(1, 8):
        e = root.find(f"link[@name='link{i}']/inertial")
        o, I = e.find("origin"), e.find("inertia")
        if o.get("rpy") != "0 0 0":
            raise SystemExit("fer.urdf inertial rpy")
        out[f"link{i}"] = {"mass": float(e.find("mass").get("value")),
                           "com": [float(v) for v in o.get("xyz").split()],
                           "inertia": inv.tensor(*(float(I.get(k)) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")))}
    return out


def fer_urdf(inertials):
    """A mesh-free URDF: franka_description 2.9.0 fer kinematics with the given inertials."""
    files = inv.tar_members()
    kin = inv.yaml_tree(files["robots/fer/kinematics.yaml"].decode(), "robots/fer/kinematics.yaml")
    r = lambda x: repr(float(x))  # noqa: E731
    out = ['<robot name="fer">', '<link name="link0"/>']
    for i in range(1, 9):
        k = kin[f"joint{i}"]["kinematic"]
        name = f"link{i}"
        if i < 8:
            L = inertials[name]
            I = L["inertia"]
            out.append(f'<link name="{name}"><inertial><origin xyz="{" ".join(map(r, L["com"]))}" rpy="0 0 0"/>'
                       f'<mass value="{r(L["mass"])}"/><inertia ixx="{r(I[0, 0])}" ixy="{r(I[0, 1])}" '
                       f'ixz="{r(I[0, 2])}" iyy="{r(I[1, 1])}" iyz="{r(I[1, 2])}" izz="{r(I[2, 2])}"/>'
                       f'</inertial></link>')
        else:
            out.append(f'<link name="{name}"/>')
        out.append(f'<joint name="joint{i}" type="{"revolute" if i < 8 else "fixed"}">'
                   f'<origin xyz="{k["x"][0]} {k["y"][0]} {k["z"][0]}" rpy="{k["roll"][0]} {k["pitch"][0]} {k["yaw"][0]}"/>'
                   f'<parent link="link{i - 1}"/><child link="{name}"/>'
                   + ('<axis xyz="0 0 1"/><limit effort="1" lower="-10" upper="10" velocity="1"/>' if i < 8 else "")
                   + "</joint>")
    out.append("</robot>")
    return "\n".join(out)


# ---------------------------------------------------------------- metrics


def summary(values, kinds):
    v = np.asarray(values, float)
    k = int(np.argmax(v))
    return {"median": float(np.median(v)), "p95": float(np.percentile(v, 95)), "worst": float(v[k]),
            "worst_state": int(k), "worst_kind": kinds[k]}


def compare(ref, cand, kinds, entries=None):
    """Per entry/joint absolute and RMS-relative errors, and per-state relative norm errors."""
    R, C = np.asarray(ref), np.asarray(cand)
    if entries is not None:  # matrices: the 28 unique entries
        Rv, Cv = R[:, IU[0], IU[1]], C[:, IU[0], IU[1]]
        norm = lambda X: np.linalg.norm(X, axis=(1, 2))  # noqa: E731
        labels = [f"M{i + 1}{j + 1}" for i, j in zip(*IU)]
    else:
        Rv, Cv = R, C
        norm = lambda X: np.linalg.norm(X, axis=1)  # noqa: E731
        labels = [f"j{i + 1}" for i in range(R.shape[1])]
    D = np.abs(Cv - Rv)
    rms = np.sqrt((Rv ** 2).mean(0))
    rel = D / np.where(rms > 0, rms, 1.0)
    nref = norm(R)
    use = nref >= 1e-9
    rel_state = norm(C - R)[use] / nref[use]
    per = {lab: {"abs": summary(D[:, i], kinds), "rel_rms": summary(rel[:, i], kinds), "ref_rms": float(rms[i])}
           for i, lab in enumerate(labels)}
    return {"abs_all": summary(D.max(1), kinds), "abs_norm": summary(norm(C - R), kinds),
            "rel_norm": summary(rel_state, [kd for kd, u in zip(kinds, use) if u]),
            "rel_norm_states": int(use.sum()), "per": per, "_absnorm": norm(C - R), "_relnorm": (rel_state, use, nref)}


def ddq(M, rhs):
    return np.linalg.solve(M, rhs)


def torques(n, draws, seed):
    rng = np.random.default_rng(seed)
    return rng.uniform(-TAU_FRACTION, TAU_FRACTION, size=(n, draws, 7)) * EFFORT


def evaluate(ref, terms, kinds, tau):
    """terms: per state (M_rigid, armature, g, g_alt, c). Returns rigid-only and with-armature
    comparisons; ddq for every torque draw."""
    M = np.array([t[0] for t in terms])
    arm = np.array([t[1] for t in terms])
    g, ga, c = (np.array([t[i] for t in terms]) for i in (2, 3, 4))
    n, draws = tau.shape[:2]
    dk = [kinds[s] for s in range(n) for _ in range(draws)]
    ref_dd = np.array([ddq(ref["M"][s], tau[s, k] - ref["c"][s] - ref["g"][s]) for s in range(n) for k in range(draws)])
    rig_dd = np.array([ddq(M[s], tau[s, k] - c[s] - g[s]) for s in range(n) for k in range(draws)])
    arm_dd = np.array([ddq(M[s] + np.diag(arm[s]), tau[s, k] - c[s] - g[s]) for s in range(n) for k in range(draws)])
    rigid = {"M": compare(ref["M"], M, kinds, entries=True), "g": compare(ref["g"], g, kinds),
             "c": compare(ref["c"], c, kinds), "ddq": compare(ref_dd, rig_dd, dk)}
    if "g_alt" in ref:
        rigid["g_alt"] = compare(ref["g_alt"], ga, kinds)
    with_arm = {"M": compare(ref["M"], M + np.array([np.diag(a) for a in arm]), kinds, entries=True),
                "ddq": compare(ref_dd, arm_dd, dk)}
    return {"armature": arm[0], "rigid": rigid, "with_armature": with_arm}


def verdict(res):
    """The protocol's Panda tolerance, rigid-only."""
    r = res["rigid"]
    c_abs = r["c"]["abs_norm"]["worst"]
    rel, use, nref = r["c"]["_relnorm"]
    c_rel = float(max((x for x, n in zip(rel, nref[use]) if n >= TOL["c_rel_floor"]), default=0.0))
    g_rel_ok = r["g"]["rel_norm"]["worst"] <= TOL["g_rel_worst"]
    checks = {
        "M_rel_worst": r["M"]["rel_norm"]["worst"] <= TOL["M_rel_worst"],
        "g_abs_worst": r["g"]["abs_norm"]["worst"] <= TOL["g_abs_worst"],
        "g_rel_worst": g_rel_ok,
        "c_abs_worst": c_abs <= TOL["c_abs_worst"],
        "c_rel_worst": c_rel <= TOL["c_rel_worst"],
        "ddq_rel_p95": r["ddq"]["rel_norm"]["p95"] <= TOL["ddq_rel_p95"],
        "ddq_rel_worst": r["ddq"]["rel_norm"]["worst"] <= TOL["ddq_rel_worst"],
    }
    roundoff = all(r[k]["abs_all"]["worst"] <= 1e-9 for k in ("M", "g", "c"))
    return {"checks": checks, "c_rel_worst_over_floor": c_rel, "agrees": all(checks.values()),
            "identical_to_roundoff": roundoff}


def strip(x):
    if isinstance(x, dict):
        return {k: strip(v) for k, v in x.items() if not k.startswith("_")}
    if isinstance(x, list):
        return [strip(v) for v in x]
    return x


def write(path, res):
    out = Path(path)
    tmp = out.with_name(out.name + ".part")
    tmp.write_text(json.dumps(inv.plain(strip(res)), indent=1) + "\n")
    tmp.replace(out)


# ---------------------------------------------------------------- Panda


def panda(args):
    d, ref = reference()
    kinds = ref["kind"]
    n = len(kinds)
    tau = torques(n, PANDA_DRAWS, PANDA_SEED)
    alt = d["meta"]["gravity_earth_alt"]
    flange = inv.PACKAGED / "panda" / "panda_flange.xml"
    results, feas = {}, {}

    def run_mj(m):
        return [(*mj_terms(m, ref["q"][s], ref["dq"][s])[:3], mj_terms(m, ref["q"][s], ref["dq"][s], alt)[2],
                 mj_terms(m, ref["q"][s], ref["dq"][s])[3]) for s in range(n)]

    def run_pin(model):
        out = []
        for s in range(n):
            M, g, c, _ = pin_terms(model, ref["q"][s], ref["dq"][s])
            _, ga, _, _ = pin_terms(model, ref["q"][s], ref["dq"][s], alt)
            out.append((M, np.zeros(7), g, ga, c))
        return out

    # P1: packaged, gravcomp 0.
    p1 = mj_spec(flange).compile()
    t1 = run_mj(p1)
    results["P1_packaged"] = evaluate(ref, t1, kinds, tau)
    results["P1_packaged"]["gravcomp_effect_on_qfrc_bias"] = mj_gravcomp_effect(flange, ref["q"])

    # P2: franka_description fer, link4 projected.
    fer = fer_inertials()
    P, lam, new = project(fer["link4"]["inertia"])
    dI = P - fer["link4"]["inertia"]
    projection = {"link": "link4", "eps": EPS_PROJECT, "principal_before": lam, "principal_after": new,
                  "principal_change": new - lam, "dI": inv.entries(dI), "dI_frobenius": float(np.linalg.norm(dI)),
                  "dI_rel_frobenius": float(np.linalg.norm(dI) / np.linalg.norm(fer["link4"]["inertia"])),
                  "mass_and_com_unchanged": True}
    p2_in = {k: (v["mass"], v["com"], P if k == "link4" else v["inertia"]) for k, v in fer.items()}
    p2 = set_inertials(mj_spec(flange), p2_in).compile()
    t2 = run_mj(p2)
    results["P2_fer_link4_projected"] = evaluate(ref, t2, kinds, tau)
    results["P2_fer_link4_projected"]["projection"] = projection
    p2_pin = urdf_model(fer_urdf({k: {"mass": v[0], "com": v[1], "inertia": v[2]} for k, v in p2_in.items() if k != "link0"}))
    t2p = run_pin(p2_pin)
    results["P2_fer_link4_projected"]["mujoco_vs_pinocchio_max_abs"] = {
        "M": max(np.abs(a[0] - b[0]).max() for a, b in zip(t2, t2p)),
        "g": max(np.abs(a[2] - b[2]).max() for a, b in zip(t2, t2p)),
        "g_alt": max(np.abs(a[3] - b[3]).max() for a, b in zip(t2, t2p)),
        "c": max(np.abs(a[4] - b[4]).max() for a, b in zip(t2, t2p))}
    feas["P2_fer_link4_projected"] = {k: feasibility(v[0], v[1], v[2]) for k, v in p2_in.items() if k != "link0"}
    feas["fer_2_9_0_unprojected"] = {k: feasibility(v["mass"], v["com"], v["inertia"]) for k, v in fer.items() if k != "link0"}

    # P3: franka-rs fer.urdf, in Pinocchio; P3p projected, in MuJoCo.
    frs = franka_rs_inertials()
    feas["P3_franka_rs"] = {k: feasibility(v["mass"], v["com"], v["inertia"]) for k, v in frs.items()}
    t3 = run_pin(urdf_model(franka_rs("crates/franka-rs/tests/data/fer.urdf").decode()))
    results["P3_franka_rs_in_sample"] = evaluate(ref, t3, kinds, tau)
    p3p_in, p3p_proj = {}, {}
    for k, v in frs.items():
        P, lam, new = project(v["inertia"])
        p3p_in[k] = (v["mass"], v["com"], P)
        p3p_proj[k] = {"principal_before": lam, "principal_after": new,
                       "dI_frobenius": float(np.linalg.norm(P - v["inertia"]))}
    feas["P3p_franka_rs_projected"] = {k: feasibility(*v) for k, v in p3p_in.items()}
    p3p = set_inertials(mj_spec(flange), p3p_in)
    p3p.body("link0").mass = p3p.body("link0").mass  # link0 kept as packaged (fixed)
    t3p = run_mj(p3p.compile())
    results["P3p_franka_rs_projected_in_sample"] = evaluate(ref, t3p, kinds, tau)
    results["P3p_franka_rs_projected_in_sample"]["projection"] = p3p_proj

    # NC: packaged with the hand (fingers at 0), gravcomp 0.
    nc = mj_spec(inv.PACKAGED / "panda" / "panda.xml").compile()
    results["NC_hand_counted"] = evaluate(ref, run_mj(nc), kinds, tau)

    for k, r in results.items():
        r["held_out"] = not k.startswith("P3")
        r["verdict"] = verdict(r)
    res = {"protocol": "docs/design/official_dynamics.md, Phase 2 protocol", "inputs": input_digests(),
           "states": {"count": n, "kinds": {k: kinds.count(k) for k in sorted(set(kinds))}},
           "torques": {"seed": PANDA_SEED, "draws_per_state": PANDA_DRAWS, "fraction_of_effort": TAU_FRACTION},
           "tolerance": TOL, "reference_includes": {"hand": False, "rotor_inertia": False, "payload": 0.0},
           "candidates": results, "feasibility": feas}
    write(args.out, res)


# ---------------------------------------------------------------- FR3


def fr3_states():
    files = inv.tar_members()
    lim = inv.yaml_tree(files["robots/fr3/joint_limits.yaml"].decode(), "robots/fr3/joint_limits.yaml")
    lo = np.array([inv.num(lim[f"joint{i}"]["limit"]["lower"]) for i in range(1, 8)])
    hi = np.array([inv.num(lim[f"joint{i}"]["limit"]["upper"]) for i in range(1, 8)])
    vel = np.array([inv.num(lim[f"joint{i}"]["limit"]["velocity"]) for i in range(1, 8)])
    rng = np.random.default_rng(FR3_SEED)
    N = FR3_PER_KIND
    q = lambda k: rng.uniform(lo, hi, size=(k, 7))  # noqa: E731
    v = lambda k: rng.uniform(-vel, vel, size=(k, 7))  # noqa: E731
    static = (q(N), np.zeros((N, 7)))
    moving = (q(N), v(N))
    qr, vr = q(N // 2), v(N // 2)
    reversal = (np.repeat(qr, 2, 0), np.stack([vr, -vr], 1).reshape(N, 7))
    qe = q(N)
    qe[:, 3] = rng.uniform(-0.30, hi[3], size=N)
    qe[:, 5] = rng.uniform(1.2, 2.2, size=N)
    extended = (qe, v(N))
    sets = (static, moving, reversal, extended)
    kinds = [k for k in ("static", "moving", "reversal", "extended") for _ in range(N)]
    return np.vstack([s[0] for s in sets]), np.vstack([s[1] for s in sets]), kinds


def fr3(args):
    urdf = inv.libfranka_urdf()
    for t, r in LIBFRANKA_FILES:
        libfranka(t, r)
    model = urdf_model(urdf)
    q, dq, kinds = fr3_states()
    n = len(kinds)
    ref = {"M": [], "g": [], "c": []}
    cdiff = 0.0
    for s in range(n):
        M, g, c, c2 = pin_terms(model, q[s], dq[s])
        ref["M"].append(M), ref["g"].append(g), ref["c"].append(c)
        cdiff = max(cdiff, float(np.abs(c - c2).max()))
    ref = {k: np.array(v) for k, v in ref.items()}
    tau = torques(n, 1, FR3_SEED + 1)
    flange = inv.PACKAGED / "fr3" / "fr3_flange.xml"
    files = inv.tar_members()
    y = inv.yaml_tree(files["robots/fr3/inertials.yaml"].decode(), "robots/fr3/inertials.yaml")
    exact = {f"link{i}": inv.franka_inertial(y[f"link{i}"]) for i in range(8)}

    def run(m):
        return [(*mj_terms(m, q[s], dq[s])[:3], None, mj_terms(m, q[s], dq[s])[3]) for s in range(n)]

    out = {}
    for name, m in (("F1_packaged", mj_spec(flange).compile()),
                    ("F2_exact_yaml", set_inertials(mj_spec(flange), {k: (v["mass"], v["com"], v["inertia"])
                                                                       for k, v in exact.items()}).compile())):
        r = evaluate(ref, run(m), kinds, tau)
        rg = r["rigid"]
        r["roundoff"] = {"M_abs": rg["M"]["abs_all"]["worst"] <= FR3_TOL["M_abs"],
                         "g_abs": rg["g"]["abs_all"]["worst"] <= FR3_TOL["g_abs"],
                         "c_abs": rg["c"]["abs_all"]["worst"] <= FR3_TOL["c_abs"],
                         "ddq_rel": rg["ddq"]["rel_norm"]["worst"] <= FR3_TOL["ddq_rel"]}
        r["rounding_bound"] = {k: rg[k]["rel_norm"]["worst"] <= FR3_TOL["rounding_rel"] for k in ("M", "g", "c")}
        r["rounding_bound"]["ddq"] = rg["ddq"]["rel_norm"]["worst"] <= FR3_TOL["rounding_ddq_rel"]
        out[name] = r
    lf = inv.libfranka_inventory(urdf, files)
    res = {"protocol": "docs/design/official_dynamics.md, Phase 2 protocol", "inputs": input_digests(),
           "pinocchio": pin.__version__, "reference": "libfranka 0.21.3 RobotModel at zero load, replicated",
           "states": {"count": n, "kinds": {k: kinds.count(k) for k in sorted(set(kinds))}, "seed": FR3_SEED},
           "torques": {"seed": FR3_SEED + 1, "draws_per_state": 1, "fraction_of_effort": TAU_FRACTION},
           "coriolis_matrix_vs_rnea_minus_g_max_abs": cdiff, "tolerance": FR3_TOL,
           "candidates": out, "limits": lf["limits"],
           "F1_packaged_model": {"file": "python/mj_franka/models/fr3/fr3_flange.xml",
                                 "sha256": inv.sha256(flange.read_bytes()), "note": F1_NOTE}}
    write(args.out, res)


# ---------------------------------------------------------------- report

BEGIN, END = "<!-- phase2:begin (bench/official_dynamics_eval.py report) -->", "<!-- phase2:end -->"
ROWS = (("rigid", "M", "M (kg m²)"), ("rigid", "g", "g (N m)"), ("rigid", "g_alt", "g_alt (N m)"),
        ("rigid", "c", "C·dq (N m)"), ("rigid", "ddq", "ddq (rad/s²)"),
        ("with_armature", "M", "M + armature"), ("with_armature", "ddq", "ddq with armature"))


def table(c, kinds_note=""):
    out = ["| quantity | abs: median | p95 | worst | rel: median | p95 | worst | worst state |",
           "| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |"]
    for part, q, label in ROWS:
        if q not in c[part]:
            continue
        a, r = c[part][q]["abs_norm"], c[part][q]["rel_norm"]
        out.append(f"| {label} | {a['median']:.3g} | {a['p95']:.3g} | {a['worst']:.3g} | {r['median']:.3g} "
                   f"| {r['p95']:.3g} | {r['worst']:.3g} | {r['worst_state']} ({r['worst_kind']}) |")
    return "\n".join(out)


def report(args):
    prov, pa, fr = (json.loads(Path(x).read_text()) for x in (args.provenance, args.panda, args.fr3))
    w = []
    ro = prov["rotor_inertia"]
    e = prov["fer_urdf_vs_reference_max_abs"]
    w.append("#### Provenance checks\n")
    w.append(f"- The 32 random states regenerate bit for bit: {prov['states']['random_regenerated_bit_for_bit']}.")
    w.append(f"- `fer.urdf` in Pinocchio against the reference: M {e['M']:.2g}, g {e['g']:.2g}, "
             f"g_alt {e['g_alt']:.2g}, C·dq {e['c']:.2g}, flange pose {e['flange_pose']:.2g}.")
    w.append(f"- The flange pose from franka_description 2.9.0's `fer` kinematics against the reference: "
             f"{prov['flange_pose_franka_description_2_9_0_vs_reference_max_abs']:.2g}.")
    w.append(f"- fer-model-fit's prior equals the packaged Panda's inertials: {prov['prior_is_packaged_panda']}.")
    w.append("- **Rotor inertia.**")
    w.append("  - Minimum M diagonal over the states: "
             + ", ".join(f"{x:.4g}" for x in ro["M_diag_min_over_states"]) + ".")
    w.append("  - Reflected inertia (motor_inertia × gear_ratio²): "
             + ", ".join(f"{x:.4g}" for x in ro["reflected_motor_inertia_times_gear_ratio_squared"]) + ".")
    w.append(f"  - Regressor rank: {ro['regressor_rank_links']} for the links alone, "
             f"{ro['regressor_rank_links_plus_armature']} with armature.")
    w.append("  - Each armature column's residual against all other columns: "
             + ", ".join(f"{x:.2g}" for x in ro["armature_column_residual_vs_others"])
             + ". Joints 1–2 are not separable.")
    w.append("  - Armature estimates: " + ", ".join(f"{x:.2g}" for x in ro["armature_estimate_min_norm"])
             + f", with a fit residual of {ro['fit_residual_max']:.2g}.")
    w.append(f"  - With the reflected armature forced into the fit, the residual is "
             f"{ro['residual_with_reflected_armature_forced']:.3g}.\n")
    w.append("#### Panda candidates against the reference\n")
    w.append("Each table gives errors per state: abs is ‖Δ‖ (Frobenius for M), rel is ‖Δ‖/‖ref‖. "
             f"There are {pa['states']['count']} states; ddq uses {pa['torques']['draws_per_state']} torque draws "
             "per state. Per-entry and per-joint errors are in the JSON.\n")
    names = {"P1_packaged": "P1, packaged Panda (held out)",
             "P2_fer_link4_projected": "P2, franka_description 2.9.0 `fer`, link4 projected (held out)",
             "P3_franka_rs_in_sample": "P3, franka-rs `fer.urdf` (in-sample only)",
             "P3p_franka_rs_projected_in_sample": "P3p, franka-rs projected (in-sample only)",
             "NC_hand_counted": "NC, packaged Panda with hand: negative control (held out)"}
    for k, label in names.items():
        c = pa["candidates"][k]
        v = c["verdict"]
        failed = [x for x, ok in v["checks"].items() if not ok]
        w.append(f"**{label}.** Armature {', '.join(f'{x:g}' for x in c['armature'])}. "
                 f"Agrees: **{'yes' if v['agrees'] else 'no'}**"
                 + (f" (fails {', '.join(failed)})" if failed else "")
                 + f"; identical to round-off: {'yes' if v['identical_to_roundoff'] else 'no'}.\n")
        w.append(table(c) + "\n")
        if k == "P2_fer_link4_projected":
            pj, mp = c["projection"], c["mujoco_vs_pinocchio_max_abs"]
            w.append("The link4 projection:")
            w.append("- principal moments " + ", ".join(f"{x:.6g}" for x in pj["principal_before"]) + " → "
                     + ", ".join(f"{x:.6g}" for x in pj["principal_after"]) + ";")
            w.append(f"- each moment moved by {pj['principal_change'][0]:+.4g}, {pj['principal_change'][1]:+.4g} "
                     f"and {pj['principal_change'][2]:+.4g} kg m², eigenvectors kept;")
            w.append(f"- ‖ΔI‖_F = {pj['dI_frobenius']:.4g} kg m², {pj['dI_rel_frobenius'] * 100:.2f}% of ‖I‖_F;")
            w.append("- ΔI (xx yy zz xy xz yz) = " + " ".join(f"{x:.4g}" for x in pj["dI"]) + ".")
            w.append(f"\nMuJoCo against Pinocchio for P2, max abs: M {mp['M']:.2g}, g {mp['g']:.2g}, "
                     f"g_alt {mp['g_alt']:.2g}, C·dq {mp['c']:.2g}.\n")
        if k == "P1_packaged":
            w.append(f"Packaged gravcomp against gravcomp 0, max |Δ qfrc_bias|: "
                     f"{c['gravcomp_effect_on_qfrc_bias']:.2g}.\n")
    w.append("#### Physical feasibility (per link: mass, PD, triangle, min pseudo-inertia eigenvalue)\n")
    w.append("| link | fer 2.9.0 | P2 | P3 franka-rs | P3p |")
    w.append("| --- | --- | --- | --- | --- |")
    F = pa["feasibility"]
    for i in range(1, 8):
        cells = []
        for k in ("fer_2_9_0_unprojected", "P2_fer_link4_projected", "P3_franka_rs", "P3p_franka_rs_projected"):
            x = F[k][f"link{i}"]
            cells.append(f"{x['mass']:.4g} kg, PD {'y' if x['positive_definite'] else 'NO'}, "
                         f"tri {'y' if x['triangle'] else 'NO'}, {x['pseudo_inertia_min_eigenvalue']:.2g}")
        w.append(f"| link{i} | " + " | ".join(cells) + " |")
    w.append("\nP3 principal moments (kg m²): " + "; ".join(
        f"link{i} " + ", ".join(f"{x:.3g}" for x in F['P3_franka_rs'][f'link{i}']['principal']) for i in range(1, 8)) + ".\n")
    w.append("#### FR3 against libfranka 0.21.3's RobotModel (Pinocchio "
             f"{fr['pinocchio']}, `test/fr3.urdf`)\n")
    w.append(f"{fr['states']['count']} states: " + ", ".join(f"{v} {k}" for k, v in fr["states"]["kinds"].items())
             + f". C·dq from the Coriolis matrix against RNEA − g: {fr['coriolis_matrix_vs_rnea_minus_g_max_abs']:.2g}.\n")
    if "F1_packaged_model" in fr:
        f1 = fr["F1_packaged_model"]
        w.append(f"F1 is `{f1['file']}` (sha256 `{f1['sha256'][:12]}…`). {f1['note']}\n")
    for k, label in (("F1_packaged", "F1, packaged FR3"), ("F2_exact_yaml", "F2, exact `fr3/inertials.yaml`")):
        c = fr["candidates"][k]
        w.append(f"**{label}.** Armature {', '.join(f'{x:g}' for x in c['armature'])}. "
                 f"Round-off tolerance: {'pass' if all(c['roundoff'].values()) else 'fail ' + str([x for x, ok in c['roundoff'].items() if not ok])}; "
                 f"6-digit rounding bound: {'pass' if all(c['rounding_bound'].values()) else 'fail'}.\n")
        w.append(table(c) + "\n")
    text = Path(args.doc).read_text()
    a, b = text.index(BEGIN) + len(BEGIN), text.index(END)
    tmp = Path(args.doc).with_name(Path(args.doc).name + ".part")
    tmp.write_text(text[:a] + "\n" + "\n".join(w) + "\n" + text[b:])
    tmp.replace(args.doc)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("provenance", "panda", "fr3"):
        p = sub.add_parser(name)
        p.add_argument("--out", required=True)
    p = sub.add_parser("report")
    for k in ("provenance", "panda", "fr3", "doc"):
        p.add_argument(f"--{k}", required=True)
    args = ap.parse_args()
    {"provenance": provenance, "panda": panda, "fr3": fr3, "report": report}[args.cmd](args)


if __name__ == "__main__":
    main()
