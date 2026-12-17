"""Franka's published dynamics against the packaged models (#115, docs/design/official_dynamics.md).

    python bench/official_dynamics.py inventory --out J [--doc D]

inventory compares, for both arms (Panda = franka_description "fer", FR3 = "fr3") and the Franka
Hand, the packaged models' compiled body inertials, body frames and joint parameters with
franka_description's (robots/<arm>/{inertials,kinematics,joint_limits,dynamics}.yaml,
end_effectors/franka_hand/inertials.yaml, composed as its xacros compose them), and the FR3
against libfranka's test fixture test/fr3.urdf. Every inertia is compared as the full tensor about
the centre of mass, expressed in Franka's link frame. It writes J (plain-type JSON, with the
digest of every input) and, with --doc, replaces the generated block of D. Two runs give the same
bytes.

The study's own dependency (PyYAML, for its line-numbered nodes) is not mj_franka's:
bench/official_dynamics-requirements.txt pins it with mujoco and numpy.
"""

import argparse
import hashlib
import io
import json
import math
import re
import sys
import tarfile
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import make_panda_model as panda_tool  # noqa: E402  (the franka_description pin and its digest)

TAR = ROOT / ".cache" / f"franka_description-{panda_tool.FRANKA_DESCRIPTION}.tar.gz"
PACKAGED = ROOT / "python" / "mj_franka" / "models"
LIBFRANKA = "0.21.3"
LIBFRANKA_URDF_URL = (f"https://raw.githubusercontent.com/frankarobotics/libfranka/{LIBFRANKA}"
                      "/test/fr3.urdf")
LIBFRANKA_URDF_SHA256 = "86cc04711b376a1a0760f5572cebd27aa92e70b357dbeb4709282650799295f9"
LIBFRANKA_URDF = ROOT / ".cache" / f"libfranka-{LIBFRANKA}-test-fr3.urdf"
MUJOCO = "3.14.0"
ARMS = {"panda": "fer", "fr3": "fr3"}  # packaged name: franka_description robot_type
VARIANTS = ("", "_flange", "_visual", "_flange_visual")
LINKS = [f"link{i}" for i in range(8)]
JOINTS = [f"joint{i}" for i in range(1, 8)]
HAND = {"hand": "hand", "leftfinger": "left_finger", "rightfinger": "right_finger"}  # Franka: packaged
BEGIN, END = "<!-- inventory:begin (bench/official_dynamics.py) -->", "<!-- inventory:end -->"
# The issue's sums of links 1-7 (kg), reproduced here as a sanity check.
ISSUE_SUMS = {"panda": (16.062132, 13.785930)}
SIG = 12  # significant digits written


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def plain(x):
    """JSON-ready plain types, floats to SIG significant digits (deterministic across runs)."""
    if isinstance(x, dict):
        return {str(k): plain(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [plain(v) for v in x]
    if isinstance(x, np.ndarray):
        return plain(x.tolist())
    if isinstance(x, (bool, np.bool_)):
        return bool(x)
    if isinstance(x, (int, np.integer)):
        return int(x)
    if isinstance(x, (float, np.floating)):
        v = float(f"{float(x):.{SIG}g}")
        return 0.0 if v == 0 else v
    return x


# ---------------------------------------------------------------- rotations


def rpy_matrix(r, p, y):
    """URDF's fixed-axis roll-pitch-yaw: R = Rz(y) Ry(p) Rx(r)."""
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def quat_matrix(q):
    m = np.zeros(9)
    mujoco.mju_quat2Mat(m, np.asarray(q, float))
    return m.reshape(3, 3)


def angle(R):
    """Rotation angle (deg), from atan2 of the skew and symmetric parts (accurate near 0)."""
    s = np.linalg.norm([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / 2
    return math.degrees(math.atan2(s, (np.trace(R) - 1) / 2))


def pose(p, R):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, p
    return T


def frame_diff(Ta, Tb):
    """(translation mm, rotation deg) between two poses."""
    return (float(np.linalg.norm(Ta[:3, 3] - Tb[:3, 3]) * 1e3),
            angle(Ta[:3, :3].T @ Tb[:3, :3]))


def tensor(xx, yy, zz, xy, xz, yz):
    return np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]], float)


def entries(I):
    return [I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]]  # xx yy zz xy xz yz


def physical(I):
    """Positive definite and satisfying the triangle inequality (MuJoCo's own check)."""
    ev = np.linalg.eigvalsh(I)
    return bool(ev.min() > 0 and ev[0] + ev[1] >= ev[2] - 1e-12 * ev[2]), sorted(ev.tolist())


def mujoco_accepts(mass, I):
    """Whether MuJoCo compiles this inertial as given, and if not, the principal moments its
    balanceinertia="true" substitutes."""
    values = " ".join(repr(float(v)) for v in entries(I))
    xml = (f'<mujoco><worldbody><body><joint/><inertial pos="0 0 0" mass="{float(mass)!r}" '
           f'fullinertia="{values}"/></body></worldbody></mujoco>')
    try:
        mujoco.MjModel.from_xml_string(xml)
    except ValueError as e:
        if "inertia must satisfy" not in str(e):
            raise
        m = mujoco.MjModel.from_xml_string(xml.replace("<mujoco>", '<mujoco><compiler balanceinertia="true"/>'))
        return False, sorted(m.body_inertia[1].tolist())
    return True, None


# ---------------------------------------------------------------- sources


def tar_members():
    if not TAR.exists() or sha256(TAR.read_bytes()) != panda_tool.FRANKA_DESCRIPTION_SHA256:
        panda_tool.srdf_pairs()  # fetches and checks the pinned tarball
    data = TAR.read_bytes()
    if sha256(data) != panda_tool.FRANKA_DESCRIPTION_SHA256:
        raise SystemExit(f"{TAR}: digest {sha256(data)}")
    with tarfile.open(fileobj=io.BytesIO(data)) as t:
        return {m.name.split("/", 1)[1]: t.extractfile(m).read()
                for m in t.getmembers() if m.isfile()}


def libfranka_urdf():
    if not LIBFRANKA_URDF.exists() or sha256(LIBFRANKA_URDF.read_bytes()) != LIBFRANKA_URDF_SHA256:
        print(f"fetching {LIBFRANKA_URDF_URL}", file=sys.stderr)
        with urllib.request.urlopen(LIBFRANKA_URDF_URL, timeout=120) as response:
            data = response.read()
        if sha256(data) != LIBFRANKA_URDF_SHA256:
            raise SystemExit(f"libfranka {LIBFRANKA} test/fr3.urdf: digest {sha256(data)}")
        LIBFRANKA_URDF.parent.mkdir(parents=True, exist_ok=True)
        part = LIBFRANKA_URDF.with_name(LIBFRANKA_URDF.name + ".part")
        part.write_bytes(data)
        part.replace(LIBFRANKA_URDF)
    data = LIBFRANKA_URDF.read_bytes()
    if sha256(data) != LIBFRANKA_URDF_SHA256:
        raise SystemExit(f"{LIBFRANKA_URDF}: digest {sha256(data)}")
    return data.decode()


def yaml_tree(text, rel):
    """The YAML as nested dicts of (scalar text, "file:line"), the numbers parsed by us, not by
    YAML 1.1's implicit typing."""
    def walk(node):
        if isinstance(node, yaml.MappingNode):
            return {k.value: walk(v) for k, v in node.value}
        if isinstance(node, yaml.ScalarNode):
            return node.value, f"{rel}:{node.start_mark.line + 1}"
        raise SystemExit(f"{rel}: unexpected node {node.tag}")
    return walk(yaml.compose(text, Loader=yaml.SafeLoader))


def num(leaf):
    return float(leaf[0])


def vec(leaf):
    v = [float(s) for s in leaf[0].split()]
    if len(v) != 3:
        raise SystemExit(f"{leaf[1]}: three numbers expected, got {leaf[0]!r}")
    return v


def line_of(text, offset, rel):
    return f"{rel}:{text.count(chr(10), 0, offset) + 1}"


XACRO_EXPR = {"0": 0.0, "${pi}": math.pi, "${-pi/4}": -math.pi / 4}


def xacro_triplet(s, where):
    out = []
    for tok in s.split():
        if tok in XACRO_EXPR:
            out.append(XACRO_EXPR[tok])
        else:
            try:
                out.append(float(tok))
            except ValueError:
                raise SystemExit(f"{where}: unexpected xacro value {tok!r}") from None
    return out


def xacro_facts(files):
    """What the xacros compose: arm joint axes, the hand's mounting, the fingers' joints."""
    facts = {}
    rel = "robots/common/franka_arm.xacro"
    text = files[rel].decode()
    axes = {}
    for m in re.finditer(r'<joint name="\$\{prefix\}(joint\d)" type="(\w+)">(.*?)</joint>', text, re.S):
        a = re.search(r'<axis xyz="([^"]+)"', m.group(3))
        axes[m.group(1)] = {"type": m.group(2), "axis": xacro_triplet(a.group(1), rel) if a else None,
                            "origin": "kinematics.yaml " + m.group(1), "at": line_of(text, m.start(), rel)}
    if sorted(axes) != [f"joint{i}" for i in range(1, 9)]:
        raise SystemExit(f"{rel}: joints {sorted(axes)}")
    facts["arm_joints"] = axes
    for arm in ARMS.values():
        rel = f"robots/{arm}/{arm}.urdf.xacro"
        text = files[rel].decode()
        m = re.search(r'<xacro:arg name="rpy_ee" default="([^"]+)"/>', text)
        x = re.search(r'<xacro:arg name="xyz_ee" default="([^"]+)"/>', text)
        facts[f"{arm}_ee"] = {"rpy": xacro_triplet(m.group(1), rel), "rpy_at": line_of(text, m.start(), rel),
                              "xyz": xacro_triplet(x.group(1), rel), "xyz_at": line_of(text, x.start(), rel)}
    rel = "robots/common/franka_robot.xacro"
    text = files[rel].decode()
    m = re.search(r"value=\"\$\{'([^']+)' if ee_id == 'franka_hand'", text)
    facts["hand_tcp"] = {"xyz": xacro_triplet(m.group(1), rel), "rpy": [0.0, 0.0, 0.0],
                         "at": line_of(text, m.start(), rel)}
    rel = "end_effectors/common/franka_hand.xacro"
    text = files[rel].decode()
    fingers = {}
    for m in re.finditer(r'<joint name="\$\{ee_prefix\}(finger_joint\d)" type="(\w+)">(.*?)</joint>', text, re.S):
        body = m.group(3)
        o = re.search(r'<origin xyz="([^"]+)" rpy="([^"]+)" />', body)
        a = re.search(r'<axis xyz="([^"]+)" />', body)
        lim = re.search(r'<limit effort="([^"]+)" lower="([^"]+)" upper="([^"]+)" velocity="([^"]+)" />', body)
        d = re.search(r'<dynamics damping="([^"]+)" />', body)
        fingers[m.group(1)] = {
            "type": m.group(2), "xyz": xacro_triplet(o.group(1), rel), "rpy": xacro_triplet(o.group(2), rel),
            "axis": xacro_triplet(a.group(1), rel), "effort": float(lim.group(1)), "lower": float(lim.group(2)),
            "upper": float(lim.group(3)), "velocity": float(lim.group(4)), "damping": float(d.group(1)),
            "mimic": "<mimic" in body, "at": line_of(text, m.start(), rel)}
    if sorted(fingers) != ["finger_joint1", "finger_joint2"]:
        raise SystemExit(f"{rel}: finger joints {sorted(fingers)}")
    facts["finger_joints"] = fingers
    rel = "robots/common/utils.xacro"
    text = files[rel].decode()
    if '<origin rpy="${link_inertials.origin.rpy}" xyz="${link_inertials.origin.xyz}" />' not in text:
        raise SystemExit(f"{rel}: the inertial origin is no longer the yaml's")
    return facts


# ---------------------------------------------------------------- Franka's model


def franka_inertial(entry):
    rpy = vec(entry["origin"]["rpy"])
    R = rpy_matrix(*rpy)
    I = entry["inertia"]
    Ii = tensor(num(I["xx"]), num(I["yy"]), num(I["zz"]), num(I["xy"]), num(I["xz"]), num(I["yz"]))
    return {"mass": num(entry["mass"]), "com": vec(entry["origin"]["xyz"]),
            "inertia": R @ Ii @ R.T,  # about the COM, in the link frame (URDF <inertial>)
            "origin_rpy": rpy, "inertial_at": entry["mass"][1]}


def franka_model(arm, files, facts):
    """Franka's links: inertial in the link frame, and the link's pose in its parent at q = 0."""
    y = {k: yaml_tree(files[f"robots/{arm}/{k}.yaml"].decode(), f"robots/{arm}/{k}.yaml")
         for k in ("inertials", "kinematics", "joint_limits", "dynamics")}
    hy = yaml_tree(files["end_effectors/franka_hand/inertials.yaml"].decode(),
                   "end_effectors/franka_hand/inertials.yaml")
    links = {}
    for i, name in enumerate(LINKS):
        if i == 0:
            parent, T, at = None, np.eye(4), "base_joint (identity)"
        else:
            k = y["kinematics"][f"joint{i}"]["kinematic"]
            T = pose([num(k[c]) for c in "xyz"], rpy_matrix(num(k["roll"]), num(k["pitch"]), num(k["yaw"])))
            parent, at = LINKS[i - 1], k["x"][1]
        links[name] = {"parent": parent, "T": T, "at": at, **franka_inertial(y["inertials"][name])}
    k = y["kinematics"]["joint8"]["kinematic"]
    links["link8"] = {"parent": "link7", "at": k["x"][1], "mass": 0.0,
                      "T": pose([num(k[c]) for c in "xyz"],
                                rpy_matrix(num(k["roll"]), num(k["pitch"]), num(k["yaw"])))}
    ee = facts[f"{arm}_ee"]
    links["hand"] = {"parent": "link8", "T": pose(ee["xyz"], rpy_matrix(*ee["rpy"])), "at": ee["rpy_at"],
                     **franka_inertial(hy["hand"])}
    for f, j in (("leftfinger", "finger_joint1"), ("rightfinger", "finger_joint2")):
        fj = facts["finger_joints"][j]
        links[f] = {"parent": "hand", "T": pose(fj["xyz"], rpy_matrix(*fj["rpy"])), "at": fj["at"],
                    "axis": fj["axis"], **franka_inertial(hy[f])}
    tcp = facts["hand_tcp"]
    links["hand_tcp"] = {"parent": "hand", "T": pose(tcp["xyz"], rpy_matrix(*tcp["rpy"])), "at": tcp["at"],
                         "mass": 0.0}
    return links, y


def world_poses(links, opening=0.0):
    """Each Franka link's pose at q = 0, fingers opened by `opening` each (along their y axes)."""
    out = {}
    for name in links:  # parents precede children
        L = links[name]
        T = L["T"] if L["parent"] is None else out[L["parent"]] @ L["T"]
        if "axis" in L:
            T = T @ pose(opening * np.asarray(L["axis"]), np.eye(3))
        out[name] = T
    return out


# ---------------------------------------------------------------- packaged models


def compile_model(path):
    return mujoco.MjModel.from_xml_path(str(path))


def body_inertial(m, b):
    R = quat_matrix(m.body_iquat[b])
    return {"mass": float(m.body_mass[b]), "com": m.body_ipos[b].copy(),
            "inertia": R @ np.diag(m.body_inertia[b]) @ R.T}


def packaged_world(m, opening=0.0):
    d = mujoco.MjData(m)
    d.qpos[:] = 0
    for j in ("finger_joint1", "finger_joint2"):
        jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)
        if jid >= 0:
            d.qpos[m.jnt_qposadr[jid]] = opening
    mujoco.mj_kinematics(m, d)
    return {m.body(b).name: pose(d.xpos[b].copy(), d.xmat[b].reshape(3, 3).copy()) for b in range(m.nbody)}


def xml_line(text, pattern, rel):
    m = re.search(pattern, text)
    return line_of(text, m.start(), rel) if m else None


def express(inert, T_from, T_to):
    """An inertial given in frame T_from, expressed in frame T_to (both world poses)."""
    Tr = np.linalg.inv(T_to) @ T_from
    R = Tr[:3, :3]
    return {"mass": inert["mass"], "com": Tr[:3, :3] @ np.asarray(inert["com"]) + Tr[:3, 3],
            "inertia": R @ inert["inertia"] @ R.T}


def composite(parts):
    """Total mass, COM and inertia about that COM of inertials already in one frame."""
    mass = sum(p["mass"] for p in parts)
    com = sum(p["mass"] * np.asarray(p["com"]) for p in parts) / mass
    I = np.zeros((3, 3))
    for p in parts:
        r = np.asarray(p["com"]) - com
        I += p["inertia"] + p["mass"] * (r @ r * np.eye(3) - np.outer(r, r))
    return {"mass": mass, "com": com, "inertia": I}


def compare(prev, up):
    dI = prev["inertia"] - up["inertia"]
    ok_p, ev_p = physical(prev["inertia"]) if prev["mass"] > 0 else (None, None)
    ok_u, ev_u = physical(up["inertia"])
    return {
        "mass": {"previous": prev["mass"], "upstream": up["mass"], "abs": prev["mass"] - up["mass"],
                 "rel": (prev["mass"] - up["mass"]) / up["mass"]},
        "com": {"previous": prev["com"], "upstream": up["com"],
                "diff_mm": float(np.linalg.norm(np.asarray(prev["com"]) - np.asarray(up["com"])) * 1e3)},
        "inertia": {"previous": entries(prev["inertia"]), "upstream": entries(up["inertia"]),
                    "max_abs": float(np.abs(dI).max()),
                    "rel_frobenius": float(np.linalg.norm(dI) / np.linalg.norm(up["inertia"])),
                    "previous_physical": ok_p, "previous_principal": ev_p,
                    "upstream_physical": ok_u, "upstream_principal": ev_u,
                    **dict(zip(("upstream_mujoco_compiles", "upstream_balanceinertia_principal"),
                               mujoco_accepts(up["mass"], up["inertia"])))},
    }


def arm_inventory(name, files, facts):
    arm = ARMS[name]
    links, y = franka_model(arm, files, facts)
    rels = {v: f"python/mj_franka/models/{name}/{name}{v}.xml" for v in VARIANTS}
    texts = {v: (ROOT / r).read_text() for v, r in rels.items()}
    models = {v: compile_model(ROOT / r) for v, r in rels.items()}
    m = models[""]
    text, rel = texts[""], rels[""]
    W = packaged_world(m)
    Wf = world_poses(links)
    bid = {m.body(b).name: b for b in range(m.nbody)}

    # Bodies: the packaged inertial, in Franka's link frame, against Franka's.
    bodies = {}
    for fname in LINKS + list(HAND):
        pname = HAND.get(fname, fname)
        b = bid[pname]
        prev = express(body_inertial(m, b), W[pname], Wf[fname])
        up = links[fname]
        bodies[fname] = {"packaged_body": pname, "upstream_at": up["inertial_at"],
                         "packaged_at": xml_line(text, rf'<body name="{pname}"', rel), **compare(prev, up)}

    # Frames: each body's pose in its parent, packaged against Franka's.
    frames = {}
    for fname in LINKS + list(HAND):
        pname = HAND.get(fname, fname)
        b = bid[pname]
        parent_p = m.body(m.body_parentid[b]).name
        Tp = pose(m.body_pos[b], quat_matrix(m.body_quat[b]))
        L = links[fname]
        Tu, uparent = L["T"], L["parent"]
        if fname == "hand":  # Franka: link7 -> link8 (joint8) -> hand (rpy_ee)
            Tu, uparent = links["link8"]["T"] @ L["T"], "link7"
        if parent_p == "base":  # the packaged FR3's extra body between world and link0
            Tp, parent_p = pose(m.body_pos[bid["base"]], quat_matrix(m.body_quat[bid["base"]])) @ Tp, "world"
        dt, dr = frame_diff(Tp, Tu)
        frames[fname] = {"packaged": {"parent": parent_p, "pos": m.body_pos[b], "quat": m.body_quat[b]},
                         "upstream": {"parent": uparent or "world", "xyz": Tu[:3, 3],
                                      "R": Tu[:3, :3], "at": L["at"]},
                         "diff_mm": dt, "diff_deg": dr}
    # Sites against Franka's frames: flange (bare-flange variant) = link8, grasp = hand_tcp.
    sites = {}
    mf = models["_flange"]
    s = mujoco.mj_name2id(mf, mujoco.mjtObj.mjOBJ_SITE, "flange")
    Tp = pose(mf.site_pos[s], quat_matrix(mf.site_quat[s]))
    sites["flange"] = {"packaged": {"body": mf.body(mf.site_bodyid[s]).name, "pos": mf.site_pos[s],
                                    "quat": mf.site_quat[s]},
                       "upstream": {"frame": "link8 in link7", "at": links["link8"]["at"]},
                       **dict(zip(("diff_mm", "diff_deg"), frame_diff(Tp, links["link8"]["T"])))}
    s = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "grasp")
    Tp = pose(m.site_pos[s], quat_matrix(m.site_quat[s]))
    sites["grasp"] = {"packaged": {"body": m.body(m.site_bodyid[s]).name, "pos": m.site_pos[s],
                                   "quat": m.site_quat[s]},
                      "upstream": {"frame": "hand_tcp in hand", "at": links["hand_tcp"]["at"]},
                      **dict(zip(("diff_mm", "diff_deg"), frame_diff(Tp, links["hand_tcp"]["T"])))}

    # Joints.
    joints = {}
    for i, j in enumerate(JOINTS, 1):
        jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)
        dof = m.jnt_dofadr[jid]
        aid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, f"actuator{i}")
        lim = y["joint_limits"][j]
        dyn = y["dynamics"][j]["dynamic"]
        jl = xml_line(text, rf'<joint name="{j}"', rel)
        own = re.search(rf'<joint name="{j}"[^>]*range=', text)
        range_at = jl if own else xml_line(text, r'<joint [^>]*axis="0 0 1" range=', rel)
        joints[j] = {
            "packaged": {"axis": m.jnt_axis[jid], "anchor": m.jnt_pos[jid], "range": m.jnt_range[jid],
                         "range_at": range_at, "at": jl,
                         "armature": m.dof_armature[dof], "damping": m.dof_damping[dof],
                         "frictionloss": m.dof_frictionloss[dof],
                         "ctrlrange": m.actuator_ctrlrange[aid], "forcerange": m.actuator_forcerange[aid],
                         "forcelimited": bool(m.actuator_forcelimited[aid])},
            "upstream": {
                "axis": facts["arm_joints"][j]["axis"], "axis_at": facts["arm_joints"][j]["at"],
                "lower": num(lim["limit"]["lower"]), "upper": num(lim["limit"]["upper"]),
                "velocity": num(lim["limit"]["velocity"]), "effort": num(lim["limit"]["effort"]),
                "limits_at": lim["limit"]["lower"][1],
                "position_based_velocity_limits": (
                    {k: num(v) for k, v in lim["position_based_velocity_limits"].items()}
                    if "position_based_velocity_limits" in lim else None),
                "dynamics": {k: num(v) for k, v in dyn.items()}, "dynamics_at": dyn["damping"][1],
                "motor_inertia_times_gear_ratio_squared":
                    num(dyn["motor_inertia"]) * num(dyn["gear_ratio"]) ** 2},
            "frame": frames[LINKS[i]],
        }
    fingers = {}
    for j, f in (("finger_joint1", "leftfinger"), ("finger_joint2", "rightfinger")):
        jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)
        dof = m.jnt_dofadr[jid]
        aid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "finger" + j[-1])
        fingers[j] = {"packaged": {"type": int(m.jnt_type[jid]), "axis": m.jnt_axis[jid], "range": m.jnt_range[jid],
                                   "armature": m.dof_armature[dof], "damping": m.dof_damping[dof],
                                   "frictionloss": m.dof_frictionloss[dof],
                                   "ctrlrange": m.actuator_ctrlrange[aid],
                                   "coupling": "equality joint (finger_joint1 = finger_joint2)"
                                   if m.neq else None},
                      "upstream": facts["finger_joints"][j], "frame": frames[f]}

    # The hand assembly (hand + both fingers) about its COM in the hand frame, at two openings.
    assembly = {}
    for w in (0.0, 0.04):
        Wp, Wu = packaged_world(m, w), world_poses(links, w)
        prev = composite([express(body_inertial(m, bid[HAND[f]]), Wp[HAND[f]], Wu["hand"]) for f in HAND])
        up = composite([express(links[f], Wu[f], Wu["hand"]) for f in HAND])
        assembly[f"opening_{w:g}"] = compare(prev, up)

    # Variants: identical inertials and joint parameters for the bodies they share?
    variants = {}
    for v in VARIANTS[1:]:
        mv = models[v]
        names = [mv.body(b).name for b in range(mv.nbody)]
        same = True
        for nm in names:
            a, b = bid[nm], mujoco.mj_name2id(mv, mujoco.mjtObj.mjOBJ_BODY, nm)
            for f in ("body_mass", "body_ipos", "body_iquat", "body_inertia", "body_pos", "body_quat"):
                same &= bool(np.array_equal(getattr(m, f)[a], getattr(mv, f)[b]))
        for jn in [mv.joint(k).name for k in range(mv.njnt)]:
            a, b = (mujoco.mj_name2id(x, mujoco.mjtObj.mjOBJ_JOINT, jn) for x in (m, mv))
            da, db = m.jnt_dofadr[a], mv.jnt_dofadr[b]
            same &= bool(np.array_equal(m.jnt_range[a], mv.jnt_range[b])
                         and m.dof_armature[da] == mv.dof_armature[db]
                         and m.dof_damping[da] == mv.dof_damping[db]
                         and m.dof_frictionloss[da] == mv.dof_frictionloss[db])
        spec = mujoco.MjSpec.from_file(str(ROOT / rels[v]))  # geoms with their class defaults
        visual = [(gm.mass, gm.density) for gm in spec.geoms if gm.group == 2]
        variants[f"{name}{v}"] = {"bodies": len(names), "identical_to_" + name: same,
                                  "visual_geoms": len(visual),
                                  "visual_geom_mass_max": max((x[0] for x in visual), default=0.0),
                                  "visual_geom_density_max": max((x[1] for x in visual), default=0.0)}

    moving = {k: sum(bodies[f"link{i}"]["mass"][k] for i in range(1, 8)) for k in ("previous", "upstream")}
    return {"franka_robot_type": arm, "packaged": rels, "bodies": bodies, "frames": frames, "sites": sites,
            "joints": joints, "fingers": fingers, "hand_assembly": assembly, "variants": variants,
            "moving_links_mass": moving}


# ---------------------------------------------------------------- libfranka's fixture


def libfranka_inventory(urdf_text, files):
    rel = f"libfranka {LIBFRANKA} test/fr3.urdf"
    root = ET.fromstring(urdf_text)
    lines = urdf_text.splitlines()

    def at(pattern, start=0):
        for k in range(start, len(lines)):
            if re.search(pattern, lines[k]):
                return k
        raise SystemExit(f"{rel}: {pattern} not found")

    header = next(c for c in lines[:5] if "autogenerated by xacro" in c).strip("<!-|> ").strip()
    y = yaml_tree(files["robots/fr3/inertials.yaml"].decode(), "robots/fr3/inertials.yaml")
    kin = yaml_tree(files["robots/fr3/kinematics.yaml"].decode(), "robots/fr3/kinematics.yaml")
    lim = yaml_tree(files["robots/fr3/joint_limits.yaml"].decode(), "robots/fr3/joint_limits.yaml")
    dyn = yaml_tree(files["robots/fr3/dynamics.yaml"].decode(), "robots/fr3/dynamics.yaml")
    values, rows = [], {}
    for name in LINKS:
        link = root.find(f"link[@name='{name}']")
        inr = link.find("inertial")
        o, mass, I = inr.find("origin"), inr.find("mass"), inr.find("inertia")
        u = y[name]
        if [float(s) for s in o.get("rpy").split()] != [0.0, 0.0, 0.0] or vec(u["origin"]["rpy"]) != [0, 0, 0]:
            raise SystemExit(f"{name}: inertial origin rpy is not zero")
        pairs = [("mass", float(mass.get("value")), num(u["mass"]))]
        pairs += [(f"com_{c}", float(a), b) for c, a, b in zip("xyz", o.get("xyz").split(), vec(u["origin"]["xyz"]))]
        pairs += [(f"i{k}", float(I.get(f"i{k}")), num(u["inertia"][k])) for k in ("xx", "xy", "xz", "yy", "yz", "zz")]
        rows[name] = {k: {"urdf": a, "yaml": b, "equal": a == b} for k, a, b in pairs}
        values += [(name, k, a, b) for k, a, b in pairs]
    inertials = {"count": len(values), "exactly_equal": sum(a == b for _, _, a, b in values),
                 "max_abs_diff": max(abs(a - b) for _, _, a, b in values), "links": rows}

    joints, limits = {}, {}
    for i in range(1, 9):
        j = f"joint{i}"
        el = root.find(f"joint[@name='{j}']")
        o, ax = el.find("origin"), el.find("axis")
        k = kin[j]["kinematic"]
        T_urdf = pose([float(s) for s in o.get("xyz").split()], rpy_matrix(*[float(s) for s in o.get("rpy").split()]))
        T_yaml = pose([num(k[c]) for c in "xyz"], rpy_matrix(num(k["roll"]), num(k["pitch"]), num(k["yaw"])))
        texts_equal = ([float(s) for s in o.get("xyz").split()] == [num(k[c]) for c in "xyz"]
                       and [float(s) for s in o.get("rpy").split()] == [num(k[c]) for c in ("roll", "pitch", "yaw")])
        joints[j] = {"type": el.get("type"), "origin_equal": texts_equal,
                     "diff_mm_deg": frame_diff(T_urdf, T_yaml),
                     "axis": [float(s) for s in ax.get("xyz").split()] if ax is not None else None}
        if i == 8:
            continue
        jl = at(rf'<joint name="{j}"')
        L, sc = el.find("limit"), el.find("safety_controller")
        pb, dy = el.find("position_based_velocity_limits"), el.find("dynamics")
        ul = lim[j]
        limits[j] = {
            "urdf": {"lower": float(L.get("lower")), "upper": float(L.get("upper")),
                     "velocity": float(L.get("velocity")), "effort": float(L.get("effort")),
                     "at": f"{rel}:{at('<limit ', jl) + 1}",
                     "soft_lower": float(sc.get("soft_lower_limit")), "soft_upper": float(sc.get("soft_upper_limit")),
                     "pbvl": {"velocity_offset": float(pb.get("velocity_offset")),
                              "deceleration_limit": float(pb.get("deceleration_limit"))} if pb is not None else None,
                     "dynamics": dict(sorted(dy.attrib.items()))},
            "franka_description": {"lower": num(ul["limit"]["lower"]), "upper": num(ul["limit"]["upper"]),
                                   "velocity": num(ul["limit"]["velocity"]), "effort": num(ul["limit"]["effort"]),
                                   "at": ul["limit"]["lower"][1],
                                   "pbvl": {k2: num(v) for k2, v in ul["position_based_velocity_limits"].items()},
                                   "dynamics": {k2: v[0] for k2, v in dyn[j]["dynamic"].items()}},
        }
    return {"source": rel, "header": header, "inertials": inertials, "joints": joints, "limits": limits}


# ---------------------------------------------------------------- report


def f(x, nd=4):
    return f"{x:.{nd}f}"


def g(x, nd=4):
    return f"{x:.{nd}g}"


def markdown(res):
    out = []
    w = out.append
    s = res["sources"]
    w("### Sources\n")
    w("| source | pin | SHA-256 |")
    w("| --- | --- | --- |")
    w(f"| franka_description | {s['franka_description']['version']} ({s['franka_description']['url']}) "
      f"| `{s['franka_description']['sha256']}` |")
    w(f"| libfranka test/fr3.urdf | {s['libfranka_urdf']['version']} ({s['libfranka_urdf']['url']}) "
      f"| `{s['libfranka_urdf']['sha256']}` |")
    for p, d in s["packaged"].items():
        w(f"| packaged | `{p}` | `{d}` |")
    w(f"\nmujoco {s['mujoco']}, numpy {s['numpy']}, PyYAML {s['pyyaml']}. franka_description files read "
      "(SHA-256 of each tarball member in the JSON): "
      + ", ".join(f"`{k}`" for k in s["franka_description"]["files"]) + ".\n")

    for name, a in res["arms"].items():
        w(f"### {name} (franka_description `{a['franka_robot_type']}`)\n")
        w("Bodies: the packaged inertial expressed in Franka's link frame (full tensor about the COM) "
          "against Franka's. Δ = packaged − Franka. rel F = ‖ΔI‖_F / ‖I_Franka‖_F.\n")
        w("| link | mass pkg (kg) | mass Franka (kg) | Δ (kg) | Δ rel | COM Δ (mm) | max abs ΔI (kg m²) | rel F "
          "| Franka I: A+B≥C | Franka I: MuJoCo compiles | Franka source |")
        w("| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- | --- | --- |")
        for ln, b in a["bodies"].items():
            mm, c, i = b["mass"], b["com"], b["inertia"]
            w(f"| {ln} | {g(mm['previous'], 7)} | {g(mm['upstream'], 7)} | {g(mm['abs'], 3)} | {g(mm['rel'] * 100, 3)}% "
              f"| {g(c['diff_mm'], 3)} | {g(i['max_abs'], 3)} | {g(i['rel_frobenius'], 3)} "
              f"| {'yes' if i['upstream_physical'] else 'NO'} | {'yes' if i['upstream_mujoco_compiles'] else 'NO'} "
              f"| `{b['upstream_at']}` |")
        mv = a["moving_links_mass"]
        w(f"\nLinks 1–7: packaged {mv['previous']:.6f} kg, Franka {mv['upstream']:.6f} kg "
          f"({(mv['previous'] / mv['upstream'] - 1) * 100:+.2f}%).\n")
        w("Hand assembly (hand + both fingers), about its COM in the hand frame:\n")
        w("| fingers open (each) | mass pkg | mass Franka | COM pkg (mm) | COM Franka (mm) | COM Δ (mm) | rel F |")
        w("| --- | ---: | ---: | --- | --- | ---: | ---: |")
        for k, b in a["hand_assembly"].items():
            cp = ", ".join(f"{x * 1e3:.1f}" for x in b["com"]["previous"])
            cu = ", ".join(f"{x * 1e3:.1f}" for x in b["com"]["upstream"])
            w(f"| {k.split('_')[1]} m | {g(b['mass']['previous'], 5)} | {g(b['mass']['upstream'], 5)} | ({cp}) | ({cu}) "
              f"| {f(b['com']['diff_mm'], 2)} | {g(b['inertia']['rel_frobenius'], 3)} |")
        w("\nFrames: each body's pose in its parent, packaged against Franka's (link0: in the world; "
          "hand: in link7, through link8 and the hand mount).\n")
        w("| body | parent | Δ (mm) | Δ (deg) | Franka source |")
        w("| --- | --- | ---: | ---: | --- |")
        for ln, fr in a["frames"].items():
            w(f"| {ln} | {fr['packaged']['parent']} | {g(fr['diff_mm'], 3)} | {g(fr['diff_deg'], 3)} | "
              f"`{fr['upstream']['at']}` |")
        for sn, st in a["sites"].items():
            w(f"| site {sn} ({st['packaged']['body']}) | {st['upstream']['frame']} | {g(st['diff_mm'], 4)} "
              f"| {g(st['diff_deg'], 4)} | `{st['upstream']['at']}` |")
        w("\nJoints: range (rad), packaged `range` and Franka's `joint_limits.yaml`; velocity (rad/s); "
          "effort (N m) as the packaged actuator's forcerange; armature (kg m²), damping (N m s/rad), "
          "frictionloss (N m).\n")
        w("| joint | axis pkg / Franka | range pkg | range Franka | vel. Franka | effort pkg / Franka "
          "| armature | damping | frictionloss | Franka limits at |")
        w("| --- | --- | --- | --- | ---: | --- | ---: | ---: | ---: | --- |")
        for j, d in a["joints"].items():
            p, u = d["packaged"], d["upstream"]
            ax = "=" if np.allclose(p["axis"], u["axis"]) else f"{p['axis']} / {u['axis']}"
            w(f"| {j} | {ax} | [{p['range'][0]:g}, {p['range'][1]:g}] | [{u['lower']:g}, {u['upper']:g}] "
              f"| {u['velocity']:g} | {p['forcerange'][1]:g} / {u['effort']:g} | {p['armature']:g} | {p['damping']:g} "
              f"| {p['frictionloss']:g} | `{u['limits_at']}` |")
        w("")
        w("Franka's `dynamics.yaml` (identical keys for every joint; units stated only for motor_inertia):\n")
        w("| joint | D | K | damping | friction | mu_coulomb | mu_viscous | motor_inertia (kg m²) | gear_ratio "
          "| motor_inertia × gear_ratio² (kg m²) | packaged armature |")
        w("| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |")
        for j, d in a["joints"].items():
            dd = d["upstream"]["dynamics"]
            w(f"| {j} | {dd['D']:g} | {dd['K']:g} | {dd['damping']:g} | {dd['friction']:g} | {dd['mu_coulomb']:g} "
              f"| {dd['mu_viscous']:g} | {dd['motor_inertia']:g} | {dd['gear_ratio']:g} "
              f"| {d['upstream']['motor_inertia_times_gear_ratio_squared']:.5f} | {d['packaged']['armature']:g} |")
        w("")
        w("| finger joint | pkg axis, range, armature, damping | Franka axis, range, damping, effort, velocity | "
          "coupling pkg / Franka |")
        w("| --- | --- | --- | --- |")
        for j, d in a["fingers"].items():
            p, u = d["packaged"], d["upstream"]
            w(f"| {j} | {p['axis']}, [{p['range'][0]:g}, {p['range'][1]:g}], {p['armature']:g}, "
              f"{p['damping']:g} | {u['axis']}, [{u['lower']:g}, {u['upper']:g}], {u['damping']:g}, {u['effort']:g}, "
              f"{u['velocity']:g} (`{u['at']}`) | {p['coupling'] or '-'} / {'mimic' if u['mimic'] else '-'} |")
        w("")
        w("Variants: " + "; ".join(
            f"`{k}` {'identical' if v['identical_to_' + name] else 'DIFFERENT'} inertials, frames and joint "
            f"parameters on its {v['bodies']} bodies ({v['visual_geoms']} visual geoms, max mass, density "
            f"{v['visual_geom_mass_max']:g}, {v['visual_geom_density_max']:g})" for k, v in a["variants"].items()) + ".\n")

    lf = res["libfranka_fr3"]
    w(f"### libfranka {LIBFRANKA} `test/fr3.urdf` against franka_description `fr3`\n")
    w(f"Header: \"{lf['header']}\".\n")
    inn = lf["inertials"]
    w(f"Inertials (links 0–7 × mass, COM xyz, ixx ixy ixz iyy iyz izz): {inn['exactly_equal']} of "
      f"{inn['count']} values exactly equal as parsed floats, max abs difference {inn['max_abs_diff']:g}.\n")
    w("Joint origins: " + ", ".join(
        f"{j} {'equal' if d['origin_equal'] else 'DIFFERENT (%g mm, %g deg)' % tuple(d['diff_mm_deg'])}"
        f"{'' if d['axis'] in (None, [0.0, 0.0, 1.0]) else ' axis ' + str(d['axis'])}"
        for j, d in lf["joints"].items()) + " (axes 0 0 1 for joints 1–7, as franka_arm.xacro).\n")
    w("| joint | URDF `<limit>` [lower, upper] | URDF `<safety_controller>` soft | 2.9.0 `joint_limits.yaml` "
      "| URDF vel., effort | 2.9.0 vel., effort | URDF pbvl offset, decel. | 2.9.0 pbvl offset, decel. |")
    w("| --- | --- | --- | --- | --- | --- | --- | --- |")
    for j, d in lf["limits"].items():
        u, y = d["urdf"], d["franka_description"]
        pb = u["pbvl"] or {}
        w(f"| {j} | [{u['lower']:g}, {u['upper']:g}] (`:{u['at'].rsplit(':', 1)[1]}`) "
          f"| [{u['soft_lower']:g}, {u['soft_upper']:g}] | [{y['lower']:g}, {y['upper']:g}] (`{y['at']}`) "
          f"| {u['velocity']:g}, {u['effort']:g} | {y['velocity']:g}, {y['effort']:g} "
          f"| {pb.get('velocity_offset', math.nan):g}, {pb.get('deceleration_limit', math.nan):g} "
          f"| {y['pbvl']['velocity_offset']:g}, {y['pbvl']['deceleration_limit']:g} |")
    d1 = lf["limits"]["joint1"]
    w(f"\nURDF `<dynamics>` attributes: {', '.join(f'{k}={v}' for k, v in d1['urdf']['dynamics'].items())} "
      f"(every joint); 2.9.0 adds motor_inertia and gear_ratio.\n")
    return "\n".join(out) + "\n"


def inventory(args):
    files = tar_members()
    urdf = libfranka_urdf()
    facts = xacro_facts(files)
    read = sorted(k for k in files if re.fullmatch(
        r"robots/(fer|fr3)/(inertials|kinematics|joint_limits|dynamics)\.yaml|end_effectors/franka_hand/inertials\.yaml"
        r"|robots/(fer|fr3)/(fer|fr3)\.urdf\.xacro|robots/common/(franka_arm|franka_robot|utils)\.xacro"
        r"|end_effectors/common/(franka_hand|utils)\.xacro", k))
    arms = {name: arm_inventory(name, files, facts) for name in ARMS}
    for name, (prev, up) in ISSUE_SUMS.items():
        mv = arms[name]["moving_links_mass"]
        if (round(mv["previous"], 6), round(mv["upstream"], 6)) != (prev, up):
            raise SystemExit(f"{name}: links 1-7 {mv}, the issue states {prev}, {up}")
    packaged = {f"python/mj_franka/models/{n}/{n}{v}.xml":
                sha256((PACKAGED / n / f"{n}{v}.xml").read_bytes()) for n in ARMS for v in VARIANTS}
    res = {
        "issue": 115, "command": "python bench/official_dynamics.py inventory",
        "conventions": {
            "units": "kg, m, kg m^2, rad, N m",
            "inertia": "full tensor about the COM in Franka's link frame; entries xx yy zz xy xz yz",
            "packaged_inertial": "MuJoCo body_ipos, R(body_iquat) diag(body_inertia) R^T, moved into Franka's "
                                 "link frame through both models' poses at q = 0",
            "diff": "packaged minus Franka; rel = diff / Franka; rel_frobenius = |dI|_F / |I_Franka|_F",
            "rpy": "URDF fixed-axis roll, pitch, yaw: R = Rz(yaw) Ry(pitch) Rx(roll)",
            "hand_mount": "Franka: link7 -> link8 (kinematics.yaml joint8) -> hand (rpy_ee, xyz_ee)",
            "significant_digits": SIG},
        "sources": {
            "franka_description": {"version": panda_tool.FRANKA_DESCRIPTION, "url": panda_tool.FRANKA_DESCRIPTION_URL,
                                   "sha256": panda_tool.FRANKA_DESCRIPTION_SHA256,
                                   "files": {k: sha256(files[k]) for k in read}},
            "libfranka_urdf": {"version": LIBFRANKA, "url": LIBFRANKA_URDF_URL, "sha256": LIBFRANKA_URDF_SHA256},
            "packaged": packaged, "mujoco": mujoco.__version__, "numpy": np.__version__,
            "pyyaml": yaml.__version__},
        "xacro": facts,
        "arms": arms,
        "libfranka_fr3": libfranka_inventory(urdf, files),
    }
    if mujoco.__version__ != MUJOCO:
        raise SystemExit(f"mujoco {mujoco.__version__}, {MUJOCO} expected")
    res = plain(res)
    out = Path(args.out)
    tmp = out.with_name(out.name + ".part")
    tmp.write_text(json.dumps(res, indent=1, sort_keys=False) + "\n")
    tmp.replace(out)
    if args.doc:
        doc = Path(args.doc)
        text = doc.read_text()
        a, b = text.index(BEGIN) + len(BEGIN), text.index(END)
        new = text[:a] + "\n" + markdown(res) + text[b:]
        tmp = doc.with_name(doc.name + ".part")
        tmp.write_text(new)
        tmp.replace(doc)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("inventory")
    p.add_argument("--out", required=True, help="the JSON to write")
    p.add_argument("--doc", help="a markdown file whose generated block to replace")
    args = ap.parse_args()
    inventory(args)


if __name__ == "__main__":
    main()
