"""Write the packaged FR3 models (python/mj_franka/models/fr3/).

    python tools/make_fr3_model.py [--check]

The Franka Research 3 (the original revision, not FR3 v2) with the Franka Hand (#17,
docs/fr3.md). Sources, each fetched at a pinned commit and checked against its digest:
  - the arm: MuJoCo Menagerie's franka_fr3 (fr3.xml, its LICENSE and the meshes it names);
  - the hand: Menagerie's franka_emika_panda, as tools/make_panda_model.py pins it. The Franka
    Hand is one product on both arms; franka_description composes fr3 with franka_hand the same
    way, at the flange (link7 + 0.107 m, -45 degrees about z).
The edits, so that the profile runs through the same API as the Panda:
  - names as the Panda's: fr3_jointN -> jointN, fr3_linkN -> linkN (the collision geoms too);
  - the inertials of the moving links link1..7 from franka_description (the version
    tools/make_panda_model.py pins, 2.9.0), robots/fr3/inertials.yaml, the numbers as written:
    origin xyz as pos, mass, and the inertia tensor about the COM as fullinertia (#115; libfranka
    computes the FR3's dynamics from the same file). link0 is left as Menagerie writes it, with
    no <inertial>: it is welded to the world, so its mass moves nothing. Franka's link0 values
    (2.3966 kg) were not adopted in #119: they change no physics, but MuJoCo computes spatial
    quantities about the root body's subtree center of mass, which they move, so every rollout
    would differ by round-off (1e-17 rad). inertiafromgeom="false": no geom adds to any body's
    inertia, so link0 stays at 0 kg whatever its collision geometry. The hand's inertials and
    every other number still come from Menagerie;
  - the arm's joint armature, damping and frictionloss as Menagerie writes them (identified in
    torque control, Menagerie's changelog 2025-04-25), not the Panda's;
  - the arm's position servos actuator1..7 with libfranka's joint impedance K and D (the
    Panda's), the joint ranges as ctrlrange and the FR3's torque limits (87, 12 N m) as forcerange;
  - the hand as the packaged Panda's: its bodies, collision geometry and finger equality from the
    Panda source, finger force motors finger1, finger2, armature 0.1, no damping or friction, and
    the grasp site 107 mm along the hand; each finger collides as Franka's four boxes
    (franka_hand.xacro), as on the Panda;
  - the arm's collision geometry Franka's FR3 collision meshes (franka_description, pinned in
    tools/make_panda_model.py), which MuJoCo collides as their convex hulls, but link5 as nine
    convex pieces pinned in tools/fr3_link5_collision (#114; docs/design/collision_geometry.md:
    the single hull of Menagerie's link5, the Panda's mesh, reached 71 mm past Franka's FR3 mesh);
  - gravity compensation on every body, robot geoms colliding with the scene and with each other
    (contype 2, conaffinity 3, and franka_description's SRDF pairs excluded, as the packaged
    Panda's) with the Panda's contact parameters, a floor, the Panda's options (implicitfast,
    elliptic cone, impratio 10, 1 ms), the keyframe "home" (Menagerie's, fingers open), and the
    text "mj_franka.robot" = "fr3", which PandaModel checks against the profile.
Visual geoms and the meshes and materials only they use are removed. The XML is edited as
elements, so every number Menagerie states is kept as written.

Four variants, as the Panda's (tools/make_panda_model.py; #74, #75): fr3.xml (the above),
fr3_flange.xml (no hand, Menagerie's attachment_site replaced by the site "flange", no floor),
and fr3_visual.xml and fr3_flange_visual.xml with Menagerie's visual geometry kept (group 2,
contype and conaffinity 0, massless: Menagerie's FR3 takes link0's inertia from it, which the
packaged models never had). The hand's visual geometry is the Panda source's, its materials
renamed hand_<name> (the two sources both define "black", differently).

--check writes to a temporary directory and exits 1 unless the result equals the committed files
byte for byte. Needs mujoco==3.14.0.
"""

import argparse
import copy
import json
import re
import shutil
import sys
import tempfile
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco

sys.path.insert(0, str(Path(__file__).resolve().parent))
import make_panda_model as panda  # noqa: E402  (the hand's source, constants and helpers)

ROOT = panda.ROOT
OUT = ROOT / "python" / "mj_franka" / "models" / "fr3"
CACHE = ROOT / ".cache" / "menagerie-fr3"

# Menagerie's franka_fr3: fr3.xml, its LICENSE and the mesh files it names, and the SHA-256 of
# the lines "<path> <sha256>\n" over them.
MENAGERIE_COMMIT = "526cc497b73413ecd990200b926be9357c6e6b26"
MENAGERIE_RAW = (
    f"https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/{MENAGERIE_COMMIT}"
    "/franka_fr3"
)
FR3_DIGEST = "84a92f27e8b849bcb93950131948c58872a86ed4a89e83b43e4e62b83be0e5ea"

# The arm's collision geometry (#114): Franka's FR3 collision meshes from franka_description, one
# convex hull each as MuJoCo collides them, but link5, whose hull is 71 mm too large, as the nine
# pieces pinned in LINK5 (its manifest.json: source, CoACD parameters, digests, audit).
LINK5 = ROOT / "tools" / "fr3_link5_collision"
FRANKA_MESHES = "meshes/robots/fr3/collision"

JOINTS = [f"joint{i}" for i in range(1, 8)]
# Franka's FR3 joint torque limits (frankarobotics/docs control-parameters-joint-fr3.csv), the
# same as the Panda's.
ARM_EFFORT = (87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0)
# The arm's link inertials (links 1-7), in franka_description as tools/make_panda_model.py pins it.
INERTIALS = "robots/fr3/inertials.yaml"

NOTICE = f"""\
This directory is derived from MuJoCo Menagerie
(https://github.com/google-deepmind/mujoco_menagerie), licensed under the Apache License,
Version 2.0 (LICENSE in this directory): the arm from franka_fr3 at commit
{MENAGERIE_COMMIT}, and the Franka Hand from franka_emika_panda at commit
{panda.MENAGERIE_COMMIT}. Menagerie derives both from Franka Robotics' franka_description
(Apache-2.0).

Modified by mj_franka (tools/make_fr3_model.py): in fr3.xml and fr3_flange.xml the visual
geometry and the meshes and materials only it uses are removed (the *_visual.xml variants keep
them, the hand's materials renamed hand_<name>); the *_flange*.xml variants leave out the hand,
replace the attachment site by a site "flange" and have no floor; the arm's elements are renamed (fr3_jointN to jointN,
fr3_linkN to linkN); the inertials of link1-link7 are replaced by those of franka_description's
robots/fr3/inertials.yaml (below); the Franka Hand, its collision geometry and finger equality are attached at
the flange; the actuators and keyframes are replaced by joint position servos (actuator1-7),
finger force motors (finger1, finger2) and a keyframe "home"; finger armature and damping,
gravity compensation, contact filtering and contact parameters are set; a site "grasp", a floor,
simulation options and a text "mj_franka.robot" are added. The arm's collision meshes
link0-link4, link6 and link7 are unmodified copies of franka_description {panda.FRANKA_DESCRIPTION}'s
meshes/robots/fr3/collision (https://github.com/frankarobotics/franka_description, Apache License
2.0); link5_collision_0-8 are convex pieces of its link5 (tools/fr3_link5_collision); the
fingers' collision boxes are its franka_hand.xacro's. The remaining mesh files are unmodified
copies.

The contact exclusions are the link pairs that the SRDF of Franka Robotics' franka_description
{panda.FRANKA_DESCRIPTION} (https://github.com/frankarobotics/franka_description, Apache License
2.0) disables: robots/common/franka_arm.srdf.xacro and
end_effectors/franka_hand/franka_hand.srdf.xacro. The inertials of link1-link7 (position of
the center of mass, mass and inertia tensor) are copied as written from that release's
robots/fr3/inertials.yaml.
"""


def fr3_inertials():
    """franka_description's robots/fr3/inertials.yaml as {linkN: (pos, mass, fullinertia)} for the
    moving links 1-7, each number the yaml's own text. A reader for exactly that file's shape (no
    YAML dependency); anything else fails."""
    text = panda.franka_file(INERTIALS).decode()
    tree, stack = {}, [(-1, None)]
    for n, line in enumerate(text.splitlines(), 1):
        if not line.strip():
            continue
        m = re.fullmatch(r"( *)([a-z0-9_]+):(?: (.+?))? *", line)
        if not m:
            raise SystemExit(f"{INERTIALS}:{n}: unexpected line {line!r}")
        depth, key, value = len(m.group(1)), m.group(2), m.group(3)
        while stack[-1][0] >= depth:
            stack.pop()
        node = tree
        for _, k in stack[1:]:
            node = node[k]
        if key in node:
            raise SystemExit(f"{INERTIALS}:{n}: {key} repeated")
        node[key] = {} if value is None else value
        if value is None:
            stack.append((depth, key))

    def number(s, where):
        try:
            float(s)
        except ValueError:
            raise SystemExit(f"{INERTIALS}: {where} = {s!r} is not a number") from None
        return s

    out = {}
    for i in range(1, 8):
        name = f"link{i}"
        link = tree.get(name)
        if (not isinstance(link, dict) or sorted(link) != ["inertia", "mass", "origin"]
                or sorted(link["origin"]) != ["rpy", "xyz"]
                or sorted(link["inertia"]) != ["xx", "xy", "xz", "yy", "yz", "zz"]):
            raise SystemExit(f"{INERTIALS}: {name} is not origin/mass/inertia as expected")
        if link["origin"]["rpy"].split() != ["0", "0", "0"]:  # the tensor is in the link frame
            raise SystemExit(f"{INERTIALS}: {name} origin rpy {link['origin']['rpy']!r}")
        xyz = link["origin"]["xyz"].split()
        if len(xyz) != 3:
            raise SystemExit(f"{INERTIALS}: {name} origin xyz {link['origin']['xyz']!r}")
        pos = " ".join(number(v, f"{name}.origin.xyz") for v in xyz)
        full = " ".join(number(link["inertia"][k], f"{name}.inertia.{k}")
                        for k in ("xx", "yy", "zz", "xy", "xz", "yz"))
        out[name] = (pos, number(link["mass"], f"{name}.mass"), full)
    return out


def fr3_files(xml):
    names = set(re.findall(r'file="([^"]+)"', xml))
    return ["fr3.xml", "LICENSE", *sorted(f"assets/{n}" for n in names)]


def digest(d):
    files = fr3_files((d / "fr3.xml").read_text())
    return panda.sha256(
        "".join(f"{f} {panda.sha256((d / f).read_bytes())}\n" for f in files).encode())


def fetch():
    """The pinned Menagerie FR3 in CACHE, fetched once and refused unless its digest matches."""
    if (CACHE / "fr3.xml").exists() and digest(CACHE) == FR3_DIGEST:
        return CACHE
    part = CACHE.with_name(CACHE.name + ".part")
    shutil.rmtree(part, ignore_errors=True)

    def get(rel):
        print(f"fetching {MENAGERIE_RAW}/{rel}", file=sys.stderr)
        with urllib.request.urlopen(f"{MENAGERIE_RAW}/{rel}", timeout=120) as response:
            data = response.read()
        (part / rel).parent.mkdir(parents=True, exist_ok=True)
        (part / rel).write_bytes(data)
        return data

    for rel in fr3_files(get("fr3.xml").decode())[1:]:
        get(rel)
    if digest(part) != FR3_DIGEST:
        raise SystemExit(f"Menagerie FR3 digest {digest(part)} does not match {FR3_DIGEST}")
    shutil.rmtree(CACHE, ignore_errors=True)
    part.replace(CACHE)
    return CACHE


def link5_pieces():
    """The pinned link5 pieces' file names, refused unless each matches its manifest digest and the
    manifest's source is the pinned franka_description's link5."""
    manifest = json.loads((LINK5 / "manifest.json").read_text())
    source = panda.franka_file(f"{FRANKA_MESHES}/link5.stl")
    if (manifest["source"]["franka_description"] != panda.FRANKA_DESCRIPTION
            or manifest["source"]["sha256"] != panda.sha256(source)):
        raise SystemExit(f"{LINK5}/manifest.json: not from the pinned link5")
    for name, digest in manifest["pieces"].items():
        if panda.sha256((LINK5 / name).read_bytes()) != digest:
            raise SystemExit(f"{LINK5}/{name}: digest does not match the manifest")
    return sorted(manifest["pieces"], key=lambda n: int(re.search(r"(\d+)\.stl$", n)[1]))


def mesh_source(f, src, hand_src):
    """A mesh file's bytes: the arm's collision meshes from franka_description, link5's pieces
    from LINK5, the rest (visual meshes, the hand) from Menagerie."""
    if re.fullmatch(r"link[0-7]\.stl", f):
        return panda.franka_file(f"{FRANKA_MESHES}/{f}")
    if f.startswith("link5_collision_"):
        return (LINK5 / f).read_bytes()
    origin = src / "assets" / f
    return (origin if origin.exists() else hand_src / "assets" / f).read_bytes()


def build(src, hand_src, hand=True, visual=False):
    """Edit Menagerie's XML as text elements, so every number it states is kept as written.
    hand=False leaves out the Franka Hand; visual=True keeps the visual geometry."""
    numbers = panda.numbers
    root = ET.fromstring((src / "fr3.xml").read_text())
    proot = ET.fromstring((hand_src / "panda.xml").read_text())

    # The Panda's names.
    def rename(name):
        return re.sub(r"^fr3_", "", name)

    for element in root.iter():
        for attr in ("name", "joint", "body1", "body2"):
            if element.get(attr, "").startswith("fr3_"):
                element.set(attr, rename(element.get(attr)))
    spec = mujoco.MjSpec.from_string(ET.tostring(root, encoding="unicode"))
    ranges = {name: list(spec.joint(name).range) for name in JOINTS}

    # The moving links' inertials as Franka states them (#115): its yaml's numbers, as written.
    bodies = {b.get("name"): b for b in root.iter("body")}
    for name, (pos, mass, full) in fr3_inertials().items():
        inertial = bodies[name].find("inertial")
        inertial.attrib.clear()
        inertial.attrib.update(pos=pos, mass=mass, fullinertia=full)

    # The Franka Hand from the Panda source: its default classes, meshes, bodies and equality.
    pdefaults = next(d for d in proot.iter("default") if d.get("class") == "panda")
    fr3_class = next(d for d in root.iter("default") if d.get("class") == "fr3")
    collision = next(d for d in fr3_class if d.get("class") == "collision")
    phand = copy.deepcopy(next(b for b in proot.iter("body") if b.get("name") == "hand"))
    asset = root.find("asset")
    link7 = next(b for b in root.iter("body") if b.get("name") == "link7")
    flange = link7.find("site[@name='attachment_site']")
    assert flange is not None and flange.get("pos") == "0 0 0.107" == phand.get("pos")
    if hand:
        fr3_class.append(copy.deepcopy(next(d for d in pdefaults if d.get("class") == "finger")))
        pcollision = next(d for d in pdefaults if d.get("class") == "collision")
        for pad in [d for d in pcollision if d.tag == "default"]:
            collision.append(copy.deepcopy(pad))
        classes = ("collision", "visual") if visual else ("collision",)
        hand_meshes = {g.get("mesh") for g in phand.iter("geom")
                       if g.get("mesh") and g.get("class") in classes}
        for mesh in proot.find("asset").iter("mesh"):
            name = mesh.get("name") or Path(mesh.get("file")).stem
            if name in hand_meshes:
                asset.append(copy.deepcopy(mesh))
        if visual:  # the hand's own colors, under names of their own
            hand_materials = {g.get("material") for g in phand.iter("geom") if g.get("material")}
            for material in proot.find("asset").iter("material"):
                if material.get("name") in hand_materials:
                    m = copy.deepcopy(material)
                    m.attrib.pop("class", None)
                    m.set("name", "hand_" + m.get("name"))
                    asset.append(m)
            for g in phand.iter("geom"):
                if g.get("material"):
                    g.set("material", "hand_" + g.get("material"))
        link7.remove(flange)
        link7.append(phand)
        root.insert(list(root).index(root.find("contact")), copy.deepcopy(proot.find("equality")))
    else:
        link7.remove(flange)
        link7.append(ET.Element("site", name="flange",
                                pos=numbers((0, 0, panda.FLANGE_OFFSET)), size="0.002"))

    if hand:  # Franka's finger boxes, on both arms (#114)
        panda.franka_fingers(root)
    link5 = next(b for b in root.iter("body") if b.get("name") == "link5")
    single = link5.find("geom[@name='link5_collision']")
    at = list(link5).index(single)
    link5.remove(single)
    mesh = asset.find("mesh[@name='link5_coll']")
    mesh_at = list(asset).index(mesh)
    asset.remove(mesh)
    for i, piece in enumerate(link5_pieces()):
        asset.insert(mesh_at + i, ET.Element("mesh", name=f"link5_coll_{i}", file=piece))
        link5.insert(at + i, ET.Element("geom", name=f"link5_collision_{i}", mesh=f"link5_coll_{i}",
                                        attrib={"class": "collision"}))

    # Headless: drop the visual geoms (class "visual"), and the meshes and materials only they use.
    parents = {child: parent for parent in root.iter() for child in parent}
    if not visual:
        for geom in [g for g in root.iter("geom") if g.get("class") == "visual"]:
            parents[geom].remove(geom)
    if visual:  # massless, so that it changes no inertia (a body without <inertial> takes its
        # inertia from its geoms: the FR3's link0)
        for d in root.iter("default"):
            if d.get("class") == "visual":
                d.find("geom").set("mass", "0"), d.find("geom").set("density", "0")
    used = {g.get("mesh") for g in root.iter("geom") if g.get("mesh")}
    materials = {g.get("material") for g in root.iter("geom") if g.get("material")}
    for element in list(asset):
        name = element.get("name") or Path(element.get("file", "")).stem
        keep = name in (used if element.tag == "mesh" else
                        materials if element.tag == "material" and visual else ())
        if not keep:
            asset.remove(element)
    for tag in ("actuator", "keyframe"):
        root.remove(root.find(tag))
    root.find("compiler").set("autolimits", "true")
    # Every body's inertia is its <inertial>: no geom can add to it (#119). A body without one
    # (the welded base and link0) has none.
    root.find("compiler").set("inertiafromgeom", "false")

    # The hand as the packaged Panda's; gravcomp, contact and the grasp site.
    joints = {j.get("name"): j for j in root.iter("joint") if j.get("name")}
    for name in ("finger_joint1", "finger_joint2") if hand else ():
        joints[name].set("armature", repr(panda.FINGER_ARMATURE))
        joints[name].set("damping", "0")
        joints[name].set("frictionloss", "0")
    for body in root.iter("body"):
        body.set("gravcomp", "1")
    g = collision.find("geom")
    g.set("contype", "2"), g.set("conaffinity", "3")  # robot-robot pairs too (#110)
    g.set("friction", numbers(panda.CONTACT_FRICTION))
    g.set("solref", numbers(panda.CONTACT_SOLREF)), g.set("solimp", numbers(panda.CONTACT_SOLIMP))
    panda.set_excludes(root, hand)
    if hand:
        body = next(b for b in root.iter("body") if b.get("name") == "hand")
        site = ET.Element("site", name="grasp", pos=numbers((0, 0, panda.GRASP_OFFSET)),
                          quat=numbers((0, 0, 1, 0)), size="0.002")
        body.insert(list(body).index(body.find("body")), site)

    # The scene, as the packaged Panda's.
    option = root.find("option")
    option.attrib.clear()
    option.attrib.update(timestep="0.001", integrator="implicitfast", cone="elliptic",
                         impratio="10")
    world = root.find("worldbody")
    if hand:  # a scene for the hand-less arm brings its own surface
        world.insert(0, ET.Element(
            "geom", name="floor", type="plane", size="0 0 0.05",
            friction=numbers(panda.CONTACT_FRICTION), solref=numbers(panda.CONTACT_SOLREF),
            solimp=numbers(panda.CONTACT_SOLIMP)))

    actuator = ET.SubElement(root, "actuator")
    for i, name in enumerate(JOINTS):
        ET.SubElement(
            actuator, "general", name=f"actuator{i + 1}", joint=name, gaintype="fixed",
            biastype="affine", gainprm=repr(panda.ARM_KP[i]),
            biasprm=numbers((0.0, -panda.ARM_KP[i], -panda.ARM_KD[i])),
            ctrlrange=numbers(ranges[name]), forcerange=numbers((-ARM_EFFORT[i], ARM_EFFORT[i])))
    for i, name in enumerate(("finger_joint1", "finger_joint2") if hand else ()):
        ET.SubElement(actuator, "general", name=f"finger{i + 1}", joint=name, gaintype="fixed",
                      biastype="none", gainprm="1",
                      ctrlrange=numbers((-panda.GRASP_FORCE, panda.GRASP_FORCE)))
    keyframe = ET.SubElement(root, "keyframe")
    home = panda.HOME if hand else panda.HOME[:7]
    ET.SubElement(keyframe, "key", name="home", qpos=numbers(home),
                  ctrl=numbers((*panda.HOME[:7], 0.0, 0.0) if hand else home))
    custom = ET.SubElement(root, "custom")
    ET.SubElement(custom, "text", name="mj_franka.robot", data="fr3")

    ET.indent(root, "  ")
    xml = ET.tostring(root, encoding="unicode") + "\n"
    files = sorted(m.get("file") for m in root.find("asset") if m.tag == "mesh")
    return xml, files


def write(out, src, hand_src):
    out.mkdir(parents=True)
    (out / "assets").mkdir()
    for suffix, (hand, visual) in panda.VARIANTS.items():
        xml, files = build(src, hand_src, hand, visual)
        (out / f"fr3{suffix}.xml").write_text(xml)
        for f in files:
            (out / "assets" / f).write_bytes(mesh_source(f, src, hand_src))
    # Both are the Apache License 2.0: the arm's copy adds the license's own appendix.
    if (hand_src / "LICENSE").read_text().strip() not in (src / "LICENSE").read_text():
        raise SystemExit("the two Menagerie LICENSE files differ in their terms: ship both")
    shutil.copyfile(src / "LICENSE", out / "LICENSE")
    (out / "NOTICE").write_text(NOTICE)
    for suffix in panda.VARIANTS:
        mujoco.MjModel.from_xml_path(str(out / f"fr3{suffix}.xml"))  # it compiles


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--check", action="store_true", help="compare with the committed model")
    args = ap.parse_args()
    if mujoco.__version__ != panda.MUJOCO:
        raise SystemExit(f"needs mujoco=={panda.MUJOCO}, found {mujoco.__version__}")
    src, hand_src = fetch(), panda.fetch()
    with tempfile.TemporaryDirectory() as tmp:
        new = Path(tmp) / "fr3"
        write(new, src, hand_src)
        if args.check:
            want, got = panda.tree(OUT), panda.tree(new)
            if want != got:
                diff = sorted(k for k in want.keys() | got.keys() if want.get(k) != got.get(k))
                raise SystemExit(f"FAIL: the committed model differs in {diff}")
            print(f"model reproduced byte for byte: {len(got)} files")
            return
        shutil.rmtree(OUT, ignore_errors=True)
        shutil.copytree(new, OUT)
    print(f"wrote {OUT.relative_to(ROOT)}: {len(panda.tree(OUT))} files")


if __name__ == "__main__":
    main()
