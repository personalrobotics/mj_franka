"""Write the packaged Panda models (python/mj_franka/models/panda/).

    python tools/make_panda_model.py [--check]

Source: MuJoCo Menagerie's franka_emika_panda at a pinned commit, fetched and checked against
its digest. The edits are mj_assembly's (franka.py, panda_spec(), and scene.py, at commit
881f5fa69b7a456831345aa0103e8efa200b898a, the pin in reference/pin.json), so the packaged arm is
the controller's reference arm:
  - the arm's position servos actuator1..7 with libfranka's joint impedance K and D, Isaac Lab
    NIST's armature, no joint damping, and the Panda's torque limits as forcerange
  - the fingers' force motors finger1, finger2, armature 0.1, no damping; each finger collides
    as Franka's four boxes (franka_description's franka_hand.xacro, #114), not Menagerie's finger
    mesh and pads
  - gravity compensation on every body (the robot compensates its own weight)
  - robot geoms with the scene's contact parameters
  - the grasp site, 107 mm along the hand
One departure from mj_assembly: robot geoms have contype 2 and conaffinity 3, so they collide
with the scene and with each other (#110); mj_assembly's conaffinity 1 left out every robot-robot
pair. The pairs left out are Franka Robotics' own: an <exclude> for each link pair the MoveIt
SRDF of franka_description (pinned below) disables, "Adjacent", "Never" or "Default", the same
lists for the Panda and the FR3. Without the hand, the hand's and fingers' pairs are left out.
Then, for a headless model: visual geoms and the meshes, materials and textures only they use are
removed with the light (collision geometry is kept), a floor is added, the scene's options are
set (implicitfast, elliptic cone, impratio 10) with a 1 ms timestep, the real robot's control
period and PandaConfig::panda()'s, and the keyframe "home" is Menagerie's. The
XML is edited as elements, not regenerated, so every number Menagerie states is kept as written.

Four variants share the directory and its meshes (#74, #75):
  - panda.xml: the above, with the Franka Hand;
  - panda_flange.xml: without the hand (no hand or finger bodies, finger joints, motors or
    equality: nq = nu = 7), with a site "flange" at libfranka's flange frame F (link7 + 0.107 m
    along z, oriented as link7) to mount a tool on, and without the floor;
  - panda_visual.xml and panda_flange_visual.xml: the same with Menagerie's visual geometry
    kept, in group 2 with contype and conaffinity 0 (its class "visual"), massless, and the
    meshes and materials it uses. It adds no contact, mass or inertia: the dynamics are the same.

--check writes to a temporary directory and exits 1 unless the result equals the committed files
byte for byte. Needs mujoco==3.14.0, the version the model is checked with.
"""

import argparse
import functools
import hashlib
import re
import shutil
import sys
import tarfile
import tempfile
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "python" / "mj_franka" / "models" / "panda"
CACHE = ROOT / ".cache" / "menagerie-panda"
MUJOCO = "3.14.0"

# mj_assembly nist_assets.py: Menagerie's Panda with hand, panda.xml, its LICENSE and the 67 mesh
# files it names, and the SHA-256 of the lines "<path> <sha256>\n" over them.
MENAGERIE_COMMIT = "feadf76d42f8a2162426f7d226a3b539556b3bf5"
MENAGERIE_RAW = (
    f"https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/{MENAGERIE_COMMIT}"
    "/franka_emika_panda"
)
PANDA_DIGEST = "750a61ea427dc31948e54af2e28b0ba752713e5bb21d9f0041e99518b8ff8c3d"

# Franka Robotics' franka_description, whose MoveIt SRDF lists the link pairs that need no
# collision check (disable_collisions, the same lists for the Panda, "fer", and the FR3). The pin
# is tests/motion_libfranka's; docs/releasing.md says when to move it.
FRANKA_DESCRIPTION = "2.9.0"
FRANKA_DESCRIPTION_URL = (
    "https://github.com/frankarobotics/franka_description/archive/refs/tags/"
    f"{FRANKA_DESCRIPTION}.tar.gz")
FRANKA_DESCRIPTION_SHA256 = "0667dd69e126c18c4af7ba6f7996a1b8178516e7a6af4a8cfef57607838ca3b0"
SRDF_FILES = {"robots/common/franka_arm.srdf.xacro": 23,  # path: its disable_collisions count
              "end_effectors/franka_hand/franka_hand.srdf.xacro": 18}
# franka_description's links as this model's bodies: link8 is the flange frame, fixed to link7,
# which here carries it (the site "flange").
SRDF_BODY = {"leftfinger": "left_finger", "rightfinger": "right_finger", "link8": "link7"}

# mj_assembly franka.py.
JOINTS = [f"joint{i}" for i in range(1, 8)]
ARM_KP = (600.0, 600.0, 600.0, 600.0, 250.0, 150.0, 50.0)
ARM_KD = (50.0, 50.0, 50.0, 50.0, 30.0, 25.0, 15.0)
ARM_ARMATURE = (0.6057, 0.6057, 0.4625, 0.4625, 0.2055, 0.2055, 0.2055)
ARM_EFFORT = (87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0)
GRASP_FORCE = 60.0
FINGER_ARMATURE = 0.1
GRASP_OFFSET = 0.107
FLANGE_OFFSET = 0.107  # libfranka's F: link7 + 0.107 m along z (franka_description's flange)
VARIANTS = {"": (True, False), "_flange": (False, False), "_visual": (True, True),
            "_flange_visual": (False, True)}  # file suffix: (hand, visual)
# mj_assembly scene.py.
CONTACT_SOLREF = (0.004, 1.0)
CONTACT_SOLIMP = (0.99, 0.999, 0.0005, 0.5, 2.0)
CONTACT_FRICTION = (0.75, 0.005, 0.0001)
# Menagerie's keyframe "home" (arm, then fingers).
HOME = (0.0, 0.0, 0.0, -1.57079, 0.0, 1.57079, -0.7853, 0.04, 0.04)
# Franka's finger collision boxes (franka_description end_effectors/common/franka_hand.xacro,
# leftfinger): (pos, quat, half sizes) in the finger's frame, in metres. The rightfinger's are the
# same boxes in its own frame (its diagonal box's rpy (-pi/6, 0, pi) is the left's pi/6 composed
# with the box's own half turn about z), and the right finger body here is the left's turned by pi
# about z, as in the xacro.
FINGER_BOXES = (
    ((0.0, 0.0185, 0.011), (1.0, 0.0, 0.0, 0.0), (0.011, 0.0075, 0.01)),  # screw mount
    ((0.0, 0.0068, 0.0022), (1.0, 0.0, 0.0, 0.0), (0.011, 0.0044, 0.0019)),  # carriage sledge
    ((0.0, 0.0159, 0.02835), (0.9659258262890683, 0.25881904510252074, 0.0, 0.0),
     (0.00875, 0.0035, 0.01175)),  # diagonal finger, rpy (pi/6, 0, 0)
    ((0.0, 0.00758, 0.04525), (1.0, 0.0, 0.0, 0.0), (0.00875, 0.0076, 0.00925)),  # rubber tip
)

NOTICE = f"""\
This directory is derived from MuJoCo Menagerie's franka_emika_panda
(https://github.com/google-deepmind/mujoco_menagerie, commit {MENAGERIE_COMMIT}),
licensed under the Apache License, Version 2.0 (LICENSE in this directory).

Modified by mj_franka (tools/make_panda_model.py): in panda.xml and panda_flange.xml the
visual geometry and the meshes, materials and textures only it uses are removed (the *_visual.xml
variants keep them); the *_flange*.xml variants leave out the hand and its fingers and add a site
"flange"; the actuators, tendons and keyframes are
replaced by joint position servos (actuator1-7), finger force motors (finger1, finger2) and a
keyframe "home"; joint armature and damping, gravity compensation, contact filtering and contact
parameters are set; the fingers' collision geometry is replaced by the boxes of
franka_description's end_effectors/common/franka_hand.xacro; a site "grasp", a floor and
simulation options are added. The remaining mesh files are unmodified copies.

The contact exclusions are the link pairs that the SRDF of Franka Robotics' franka_description
{FRANKA_DESCRIPTION} (https://github.com/frankarobotics/franka_description, Apache License 2.0)
disables: robots/common/franka_arm.srdf.xacro and end_effectors/franka_hand/franka_hand.srdf.xacro.
"""


def sha256(data):
    return hashlib.sha256(data).hexdigest()


@functools.cache
def franka_tarball():
    """The pinned franka_description release, fetched once into .cache and checked."""
    tar = ROOT / ".cache" / f"franka_description-{FRANKA_DESCRIPTION}.tar.gz"
    if not tar.exists() or sha256(tar.read_bytes()) != FRANKA_DESCRIPTION_SHA256:
        print(f"fetching {FRANKA_DESCRIPTION_URL}", file=sys.stderr)
        with urllib.request.urlopen(FRANKA_DESCRIPTION_URL, timeout=120) as response:
            data = response.read()
        if sha256(data) != FRANKA_DESCRIPTION_SHA256:
            raise SystemExit(f"franka_description {FRANKA_DESCRIPTION}: digest {sha256(data)}")
        tar.parent.mkdir(parents=True, exist_ok=True)
        part = tar.with_name(tar.name + ".part")
        part.write_bytes(data)
        part.replace(tar)
    return tar


def franka_file(rel):
    """A file of the pinned franka_description, by its path inside the release."""
    with tarfile.open(franka_tarball()) as t:
        return t.extractfile(f"franka_description-{FRANKA_DESCRIPTION}/{rel}").read()


@functools.cache
def srdf_pairs():
    """franka_description's disable_collisions pairs, as (body, body, reason) of this model in
    the SRDF's order, from the pinned release."""
    pairs = []
    with tarfile.open(franka_tarball()) as t:
        for rel, count in SRDF_FILES.items():
            member = next(m for m in t.getmembers() if m.name.endswith("/" + rel))
            text = t.extractfile(member).read().decode()
            found = re.findall(r'<disable_collisions link1="\$\{prefix\}(\w+)" '
                               r'link2="\$\{prefix\}(\w+)" reason="(\w+)"/>', text)
            if len(found) != count or text.count("<disable_collisions") != count:
                raise SystemExit(f"{rel}: {len(found)} disable_collisions read, {count} expected")
            for a, b, reason in found:
                a, b = SRDF_BODY.get(a, a), SRDF_BODY.get(b, b)
                if a != b and {a, b} not in [set(p[:2]) for p in pairs]:
                    pairs.append((a, b, reason))
    return pairs


def franka_fingers(root):
    """Replace each finger's collision geometry (the finger mesh and the fingertip pads) by
    Franka's boxes (FINGER_BOXES, #114), and drop the pads' default classes."""
    parents = {child: parent for parent in root.iter() for child in parent}
    for d in [d for d in root.iter("default")
              if d.get("class", "").startswith("fingertip_pad_collision")]:
        parents[d].remove(d)
    for body in root.iter("body"):
        if body.get("name") not in ("left_finger", "right_finger"):
            continue
        for g in [g for g in body.findall("geom") if g.get("class") != "visual"]:
            body.remove(g)
        at = len([e for e in body if e.tag != "geom" or e.get("class") == "visual"])
        for pos, quat, size in FINGER_BOXES:
            box = ET.Element("geom", type="box", size=numbers(size), pos=numbers(pos),
                             **({} if quat == (1.0, 0.0, 0.0, 0.0) else {"quat": numbers(quat)}),
                             attrib={"class": "collision"})
            body.insert(at, box)
            at += 1


def set_excludes(root, hand):
    """The model's <contact>: an <exclude> per franka_description SRDF pair, without the hand's
    and fingers' pairs when there is no hand. MuJoCo's parent-child filter already leaves out the
    "Adjacent" pairs but link0-link1 (link0 is welded to the world); they are kept, as written."""
    contact = root.find("contact")
    for e in list(contact):
        contact.remove(e)
    hand_bodies = {"hand", "left_finger", "right_finger"}
    contact.append(ET.Comment(
        f" The link pairs franka_description {FRANKA_DESCRIPTION}'s SRDF disables "
        f"({', '.join(SRDF_FILES)}; {FRANKA_DESCRIPTION_URL}) "))
    for a, b, reason in srdf_pairs():
        if hand or not {a, b} & hand_bodies:
            ET.SubElement(contact, "exclude", body1=a, body2=b)


def panda_files(xml):
    names = set(re.findall(r'file="([^"]+)"', xml))
    return ["panda.xml", "LICENSE", *sorted(f"assets/{n}" for n in names)]


def fetch():
    """The pinned Menagerie Panda in CACHE, fetched once and refused unless its digest matches."""
    def digest(d):
        files = panda_files((d / "panda.xml").read_text())
        return sha256("".join(f"{f} {sha256((d / f).read_bytes())}\n" for f in files).encode())

    if (CACHE / "panda.xml").exists() and digest(CACHE) == PANDA_DIGEST:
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

    for rel in panda_files(get("panda.xml").decode())[1:]:
        get(rel)
    if digest(part) != PANDA_DIGEST:
        raise SystemExit(f"Menagerie Panda digest {digest(part)} does not match {PANDA_DIGEST}")
    shutil.rmtree(CACHE, ignore_errors=True)
    part.replace(CACHE)
    return CACHE


def numbers(values):
    return " ".join(repr(float(v)) for v in values)


def build(src, hand=True, visual=False):
    """Edit Menagerie's XML as text elements, so every number it states is kept as written.
    hand=False leaves out the Franka Hand; visual=True keeps the visual geometry."""
    text = (src / "panda.xml").read_text()
    root = ET.fromstring(text)
    spec = mujoco.MjSpec.from_string(text)  # the joints' ranges, as parsed (not compiled)
    ranges = {name: list(spec.joint(name).range) for name in JOINTS}

    # Without the hand: no hand body (its fingers inside it) and no finger equality.
    link7 = next(b for b in root.iter("body") if b.get("name") == "link7")
    if not hand:
        link7.remove(link7.find("body[@name='hand']"))
        root.remove(root.find("equality"))
    if hand:
        franka_fingers(root)
    # Headless: drop the visual geoms (Menagerie's class "visual") and the light.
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
    asset = root.find("asset")
    for element in list(asset):
        name = element.get("name") or Path(element.get("file", "")).stem
        keep = name in (used if element.tag == "mesh" else
                        materials if element.tag == "material" and visual else ())
        if not keep:
            asset.remove(element)
    world = root.find("worldbody")
    world.remove(world.find("light"))
    for tag in ("tendon", "actuator", "keyframe"):
        root.remove(root.find(tag))
    root.find("compiler").set("autolimits", "true")
    # Every body's inertia is its <inertial>: no geom can add to it (#119).
    root.find("compiler").set("inertiafromgeom", "false")

    # mj_assembly panda_spec(): joint armature and damping, gravcomp, contact, the grasp site.
    joints = {j.get("name"): j for j in root.iter("joint") if j.get("name")}
    for i, name in enumerate(JOINTS):
        joints[name].set("armature", repr(ARM_ARMATURE[i]))
        joints[name].set("damping", "0")
    for name in ("finger_joint1", "finger_joint2") if hand else ():
        joints[name].set("armature", repr(FINGER_ARMATURE))
        joints[name].set("damping", "0")
    for body in root.iter("body"):
        body.set("gravcomp", "1")
    collision = next(d for d in root.iter("default") if d.get("class") == "collision")
    g = collision.find("geom")
    g.set("contype", "2"), g.set("conaffinity", "3")  # robot-robot pairs too (#110)
    g.set("friction", numbers(CONTACT_FRICTION))
    g.set("solref", numbers(CONTACT_SOLREF)), g.set("solimp", numbers(CONTACT_SOLIMP))
    set_excludes(root, hand)
    if hand:
        body = next(b for b in root.iter("body") if b.get("name") == "hand")
        site = ET.Element("site", name="grasp", pos=numbers((0, 0, GRASP_OFFSET)),
                          quat=numbers((0, 0, 1, 0)), size="0.002")
        body.insert(list(body).index(body.find("body")), site)
    else:
        ET.SubElement(link7, "site", name="flange", pos=numbers((0, 0, FLANGE_OFFSET)),
                      size="0.002")

    # The scene: mj_assembly scene.py OPTION but a 1 ms timestep (the robot's 1 kHz control loop,
    # PandaConfig::panda()), and a floor.
    option = root.find("option")
    option.attrib.clear()
    option.attrib.update(timestep="0.001", integrator="implicitfast", cone="elliptic",
                         impratio="10")
    if hand:  # a scene for the hand-less arm brings its own surface
        world.insert(0, ET.Element(
            "geom", name="floor", type="plane", size="0 0 0.05",
            friction=numbers(CONTACT_FRICTION), solref=numbers(CONTACT_SOLREF),
            solimp=numbers(CONTACT_SOLIMP)))

    actuator = ET.SubElement(root, "actuator")
    for i, name in enumerate(JOINTS):
        ET.SubElement(
            actuator, "general", name=f"actuator{i + 1}", joint=name, gaintype="fixed",
            biastype="affine", gainprm=repr(ARM_KP[i]),
            biasprm=numbers((0.0, -ARM_KP[i], -ARM_KD[i])), ctrlrange=numbers(ranges[name]),
            forcerange=numbers((-ARM_EFFORT[i], ARM_EFFORT[i])))
    for i, name in enumerate(("finger_joint1", "finger_joint2") if hand else ()):
        ET.SubElement(actuator, "general", name=f"finger{i + 1}", joint=name, gaintype="fixed",
                      biastype="none", gainprm="1", ctrlrange=numbers((-GRASP_FORCE, GRASP_FORCE)))
    keyframe = ET.SubElement(root, "keyframe")
    ET.SubElement(keyframe, "key", name="home", qpos=numbers(HOME if hand else HOME[:7]),
                  ctrl=numbers((*HOME[:7], 0.0, 0.0) if hand else HOME[:7]))

    ET.indent(root, "  ")
    xml = ET.tostring(root, encoding="unicode") + "\n"
    files = sorted(m.get("file") for m in root.find("asset") if m.tag == "mesh")
    return xml, files


def write(out, src):
    out.mkdir(parents=True)
    (out / "assets").mkdir()
    for suffix, (hand, visual) in VARIANTS.items():
        xml, files = build(src, hand, visual)
        (out / f"panda{suffix}.xml").write_text(xml)
        for f in files:
            shutil.copyfile(src / "assets" / f, out / "assets" / f)
        mujoco.MjModel.from_xml_path(str(out / f"panda{suffix}.xml"))  # it compiles
    shutil.copyfile(src / "LICENSE", out / "LICENSE")
    (out / "NOTICE").write_text(NOTICE)


def tree(d):
    files = sorted(p for p in d.rglob("*") if p.is_file())
    return {p.relative_to(d).as_posix(): p.read_bytes() for p in files}


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--check", action="store_true", help="compare with the committed model")
    args = ap.parse_args()
    if mujoco.__version__ != MUJOCO:
        raise SystemExit(f"needs mujoco=={MUJOCO}, found {mujoco.__version__}")
    src = fetch()
    with tempfile.TemporaryDirectory() as tmp:
        new = Path(tmp) / "panda"
        write(new, src)
        if args.check:
            want, got = tree(OUT), tree(new)
            if want != got:
                diff = sorted(k for k in want.keys() | got.keys() if want.get(k) != got.get(k))
                raise SystemExit(f"FAIL: the committed model differs in {diff}")
            print(f"model reproduced byte for byte: {len(got)} files")
            return
        shutil.rmtree(OUT, ignore_errors=True)
        shutil.copytree(new, OUT)
    print(f"wrote {OUT.relative_to(ROOT)}: {len(tree(OUT))} files")


if __name__ == "__main__":
    main()
