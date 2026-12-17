"""The edits tools/make_panda_model.py and tools/make_fr3_model.py share, one concern each (#119).

Each operation edits a parsed MJCF tree (xml.etree.ElementTree) in place and takes the numbers it
writes as arguments; the generators own the sources, the pins and the robot-specific decisions,
and call these in a fixed order, so the files they write do not change. By concern:
  visual              visual_geometry: drop the visual geoms, or keep them massless; prune meshes
                      and materials no geom uses
  collision           finger_boxes, collision_defaults, excludes
  inertials           compiler: every body's inertia from its <inertial> alone
  passive dynamics    joint_dynamics, finger_coupling
  attachments         gravcomp, grasp_site, flange_site, home_keyframe
  actuators           servos
  scene               scene
Frames and topology (which bodies exist, their names and poses) and the inertial values are the
generators' own. None of these is needed to use the packaged XML.
"""

import xml.etree.ElementTree as ET
from pathlib import Path


def numbers(values):
    return " ".join(repr(float(v)) for v in values)


def visual_geometry(root, visual):
    """Headless: drop the visual geoms (class "visual"). Visual: keep them, massless (mass and
    density 0), so that they change no inertia. Then drop the meshes no geom uses, and every
    material unless visual."""
    parents = {child: parent for parent in root.iter() for child in parent}
    if not visual:
        for geom in [g for g in root.iter("geom") if g.get("class") == "visual"]:
            parents[geom].remove(geom)
    if visual:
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


def compiler(root):
    """autolimits. inertiafromgeom stays MuJoCo's default, "auto": a body with an <inertial>
    takes its mass properties from it alone, so a collision or visual edit cannot change them
    (#119). Every robot body with mass has one. A body without one, such as a tool mounted
    downstream with only geoms, takes its mass from them, as MuJoCo documents ("false" would
    leave such a tool massless)."""
    root.find("compiler").set("autolimits", "true")


def finger_boxes(root, boxes):
    """Replace each finger's collision geometry (the finger mesh and the fingertip pads) by
    boxes, (pos, quat, half-size) each, and drop the pads' default classes (#114)."""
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
        for pos, quat, size in boxes:
            box = ET.Element("geom", type="box", size=numbers(size), pos=numbers(pos),
                             **({} if quat == (1.0, 0.0, 0.0, 0.0) else {"quat": numbers(quat)}),
                             attrib={"class": "collision"})
            body.insert(at, box)
            at += 1


def collision_defaults(default, friction, solref, solimp):
    """The collision class's geom default: contype 2 and conaffinity 3, so that robot geoms
    collide with each other (#110) and with the scene, and the contact parameters."""
    g = default.find("geom")
    g.set("contype", "2"), g.set("conaffinity", "3")
    g.set("friction", numbers(friction))
    g.set("solref", numbers(solref)), g.set("solimp", numbers(solimp))


def excludes(root, pairs, comment, hand):
    """The model's <contact>: an <exclude> per (body1, body2) pair, without the hand's and
    fingers' pairs when there is no hand."""
    contact = root.find("contact")
    for e in list(contact):
        contact.remove(e)
    hand_bodies = {"hand", "left_finger", "right_finger"}
    contact.append(ET.Comment(comment))
    for a, b in pairs:
        if hand or not {a, b} & hand_bodies:
            ET.SubElement(contact, "exclude", body1=a, body2=b)


def joint_dynamics(root, values):
    """Set each named joint's passive dynamics: {joint: {attribute: text}}, in order."""
    joints = {j.get("name"): j for j in root.iter("joint") if j.get("name")}
    for name, attributes in values.items():
        for attribute, text in attributes.items():
            joints[name].set(attribute, text)


def finger_coupling(root, solref, solimp):
    """The hand's finger equality (finger_joint1 = finger_joint2) with these constraint
    parameters."""
    joint = root.find("equality").find("joint")
    joint.set("solimp", numbers(solimp)), joint.set("solref", numbers(solref))


def gravcomp(root):
    """Gravity compensation on every body."""
    for body in root.iter("body"):
        body.set("gravcomp", "1")


def grasp_site(root, offset):
    """A site "grasp" on the hand, offset along its z, before its finger bodies."""
    body = next(b for b in root.iter("body") if b.get("name") == "hand")
    site = ET.Element("site", name="grasp", pos=numbers((0, 0, offset)),
                      quat=numbers((0, 0, 1, 0)), size="0.002")
    body.insert(list(body).index(body.find("body")), site)


def flange_site(link7, offset):
    """A site "flange" at libfranka's flange frame: on link7, offset along its z."""
    ET.SubElement(link7, "site", name="flange", pos=numbers((0, 0, offset)), size="0.002")


def scene(root, hand, friction, solref, solimp):
    """1 ms steps (the robot's 1 kHz control loop), implicitfast, an elliptic cone, and, with the
    hand, a floor (a scene for the bare arm brings its own surface)."""
    option = root.find("option")
    option.attrib.clear()
    option.attrib.update(timestep="0.001", integrator="implicitfast", cone="elliptic",
                         impratio="10")
    if hand:
        root.find("worldbody").insert(0, ET.Element(
            "geom", name="floor", type="plane", size="0 0 0.05", friction=numbers(friction),
            solref=numbers(solref), solimp=numbers(solimp)))


def servos(root, joints, ranges, kp, kd, effort, hand, finger_force):
    """A new <actuator>: a joint position servo per arm joint (gain kp, damping kd, its joint's
    range as ctrlrange, effort as forcerange), and with the hand a force motor per finger, its
    command bounded by finger_force (N)."""
    actuator = ET.SubElement(root, "actuator")
    for i, name in enumerate(joints):
        ET.SubElement(
            actuator, "general", name=f"actuator{i + 1}", joint=name, gaintype="fixed",
            biastype="affine", gainprm=repr(kp[i]), biasprm=numbers((0.0, -kp[i], -kd[i])),
            ctrlrange=numbers(ranges[name]), forcerange=numbers((-effort[i], effort[i])))
    for i, name in enumerate(("finger_joint1", "finger_joint2") if hand else ()):
        ET.SubElement(actuator, "general", name=f"finger{i + 1}", joint=name, gaintype="fixed",
                      biastype="none", gainprm="1", ctrlrange=numbers((-finger_force, finger_force)))


def home_keyframe(root, home, hand):
    """A new <keyframe> with the key "home": the arm (and fingers) at home, the servos holding
    it, the finger motors off."""
    keyframe = ET.SubElement(root, "keyframe")
    ET.SubElement(keyframe, "key", name="home", qpos=numbers(home if hand else home[:7]),
                  ctrl=numbers((*home[:7], 0.0, 0.0) if hand else home[:7]))
