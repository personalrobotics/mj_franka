"""Per-robot calibration of the packaged models' measured physical parameters (#119;
docs/api.md, "Calibration").

A calibration is a mapping, or a .json file, or a .yaml/.yml file (PyYAML: pip install
mj_franka[calibration]), of this shape (schema 1):

    schema_version: 1
    robot: panda                      # the profile it was measured on
    base_model: <models.baseline_id("panda")>
    joints:                           # joint1..joint7, finger_joint1, finger_joint2
      joint2: {damping: 0.42, frictionloss: 0.18, armature: 0.6}
    links:                            # link1..link7, hand, left_finger, right_finger
      link3: {mass: 3.2, com: [x, y, z], inertia: [xx, yy, zz, xy, xz, yz]}

Units are SI: damping N m s/rad, frictionloss N m, armature kg m^2 (the finger joints slide:
N s/m, N, kg), mass kg, com m in the link's frame, inertia kg m^2 about the center of mass in the
link's frame. The fingers share one drive: a finger joint's field must be given for both finger
joints, with the same value. Every field replaces the
packaged value; none adds to it. A link's omitted fields keep the packaged values: the tensor is
about the center of mass, so a com alone leaves it as it is. Values must be real numbers (not
strings, booleans or nulls), finite; damping, frictionloss and armature >= 0; mass > 0; the
link's resulting tensor positive definite with principal moments that satisfy the triangle
inequalities. Anything else is refused with the field and the reason; nothing is repaired.

base_model binds a calibration to the packaged parameters it was measured against: a hash of
every calibratable parameter as the packaged model states it, the same for each variant of a
robot. A calibration that names no hand link or finger joint applies to every variant; one that
does, only to the variants with the hand.
"""

import hashlib
import json
import math
from pathlib import Path

import numpy as np

SCHEMA_VERSION = 1
FINGER_JOINTS = ("finger_joint1", "finger_joint2")
JOINTS = tuple(f"joint{i}" for i in range(1, 8)) + FINGER_JOINTS
LINKS = tuple(f"link{i}" for i in range(1, 8)) + ("hand", "left_finger", "right_finger")
HAND_LINKS = ("hand", "left_finger", "right_finger")
JOINT_FIELDS = {"damping": "N m s/rad", "frictionloss": "N m", "armature": "kg m^2"}
FINGER_UNITS = {"damping": "N s/m", "frictionloss": "N", "armature": "kg"}  # slide joints
LINK_FIELDS = {"mass": "kg", "com": "m", "inertia": "kg m^2"}
TOP = ("schema_version", "robot", "base_model", "joints", "links")
TRIANGLE_TOLERANCE = 1e-12  # relative to the largest principal moment


class CalibrationError(ValueError):
    """A calibration that cannot be applied: every field refused, with its reason."""


def _number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def read(calibration):
    """(data, source): the calibration's data and, for a file, its name and sha256."""
    if isinstance(calibration, dict):
        return calibration, None
    if not isinstance(calibration, (str, Path)):
        raise CalibrationError(f"calibration: a mapping or a path to a .json or .yaml file, "
                               f"not {type(calibration).__name__}")
    path = Path(calibration)
    raw = path.read_bytes()
    source = {"file": path.name, "sha256": hashlib.sha256(raw).hexdigest()}
    if path.suffix == ".json":
        def unique(pairs):
            keys = [k for k, _ in pairs]
            repeated = sorted({k for k in keys if keys.count(k) > 1})
            if repeated:
                raise CalibrationError(f"{path.name}: key {repeated[0]!r} repeated")
            return dict(pairs)
        try:
            data = json.loads(raw.decode(), object_pairs_hook=unique)
        except json.JSONDecodeError as e:
            raise CalibrationError(f"{path.name}: not JSON: {e}") from None
    elif path.suffix in (".yaml", ".yml"):
        data = _yaml(raw.decode(), path.name)
    else:
        raise CalibrationError(f"{path.name}: a calibration file is .json, .yaml or .yml")
    if not isinstance(data, dict):
        raise CalibrationError(f"{path.name}: a mapping at the top level")
    return data, source


def _yaml(text, name):
    try:
        import yaml
    except ImportError:
        raise CalibrationError(f"{name}: reading YAML needs PyYAML: pip install "
                               f"mj_franka[calibration] (or give the calibration as JSON or a "
                               f"mapping)") from None

    class Loader(yaml.SafeLoader):
        pass

    def mapping(loader, node, deep=False):
        keys = set()
        for key_node, _ in node.value:
            key = loader.construct_object(key_node, deep=deep)
            if key in keys:
                raise CalibrationError(f"{name}: key {key!r} repeated (line {key_node.start_mark.line + 1})")
            keys.add(key)
        return loader.construct_mapping(node, deep=deep)

    Loader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, mapping)
    try:
        return yaml.load(text, Loader=Loader)
    except yaml.YAMLError as e:
        raise CalibrationError(f"{name}: not YAML: {e}") from None


def _raw(spec):
    """Every calibratable parameter as the spec states it, before compiling: no arithmetic, so
    the same on every platform."""
    def floats(a):
        return [None if math.isnan(v) else float(v) for v in np.atleast_1d(a)]
    joints = {n: {"damping": floats(spec.joint(n).damping),
                  "frictionloss": float(spec.joint(n).frictionloss),
                  "armature": float(spec.joint(n).armature)}
              for n in JOINTS if spec.joint(n) is not None}
    links = {}
    for n in LINKS:
        b = spec.body(n)
        if b is None:
            continue
        links[n] = {"mass": float(b.mass), "ipos": floats(b.ipos), "iquat": floats(b.iquat),
                    "inertia": floats(b.inertia), "fullinertia": floats(b.fullinertia)}
    return {"joints": joints, "links": links}


def _canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False)


def baseline_id(robot, spec):
    """robot + the sha256 of the packaged hand model's calibratable parameters, as stated."""
    return f"{robot}-{hashlib.sha256(_canonical(_raw(spec)).encode()).hexdigest()}"


def _tensor(body):
    """The body's inertia tensor about its center of mass in its frame, as a 3x3 array."""
    full = np.asarray(body.fullinertia, dtype=float)
    if not math.isnan(full[0]):
        xx, yy, zz, xy, xz, yz = full
        return np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
    w, x, y, z = np.asarray(body.iquat, dtype=float) / np.linalg.norm(body.iquat)
    r = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                  [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                  [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
    return r @ np.diag(np.asarray(body.inertia, dtype=float)) @ r.T


def _six(t):
    return [float(t[0, 0]), float(t[1, 1]), float(t[2, 2]), float(t[0, 1]), float(t[0, 2]),
            float(t[1, 2])]


def validate(data, robot, hand, spec, expected_base):
    """The calibration as {"joints": {name: {field: float}}, "links": {name: {field: value}}},
    or CalibrationError naming every refused field."""
    errors = []

    def refuse(field, reason):
        errors.append(f"{field}: {reason}")

    if not isinstance(data, dict):
        raise CalibrationError("calibration: a mapping at the top level")
    for key in data:
        if key not in TOP:
            refuse(str(key), f"unknown key (expected {', '.join(TOP)})")
    for key in ("schema_version", "robot", "base_model"):
        if key not in data:
            refuse(key, "missing")
    if "schema_version" in data and (not _number(data["schema_version"])
                                     or data["schema_version"] != SCHEMA_VERSION):
        refuse("schema_version", f"{data['schema_version']!r}; this mj_franka reads schema "
                                 f"{SCHEMA_VERSION}")
    if "robot" in data and data["robot"] != robot:
        refuse("robot", f"{data['robot']!r}, but the model is {robot!r}")
    if "base_model" in data and data["base_model"] != expected_base:
        refuse("base_model", f"{data['base_model']!r} is not this package's {robot} "
                             f"({expected_base}): the calibration was measured against other "
                             f"packaged parameters")

    def scalar(field, value):
        if not _number(value):
            hint = ""
            if isinstance(value, str):
                try:
                    float(value)
                    hint = (" (a string: YAML 1.1 reads an exponent without a decimal point, "
                            "such as 1e-06, as text; write 1.0e-06)")
                except ValueError:
                    pass
            refuse(field, f"{value!r} is not a number{hint}")
            return None
        if not math.isfinite(value):
            refuse(field, f"{value!r} is not finite")
            return None
        return float(value)

    def vector(field, value, n):
        if not isinstance(value, (list, tuple)) or len(value) != n:
            refuse(field, f"{value!r} is not a list of {n} numbers")
            return None
        out = [scalar(f"{field}[{i}]", v) for i, v in enumerate(value)]
        return None if None in out else out

    out = {"joints": {}, "links": {}}
    for section, targets, fields in (("joints", JOINTS, JOINT_FIELDS),
                                     ("links", LINKS, LINK_FIELDS)):
        entries = data.get(section, {})
        if not isinstance(entries, dict):
            refuse(section, "a mapping of names")
            continue
        for name, values in entries.items():
            where = f"{section}.{name}"
            if name not in targets:
                refuse(where, f"unknown target (expected one of {', '.join(targets)})")
                continue
            if name in HAND_LINKS + FINGER_JOINTS and not hand:
                refuse(where, "the model has no hand (hand=False)")
                continue
            if not isinstance(values, dict) or not values:
                refuse(where, f"a mapping of one or more of {', '.join(fields)}")
                continue
            parsed = {}
            for field, value in values.items():
                f = f"{where}.{field}"
                if field not in fields:
                    refuse(f, f"unknown field (expected {', '.join(fields)})")
                elif field == "com":
                    parsed[field] = vector(f, value, 3)
                elif field == "inertia":
                    parsed[field] = vector(f, value, 6)
                else:
                    parsed[field] = scalar(f, value)
                    if parsed[field] is not None and field == "mass" and parsed[field] <= 0:
                        refuse(f, f"{parsed[field]!r} kg is not positive")
                    elif parsed[field] is not None and field != "mass" and parsed[field] < 0:
                        refuse(f, f"{parsed[field]!r} is negative")
            if section == "joints" and "damping" in parsed:
                poly = list(spec.joint(name).damping)[1:]
                if any(v != 0 for v in poly):
                    refuse(f"{where}.damping", f"the packaged joint has nonlinear damping terms "
                                               f"{poly}, which schema 1 cannot replace")
            if section == "links" and "inertia" in parsed and parsed["inertia"] is not None:
                xx, yy, zz, xy, xz, yz = parsed["inertia"]
                t = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
                moments = np.linalg.eigvalsh(t)
                if moments[0] <= 0:
                    refuse(f"{where}.inertia", f"not positive definite (principal moments "
                                               f"{moments.tolist()})")
                elif moments[0] + moments[1] < moments[2] * (1 - TRIANGLE_TOLERANCE):
                    refuse(f"{where}.inertia", f"principal moments {moments.tolist()} break "
                                               f"the triangle inequality")
            out[section][name] = parsed
    joints = data.get("joints", {})
    given = [joints.get(n) for n in FINGER_JOINTS] if hand and isinstance(joints, dict) else []
    if any(isinstance(g, dict) for g in given):
        g1, g2 = (g if isinstance(g, dict) else {} for g in given)
        for field in sorted(set(g1) | set(g2)):
            if field in JOINT_FIELDS and (field not in g1 or field not in g2
                                          or g1[field] != g2[field]):
                refuse(f"joints.finger_joint1/2.{field}", "the fingers share one drive: give "
                                                         "both finger joints the same value")
    if errors:
        raise CalibrationError("calibration refused: " + "; ".join(errors))
    return out


def apply(spec, calibration):
    """Apply a validated calibration to spec in place; returns the changes, in order, as
    {target, field, before, after, units}."""
    changes = []
    for name, fields in calibration["joints"].items():
        joint = spec.joint(name)
        for field, value in fields.items():
            if field == "damping":
                before = float(joint.damping[0])
                damping = np.array(joint.damping, dtype=float)
                damping[0] = value
                joint.damping = damping
            else:
                before = float(getattr(joint, field))
                setattr(joint, field, value)
            changes.append({"target": f"joints.{name}", "field": field, "before": before,
                            "after": value, "units": (FINGER_UNITS if name in FINGER_JOINTS
                                                      else JOINT_FIELDS)[field]})
    for name, fields in calibration["links"].items():
        body = spec.body(name)
        if "mass" in fields:
            changes.append({"target": f"links.{name}", "field": "mass",
                            "before": float(body.mass), "after": fields["mass"], "units": "kg"})
            body.mass = fields["mass"]
        if "com" in fields:
            changes.append({"target": f"links.{name}", "field": "com",
                            "before": [float(v) for v in body.ipos], "after": fields["com"],
                            "units": "m"})
            body.ipos = fields["com"]
        if "inertia" in fields:
            changes.append({"target": f"links.{name}", "field": "inertia",
                            "before": _six(_tensor(body)), "after": fields["inertia"],
                            "units": "kg m^2"})
            body.fullinertia = fields["inertia"]
            body.inertia = [0.0, 0.0, 0.0]
            body.iquat = [1.0, 0.0, 0.0, 0.0]
        body.explicitinertial = True
    return changes


def digest(calibration):
    """The sha256 of the validated calibration, canonically written."""
    return hashlib.sha256(_canonical(calibration).encode()).hexdigest()
