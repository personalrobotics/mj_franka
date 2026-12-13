"""The internal joint impedance controller driven by a desired state (mj_franka.JointImpedance,
issue #58), from an installed wheel, on both packaged robots.

    python tests/test_joint_impedance.py <report.json>

A JointImpedance is the robot model Motion uses after it has made the desired state. An FCI
server owns the desired state and hands it over, so the server path is only faithful if the two
give the same arm. Declared before the first run:

  free      on the packaged model (no table), a joint position Motion (examples/joint_motion.py's
            position case) from home; a
            JointImpedance from the same state, given each period's q_d and dq_d, gives the same
            q, dq and applied torque in every period, bitwise, and finishes running
  contact   a joint position Motion lowering joint 2 at 0.01 rad/s (reached over 0.5 s) onto a
            table and into it until the collision reflex, in contact for at least 20 periods before it; the
            JointImpedance replay is bitwise the same in every period, including the period the
            reflex stops it (status reflex)
  restore   from a checkpoint captured halfway between first contact and the reflex, the
            remaining periods continue bitwise the same as without it; a TorqueControl's
            checkpoint is refused
  refusals  a 2 ms model is refused (ValueError); a non-finite desired state ends with status
            fault before any physics step (data unchanged)
  repeat    the report is the same, byte for byte, on a second run on the same build

Writes the report (SHA-256 of each replayed trace) and exits 1 on any failure.
"""

import hashlib
import importlib.util
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

import mj_franka

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("joint_motion", ROOT / "examples" / "joint_motion.py")
ex = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ex)

failures = []


def check(ok, what):
    print(("PASS " if ok else "FAIL ") + what)
    if not ok:
        failures.append(what)


def scene(robot):
    spec = mujoco.MjSpec.from_file(str(mj_franka.models.path(robot)))
    spec.worldbody.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                            size=[0.2, 0.2, 0.245], pos=[0.55, 0.0, 0.245])
    return spec.compile()


def home(model):
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    return data


def digest(*arrays):
    h = hashlib.sha256()
    for a in arrays:
        h.update(np.ascontiguousarray(a, dtype=np.float64).tobytes())
    return h.hexdigest()


def replay(panda, data, trace):
    """Drive a JointImpedance with a Motion trace's desired states; per-period q, dq, tau."""
    control = mj_franka.JointImpedance(panda)
    control.start(data)
    rows = {"q": [], "dq": [], "tau": [], "status": []}
    for q_d, dq_d in zip(trace["q_d"], trace["dq_d"]):
        r = control.step(data, np.ascontiguousarray(q_d), np.ascontiguousarray(dq_d))
        rows["q"].append(r.q), rows["dq"].append(r.dq), rows["tau"].append(r.tau)
        rows["status"].append(int(r.status))
        if control.status != mj_franka.MotionStatus.RUNNING:
            break
    return control, {k: np.array(v) for k, v in rows.items()}


def compare(label, trace, rows):
    n = len(trace["q"])
    same_length = len(rows["q"]) == n
    equal = same_length and all(np.array_equal(trace[k], rows[k]) for k in ("q", "dq", "tau"))
    first = None
    if not equal and same_length:
        for k in ("q", "dq", "tau"):
            bad = np.flatnonzero(np.any(trace[k] != rows[k], axis=1))
            if bad.size:
                first = (k, int(bad[0]))
                break
    check(equal, f"{label}: {n} periods equal to the Motion bitwise"
          + ("" if same_length else f" (replay ran {len(rows['q'])})")
          + ("" if first is None else f"; first difference {first[0]} at period {first[1]}"))
    return digest(rows["q"], rows["dq"], rows["tau"])


def free(robot, report):
    model = mj_franka.models.load(robot)
    panda = mj_franka.Panda(model, mj_franka.models.config(robot))
    data = home(model)
    q0 = data.qpos[:7].copy()
    motion = mj_franka.Motion(panda, mj_franka.MotionConfig(mj_franka.MotionType.JOINT_POSITION))
    motion.start(data)
    trace = motion.run(data, ex.position_commands(q0))
    check(motion.status == mj_franka.MotionStatus.FINISHED, f"{robot} free: the Motion finished")
    control, rows = replay(panda, home(model), trace)
    report[f"{robot}/free"] = compare(f"{robot} free", trace, rows)
    check(control.status == mj_franka.MotionStatus.RUNNING,
          f"{robot} free: the JointImpedance is still running")


def contact(robot, report):
    model = scene(robot)
    panda = mj_franka.Panda(model, mj_franka.models.config(robot))
    data = home(model)
    q0 = data.qpos[:7].copy()
    # Joint 2 down at 0.01 rad/s, the speed reached smoothly over 500 periods: through the table
    # top, until the reflex.
    k = np.arange(1, 12001)
    ramp = 500
    speed = 0.01 * np.where(k < ramp, np.sin(np.pi * k / (2 * ramp)) ** 2, 1.0)
    lower = np.zeros(7)
    lower[1] = 1.0
    commands = np.ascontiguousarray(q0 + np.outer(np.cumsum(speed) * 1e-3, lower))
    motion = mj_franka.Motion(panda, mj_franka.MotionConfig(mj_franka.MotionType.JOINT_POSITION))
    motion.start(data)
    trace = motion.run(data, commands)
    check(motion.status == mj_franka.MotionStatus.REFLEX,
          f"{robot} contact: the Motion ended on the reflex ({motion.status.name}, "
          f"period {len(trace['q']) - 1})")
    control, rows = replay(panda, home(model), trace)
    report[f"{robot}/contact"] = compare(f"{robot} contact", trace, rows)
    check(control.status == mj_franka.MotionStatus.REFLEX
          and len(rows["q"]) == len(trace["q"]),
          f"{robot} contact: the replay ended on the reflex at the same period")
    first = first_contact(model, panda, trace)
    reflex = len(trace["q"]) - 1
    check(first is not None and reflex - first >= 20,
          f"{robot} contact: first contact at period {first}, reflex at {reflex}")
    return model, panda, trace, first


def first_contact(model, panda, trace):
    table = model.geom("table").id
    data = home(model)
    control = mj_franka.JointImpedance(panda)
    control.start(data)
    for k in range(len(trace["q"])):
        control.step(data, trace["q_d"][k], trace["dq_d"][k])
        if any(table in (c.geom1, c.geom2) for c in data.contact[:data.ncon]):
            return k
    return None


def restore(robot, model, panda, trace, first):
    """Split in contact, halfway to the reflex, and continue both ways."""
    at = ((first or 0) + len(trace["q"])) // 2
    data = home(model)
    control = mj_franka.JointImpedance(panda)
    control.start(data)
    for k in range(at):
        control.step(data, trace["q_d"][k], trace["dq_d"][k])
    checkpoint = control.capture(data)
    table = model.geom("table").id
    touching = any(table in (c.geom1, c.geom2) for c in data.contact[:data.ncon])

    def continue_(c, d):
        out = []
        for k in range(at, len(trace["q"])):
            r = c.step(d, trace["q_d"][k], trace["dq_d"][k])
            out.append(np.concatenate([r.q, r.dq, r.tau]))
        return np.array(out)

    straight = continue_(control, data)
    other = mj_franka.JointImpedance(panda)
    data2 = mujoco.MjData(model)
    other.restore(data2, checkpoint)
    again = continue_(other, data2)
    check(touching and np.array_equal(straight, again),
          f"{robot} restore: split in contact at period {at}; {len(again)} periods bitwise equal")
    torque = mj_franka.TorqueControl(panda)
    torque.start(home(model))
    try:
        other.restore(data2, torque.capture(data2))
        check(False, f"{robot} restore: a TorqueControl checkpoint is refused")
    except ValueError:
        check(True, f"{robot} restore: a TorqueControl checkpoint is refused")


def refusals(robot):
    spec = mujoco.MjSpec.from_file(str(mj_franka.models.path(robot)))
    spec.option.timestep = 0.002
    slow = spec.compile()
    try:
        mj_franka.JointImpedance(mj_franka.Panda(slow, mj_franka.models.config(robot)))
        check(False, f"{robot} refusals: a 2 ms model is refused")
    except ValueError:
        check(True, f"{robot} refusals: a 2 ms model is refused")
    model = mj_franka.models.load(robot)
    panda = mj_franka.Panda(model, mj_franka.models.config(robot))
    data = home(model)
    control = mj_franka.JointImpedance(panda)
    control.start(data)
    before = (data.time, data.qpos.copy(), data.qvel.copy())
    q_d = data.qpos[:7].copy()
    q_d[3] = np.nan
    control.step(data, q_d, np.zeros(7))
    check(control.status == mj_franka.MotionStatus.FAULT
          and control.reason == "the desired state is infinite or NaN"
          and data.time == before[0] and np.array_equal(data.qpos, before[1])
          and np.array_equal(data.qvel, before[2]),
          f"{robot} refusals: a NaN desired state faults before any physics step")


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    report = {"mj_franka": mj_franka.__version__, "mujoco": mujoco.__version__}
    for robot in ("panda", "fr3"):
        free(robot, report)
        model, panda, trace, first = contact(robot, report)
        restore(robot, model, panda, trace, first)
        refusals(robot)
    report["failures"] = failures
    Path(sys.argv[1]).write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"{len(failures)} failure(s); report: {sys.argv[1]}")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
