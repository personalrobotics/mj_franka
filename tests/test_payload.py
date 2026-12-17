"""A payload set with libfranka's setLoad, carried by the simulated plant (#94).

    python tests/test_payload.py <report.json>

Needs only the installed package. mj_franka.fci.Arm.set_load adds the payload's mass and inertia
to link7's, which gravity compensation covers. Here each case is compared with a native MuJoCo
model built independently: the plant's MjSpec with the payload as a separate body on link7 at
the flange (0.107 m along link7's z axis, franka_description's joint8), with an explicit full
inertia and gravcomp 1.

Matrix: Panda and FR3; the hand, the bare flange, and an offset pusher on the flange (as in
examples/mounted_tool.py, rebuilt here); loads zero, L1 added, L2 replacing it, then cleared.

Declared before the first run (issue #94, protocol comment):
  E1 static      at three nonvertical poses, against the oracle: the mass matrix within
                 1e-12 kg m^2; qfrc_gravcomp, and qfrc_bias at a nonzero velocity, within
                 1e-10 N m
  E2 wrench      holding still, the change in published tau_J from no load to L1 equals the
                 torque that holds the payload's weight at its known moment arm from the flange,
                 J_F^T [f; r x f], within 1e-9 N m in float64; after float32 rounding (protocol
                 10's float state) the discrepancy is reported
  E3 transient   a 1000-period accelerating sweep on joints 1, 2, 4 and 6 tracked by the Arm,
                 against the same desired states on the oracle under a native JointImpedance:
                 |dq| <= 1e-9 rad, |d dq| <= 1e-7 rad/s
  E4 negative    an omitted payload, a double-counted one, and its inertia rotated 90 degrees
                 about z are each detected by E1 or E3 by at least 1e3 times the tolerance
  E5 fields      m_load, F_x_Cload and I_load are published as configured; combined with the
                 published end effector by libfranka's formulas (load_calculations.cpp,
                 reimplemented here), they equal the oracle's bodies beyond link7 (mass, centre
                 of mass and inertia about it, in the flange frame) within 1e-12 in float64;
                 after float32 rounding the discrepancy is reported
  E6 replace     after L2 the model equals an Arm's that set L2 directly, bitwise; after
                 clearing, the model is the base, bitwise, and the cleared segment's trace equals
                 a native JointImpedance's on the base model from the same state
  E7 siblings    two Arms on one model object: a load on one leaves the model's bytes and the
                 other's trace unchanged (bitwise against an Arm alone), and the loaded one's
                 trace differs
  E8 continue    replay(log, base) is bitwise across load changes; a native checkpoint on L1's
                 model continues bitwise on another L1 model, and is refused on the base and L2
                 models
  E9 refusals    each invalid load raises ValueError naming the field; the model's bytes, the
                 published load and the next trace are unchanged
  E10 no load    (outside this file) an Arm that never sets a load gives tests/test_fci_core.py's
                 report unchanged

Amended after run 1 (macOS arm64; every other check passed, as declared): E5 failed on both hand
plants at 4.5e-5, with the end effector alone off by the same amount and the payload's share
exact. The Arm publishes the hand as a configured end effector, a constant: the hand and
fingers at its start state, fingers open. The oracle took the fingers where they were after 400
held periods, closed by the grasp force. At the start state the published end effector agrees
to 3e-18. E5's oracle now takes the fingers at the start state; the tolerance is unchanged, and
the difference with the fingers where they are is reported (fingers_as_now): the published
I_ee does not follow the fingers, as a configured end effector does not.

Writes a deterministic JSON report and exits 1 on any failure.
"""

import hashlib
import json
import math
import os
import sys

import mujoco
import numpy as np

import mj_franka
from mj_franka import fci, models

FLANGE = np.array([0.0, 0.0, 0.107])  # franka_description: joint8, link7 to the flange
STEPS, HOLD = 1000, 200
STATE = mujoco.mjtState.mjSTATE_INTEGRATION
TOL = {"M": 1e-12, "gravity": 1e-10, "bias": 1e-10, "wrench": 1e-9, "q": 1e-9, "dq": 1e-7,
       "fields": 1e-12}


def rot(axis, angle):
    c, s = math.cos(angle), math.sin(angle)
    i, j = [(1, 2), (2, 0), (0, 1)][axis]
    r = np.eye(3)
    r[i, i], r[i, j], r[j, i], r[j, j] = c, -s, s, c
    return r


def load(mass, com, principal, r):
    """(m_load, F_x_Cload, I_load column-major) with the principal moments along r's axes."""
    tensor = r @ np.diag(principal) @ r.T
    return mass, np.array(com, dtype=float), tensor.flatten(order="F")


L1 = load(1.2, [0.03, -0.02, 0.06], [0.004, 0.006, 0.008], rot(0, 0.4) @ rot(1, -0.7))
L2 = load(0.6, [-0.01, 0.04, 0.10], [0.002, 0.0025, 0.003], rot(2, 1.1) @ rot(0, 0.3))
CLEAR = (0.0, np.zeros(3), np.zeros(9))
RZ90 = rot(2, math.pi / 2)


def rotated(payload):
    m, c, i = payload
    tensor = i.reshape(3, 3, order="F")
    return m, c, (RZ90 @ tensor @ RZ90.T).flatten(order="F")


def doubled(payload):
    m, c, i = payload
    return 2 * m, c, 2 * i


# ---- the plants -------------------------------------------------------------------------------

PUSHER = {"mass": 0.35, "ipos": [0.002, -0.001, 0.045], "inertia": [4.5e-4, 4.6e-4, 5.0e-5]}


def plant_spec(robot, plant):
    if plant == "hand":
        return models.spec(robot)
    spec = models.spec(robot, hand=False)
    if plant == "pusher":
        flange = spec.site("flange")
        body = spec.body("link7").add_body(name="pusher", pos=flange.pos, quat=flange.quat,
                                           gravcomp=1, explicitinertial=True, **PUSHER)
        body.add_geom(name="pusher", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                      size=[0.015, 0.04, 0], pos=[0, 0, 0.04], contype=2, conaffinity=1)
        body.add_site(name="wrench_ref", pos=[0, 0, 0.08], size=[0.002] * 3)
    return spec


def oracle(robot, plant, payloads):
    """The plant with each payload a separate body on link7 at the flange."""
    spec = plant_spec(robot, plant)
    for k, (m, c, i) in enumerate(payloads):
        if m == 0:
            continue
        t = i.reshape(3, 3, order="F")
        spec.body("link7").add_body(
            name=f"payload{k}", pos=FLANGE, gravcomp=1, explicitinertial=True, mass=m, ipos=c,
            fullinertia=[t[0, 0], t[1, 1], t[2, 2], t[0, 1], t[0, 2], t[1, 2]])
    return spec.compile()


def arm_args(plant):
    return {"hand": plant == "hand", "reflex_site": "wrench_ref" if plant == "pusher" else None}


def config(robot, plant):
    c = models.config(robot, plant == "hand")
    if plant == "pusher":
        c.reflex_site = "wrench_ref"
    return c


def model_bytes(model):
    buf = np.empty(mujoco.mj_sizeModel(model), dtype=np.uint8)
    mujoco.mj_saveModel(model, None, buf)
    return buf.tobytes()


def sha(model):
    return hashlib.sha256(model_bytes(model)).hexdigest()


def world(model, data):
    out = np.empty(mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_INTEGRATION))
    mujoco.mj_getState(model, data, out, mujoco.mjtState.mjSTATE_INTEGRATION)
    return out


# The integration state without xfrc_applied (one wrench per body, zero throughout): the oracle
# has one more body than the Arm's model.
_SHARED = int(mujoco.mjtState.mjSTATE_INTEGRATION) & ~int(mujoco.mjtState.mjSTATE_XFRC_APPLIED)


def transfer(src_model, state, dst_model):
    """dst_model's data in the state src_model's full integration state describes."""
    src = mujoco.MjData(src_model)
    mujoco.mj_setState(src_model, src, state, mujoco.mjtState.mjSTATE_INTEGRATION)
    assert not np.any(src.xfrc_applied)
    shared = np.empty(mujoco.mj_stateSize(src_model, _SHARED))
    mujoco.mj_getState(src_model, src, shared, _SHARED)
    data = mujoco.MjData(dst_model)
    mujoco.mj_setState(dst_model, data, shared, _SHARED)
    mujoco.mj_forward(dst_model, data)
    return data


failures = []


def check(ok, name, detail):
    print(("ok    " if ok else "FAIL  ") + f"{name}: {detail}")
    if not ok:
        failures.append(name)
    return bool(ok)


# ---- E1: static terms -------------------------------------------------------------------------

def poses(model):
    home = model.key("home").qpos[:7].copy()
    return [home + np.array(d) for d in ([0.3, 0.4, -0.2, -0.3, 0.5, 0.6, -0.4],
                                         [-0.6, -0.3, 0.4, -0.8, -0.4, 0.9, 0.8],
                                         [0.9, 0.6, -0.5, 0.4, 0.7, -0.3, 0.2])]


DQ = np.array([0.3, -0.2, 0.4, 0.1, -0.5, 0.3, 0.6])


def terms(model, q, dq):
    data = mujoco.MjData(model)
    data.qpos[:7], data.qvel[:7] = q, dq
    mujoco.mj_forward(model, data)
    full = np.zeros((model.nv, model.nv))
    mujoco.mj_fullM(model, data, full)
    return {"M": full, "gravity": data.qfrc_gravcomp.copy(), "bias": data.qfrc_bias.copy()}


def static(model, reference):
    """The largest difference of each term over the poses, against reference."""
    out = {"M": 0.0, "gravity": 0.0, "bias": 0.0}
    for q in poses(reference):
        a, b = terms(model, q, DQ), terms(reference, q, DQ)
        for k in out:
            out[k] = max(out[k], float(np.max(np.abs(a[k] - b[k]))))
    return out


def ratio(diffs):
    return max(diffs[k] / TOL[k] for k in diffs)


# ---- E3: the accelerating sweep ---------------------------------------------------------------

def desired(q0, k):
    """q_d, dq_d at period k: 0.1 (1 - cos 2 pi t) rad on joints 1, 2, 4 and 6."""
    t, w = (k + 1) * fci.DT, 2 * math.pi
    q, dq = q0.copy(), np.zeros(7)
    for j, s in zip((0, 1, 3, 5), (1, -1, 1, -1)):
        q[j] += s * 0.1 * (1 - math.cos(w * t))
        dq[j] = s * 0.1 * w * math.sin(w * t)
    return q, dq


def sweep_arm(arm):
    """Track the sweep from where the arm is; returns the q, dq rows and the segment."""
    q0 = arm.state()["q"].copy()
    qs, dqs = [], []
    for k in range(STEPS):
        arm.track(*desired(q0, k))
        s = arm.step()
        qs.append(s["q"].copy())
        dqs.append(s["dq"].copy())
    return np.array(qs), np.array(dqs), arm.log["segments"][-1]


def sweep_native(model, cfg, start, start_model):
    data = transfer(start_model, start, model)
    control = mj_franka.JointImpedance(mj_franka.Panda(model, cfg))
    control.start(data)
    q0 = data.qpos[:7].copy()
    qs, dqs = [], []
    for k in range(STEPS):
        r = control.step(data, *desired(q0, k))
        qs.append(np.array(r.q))
        dqs.append(np.array(r.dq))
    return np.array(qs), np.array(dqs)


def transient(robot, plant, payload, reference):
    """Arm with payload swept, against the native sweep on reference: the largest q and dq
    differences."""
    arm = fci.Arm(robot, model=plant_spec(robot, plant).compile(), **arm_args(plant))
    if payload is not None:
        arm.set_load(*payload)
    q, dq, segment = sweep_arm(arm)
    nq, ndq = sweep_native(reference, config(robot, plant), segment["start"], arm.model)
    return {"q": float(np.max(np.abs(q - nq))), "dq": float(np.max(np.abs(dq - ndq)))}


# ---- E2 and E5: published torque and fields ---------------------------------------------------

def skew(c):
    return np.array([[0, -c[2], c[1]], [c[2], 0, -c[0]], [-c[1], c[0], 0]])


def combine(m_ee, c_ee, i_ee, m_l, c_l, i_l):
    """libfranka 0.21.3's m_total, F_x_Ctotal, I_total (src/load_calculations.cpp)."""
    m = m_ee + m_l
    c = (m_ee * c_ee + m_l * c_l) / m if m > 0 else np.zeros(3)

    def at_flange(i, mass, com):
        return i - mass * skew(com) @ skew(com) if mass > 0 else np.zeros((3, 3))

    flange = at_flange(i_ee, m_ee, c_ee) + at_flange(i_l, m_l, c_l)
    return m, c, flange + m * skew(c) @ skew(c)


def beyond_link7(model, data):
    """The oracle's bodies beyond link7: mass, centre of mass and inertia about it, in the
    flange frame (link7's axes, 0.107 m along its z)."""
    link7 = model.body("link7").id

    def beyond(i):
        while i > 0:
            i = model.body_parentid[i]
            if i == link7:
                return True
        return False

    ids = [i for i in range(model.nbody) if beyond(i)]
    mass = sum(model.body_mass[i] for i in ids)
    r7, p7 = data.xmat[link7].reshape(3, 3), data.xpos[link7]
    if mass == 0:
        return 0.0, np.zeros(3), np.zeros((3, 3))
    com = sum(model.body_mass[i] * data.xipos[i] for i in ids) / mass
    inertia = np.zeros((3, 3))
    for i in ids:
        r = data.ximat[i].reshape(3, 3)
        d = data.xipos[i] - com
        inertia += r @ np.diag(model.body_inertia[i]) @ r.T
        inertia += model.body_mass[i] * (d @ d * np.eye(3) - np.outer(d, d))
    flange = p7 + r7 @ FLANGE
    return float(mass), r7.T @ (com - flange), r7.T @ inertia @ r7


def totals(state, dtype):
    f = {k: np.asarray(state[k], dtype=dtype).astype(float) for k in
         ("m_ee", "F_x_Cee", "I_ee", "m_load", "F_x_Cload", "I_load")}
    return combine(float(f["m_ee"]), f["F_x_Cee"], f["I_ee"].reshape(3, 3, order="F"),
                   float(f["m_load"]), f["F_x_Cload"], f["I_load"].reshape(3, 3, order="F"))


def field_error(state, reference, dtype):
    m, c, i = totals(state, dtype)
    rm, rc, ri = reference
    return max(abs(m - rm), float(np.max(np.abs(c - rc))), float(np.max(np.abs(i - ri))))


def weight_torque(model, data, payload):
    """J_F^T [f; r x f]: the torque that holds the payload's weight, from the flange Jacobian
    and the moment arm r from the flange to the payload's centre of mass."""
    m, c, _ = payload
    link7 = model.body("link7").id
    r7, p7 = data.xmat[link7].reshape(3, 3), data.xpos[link7]
    flange = p7 + r7 @ FLANGE
    jacp, jacr = np.zeros((3, model.nv)), np.zeros((3, model.nv))
    mujoco.mj_jac(model, data, jacp, jacr, flange, link7)
    f = -m * model.opt.gravity
    r = r7 @ c
    return (jacp.T @ f + jacr.T @ np.cross(r, f))[:7]


# ---- one robot and plant ----------------------------------------------------------------------

def case(robot, plant, report):
    tag = f"{robot}/{plant}"
    base_model = plant_spec(robot, plant).compile()
    o = {"zero": oracle(robot, plant, []), "L1": oracle(robot, plant, [L1]),
         "L2": oracle(robot, plant, [L2])}
    out = report.setdefault(tag, {})

    # E1, with the Arm's model at each step of zero, added, replaced, cleared.
    arm = fci.Arm(robot, model=base_model, **arm_args(plant))
    e1 = {"zero": static(arm.model, o["zero"])}
    arm.set_load(*L1)
    e1["added"] = static(arm.model, o["L1"])
    l1_model = arm.model
    arm.set_load(*L2)
    e1["replaced"] = static(arm.model, o["L2"])
    l2_model = arm.model
    arm.set_load(*CLEAR)
    e1["cleared"] = static(arm.model, o["zero"])
    out["E1"] = e1
    worst = max(ratio(v) for v in e1.values())
    check(worst <= 1, f"E1 static {tag}",
          "; ".join(f"{k} M {v['M']:.1e}, gravity {v['gravity']:.1e}, bias {v['bias']:.1e}"
                    for k, v in e1.items()))

    # E3: the sweep under L1, and with no load.
    e3 = {"L1": transient(robot, plant, L1, o["L1"]), "zero": transient(robot, plant, None,
                                                                         o["zero"])}
    out["E3"] = e3
    check(all(v["q"] <= TOL["q"] and v["dq"] <= TOL["dq"] for v in e3.values()),
          f"E3 transient {tag}", "; ".join(f"{k} q {v['q']:.1e} rad, dq {v['dq']:.1e} rad/s"
                                           for k, v in e3.items()))

    # E4: negative controls, by E1 and E3 against the L1 oracle.
    e4 = {}
    for name, bad in (("omitted", None), ("doubled", doubled(L1)), ("rotated", rotated(L1))):
        a = fci.Arm(robot, model=base_model, **arm_args(plant))
        if bad is not None:
            a.set_load(*bad)
        s = static(a.model, o["L1"])
        t = transient(robot, plant, bad, o["L1"])
        e4[name] = {"static": s, "transient": t,
                    "ratio": max(ratio(s), t["q"] / TOL["q"], t["dq"] / TOL["dq"])}
    out["E4"] = e4
    check(all(v["ratio"] >= 1e3 for v in e4.values()), f"E4 negative {tag}",
          "; ".join(f"{k} detected at {v['ratio']:.1e} x tolerance" for k, v in e4.items()))

    # E2: holding still, the published tau_J's change.
    a = fci.Arm(robot, model=base_model, **arm_args(plant))
    for _ in range(HOLD):
        a.step()
    before = a.state()["tau_J"].copy()
    q_before = a.state()["q"].copy()
    a.set_load(*L1)
    now = a.state()["tau_J"].copy()
    data = mujoco.MjData(base_model)
    mujoco.mj_setState(base_model, data, world(a.model, a.data), STATE)
    mujoco.mj_forward(base_model, data)
    expect = weight_torque(base_model, data, L1)
    immediate = float(np.max(np.abs(now - before - expect)))
    for _ in range(HOLD):
        a.step()
    held = a.state()
    mujoco.mj_setState(base_model, data, world(a.model, a.data), STATE)
    mujoco.mj_forward(base_model, data)
    expect_held = weight_torque(base_model, data, L1)
    after = float(np.max(np.abs(held["tau_J"] - before - expect_held)))
    f32 = float(np.max(np.abs(held["tau_J"].astype(np.float32).astype(float)
                              - before.astype(np.float32).astype(float) - expect_held)))
    moved = float(np.max(np.abs(held["q"] - q_before)))
    out["E2"] = {"at_set": immediate, "after_hold": after, "after_hold_float32": f32,
                 "moved_rad": moved, "expected_norm": float(np.linalg.norm(expect_held))}
    check(immediate <= TOL["wrench"] and after <= TOL["wrench"], f"E2 wrench {tag}",
          f"|change - J_F^T [f; r x f]| at setLoad {immediate:.1e} N m, after {HOLD} periods "
          f"held {after:.1e} N m (float32 {f32:.1e}); torque {np.linalg.norm(expect_held):.2f} "
          f"N m; moved {moved:.1e} rad")

    # E5: the published fields.
    s = a.state()
    given = (s["m_load"] == L1[0] and np.array_equal(s["F_x_Cload"], L1[1])
             and np.array_equal(s["I_load"], L1[2]))
    od = transfer(a.model, world(a.model, a.data), o["L1"])
    moved = field_error(s, beyond_link7(o["L1"], od), np.float64)
    if plant == "hand":  # the hand as the Arm publishes it: its fingers at the start state
        od.qpos[7:9] = o["L1"].key("home").qpos[7:9]
        mujoco.mj_forward(o["L1"], od)
    reference = beyond_link7(o["L1"], od)
    e64, e32 = field_error(s, reference, np.float64), field_error(s, reference, np.float32)
    zd = transfer(a.model, world(a.model, a.data), o["zero"])
    if plant == "hand":
        zd.qpos[7:9] = o["zero"].key("home").qpos[7:9]
        mujoco.mj_forward(o["zero"], zd)
    ee = beyond_link7(o["zero"], zd)
    ee_err = max(abs(s["m_ee"] - ee[0]), float(np.max(np.abs(s["F_x_Cee"] - ee[1]))),
                 float(np.max(np.abs(s["I_ee"].reshape(3, 3, order="F") - ee[2]))))
    out["E5"] = {"as_configured": bool(given), "totals_float64": e64, "totals_float32": e32,
                 "end_effector_only": ee_err, "fingers_as_now": moved}
    check(given and e64 <= TOL["fields"], f"E5 fields {tag}",
          f"published as configured {given}; totals vs the oracle {e64:.1e} (float32 {e32:.1e}); "
          f"end effector alone {ee_err:.1e}; with the fingers where they are now {moved:.1e}")

    # E6: replace and clear.
    direct = fci.Arm(robot, model=base_model, **arm_args(plant))
    direct.set_load(*L2)
    replaced = model_bytes(l2_model) == model_bytes(direct.model)
    cleared_is_base = arm.model is base_model and sha(arm.model) == sha(base_model)
    q, dq, segment = sweep_arm(arm)
    nq, ndq = sweep_native(base_model, config(robot, plant), segment["start"], arm.model)
    cleared_trace = np.array_equal(q, nq) and np.array_equal(dq, ndq)
    out["E6"] = {"replaced_equals_direct": replaced, "cleared_is_base": cleared_is_base,
                 "cleared_trace_bitwise": cleared_trace}
    check(replaced and cleared_is_base and cleared_trace, f"E6 replace {tag}",
          f"L2 after L1 == L2 directly: {replaced}; cleared model is the base: "
          f"{cleared_is_base}; cleared trace == native on the base: {cleared_trace}")

    # E8: replay across the load changes, and native checkpoints.
    a = fci.Arm(robot, model=base_model, **arm_args(plant))
    sweep_arm(a)
    a.set_load(*L1)
    sweep_arm(a)
    a.set_load(*L2)
    sweep_arm(a)
    a.set_load(*CLEAR)
    sweep_arm(a)
    equal, first = fci.replay(a.log, base_model)
    cfg = config(robot, plant)
    panda = mj_franka.Panda(l1_model, cfg)
    d = mujoco.MjData(l1_model)
    mujoco.mj_resetDataKeyframe(l1_model, d, l1_model.key("home").id)
    mujoco.mj_forward(l1_model, d)
    c = mj_franka.Controller(panda)
    home = d.qpos[:7].copy()
    c.reset(home)
    target = home + np.array([0.05, -0.05, 0.0, 0.05, 0.0, 0.0, 0.0])
    for _ in range(20):
        c.tick(d, target)
    cp = mj_franka.Checkpoint.capture(panda, d, c)

    def go(p, m):
        dd, cc = mujoco.MjData(m), mj_franka.Controller(p)
        cp.restore(p, dd, cc)
        for _ in range(20):
            cc.tick(dd, target)
        return world(m, dd).tobytes()

    for _ in range(20):
        c.tick(d, target)
    continued = world(l1_model, d).tobytes()
    other = fci.Arm(robot, model=base_model, **arm_args(plant))
    other.set_load(*L1)
    matching = go(mj_franka.Panda(other.model, cfg), other.model) == continued
    refused = {}
    for name, m in (("base", base_model), ("L2", l2_model)):
        try:
            go(mj_franka.Panda(m, cfg), m)
            refused[name] = False
        except ValueError:
            refused[name] = True
    out["E8"] = {"replay": bool(equal), "first_difference": first, "matching": matching,
                 "refused": refused}
    check(equal and matching and all(refused.values()), f"E8 continue {tag}",
          f"replay across zero, L1, L2, cleared: {equal} {first or ''}; L1 checkpoint continues "
          f"on another L1 model bitwise: {matching}; refused on {refused}")


def siblings(robot, report):
    shared = models.load(robot)
    before = sha(shared)
    a, b = fci.Arm(robot, model=shared), fci.Arm(robot, model=shared)
    alone = fci.Arm(robot)
    a.set_load(*L1)
    rows = {"a": [], "b": [], "alone": []}
    q0 = alone.state()["q"].copy()
    for k in range(STEPS):
        for name, x in (("a", a), ("b", b), ("alone", alone)):
            x.track(*desired(q0, k))
            rows[name].append(x.step()["q"].copy())
    untouched = sha(shared) == before and b.model is shared
    same = np.array_equal(rows["b"], rows["alone"])
    differs = not np.array_equal(rows["a"], rows["b"])
    report[f"{robot}/siblings"] = {"model_unchanged": untouched, "sibling_bitwise": same,
                                   "loaded_differs": differs}
    check(untouched and same and differs, f"E7 siblings {robot}",
          f"shared model unchanged {untouched}; sibling == an Arm alone, bitwise: {same}; "
          f"the loaded arm's trace differs: {differs}")


INVALID = {
    "m_load negative": ((-0.1, L1[1], L1[2]), "m_load"),
    "m_load NaN": ((float("nan"), L1[1], L1[2]), "m_load"),
    "F_x_Cload infinite": ((1.0, [0.0, float("inf"), 0.0], L1[2]), "F_x_Cload"),
    "F_x_Cload shape": ((1.0, [0.0, 0.0], L1[2]), "F_x_Cload"),
    "I_load shape": ((1.0, L1[1], L1[2][:8]), "I_load"),
    "I_load asymmetric": ((1.0, L1[1], [1e-3, 2e-4, 0, 0, 1e-3, 0, 0, 0, 1e-3]), "I_load"),
    "I_load not PSD": ((1.0, L1[1], np.diag([1e-3, -1e-4, 1e-3]).flatten()), "I_load"),
    "I_load triangle": ((1.0, L1[1], np.diag([1e-3, 1e-3, 3e-3]).flatten()), "I_load"),
}


def refusals(robot, report):
    out = {}
    for name, (args, field) in INVALID.items():
        a, twin = fci.Arm(robot), fci.Arm(robot)
        a.set_load(*L1)
        twin.set_load(*L1)
        before, published = sha(a.model), {k: np.copy(a.state()[k])
                                            for k in ("m_load", "F_x_Cload", "I_load")}
        try:
            a.set_load(*args)
            message = None
        except ValueError as e:
            message = str(e)
        kept = sha(a.model) == before and all(np.array_equal(a.state()[k], v)
                                              for k, v in published.items())
        q0 = a.state()["q"].copy()
        trace = []
        for x in (a, twin):
            rows = []
            for k in range(100):
                x.track(*desired(q0, k))
                rows.append(x.step()["q"].copy())
            trace.append(np.array(rows))
        out[name] = {"refused": message is not None and field in message, "message": message,
                     "kept": kept, "trace_unchanged": bool(np.array_equal(*trace))}
    report[f"{robot}/refusals"] = out
    check(all(v["refused"] and v["kept"] and v["trace_unchanged"] for v in out.values()),
          f"E9 refusals {robot}", "; ".join(
              f"{k}: {'refused' if v['refused'] else 'ACCEPTED'}"
              f"{'' if v['kept'] and v['trace_unchanged'] else ' (state changed)'}"
              for k, v in out.items()))


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    report = {"mj_franka": mj_franka.__version__, "mujoco": mujoco.__version__,
              "tolerances": TOL}
    for robot in ("panda", "fr3"):
        for plant in ("hand", "flange", "pusher"):
            case(robot, plant, report)
        siblings(robot, report)
        refusals(robot, report)
    report["failures"] = failures
    tmp = sys.argv[1] + ".tmp"
    with open(tmp, "w") as fh:
        json.dump(report, fh, indent=1, sort_keys=True, default=str)
        fh.write("\n")
    os.replace(tmp, sys.argv[1])
    print(f"{len(failures)} failure(s)")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
