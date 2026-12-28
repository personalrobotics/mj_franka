"""The gains and limits of the shipped controls, sessions and torque laws, refused where they are
given (docs/api.md, "What each configuration accepts"; issue #177), from an installed wheel. The
checks below were declared before the first run.

    python tests/test_gain_refusals.py <report.json>

  refusals   for every enumerated parameter, and every element of an array or 6 x 6 matrix, a
             default configuration with that one value replaced is given to each control that
             takes it: NaN, +inf and -inf, and the documented out-of-range values (0 and -1 where
             the range is > 0, -1 where it is >= 0). Each must raise ValueError whose message names
             the parameter (with its index) and the value ("got nan", "got -1"). The range's edge
             is accepted: 0 where it is >= 0, and +inf for ImpedanceConfig.stop_force, whose
             default it is. The controls: TorqueControl, TorquePool, CartesianImpedance,
             ImpedancePool, compliance_gains, Motion (with and without an external torque),
             MotionPool, CartesianMotion (likewise), CartesianMotionPool, Panda (the PandaConfig
             every control's model has), and mj_franka.hardware's JointImpedanceLaw,
             CartesianImpedanceLaw, Session, MotionSession, CartesianSession and TorqueSession.
  set_gains  CartesianImpedance.set_gains and CartesianImpedanceLaw.set_gains refuse as the
             constructors do and leave the gains as they were.
  alignment  CartesianImpedanceLaw's alignment tolerances, set after construction: a
             TorqueSession with that law is refused at its start, its reason naming the tolerance.
  unchanged  after every refusal, a TorqueControl, a CartesianImpedance and a Motion run bitwise
             as the same ones did before the first.
Pools are given one worker. The same refusals are checked in C++ by tests/gain_refusals.cpp
(ctest gain_refusals). Writes the report: per control and parameter, the values tried, refused
with the parameter named, and accepted, and the message for the first element's NaN. Exits 1 if
any check failed. Running it twice gives the same report.
"""

import json
import math
import sys

import mujoco
import numpy as np

import mj_franka
from mj_franka import hardware

REPORT = {}
FAILURES = []
NAN, INF = float("nan"), float("inf")
POSITIVE, NONNEGATIVE, FINITE, NONNEGATIVE_OR_INF = "> 0", ">= 0", "finite", ">= 0 or +inf"
REFUSED = {FINITE: [NAN, INF, -INF], POSITIVE: [NAN, INF, -INF, 0.0, -1.0],
           NONNEGATIVE: [NAN, INF, -INF, -1.0], NONNEGATIVE_OR_INF: [NAN, -INF, -1.0]}
ACCEPTED = {FINITE: [], POSITIVE: [], NONNEGATIVE: [0.0], NONNEGATIVE_OR_INF: [0.0, INF]}


def shown(v):
    if math.isnan(v):
        return "nan"
    if math.isinf(v):
        return "inf" if v > 0 else "-inf"
    return f"{v:g}"


def replaced(obj, path, i, n, v):
    """obj with the value at attribute path (dotted), element i of n (a 6 x 6 matrix when n is
    36, row i % 6 and column i // 6, as C++'s column-major index i), set to v."""
    parts = path.split(".")
    chain = [obj]
    for p in parts[:-1]:
        chain.append(getattr(chain[-1], p))
    leaf = getattr(chain[-1], parts[-1])
    if n == 1:
        new = v
    elif n == 36:
        new = np.array(leaf, dtype=float)
        new[i % 6, i // 6] = v
    else:
        new = list(leaf)
        new[i] = v
    setattr(chain[-1], parts[-1], new)
    for k in reversed(range(len(parts) - 1)):
        setattr(chain[k], parts[k], chain[k + 1])
    return obj


def element(name, i, n):
    if n == 36:
        return f"{name}[{i % 6}, {i // 6}]"
    return f"{name}[{i}]" if n > 1 else name


def param(control, name, n, rng, make):
    """Parameter name (as the message names it; n elements) of a control: make(i, v) builds the
    control from a default configuration with element i set to v."""
    t = {"tried": 0, "refused": 0, "accepted": 0}
    bad = []
    for i in range(n):
        e = element(name, i, n)
        for v in REFUSED[rng]:
            t["tried"] += 1
            try:
                make(i, v)
                bad.append(f"{e} = {shown(v)}: accepted")
            except ValueError as err:
                m = str(err)
                if f"{e} must be" in m and f"got {shown(v)}" in m:
                    t["refused"] += 1
                else:
                    bad.append(f"{e} = {shown(v)}: {m}")
                if i == 0 and math.isnan(v):
                    t["nan message"] = m
            except Exception as err:  # noqa: BLE001 - a wrong kind of refusal is a failure
                bad.append(f"{e} = {shown(v)}: {type(err).__name__} {err}")
        for v in ACCEPTED[rng]:
            t["tried"] += 1
            try:
                make(i, v)
                t["accepted"] += 1
            except Exception as err:  # noqa: BLE001
                bad.append(f"{e} = {shown(v)} refused: {err}")
    record(control, name, not bad, t, bad)


def record(control, name, ok, t, bad=()):
    t["ok"] = bool(ok)
    REPORT.setdefault(control, {})[name] = t
    print(f"{control:34} {'ok  ' if ok else 'FAIL'} {name} ({t['tried']} tried, "
          f"{t['refused']} refused, {t['accepted']} accepted)")
    for b in bad:
        print(f"    {b}")
    if not ok:
        FAILURES.append(f"{control}: {name}")


def home(model):
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    return data


def runs(model, panda):
    """What a short run of each control leaves (qpos, qvel)."""
    out = []
    d = home(model)
    c = mj_franka.TorqueControl(panda)
    c.start(d)
    for _ in range(50):
        c.step(d, np.array([1, -1, 0.5, 0, 0.2, 0, 0.1]))
    out += [d.qpos.copy(), d.qvel.copy()]
    d = home(model)
    c = mj_franka.CartesianImpedance(panda)
    c.start(d)
    target = np.array(c.pose(d), dtype=float)
    target[1, 3] += 0.01
    for _ in range(50):
        c.step(d, target)
    out += [d.qpos.copy(), d.qvel.copy()]
    d = home(model)
    c = mj_franka.Motion(panda)
    c.start(d)
    q = d.qpos[:7].copy()
    for _ in range(50):
        q[0] += 1e-5
        c.step(d, q)
    out += [d.qpos.copy(), d.qvel.copy()]
    return np.concatenate(out)


def configured(cls, path, i, n, v, **fixed):
    c = cls()
    for k, x in fixed.items():
        setattr(c, k, x)
    return replaced(c, path, i, n, v)


def main():
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    model = mujoco.MjModel.from_xml_path(str(mj_franka.models.path("panda")))
    panda = mj_franka.Panda(model, mj_franka.models.config("panda"))
    before = runs(model, panda)

    # TorqueConfig: TorqueControl, TorquePool.
    tc = mj_franka.TorqueConfig
    param("TorqueControl", "TorqueConfig.cutoff_frequency", 1, POSITIVE,
          lambda i, v: mj_franka.TorqueControl(panda, configured(tc, "cutoff_frequency", i, 1, v)))
    param("TorquePool", "TorqueConfig.cutoff_frequency", 1, POSITIVE,
          lambda i, v: mj_franka.TorquePool(panda, configured(tc, "cutoff_frequency", i, 1, v), 1,
                                            False))

    # ImpedanceConfig: CartesianImpedance, ImpedancePool.
    for control, build in (
            ("CartesianImpedance", lambda c: mj_franka.CartesianImpedance(panda, c)),
            ("ImpedancePool", lambda c: mj_franka.ImpedancePool(panda, c, 1, False))):
        for path, name, n, rng in (("torque.cutoff_frequency", "torque.cutoff_frequency", 1,
                                    POSITIVE),
                                   ("stiffness", "gains.stiffness", 36, FINITE),
                                   ("damping", "gains.damping", 36, FINITE),
                                   ("stop_force", "stop_force", 1, NONNEGATIVE_OR_INF)):
            param(control, "ImpedanceConfig." + name, n, rng,
                  lambda i, v, path=path, n=n, build=build: build(
                      configured(mj_franka.ImpedanceConfig, path, i, n, v)))
    ci = mj_franka.CartesianImpedance(panda)
    K0, D0 = ci.config.stiffness.copy(), ci.config.damping.copy()
    unchanged = []

    def set_gains(target, which, i, v, K0, D0):
        K, D = K0.copy(), D0.copy()
        (K if which == "stiffness" else D)[i % 6, i // 6] = v
        try:
            target.set_gains(K, D)
        finally:
            gains = (target.config.stiffness, target.config.damping) if hasattr(target, "config") \
                else (target.stiffness, target.damping)
            unchanged.append(np.array_equal(gains[0], K0) and np.array_equal(gains[1], D0))

    for which in ("stiffness", "damping"):
        param("CartesianImpedance.set_gains", f"CartesianImpedance.set_gains.{which}", 36, FINITE,
              lambda i, v, which=which: set_gains(ci, which, i, v, K0, D0))
    record("CartesianImpedance.set_gains", "gains unchanged after each refusal", all(unchanged),
           {"tried": len(unchanged), "refused": 0, "accepted": sum(unchanged)})
    for name in ("translational", "rotational"):
        def gains(i, v, name=name):
            k = {"translational": [150.0] * 3, "rotational": [10.0] * 3}
            k[name][i] = v
            mj_franka.compliance_gains(k["translational"], k["rotational"])
        param("compliance_gains", f"compliance_gains.{name}", 3, NONNEGATIVE, gains)

    # MotionConfig and CartesianConfig: the motions, with and without an external torque, and
    # their pools.
    law = hardware.JointImpedanceLaw()
    motion_params = (("cutoff_frequency", 1, POSITIVE), ("rest_velocity", 1, NONNEGATIVE),
                     ("torque.cutoff_frequency", 1, POSITIVE), ("cartesian_stiffness", 6, POSITIVE))
    cartesian_params = motion_params[:2] + (("stop_deceleration", 3, POSITIVE),) + motion_params[2:]
    for cls, what, params, builds in (
            (mj_franka.MotionConfig, "MotionConfig", motion_params,
             (("Motion", False, lambda c: mj_franka.Motion(panda, c)),
              ("Motion (external torque)", True, lambda c: mj_franka.Motion(panda, c, law)),
              ("MotionPool", False, lambda c: mj_franka.MotionPool(panda, c, 1, False)))),
            (mj_franka.CartesianConfig, "CartesianConfig", cartesian_params,
             (("CartesianMotion", False, lambda c: mj_franka.CartesianMotion(panda, c)),
              ("CartesianMotion (external torque)", True,
               lambda c: mj_franka.CartesianMotion(panda, c, law)),
              ("CartesianMotionPool", False,
               lambda c: mj_franka.CartesianMotionPool(panda, c, 1, False))))):
        for control, external, build in builds:
            for path, n, rng in params:
                param(control, f"{what}.{path}", n, rng,
                      lambda i, v, cls=cls, path=path, n=n, external=external, build=build: build(
                          configured(cls, path, i, n, v, external_torque=external)))

    # PandaConfig: every control's model (JointImpedance and JointImpedancePool have no other
    # configuration).
    for path, n in (("reflex_thresholds", 13), ("max_velocity", 7), ("max_acceleration", 7),
                    ("max_jerk", 7), ("max_torque", 7), ("max_torque_rate", 1)):
        param("Panda", f"PandaConfig.{path}", n, POSITIVE,
              lambda i, v, path=path, n=n: mj_franka.Panda(
                  model, replaced(mj_franka.models.config("panda"), path, i, n, v)))

    # The torque laws.
    for name in ("stiffness", "damping"):
        def joint_law(i, v, name=name):
            k = {"stiffness": list(hardware.JointImpedanceLaw().stiffness),
                 "damping": list(hardware.JointImpedanceLaw().damping)}
            k[name][i] = v
            hardware.JointImpedanceLaw(stiffness=np.array(k["stiffness"]),
                                       damping=np.array(k["damping"]))
        param("JointImpedanceLaw", f"JointImpedanceLaw.{name}", 7, NONNEGATIVE, joint_law)
    law_K, law_D = mj_franka.compliance_gains([150.0] * 3, [10.0] * 3)
    for name in ("stiffness", "damping"):
        def cartesian_law(i, v, name=name):
            K, D = law_K.copy(), law_D.copy()
            (K if name == "stiffness" else D)[i % 6, i // 6] = v
            hardware.CartesianImpedanceLaw(K, D)
        param("CartesianImpedanceLaw", f"CartesianImpedanceLaw.{name}", 36, FINITE, cartesian_law)
    cl = hardware.CartesianImpedanceLaw(law_K, law_D)
    unchanged.clear()
    for which in ("stiffness", "damping"):
        param("CartesianImpedanceLaw.set_gains", f"CartesianImpedanceLaw.set_gains.{which}", 36,
              FINITE, lambda i, v, which=which: set_gains(cl, which, i, v, law_K, law_D))
    record("CartesianImpedanceLaw.set_gains", "gains unchanged after each refusal",
           all(unchanged), {"tried": len(unchanged), "refused": 0, "accepted": sum(unchanged)})
    pose = None
    for name in ("alignment_translation", "alignment_rotation"):
        def start(i, v, name=name):
            nonlocal pose
            d = home(model)
            if pose is None:
                c = mj_franka.CartesianImpedance(panda)
                c.start(d)
                pose = np.array(c.pose(d), dtype=float)
            law_ = hardware.CartesianImpedanceLaw()
            setattr(law_, name, v)
            session = hardware.TorqueSession(law_, hardware.TorqueSessionConfig())
            session.submit(pose[None])
            session.finish()
            hardware.run_simulated(session, mj_franka.TorqueControl(panda), d)
            # A tolerance of 0 passes the check; the start may still be refused as misaligned by
            # rounding, which is not this check.
            if session.status == hardware.Status.REFUSED and " must be " in session.reason:
                raise ValueError(session.reason)
        param("CartesianImpedanceLaw (TorqueSession start)", f"CartesianImpedanceLaw.{name}", 1,
              NONNEGATIVE, start)

    # The sessions.
    for cls, what, control, build, params in (
            (hardware.Config, "HardwareConfig", "Session", hardware.Session,
             (("stiffness", 7, NONNEGATIVE), ("damping", 7, NONNEGATIVE),
              ("max_servo_torque", 7, POSITIVE), ("alignment_tolerance", 1, NONNEGATIVE),
              ("joint_reflex_nm", 7, POSITIVE), ("cartesian_reflex", 6, POSITIVE))),
            (hardware.MotionSessionConfig, "MotionSessionConfig", "MotionSession",
             hardware.MotionSession,
             tuple(("motion." + p, n, r) for p, n, r in motion_params)
             + (("alignment_tolerance", 1, NONNEGATIVE), ("joint_reflex_nm", 7, POSITIVE),
                ("cartesian_reflex", 6, POSITIVE), ("joint_impedance", 7, NONNEGATIVE))),
            (hardware.CartesianSessionConfig, "CartesianSessionConfig", "CartesianSession",
             hardware.CartesianSession,
             tuple(("motion." + p, n, r) for p, n, r in cartesian_params)
             + (("alignment_translation", 1, NONNEGATIVE),
                ("alignment_rotation", 1, NONNEGATIVE), ("joint_reflex_nm", 7, POSITIVE),
                ("cartesian_reflex", 6, POSITIVE), ("joint_impedance", 7, NONNEGATIVE))),
            (hardware.TorqueSessionConfig, "TorqueSessionConfig", "TorqueSession",
             lambda c: hardware.TorqueSession(hardware.CartesianImpedanceLaw(), c),
             (("torque.cutoff_frequency", 1, POSITIVE), ("rest_velocity", 1, NONNEGATIVE),
              ("joint_reflex_nm", 7, POSITIVE), ("cartesian_reflex", 6, POSITIVE)))):
        for path, n, rng in params:
            param(control, f"{what}.{path}", n, rng,
                  lambda i, v, cls=cls, path=path, n=n, build=build: build(
                      configured(cls, path, i, n, v)))

    same = runs(model, panda).tobytes() == before.tobytes()
    record("after the refusals",
           "TorqueControl, CartesianImpedance and Motion run bitwise as before", same,
           {"tried": 1, "refused": 0, "accepted": int(same)})

    totals = {k: sum(t[k] for p in REPORT.values() for t in p.values())
              for k in ("tried", "refused", "accepted")}
    REPORT["totals"] = totals
    REPORT["pass"] = not FAILURES
    with open(sys.argv[1], "w") as f:
        json.dump(REPORT, f, indent=1, sort_keys=True)
        f.write("\n")
    print(f"{totals['tried']} tried, {totals['refused']} refused, {totals['accepted']} accepted: "
          + ("FAIL" if FAILURES else "all checks passed"))
    return 1 if FAILURES else 0


if __name__ == "__main__":
    raise SystemExit(main())
