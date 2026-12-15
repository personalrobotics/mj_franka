"""The FCI Arm's motion generator checks (mj_franka.fci, issue #79), from an installed wheel, on
both packaged robots. No FCI server is involved: the test plays the server's part.

    python tests/test_fci_checks.py <report.json>

Each case starts a fresh Arm (the packaged model at home, or at a keyframe added near a joint's
upper limit), sends one motion generator's commands, one per period, and reads state()["_error"]
after each step. Commands are built from the profile's own limits (models.config(robot)): each
check is crossed by 1% ("beyond") and approached to within 1% ("inside").

The oracle, for every command check: a native mj_franka Motion or CartesianMotion (no filter,
no rate limiter: the client shapes commands) on the Arm's profile, started from the same state
and stepped with the same commands. The Arm and native run the same compiled checks
(src/generator_checks.hpp), so they must agree on the error and its period.

Joint cases (position and velocity generators; joint 1, or joint 7 near its limit):
  position     cosine approach to 2 mrad beyond / short of the upper limit (from the "near"
               keyframe, 20 mrad short of it): beyond refuses
               joint_motion_generator_position_limits_violation
  velocity     an S-curve (acceleration at half the limit, jerk at half the limit) to 1.01 /
               0.99 of max_velocity, then held 5 periods: beyond refuses
               joint_motion_generator_velocity_limits_violation
  acceleration an acceleration ramp (jerk at half the limit) to 1.01 / 0.99 of
               max_acceleration, held 3 periods: beyond refuses
               joint_motion_generator_velocity_discontinuity
  jerk         an acceleration step of 1.01 / 0.99 x max_jerk x DT, held 3 periods: beyond
               refuses joint_motion_generator_acceleration_discontinuity
Cartesian cases (rotation about the end effector's z axis, which is joint 7's):
  velocity     a Cartesian velocity S-curve to 1.01 / 0.99 of the rotational velocity limit:
               beyond refuses cartesian_motion_generator_velocity_limits_violation
  acceleration a one-period angular acceleration step to 1.01 / 0.99 of the limit: beyond
               refuses cartesian_motion_generator_velocity_discontinuity; inside refuses the
               next check in order, the jerk (acceleration_discontinuity), the same as native
  jerk         an angular acceleration step of 1.01 / 0.99 x the jerk limit x DT, held 3
               periods: beyond refuses cartesian_motion_generator_acceleration_discontinuity
  elbow        a pose motion holding the pose while the elbow's acceleration steps to 1.01 /
               0.99 x the elbow jerk limit x DT: beyond refuses
               cartesian_motion_generator_elbow_limit_violation
  elbow sign   a pose motion whose first command flips / keeps the elbow's sign: flipped
               refuses cartesian_motion_generator_elbow_sign_inconsistent
  joint limit  from the "near" keyframe, a rotation taking joint 7 2 mrad beyond / short of its
               upper limit: beyond refuses
               cartesian_motion_generator_joint_position_limits_violation
  reach        a translation along the base x axis at 0.2 m/s for 3 s, beyond the arm's reach:
               refused, with the same error and period as native (recorded)
Finish (the implied-stop rule, Arm.finish(); no native oracle: native Motion's rest threshold is
a different rule). A joint 1 position motion reaches a steady velocity v (acceleration 0.01
rad/s^2, jerk 0.1 rad/s^3), holds it 10 periods, and finishes. Stopping from v in one period
implies a jerk of v / DT^2, so the threshold is v* = max_jerk[0] x DT^2:
  finish v     at 1.01 v* the finish is refused with
               joint_motion_generator_acceleration_discontinuity; at 0.99 v* it is accepted
  example      at 1.3e-3 rad/s (libfranka 0.21.3's generate_joint_position_motion at its
               finish) it is accepted
  cartesian    a rotation (as Cartesian velocity) at 1.01 / 0.99 x the rotational jerk limit x
               DT^2, then finish: refused with
               cartesian_motion_generator_acceleration_discontinuity / accepted

Declared before the first run, for every case and robot:
  agree        the Arm refuses exactly when native faults, with the same error, at the same
               period; for the named cases, the error is the one named above
  inside       an inside case is never refused, and its last q equals native's bitwise
  reflex       after a refusal, state() shows _reflex and _error; the refused command is not
               applied (the period steps the hold), and later commands are ignored
  replay       mj_franka.fci.replay(log) is bitwise after every case
  recovery     after a refused velocity case, recover() clears _error and _reflex, and the
               inside case's commands then run unrefused, equal to native bitwise
  off          with check_commands=False, every beyond joint case runs unrefused
  repeat       the report is the same, byte for byte, on a second run on the same build

Writes the report and exits 1 on any failure.
"""

import json
import sys

import mujoco
import numpy as np

import mj_franka
from mj_franka import fci

failures = []
DT = 1e-3


def check(ok, what):
    print(("PASS " if ok else "FAIL ") + what)
    if not ok:
        failures.append(what)


def model_near(robot, joint):
    """The packaged model with a keyframe "near": home, with joint at 20 mrad below its upper
    limit."""
    spec = mujoco.MjSpec.from_file(str(mj_franka.models.path(robot)))
    m = spec.compile()
    qpos = m.key("home").qpos.copy()
    hi = float(m.jnt_range[m.joint(f"joint{joint + 1}").id][1])
    qpos[joint] = hi - 0.02
    key = spec.add_key()
    key.name, key.qpos, key.ctrl = "near", qpos, m.key("home").ctrl
    return spec.compile(), hi


def s_curve(target, a, j):
    """Velocities, one per period, from 0 to exactly target: an acceleration that rises at
    jerk j to a, holds, and falls back, scaled to end at target."""
    rise = int(np.ceil(a / (j * DT)))
    ramp = [min(a, (i + 1) * j * DT) for i in range(rise)]
    gained = 2 * sum(ramp) * DT
    hold = max(0, int(np.ceil((target - gained) / (a * DT))))
    acc = ramp + [a] * hold + ramp[::-1]
    v = np.cumsum(acc) * DT
    return v * (target / v[-1])


def positions(q0, joint, v):
    q = np.tile(q0, (len(v), 1))
    q[:, joint] += np.cumsum(v) * DT
    return q


def velocities(joint, v):
    out = np.zeros((len(v), 7))
    out[:, joint] = v
    return out


def native_joint(model, robot, key, kind, commands):
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key(key).id)
    mujoco.mj_forward(model, data)
    config = mj_franka.MotionConfig(mj_franka.MotionType.JOINT_POSITION if kind == "position"
                                    else mj_franka.MotionType.JOINT_VELOCITY)
    config.cutoff_frequency, config.limit_rate = 1000.0, False
    upper13 = mj_franka.models.config(robot).reflex_thresholds
    motion = mj_franka.Motion(fci._panda(model, robot, upper13, True), config)
    motion.start(data)
    for k, c in enumerate(commands):
        p = motion.step(data, c)
        if p.status != mj_franka.MotionStatus.RUNNING:
            return k, motion.reason, None
    return None, None, data.qpos[:7].copy()


def native_cartesian(model, robot, key, kind, commands, elbows):
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key(key).id)
    mujoco.mj_forward(model, data)
    pose = kind == "pose"
    config = mj_franka.CartesianConfig(mj_franka.CartesianType.POSE if pose
                                       else mj_franka.CartesianType.VELOCITY)
    config.cutoff_frequency, config.limit_rate = 1000.0, False
    config.NE_T_EE = np.ascontiguousarray(np.eye(4))
    upper13 = mj_franka.models.config(robot).reflex_thresholds
    motion = mj_franka.CartesianMotion(fci._panda(model, robot, upper13, True), config)
    motion.start(data)
    for k, c in enumerate(commands):
        command = fci._matrix(c) if pose else c
        elbow = None if elbows is None else elbows[k]
        motion.step(data, command, elbow)
        if motion.status != mj_franka.MotionStatus.RUNNING:
            return k, motion.reason, None
    return None, None, data.qpos[:7].copy()


def run_arm(arm, kind, commands, elbows=None):
    """Step the Arm through commands; returns (period index of the refusal or None, error)."""
    send = {"position": arm.position, "velocity": arm.velocity,
            "pose": arm.cartesian_pose, "twist": arm.cartesian_velocity}[kind]
    refused = None
    for k, c in enumerate(commands):
        if kind in ("pose", "twist"):
            send(c, None if elbows is None else elbows[k])
        else:
            send(c)
        s = arm.step(k)
        if refused is None and s["_error"] is not None:
            refused = k
    return refused, arm.state()["_error"]


def joint_cases(robot, model, cfg):
    q0 = model.key("home").qpos[:7].copy()
    vmax, amax, jmax = (np.array(x) for x in (cfg.max_velocity, cfg.max_acceleration,
                                               cfg.max_jerk))
    near, hi7 = model_near(robot, 6)
    out = []
    for f, side in ((1.01, "beyond"), (0.99, "inside")):
        # position: joint 7, from 20 mrad short of the limit to 2 mrad past / short of it
        start = near.key("near").qpos[:7].copy()
        n = 1000
        target = hi7 + (0.002 if side == "beyond" else -0.002)
        shape = (1 - np.cos(np.pi * np.arange(1, n + 1) / n)) / 2
        q = np.tile(start, (n, 1))
        q[:, 6] = start[6] + (target - start[6]) * shape
        out.append(("position", side, "position", near, "near", q,
                    "joint_motion_generator_position_limits_violation"))
        # velocity: joint 1 S-curve to f * vmax, held 5 periods
        v = s_curve(f * vmax[0], 0.5 * amax[0], 0.5 * jmax[0])
        v = np.concatenate([v, np.full(5, v[-1])])
        out.append(("velocity", side, "position", model, "home", positions(q0, 0, v),
                    "joint_motion_generator_velocity_limits_violation"))
        out.append(("velocity (generator)", side, "velocity", model, "home", velocities(0, v),
                    "joint_motion_generator_velocity_limits_violation"))
        # acceleration: ramp at half the jerk limit to f * amax, held 3 periods
        rise = int(np.ceil(f * amax[0] / (0.5 * jmax[0] * DT)))
        acc = [min(f * amax[0], (i + 1) * 0.5 * jmax[0] * DT) for i in range(rise)] + \
            [f * amax[0]] * 3
        v = np.cumsum(acc) * DT
        out.append(("acceleration", side, "position", model, "home", positions(q0, 0, v),
                    "joint_motion_generator_velocity_discontinuity"))
        # jerk: an acceleration step of f * jmax * DT, held 3 periods
        v = np.cumsum([f * jmax[0] * DT] * 4) * DT
        out.append(("jerk", side, "position", model, "home", positions(q0, 0, v),
                    "joint_motion_generator_acceleration_discontinuity"))
        out.append(("jerk (generator)", side, "velocity", model, "home", velocities(0, v),
                    "joint_motion_generator_acceleration_discontinuity"))
    return out


def ee_axis(model, robot, key):
    arm = fci.Arm(robot, model=model, keyframe=key, record=False)
    t = fci._matrix(arm.state()["O_T_EE"])
    return arm.state()["O_T_EE"].copy(), t[:3, 2].copy(), arm.state()["elbow"].copy()


def cartesian_cases(robot, model, cfg):
    # The robots' documented Cartesian limits (src/generator_checks.hpp; docs/fr3.md).
    trans = {"panda": (1.7, 13.0, 6500.0, 2.5, 25.0, 12500.0, 2.175, 10.0, 5000.0),
             "fr3": (3.0, 9.0, 4500.0, 2.5, 17.0, 8500.0, 2.62, 10.0, 5000.0)}[robot]
    rot_vel, rot_acc, rot_jerk = trans[3], trans[4], trans[5]
    elbow_jerk = trans[8]
    amax7, jmax7 = cfg.max_acceleration[6], cfg.max_jerk[6]
    pose0, z, elbow0 = ee_axis(model, robot, "home")
    near, hi7 = model_near(robot, 6)
    pose_near, z_near, _ = ee_axis(near, robot, "near")
    q7_near = near.key("near").qpos[6]
    out = []

    def twist(w, axis):
        return np.array([np.concatenate([np.zeros(3), x * axis]) for x in w])

    for f, side in ((1.01, "beyond"), (0.99, "inside")):
        w = s_curve(f * rot_vel, 0.5 * min(rot_acc, amax7), 0.5 * min(rot_jerk, jmax7))
        w = np.concatenate([w, np.full(5, w[-1])])
        out.append(("cartesian velocity", side, "twist", model, "home", twist(w, z), None,
                    "cartesian_motion_generator_velocity_limits_violation"))
        w = np.cumsum([f * rot_acc] * 2) * DT
        out.append(("cartesian acceleration", side, "twist", model, "home", twist(w, z), None,
                    "cartesian_motion_generator_velocity_discontinuity" if side == "beyond"
                    else "cartesian_motion_generator_acceleration_discontinuity"))
        w = np.cumsum([f * rot_jerk * DT] * 4) * DT
        out.append(("cartesian jerk", side, "twist", model, "home", twist(w, z), None,
                    "cartesian_motion_generator_acceleration_discontinuity"))
        # elbow: hold the pose, step the elbow's acceleration to f * elbow_jerk * DT
        de = np.cumsum([f * elbow_jerk * DT] * 4) * DT
        e = elbow0[0] + np.cumsum(de) * DT
        out.append(("elbow", side, "pose", model, "home", np.tile(pose0, (4, 1)),
                    np.array([[x, elbow0[1]] for x in e]),
                    "cartesian_motion_generator_elbow_limit_violation"))
        # joint limit through the inverse kinematics: rotate joint 7 past / short of its limit
        n = 1000
        target = hi7 + (0.002 if side == "beyond" else -0.002)
        shape = (1 - np.cos(np.pi * np.arange(0, n + 1) / n)) / 2
        angle = (target - q7_near) * shape
        w = np.diff(angle) / DT
        out.append(("cartesian joint limit", side, "twist", near, "near", twist(w, z_near), None,
                    "cartesian_motion_generator_joint_position_limits_violation"))
    out.append(("elbow sign", "beyond", "pose", model, "home", np.tile(pose0, (3, 1)),
                np.array([[elbow0[0], -elbow0[1]]] * 3),
                "cartesian_motion_generator_elbow_sign_inconsistent"))
    out.append(("elbow sign", "inside", "pose", model, "home", np.tile(pose0, (3, 1)),
                np.array([[elbow0[0], elbow0[1]]] * 3),
                "cartesian_motion_generator_elbow_sign_inconsistent"))
    v = s_curve(0.2, 1.0, 50.0)
    v = np.concatenate([v, np.full(3000, 0.2)])
    reach = np.zeros((len(v), 6))
    reach[:, 0] = v
    out.append(("reach", "beyond", "twist", model, "home", reach, None, None))
    return out


def finish_case(robot, model, cfg, v_target, kind="position"):
    """A motion at steady v_target (joint 1, or a rotation about the end effector's z), then
    a finish. Returns the Arm's error from finish() (None: accepted) and any refusal before."""
    arm = fci.Arm(robot, model=model, record=False)
    v = s_curve(v_target, 0.01, 0.1)
    v = np.concatenate([v, np.full(10, v_target)])
    if kind == "position":
        commands = positions(model.key("home").qpos[:7].copy(), 0, v)
        refused, _ = run_arm(arm, "position", commands)
    else:
        z = fci._matrix(arm.state()["O_T_EE"])[:3, 2]
        commands = np.array([np.concatenate([np.zeros(3), x * z]) for x in v])
        refused, _ = run_arm(arm, "twist", commands)
    return refused, arm.finish()


def main():
    out_path = sys.argv[1]
    report = {"cases": []}
    for robot in ("panda", "fr3"):
        cfg = mj_franka.models.config(robot)
        model = mj_franka.models.load(robot)
        for name, side, kind, m, key, commands, expected in joint_cases(robot, model, cfg):
            arm = fci.Arm(robot, model=m, keyframe=key)
            refused, error = run_arm(arm, kind, commands)
            nk, nerror, nq = native_joint(m, robot, key, kind, commands)
            tag = f"{robot} {name} {side}"
            check(refused == nk and error == nerror,
                  f"{tag} agree: Arm {refused} {error}; native {nk} {nerror}")
            if side == "beyond":
                check(error == expected, f"{tag}: refused with {error}")
                s = arm.state()
                check(s["_reflex"] and s["_error"] == error,
                      f"{tag} reflex: _reflex {s['_reflex']}, _error {s['_error']}")
                seg = [g for g in arm.log["segments"] if "refused" in g]
                check(len(seg) == 1 and arm.log["segments"][-1]["kind"] == fci.REFLEX,
                      f"{tag} reflex: one refused segment, then the hold")
            else:
                check(error is None and np.array_equal(arm.data.qpos[:7], nq),
                      f"{tag} inside: unrefused, last q equal to native bitwise")
            equal, first = fci.replay(arm.log, m)
            check(equal, f"{tag} replay: bitwise {first}")
            report["cases"].append({"robot": robot, "case": name, "side": side,
                                    "refused_at": refused, "error": error})
            if side == "beyond":
                off = fci.Arm(robot, model=m, keyframe=key, record=False, check_commands=False)
                r_off, e_off = run_arm(off, kind, commands)
                check(r_off is None and e_off is None, f"{tag} off: unrefused")

        for name, side, kind, m, key, commands, elbows, expected in cartesian_cases(
                robot, model, cfg):
            arm = fci.Arm(robot, model=m, keyframe=key)
            refused, error = run_arm(arm, kind, commands, elbows)
            nk, nerror, nq = native_cartesian(m, robot, key, kind, commands, elbows)
            tag = f"{robot} {name} {side}"
            check(refused == nk and error == nerror,
                  f"{tag} agree: Arm {refused} {error}; native {nk} {nerror}")
            if name == "elbow sign" and side == "inside":
                check(error is None, f"{tag}: unrefused ({error})")
            elif name == "cartesian acceleration" and side == "inside":
                check(error == expected, f"{tag}: the next check refuses, {error}")
            elif name == "reach":
                check(error is not None, f"{tag}: refused with {error} at period {refused}")
            elif side == "beyond":
                check(error == expected, f"{tag}: refused with {error}")
            else:
                check(error is None and np.array_equal(arm.data.qpos[:7], nq),
                      f"{tag} inside: unrefused, last q equal to native bitwise")
            equal, first = fci.replay(arm.log, m)
            check(equal, f"{tag} replay: bitwise {first}")
            report["cases"].append({"robot": robot, "case": name, "side": side,
                                    "refused_at": refused, "error": error})

        # recovery: refuse the beyond velocity case, recover, then run the inside one
        cases = {(c[0], c[1]): c for c in joint_cases(robot, model, cfg)}
        beyond, inside = cases[("velocity", "beyond")], cases[("velocity", "inside")]
        arm = fci.Arm(robot, model=model)
        run_arm(arm, "position", beyond[5])
        for _ in range(500):  # the hold settles before recovery, as the server lets it
            arm.step(-1)
        arm.recover()
        s = arm.state()
        cleared = s["_error"] is None and not s["_reflex"]
        arm.begin()
        start = fci._world(arm.model, arm.data)
        q_start = arm.data.qpos[:7].copy()
        # the inside motion's increments, from where the arm stopped
        commands = inside[5] - model.key("home").qpos[:7] + q_start
        refused, error = run_arm(arm, "position", commands)
        data = mujoco.MjData(model)
        mujoco.mj_setState(model, data, start, fci._STATE)
        mujoco.mj_forward(model, data)
        config = mj_franka.MotionConfig(mj_franka.MotionType.JOINT_POSITION)
        config.cutoff_frequency, config.limit_rate = 1000.0, False
        motion = mj_franka.Motion(fci._panda(model, robot, cfg.reflex_thresholds, True), config)
        motion.start(data)
        ok = True
        for c in commands:
            ok &= motion.step(data, c).status == mj_franka.MotionStatus.RUNNING
        check(cleared and refused is None and ok and np.array_equal(arm.data.qpos[:7],
                                                                     data.qpos[:7]),
              f"{robot} recovery: cleared {cleared}, then unrefused ({error}), equal to native")

        # finish: the implied stop
        v_star = cfg.max_jerk[0] * DT * DT
        for f, side in ((1.01, "beyond"), (0.99, "inside")):
            refused, error = finish_case(robot, model, cfg, f * v_star)
            expected = "joint_motion_generator_acceleration_discontinuity" \
                if side == "beyond" else None
            check(refused is None and error == expected,
                  f"{robot} finish v {side} ({f * v_star:.3e} rad/s): {error}")
            report["cases"].append({"robot": robot, "case": "finish v", "side": side,
                                    "error": error})
        refused, error = finish_case(robot, model, cfg, 1.3e-3)
        check(refused is None and error is None, f"{robot} finish example (1.3e-3 rad/s): {error}")
        report["cases"].append({"robot": robot, "case": "finish example", "error": error})
        w_star = {"panda": 12500.0, "fr3": 8500.0}[robot] * DT * DT
        for f, side in ((1.01, "beyond"), (0.99, "inside")):
            refused, error = finish_case(robot, model, cfg, f * w_star, kind="twist")
            expected = "cartesian_motion_generator_acceleration_discontinuity" \
                if side == "beyond" else None
            check(refused is None and error == expected,
                  f"{robot} finish cartesian {side} ({f * w_star:.3e} rad/s): {error}")
            report["cases"].append({"robot": robot, "case": "finish cartesian", "side": side,
                                    "error": error})

    report["failures"] = failures
    with open(out_path, "w") as f:
        json.dump(report, f, indent=1, sort_keys=True)
        f.write("\n")
    print(f"{len(failures)} failure(s); report: {out_path}")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
