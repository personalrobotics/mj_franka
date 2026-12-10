"""The Panda's Cartesian pose and Cartesian velocity motion generators in native MuJoCo
(docs/cartesian.md, issue #28), from recorded command sequences on the packaged Panda. Every
trajectory here is a simulation reference: the published commands are libfranka 0.9.2's, and
the robot's inverse kinematics and tracking are a simulation model.

    python examples/cartesian_motion.py               # prints one line per case
    python examples/cartesian_motion.py --out FILE    # also writes every case's trace (.npz)

The end effector is a tool both translated and rotated from the Franka Hand's frame (TOOL), so
a frame mistake is visible. The cases, from the home pose unless said otherwise:
  pose             the EE moves 0.18 m and turns 0.5 rad along sin^2 over 1.5 s, then holds 1 s
  pose_rotate      the EE turns 0.6 rad about its own origin, which stays where it is
  velocity         a linear and angular twist pulse V sin^2(pi t / 1 s), then zero for 1 s
  velocity_rotate  an angular twist only: the EE origin stays where it is
  elbow            the pose held while the commanded elbow (joint 3) sweeps +0.3 then -0.3 rad
  stop_pose        the pose case, interrupted by stop() after 0.7 s
  stop_velocity    the velocity case, interrupted by stop() after 0.5 s
  unreachable      the EE sent smoothly 0.8 m forward, beyond the arm's reach
  fast             the arm extended, a twist swinging it about the base up to 1.85 m/s: libfranka
                   0.9.2's rate limiter passes it (its cap is 1.96 m/s), the robot's 1.7 m/s
                   Cartesian velocity limit does not
Exits 1 if a case does not end as expected.
"""

import argparse
import sys

import mujoco
import numpy as np

import mj_franka

POSE, VELOCITY = mj_franka.CartesianType.POSE, mj_franka.CartesianType.VELOCITY
MOVE, HOLD = 1500, 1000  # periods (1 ms)


def rotation(axis, angle):
    """The rotation matrix of angle (rad) about axis."""
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k


TOOL = np.eye(4)  # NE_T_EE: 30 degrees about (1, 1, 1), then (2, -3, 5) cm
TOOL[:3, :3] = rotation([1, 1, 1], np.pi / 6)
TOOL[:3, 3] = [0.02, -0.03, 0.05]
EXTENDED = np.array([0.0, 1.2, 0.0, -0.3, 0.0, 1.5, 0.785])  # the fast case's start (rad)
LONG_TOOL = np.eye(4)  # the fast case's NE_T_EE: 25 cm along z
LONG_TOOL[2, 3] = 0.25


def config(kind, tool=TOOL):
    c = mj_franka.CartesianConfig(kind)
    c.NE_T_EE = tool
    return c


def world(q=None):
    """The packaged Panda at home, or at rest at joints q."""
    model = mj_franka.models.load("panda")
    panda = mj_franka.Panda(model, mj_franka.models.config("panda"))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    if q is not None:
        data.qpos[:7] = q
        data.ctrl[:7] = q
    mujoco.mj_forward(model, data)
    return panda, data


def profile(n, move=MOVE):
    """sin^2(pi t / 2) from 0 to 1 over move periods, then 1."""
    return np.sin(np.pi / 2 * np.minimum(np.arange(1, n + 1), move) / move) ** 2


def pose_commands(t0, shift=(0.10, -0.08, -0.12), axis=(0.3, -1.0, 0.5), angle=0.5, n=MOVE + HOLD,
                  move=MOVE):
    """Poses per period: from t0, the EE origin shifted and the EE turned about axis (in the
    base frame, about the EE origin), both along profile()."""
    s = profile(n, move)
    out = np.repeat(t0[None], n, axis=0)
    out[:, :3, 3] += np.outer(s, shift)
    for k in range(n):
        out[k, :3, :3] = rotation(axis, angle * s[k]) @ t0[:3, :3]
    return out


def twist_commands(twist=(0.15, -0.10, 0.10, 0.30, -0.40, 0.50)):
    """Twists per period: twist sin^2(pi t) over 1000 periods, then zero for HOLD periods."""
    t = np.arange(1, 1001) / 1000
    return np.vstack([np.outer(np.sin(np.pi * t) ** 2, twist), np.zeros((HOLD, 6))])


def elbow_commands(q3, n=2500):
    """Elbows per period: joint 3 at q3 + 0.3 sin^2(pi t) for 1 s, then q3 - 0.3 sin^2(pi t) for
    1 s, then q3; the elbow's sign is the home pose's (-1)."""
    t = np.arange(1, 1001) / 1000
    pulse = 0.3 * np.sin(np.pi * t) ** 2
    q = np.concatenate([q3 + pulse, q3 - pulse, np.full(n - 2000, q3)])
    return np.stack([q, np.full(n, -1.0)], axis=1)


def swing_commands(t0, n=2000, speed=1.85):
    """Twists per period that swing the EE about the base's z axis, its angular rate rising along
    sin^2 over 1.5 s until the EE moves at speed (m/s)."""
    p0 = t0[:3, 3]
    w = speed / np.hypot(p0[0], p0[1]) * profile(n)
    theta = np.concatenate([[0.0], np.cumsum(w)[:-1] * 1e-3])
    x = p0[0] * np.cos(theta) - p0[1] * np.sin(theta)
    y = p0[0] * np.sin(theta) + p0[1] * np.cos(theta)
    out = np.zeros((n, 6))
    out[:, 0], out[:, 1], out[:, 5] = -w * y, w * x, w
    return out


def run(kind, commands, elbows=None, stop_at=None, q=None, tool=TOOL):
    """One motion from world(q): returns (start joints, motion, trace)."""
    panda, data = world(q)
    q0 = data.qpos[:7].copy()
    m = mj_franka.CartesianMotion(panda, config(kind, tool))
    m.start(data)
    if stop_at is None:
        return q0, m, m.run(data, commands, elbows)
    e = (lambda a, b: None) if elbows is None else (lambda a, b: elbows[a:b])
    first = m.run(data, commands[:stop_at], e(0, stop_at), finish=False)
    m.stop()
    rest = m.run(data, commands[stop_at:], e(stop_at, None), finish=False)
    return q0, m, {k: np.concatenate([first[k], rest[k]]) for k in first}


def start_pose(kind, q=None, tool=TOOL):
    panda, data = world(q)
    return mj_franka.CartesianMotion(panda, config(kind, tool)).forward(data.qpos[:7].copy())


def cases():
    """Every case: name -> (type, commands, elbows, start joints, status, reason, trace)."""
    out = {}

    def case(name, kind, commands, elbows=None, **kw):
        q0, m, trace = run(kind, commands, elbows, **kw)
        out[name] = (kind, commands, elbows, q0, m.status, m.reason, trace)

    t0 = start_pose(POSE)
    case("pose", POSE, pose_commands(t0))
    case("pose_rotate", POSE, pose_commands(t0, shift=(0, 0, 0), axis=(0, 0.6, 0.8), angle=0.6))
    case("velocity", VELOCITY, twist_commands())
    case("velocity_rotate", VELOCITY, twist_commands((0, 0, 0, 0.30, -0.40, 0.50)))
    _, data = world()
    held = np.repeat(t0[None], 2500, axis=0)
    case("elbow", POSE, held, elbow_commands(data.qpos[2]))
    case("stop_pose", POSE, pose_commands(t0), stop_at=700)
    case("stop_velocity", VELOCITY, twist_commands(), stop_at=500)
    case("unreachable", POSE,
         pose_commands(t0, shift=(0.8, 0, 0), angle=0.0, n=3000, move=3000))
    case("fast", VELOCITY, swing_commands(start_pose(VELOCITY, EXTENDED, LONG_TOOL)), q=EXTENDED,
         tool=LONG_TOOL)
    return out


EXPECTED = {
    "pose": ("FINISHED", "finished"),
    "pose_rotate": ("FINISHED", "finished"),
    "velocity": ("FINISHED", "finished"),
    "velocity_rotate": ("FINISHED", "finished"),
    "elbow": ("FINISHED", "finished"),
    "stop_pose": ("STOPPED", "stopped"),
    "stop_velocity": ("STOPPED", "stopped"),
    "unreachable": ("FAULT", "cartesian_motion_generator_joint_velocity_limits_violation"),
    "fast": ("FAULT", "cartesian_motion_generator_velocity_limits_violation"),
}


def angle_between(a, b):
    """The angle (rad) of the rotation between two rotation matrices."""
    c = (np.trace(a @ b.T) - 1) / 2
    return float(np.arccos(np.clip(c, -1.0, 1.0)))


def summary(name, case):
    kind, _, _, _, status, reason, t = case
    end = f"{status.name.lower()}" + (f" ({reason})" if status.name == "FAULT" else "")
    track = np.abs(t["O_T_EE_c"][:, :3, 3] - t["O_T_EE"][:, :3, 3]).max()
    if status.name == "FAULT":
        return f"{name}: {kind.name.lower()}, {len(t['period'])} periods, {end}"
    settled = np.abs(t["O_T_EE_c"][-1, :3, 3] - t["O_T_EE"][-1, :3, 3]).max()
    turned = angle_between(t["O_T_EE_c"][-1, :3, :3], t["O_T_EE"][-1, :3, :3])
    return (f"{name}: {kind.name.lower()}, {len(t['period'])} periods, {end}; max |p_c - p| "
            f"{track:.2g} m; at the end {settled:.2g} m, {turned:.2g} rad")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", help="write every case's trace (.npz)")
    args = ap.parse_args()
    out = cases()
    ok = True
    for name, case in out.items():
        print(summary(name, case))
        got = (case[4].name, case[5])
        if got != EXPECTED[name]:
            print(f"FAIL {name}: ended {got}, expected {EXPECTED[name]}")
            ok = False
    if args.out:
        arrays = {}
        for name, (kind, commands, elbows, q0, status, reason, trace) in out.items():
            arrays[f"{name}_start"] = q0
            arrays[f"{name}_status"] = int(status)
            arrays.update({f"{name}_{k}": v for k, v in trace.items()})
        np.savez(args.out, **arrays)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
