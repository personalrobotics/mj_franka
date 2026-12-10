"""The Panda's joint-position and joint-velocity motion generators in native MuJoCo
(docs/motion.md, issue #27), from recorded command sequences on the packaged Panda.

    python examples/joint_motion.py               # prints one line per case
    python examples/joint_motion.py --out FILE    # also writes every case's trace (.npz)

Each command reaches the simulated robot as libfranka 0.9.2 would send it (its 100 Hz low-pass
filter, then its rate limiter); how the robot tracks it is a simulation model. The cases:
  position   joint positions: from home along A sin^2(pi t / 3 s) for 1.5 s, then held for 1 s;
             finished at the last period
  velocity   joint velocities: V sin^2(pi t / 1 s) for 1 s, then zero for 1 s; finished
  stop       the position case's commands, interrupted by stop() after 0.7 s
  switch     velocity, then position back to the start, then velocity back: three motions, each
             started where the previous one finished
Exits 1 if a case does not end as expected.
"""

import argparse
import sys

import mujoco
import numpy as np

import mj_franka

PERIOD = 1e-3  # s: libfranka's control period
AMPLITUDE = np.array([0.3, 0.2, 0.0, -0.25, 0.0, 0.2, 0.3])  # rad
VELOCITY = np.array([0.5, 0.4, 0.0, -0.4, 0.0, 0.4, 0.5])  # rad/s, peak
MOVE, HOLD, STOP_AT = 1500, 1000, 700  # periods


def position_commands(q0, amplitude=AMPLITUDE):
    """Joint positions per period: q0 + A sin^2(pi t / 2), t from 0 to 1 over MOVE periods (peak
    speed 0.31 rad/s), then q0 + A for HOLD periods."""
    t = np.arange(1, MOVE + 1) / MOVE
    move = q0 + np.outer(np.sin(np.pi * t / 2) ** 2, amplitude)
    return np.ascontiguousarray(np.vstack([move, np.tile(q0 + amplitude, (HOLD, 1))]))


def velocity_commands(velocity=VELOCITY):
    """Joint velocities per period: V sin^2(pi t), t from 0 to 1 over 1000 periods, then zero for
    HOLD periods. Each joint moves by V / 2 (rad)."""
    t = np.arange(1, 1001) / 1000
    pulse = np.outer(np.sin(np.pi * t) ** 2, velocity)
    return np.ascontiguousarray(np.vstack([pulse, np.zeros((HOLD, 7))]))


def world():
    """The packaged Panda at its home keyframe."""
    model = mj_franka.models.load("panda")
    panda = mj_franka.Panda(model, mj_franka.models.config("panda"))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    return panda, data


def arm(data):
    return data.qpos[:7].copy()


def motion(panda, kind):
    return mj_franka.Motion(panda, mj_franka.MotionConfig(kind))


def run(panda, data, kind, commands):
    m = motion(panda, kind)
    m.start(data)
    trace = m.run(data, commands)
    return m, trace


def cases():
    """Every case: name -> list of (motion type, commands, start q, status, reason, trace)."""
    out = {}
    POS, VEL = mj_franka.MotionType.JOINT_POSITION, mj_franka.MotionType.JOINT_VELOCITY

    panda, data = world()
    q0 = arm(data)
    cmd = position_commands(q0)
    m, trace = run(panda, data, POS, cmd)
    out["position"] = [(POS, cmd, q0, m.status, m.reason, trace)]

    panda, data = world()
    q0 = arm(data)
    cmd = velocity_commands()
    m, trace = run(panda, data, VEL, cmd)
    out["velocity"] = [(VEL, cmd, q0, m.status, m.reason, trace)]

    panda, data = world()
    q0 = arm(data)
    cmd = position_commands(q0)
    m = motion(panda, POS)
    m.start(data)
    first = m.run(data, cmd[:STOP_AT], finish=False)
    m.stop()
    rest = m.run(data, cmd[STOP_AT:], finish=False)  # ignored: the stop brings the arm to rest
    trace = {k: np.concatenate([first[k], rest[k]]) for k in first}
    out["stop"] = [(POS, cmd[:len(trace["period"])], q0, m.status, m.reason, trace)]

    panda, data = world()
    legs = []
    for kind, make in ((VEL, lambda q: velocity_commands()),
                       (POS, lambda q: position_commands(q, -VELOCITY / 2)),
                       (VEL, lambda q: velocity_commands(-VELOCITY))):
        q0 = arm(data)
        cmd = make(q0)
        m, trace = run(panda, data, kind, cmd)
        legs.append((kind, cmd, q0, m.status, m.reason, trace))
    out["switch"] = legs
    return out


EXPECTED = {"position": ["FINISHED"], "velocity": ["FINISHED"], "stop": ["STOPPED"],
            "switch": ["FINISHED"] * 3}


def summary(name, legs):
    periods = sum(len(t["period"]) for *_, t in legs)
    track = max(np.abs(t["q_d"] - t["q"]).max() for *_, t in legs)
    settled = max(np.abs(t["q_d"][-1] - t["q"][-1]).max() for *_, t in legs)
    ends = ", ".join(s.name.lower() for _, _, _, s, _, _ in legs)
    return (f"{name}: {len(legs)} motion{'s' if len(legs) > 1 else ''}, {periods} periods, "
            f"{ends}; max |q_d - q| {track:.2g} rad, {settled:.2g} rad at the end")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", help="write every case's trace (.npz)")
    args = ap.parse_args()
    out = cases()
    ok = True
    for name, legs in out.items():
        print(summary(name, legs))
        got = [s.name for _, _, _, s, _, _ in legs]
        if got != EXPECTED[name]:
            print(f"FAIL {name}: ended {got} ({[r for *_, r, _ in legs]}), expected "
                  f"{EXPECTED[name]}")
            ok = False
    if args.out:
        arrays = {}
        for name, legs in out.items():
            for i, (kind, cmd, q0, status, reason, trace) in enumerate(legs):
                arrays[f"{name}{i}_start"] = q0
                arrays[f"{name}{i}_status"] = int(status)
                arrays.update({f"{name}{i}_{k}": v for k, v in trace.items()})
        np.savez(args.out, **arrays)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
