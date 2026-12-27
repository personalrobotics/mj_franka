"""What #101's outputs cost, reported, not gated (docs/outcomes.md, "Performance").

    python bench/trace_cost.py <robot.xml> <panda|fr3> <workers> <rounds> <out.json>

#105's scene and batches (bench/py_rollout_bench.py: 32 candidates of 1000 periods, Pool 100
ticks; free and in contact with the sphere), for Pool, ImpedancePool, MotionPool (joint position)
and TorquePool. Each kernel runs every configuration below once per round, in an order that
rotates by round, after 2 warmup rounds; the value is the wall time of one rollout call. Per
configuration: the median over rounds, and the median paired ratio to "bare" (the same round)
with a percentile bootstrap interval over rounds (10,000 resamples, seed 0). One process, so this
pairs within a process, not #105's process pairs: it is a report of size, not a gate.

    bare          terminal=False, children=True, no trace (0.5 before #101's outputs)
    terminal      the default: the terminal record
    no-children   terminal, children=False
    ee            trace=["ee"]
    ee+load       trace=["ee", "load"]
    default25     trace=True (the 25 default columns)
    bodies        trace=["bodies"], bodies=["hand", "link4"]
    terminate     terminate=stop_in_region on a box no body reaches (checked every step)

Also the physics digest (status, reason, periods, steps, stop_step and the children's worlds) of
every call, which must be one value per unit, equal to bare's, for every configuration that keeps
children.
"""

import hashlib
import json
import random
import statistics
import sys
import time
from pathlib import Path

import numpy as np

ITEMS, PERIODS, MOVE, TICK = 32, 1000, 800, 10
CONFIGS = ("bare", "terminal", "no-children", "ee", "ee+load", "default25", "bodies", "terminate")


def boot(r):
    rng = random.Random(0)
    b = sorted(statistics.median(rng.choices(r, k=len(r))) for _ in range(10000))
    return [b[249], b[9749]]


def scene(mj, mujoco, xml, robot, contact):
    config = mj.Config.panda() if robot == "panda" else mj.Config.fr3()
    spec = mujoco.MjSpec.from_file(xml)
    m0 = spec.compile()
    d0 = mujoco.MjData(m0)
    home = m0.key("home").id
    mujoco.mj_resetDataKeyframe(m0, d0, home)
    mujoco.mj_forward(m0, d0)
    q0 = d0.qpos[:7].copy()
    T0 = np.asarray(mj.CartesianImpedance(mj.Panda(m0, config)).forward(q0))
    if contact:
        g = spec.worldbody.add_geom()
        g.type = mujoco.mjtGeom.mjGEOM_SPHERE
        g.size[0] = 0.05
        g.pos = [T0[0, 3] + 0.20, T0[1, 3], T0[2, 3]]
        g.name = "obstacle"  # for bench/outcome_cost.py's contact stop; no physical effect
        g.contype, g.conaffinity = 1, 2
    m = spec.compile()
    d = mujoco.MjData(m)
    panda = mj.Panda(m, config)
    mujoco.mj_resetDataKeyframe(m, d, home)
    mujoco.mj_forward(m, d)
    k = np.arange(1, PERIODS + 1)
    s = np.sin(np.pi / 2 * np.minimum(k, MOVE) / MOVE) ** 2
    targets = np.broadcast_to(T0, (ITEMS, PERIODS, 4, 4)).copy()
    for i in range(ITEMS):
        targets[i, :, 0, 3] += 0.30 * s
        targets[i, :, 1, 3] += (-0.30 + 0.60 * i / (ITEMS - 1)) * s
    return m, d, panda, q0, targets


def kernels(mj, mujoco, m, d, panda, q0, targets, workers):
    """name -> (call(**kw) running one batch); every kernel takes the same output keywords."""
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from q100_modes import Mode

    ci = mj.CartesianImpedance(panda)
    ci.start(d)
    ci_parent = ci.capture(d)
    imp = mj.ImpedancePool(panda, mj.ImpedanceConfig(), workers)
    out = mj.ImpedancePool(panda, mj.ImpedanceConfig(), 1, False).rollout(ci_parent, targets,
                                                                            trace=True)
    # Pool's joint targets as in bench/py_rollout_bench.py: the impedance trace's joints per tick.
    periods = np.asarray(out.periods)
    ticks = np.maximum(1, periods // TICK).astype(np.int32)
    joints = np.zeros((ITEMS, PERIODS // TICK, 7))
    for i in range(ITEMS):
        for t in range(ticks[i]):
            row = 0 if periods[i] < TICK else (t + 1) * TICK - 1
            joints[i, t] = out.trace[i, row, 1:8]
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    mujoco.mj_forward(m, d)
    ctl = mj.Controller(panda)
    ctl.reset(q0)
    joint_parent = mj.Checkpoint.capture(panda, d, ctl)
    pool = mj.Pool(panda, workers)
    modes = {}
    for mode in ("joint_position", "torque"):
        mb = Mode(mj, panda, mode, targets, ci_parent, workers)
        mb.make_kernel()
        modes[mode] = mb
    jp, tq = modes["joint_position"], modes["torque"]
    return {
        "pool": lambda **kw: pool.rollout(joint_parent, joints, ticks, **kw),
        "impedance": lambda **kw: imp.rollout(ci_parent, targets, **kw),
        "joint_position": lambda **kw: jp.pool.rollout(jp.parent, jp.cmds, law_targets=jp.ext, **kw),
        "torque": lambda **kw: tq.pool.rollout(tq.parent, tq.cmds, **kw),
    }


def keywords(mj, model, name):
    never = mj.stop_in_region(model, "hand", [100.0] * 3, [101.0] * 3)
    return {"bare": dict(terminal=False), "terminal": {}, "no-children": dict(children=False),
            "ee": dict(trace=["ee"]), "ee+load": dict(trace=["ee", "load"]),
            "default25": dict(trace=True),
            "bodies": dict(trace=["bodies"], bodies=["hand", "link4"]),
            "terminate": dict(terminate=never)}[name]


def physics(b):
    h = hashlib.sha256()
    for a in (b.status, b.reason, b.periods, b.steps, b.stop_step):
        h.update(np.ascontiguousarray(a).tobytes())
    if b.children is not None:
        for c in b.children:
            h.update(np.ascontiguousarray(c.world).tobytes())
    return h.hexdigest()


def main(xml, robot, workers, rounds, out):
    import mujoco

    import mj_franka as mj

    res = {"robot": robot, "workers": int(workers), "rounds": int(rounds), "items": ITEMS,
           "periods": PERIODS, "mujoco": mujoco.__version__, "mj_franka": mj.__version__,
           "units": {}}
    for contact in (False, True):
        m, d, panda, q0, targets = scene(mj, mujoco, xml, robot, contact)
        ks = kernels(mj, mujoco, m, d, panda, q0, targets, int(workers))
        kw = {c: keywords(mj, m, c) for c in CONFIGS}
        for kname, call in ks.items():
            unit = f"{kname}-{'contact' if contact else 'free'}"
            t = {c: [] for c in CONFIGS}
            phys = {c: set() for c in CONFIGS}
            for r in range(int(rounds) + 2):
                k = r % len(CONFIGS)
                for c in CONFIGS[k:] + CONFIGS[:k]:
                    t0 = time.perf_counter()
                    b = call(**kw[c])
                    dt = time.perf_counter() - t0
                    if c == "no-children":
                        phys[c].add(None)
                    else:
                        phys[c].add(physics(b))
                    if r >= 2:
                        t[c].append(dt)
            ref = phys["bare"]
            u = {"median_s": {}, "ratio_to_bare": {}, "ci95": {}, "physics_equal": {}}
            for c in CONFIGS:
                ratio = [a / b for a, b in zip(t[c], t["bare"], strict=True)]
                u["median_s"][c] = statistics.median(t[c])
                u["ratio_to_bare"][c] = statistics.median(ratio)
                u["ci95"][c] = boot(ratio)
                u["physics_equal"][c] = (c == "no-children") or (phys[c] == ref and len(ref) == 1)
            res["units"][unit] = u
            print(unit, " ".join(f"{c} {u['ratio_to_bare'][c]:.3f}" for c in CONFIGS),
                  "physics equal" if all(u["physics_equal"].values()) else "PHYSICS DIFFERS",
                  flush=True)
    tmp = Path(out + ".tmp")
    tmp.write_text(json.dumps(res, indent=1) + "\n")
    tmp.rename(out)


if __name__ == "__main__":
    if len(sys.argv) != 6:
        sys.exit(__doc__)
    main(*sys.argv[1:])
