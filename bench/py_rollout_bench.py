"""#105's frozen rollout instrument through the Python package (bench/RELEASE_0_5.md).

    python bench/py_rollout_bench.py <case> <robot.xml> <panda|fr3> <workers> <reps> <warmup>
    cases: pool-free pool-contact impedance-free impedance-contact
           impedance-free-trace impedance-contact-trace
           <mode>-{free,contact}[-trace], for #100's ten modes (bench/q100_modes.py)

The same scenes, parents, paths and batches as bench/rollout_bench.cpp, run by one
mj_franka.Pool.rollout or mj_franka.ImpedancePool.rollout call per repetition, written against
0.5's Python API, with 0.4's result values in the digest (stop_fields, motion_status). It prints
rollout_bench's JSON line with the same output digest, so bench/rollout_compare.py can pair the
two and the native-to-Python cost is the ratio.
"""

import resource
import struct
import sys
import time
from pathlib import Path

import numpy as np

ITEMS, PERIODS, MOVE, TICK = 32, 1000, 800, 10
TICKS = PERIODS // TICK
CASES = ("pool-free", "pool-contact", "impedance-free", "impedance-contact",
         "impedance-free-trace", "impedance-contact-trace")


class Fnv:
    def __init__(self):
        self.h = 1469598103934665603

    def add(self, data):
        h = self.h
        for byte in bytes(data):
            h = ((h ^ byte) * 1099511628211) & 0xFFFFFFFFFFFFFFFF
        self.h = h


def stop_fields(mj_franka, out, i, substeps):
    """Candidate i's 0.4 Pool fields (stop, ticks, steps, stop_substep) from the contract's
    attributes, as 0.4's dict form, removed in 0.6, gave them: the digest is unchanged."""
    S, R = mj_franka.Stop, mj_franka.RolloutStatus
    stop = {int(R.REFLEX): S.REFLEX, int(R.JUDGE): S.TASK,
            int(R.LIMIT): S.LIMIT}.get(int(out.status[i]), S.NONE)
    periods = int(out.periods[i])
    sub = int(out.stop_step[i]) if stop != S.NONE else substeps if periods > 0 else 0
    return int(stop), periods, int(out.steps[i]), sub


def motion_status(mj_franka, status):
    """0.4's ImpedancePool status (a MotionStatus value) from the contract's."""
    M, R = mj_franka.MotionStatus, mj_franka.RolloutStatus
    return int({int(R.COMPLETE): M.RUNNING, int(R.FINISHED): M.FINISHED,
                int(R.STOP_FORCE): M.STOPPED, int(R.REFLEX): M.REFLEX}.get(int(status), M.FAULT))


def main(argv):
    if len(argv) != 7:
        sys.exit(__doc__)
    kase, xml, robot = argv[1], argv[2], argv[3]
    workers, reps, warmup = int(argv[4]), int(argv[5]), int(argv[6])
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from q100_modes import MODES

    mode, _, rest = kase.partition("-")
    mode_case = mode in MODES and rest in ("free", "contact", "free-trace", "contact-trace")
    if (kase not in CASES and not mode_case) or robot not in ("panda", "fr3"):
        sys.exit(f"unknown case or robot: {kase} {robot}")
    contact, traced, pool_case = "contact" in kase, kase.endswith("-trace"), kase.startswith("pool-")
    c0 = time.perf_counter()
    import mj_franka
    import mujoco

    config = mj_franka.Config.panda() if robot == "panda" else mj_franka.Config.fr3()
    spec = mujoco.MjSpec.from_file(xml)
    m0 = spec.compile()
    d0 = mujoco.MjData(m0)
    home = mujoco.mj_name2id(m0, mujoco.mjtObj.mjOBJ_KEY, "home")
    mujoco.mj_resetDataKeyframe(m0, d0, home)
    mujoco.mj_forward(m0, d0)
    q0 = d0.qpos[:7].copy()
    T0 = np.asarray(mj_franka.CartesianImpedance(mj_franka.Panda(m0, config)).forward(q0))
    if contact:
        g = spec.worldbody.add_geom()
        g.type = mujoco.mjtGeom.mjGEOM_SPHERE
        g.size[0] = 0.05
        g.pos = [T0[0, 3] + 0.20, T0[1, 3], T0[2, 3]]
        g.contype, g.conaffinity = 1, 2
    m = spec.compile()
    d = mujoco.MjData(m)
    panda = mj_franka.Panda(m, config)
    mujoco.mj_resetDataKeyframe(m, d, home)
    mujoco.mj_forward(m, d)

    k = np.arange(1, PERIODS + 1)
    s = np.sin(np.pi / 2 * np.minimum(k, MOVE) / MOVE) ** 2
    targets = np.broadcast_to(T0, (ITEMS, PERIODS, 4, 4)).copy()
    for i in range(ITEMS):
        y = -0.30 + 0.60 * i / (ITEMS - 1)
        targets[i, :, 0, 3] += 0.30 * s
        targets[i, :, 1, 3] += y * s
    ci = mj_franka.CartesianImpedance(panda)
    ci.start(d)
    ci_parent = ci.capture(d)
    mujoco.mj_resetDataKeyframe(m, d, home)
    mujoco.mj_forward(m, d)
    ctl = mj_franka.Controller(panda)
    ctl.reset(q0)
    joint_parent = mj_franka.Checkpoint.capture(panda, d, ctl)

    if mode_case:
        from q100_modes import Mode

        mb = Mode(mj_franka, panda, mode, targets, ci_parent, workers)
        mb.make_kernel()
    elif pool_case:
        out = mj_franka.ImpedancePool(panda, mj_franka.ImpedanceConfig(), 1, False).rollout(
            ci_parent, targets, trace=True)
        ticks = np.maximum(1, np.asarray(out.periods) // TICK).astype(np.int32)
        joints = np.zeros((ITEMS, TICKS, 7))
        for i in range(ITEMS):
            for t in range(ticks[i]):
                row = 0 if out.periods[i] < TICK else (t + 1) * TICK - 1
                joints[i, t] = out.trace[i, row, 1:8]
        pool = mj_franka.Pool(panda, workers)
    else:
        pool = mj_franka.ImpedancePool(panda, mj_franka.ImpedanceConfig(), workers)
    setup_s = time.perf_counter() - c0

    seconds = []
    for r in range(warmup + reps):
        t = time.perf_counter()
        if mode_case:
            out = mb.rollout(trace=traced)
        elif pool_case:
            out = pool.rollout(joint_parent, joints, ticks)
        else:
            out = pool.rollout(ci_parent, targets, trace=traced)
        dt = time.perf_counter() - t
        if r >= warmup:
            seconds.append(dt)

    digest, steps, periods, early = Fnv(), 0, 0, 0
    for i in range(ITEMS):
        child = out.children[i]
        digest.add(np.ascontiguousarray(child.world, dtype=np.float64).tobytes())
        if mode_case:
            x = (int(out.status[i]), int(out.periods[i]))
            digest.add(struct.pack("<ii", *x))
            steps, periods = steps + int(out.steps[i]), periods + x[1]
            early += x[1] < PERIODS
        elif pool_case:
            x = stop_fields(mj_franka, out, i, pool.steps_per_period)
            digest.add(struct.pack("<iiqi", *x))
            steps, periods, early = steps + x[2], periods + x[1], early + (x[1] < ticks[i])
        else:
            x = (motion_status(mj_franka, out.status[i]), int(out.periods[i]))
            digest.add(struct.pack("<ii", *x))
            steps, periods, early = steps + x[1], periods + x[1], early + (x[1] < PERIODS)
    if traced:
        digest.add(np.ascontiguousarray(out.trace, dtype=np.float64).tobytes())
    rss = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    rss = rss // 1024 if sys.platform == "darwin" else rss
    secs = ", ".join(f"{x:.9f}" for x in seconds)
    print(f'{{"case": "{kase}", "robot": "{robot}", "workers": {workers}, "reps": {reps}, '
          f'"warmup": {warmup}, "items": {ITEMS}, "steps": {steps}, "periods": {periods}, '
          f'"early": {early}, "setup_s": {setup_s:.6f}, "peak_rss_kb": {rss}, '
          f'"mujoco": "{mujoco.__version__}", "output_fnv1a": "{digest.h:016x}", '
          f'"seconds": [{secs}]}}')


if __name__ == "__main__":
    main(sys.argv)
