"""The single-geom fast path on mj_franka's packaged arms (#106): cost and bitwise equality.

    python bench/second_geom.py ROUNDS OUT.json

For panda and fr3, in three scenes (bare: the packaged floor only; world-table: a 40 x 40 x 49 cm
table on the world body, as examples/downstream/press.cpp; body-table: the same table as a static
body of its own), two variants:
  base    the packaged model
  second  plus one massless, non-collidable sphere at the origin of each link body that has
          exactly one geom, so MuJoCo collides that body's pairs through the midphase (bounding
          box tree) instead of the two-single-geom path (bounding spheres only)
The masses and inertias must be equal. Workload: 8 open-loop rollouts of 2000 steps (1 ms) of
joint targets home + 0.4 sin(2 pi f t + phase) on joints 1-7 (f = 0.5 Hz, phases k pi / 4);
mujoco.rollout, one thread. Every trajectory (full state each step) must be bitwise equal
between the variants, or the run is invalid. Per round, both variants of every (robot, scene)
alternate (order flipped on odd rounds); the trial value is the median of 5 repetitions after 1
warmup; reported: the median ratio second / base over rounds with a percentile bootstrap 95%
interval (10,000 resamples, seed 0), us per step, and narrow-phase pairs per step.
"""

import json
import os
import platform
import sys
import time
from collections import Counter

import mj_franka
import mujoco
import numpy as np
from mujoco import rollout

T, N, REPS = 2000, 8, 5


def model(robot, scene, second):
    spec = mujoco.MjSpec.from_file(str(mj_franka.models.path(robot)))
    if scene != "bare":
        parent = spec.worldbody
        if scene == "body-table":
            parent = spec.worldbody.add_body(name="table_body", pos=[0.55, 0, 0.245])
            pos = [0, 0, 0]
        else:
            pos = [0.55, 0, 0.245]
        parent.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.2, 0.2, 0.245],
                        pos=pos)
    if second:
        for b in spec.bodies:
            if (b.name.startswith("link") or b.name == "hand") and len(b.geoms) == 1:
                b.add_geom(name=f"{b.name}_second", type=mujoco.mjtGeom.mjGEOM_SPHERE,
                               size=[1e-4, 0, 0], contype=0, conaffinity=0, group=5,
                               density=0, mass=0)
    return spec.compile()


def workload(m):
    home = m.key("home").qpos.copy()
    state = np.zeros(mujoco.mj_stateSize(m, mujoco.mjtState.mjSTATE_FULLPHYSICS))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    mujoco.mj_getState(m, d, state, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    t = np.arange(T) * m.opt.timestep
    ctrl = np.tile(m.key("home").ctrl, (N, T, 1))
    for k in range(N):
        for j in range(7):
            ctrl[k, :, j] = home[j] + 0.4 * np.sin(2 * np.pi * 0.5 * t + k * np.pi / 4 + j)
    return np.tile(state, (N, 1)), ctrl


def narrow_pairs(m, init, ctrl):
    """Pairs reaching narrow-phase per step on rollout 0 (bounding spheres overlap)."""
    d = mujoco.MjData(m)
    mujoco.mj_setState(m, d, init[0], mujoco.mjtState.mjSTATE_FULLPHYSICS)
    rb, ct, ca, n = m.geom_rbound, m.geom_contype, m.geom_conaffinity, Counter()

    def f(mm, dd, g1, g2):
        rej = not ((ct[g1] & ca[g2]) or (ct[g2] & ca[g1]))
        if not rej and (rb[g1] == 0 or rb[g2] == 0 or
                        np.linalg.norm(dd.geom_xpos[g1] - dd.geom_xpos[g2]) <= rb[g1] + rb[g2]):
            n["narrow"] += 1
        return int(rej)

    mujoco.set_mjcb_contactfilter(f)
    for s in range(T):
        d.ctrl[:] = ctrl[0, s]
        mujoco.mj_step(m, d)
        n["contacts"] += d.ncon
    mujoco.set_mjcb_contactfilter(None)
    return {k: v / T for k, v in n.items()}


def boot(x, n=10000):
    x = np.asarray(x)
    rng = np.random.default_rng(0)
    meds = np.median(x[rng.integers(0, len(x), (n, len(x)))], axis=1)
    return [float(np.median(x)), float(np.percentile(meds, 2.5)), float(np.percentile(meds, 97.5))]


def main():
    rounds, out = int(sys.argv[1]), sys.argv[2]
    cases = {}
    for robot in ("panda", "fr3"):
        for scene in ("bare", "world-table", "body-table"):
            mb, ms = model(robot, scene, False), model(robot, scene, True)
            assert np.array_equal(mb.body_mass, ms.body_mass)
            assert np.array_equal(mb.body_inertia, ms.body_inertia)
            init, ctrl = workload(mb)
            sb, _ = rollout.rollout(mb, mujoco.MjData(mb), init, ctrl)
            ss, _ = rollout.rollout(ms, mujoco.MjData(ms), init, ctrl)
            equal = bool(np.array_equal(sb, ss))
            cases[(robot, scene)] = {"models": (mb, ms), "init": init, "ctrl": ctrl, "equal": equal,
                                     "pairs": [narrow_pairs(mb, init, ctrl),
                                               narrow_pairs(ms, init, ctrl)],
                                     "times": ([], [])}
            pairs = cases[(robot, scene)]["pairs"]
            print(f"{robot} {scene}: trajectories bitwise equal {equal}; narrow-phase pairs/step "
                  f"{pairs[0]} -> {pairs[1]}", flush=True)
            if not equal:
                sys.exit("invalid: the variants' trajectories differ")
    for r in range(rounds):
        for c in cases.values():
            order = (0, 1) if r % 2 == 0 else (1, 0)
            for v in order:
                m = c["models"][v]
                d = mujoco.MjData(m)
                ts = []
                for rep in range(1 + REPS):
                    t0 = time.perf_counter()
                    rollout.rollout(m, d, c["init"], c["ctrl"])
                    ts.append(time.perf_counter() - t0)
                c["times"][v].append(float(np.median(ts[1:])) / (N * T))
        print(f"round {r + 1}/{rounds} load {os.getloadavg()[0]:.2f}", flush=True)
    res = {"host": platform.node(), "mujoco": mujoco.__version__,
           "mj_franka": mj_franka.__version__, "rounds": rounds, "cases": {}}
    for (robot, scene), c in cases.items():
        b, s = np.array(c["times"][0]), np.array(c["times"][1])
        res["cases"][f"{robot}/{scene}"] = {
            "bitwise_equal": c["equal"], "narrow_pairs_per_step": c["pairs"],
            "us_per_step": [float(np.median(b) * 1e6), float(np.median(s) * 1e6)],
            "second_over_base": boot(s / b)}
        print(f"{robot:5s} {scene:11s} base {np.median(b) * 1e6:6.3f} us/step, "
              f"second {np.median(s) * 1e6:6.3f}; "
              f"ratio {res['cases'][f'{robot}/{scene}']['second_over_base']}")
    with open(out + ".tmp", "w") as f:
        json.dump(res, f, indent=1)
    os.replace(out + ".tmp", out)


if __name__ == "__main__":
    main()
