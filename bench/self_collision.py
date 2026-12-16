"""What arm self-collision costs and changes on mj_franka's packaged scenes (#110).

    python bench/self_collision.py ROUNDS OUT.json [--quick]

For panda and fr3, with the hand and without it (bare flange), in two scenes (floor: the
packaged floor only; table: a 40 x 40 x 49 cm table on the world body, as
examples/downstream/press.cpp), three variants:
  base  every robot geom (links, hand, fingers) given contype 2, conaffinity 1, the packaged
        models' bits before 0.4: no robot-robot pair
  self  every robot geom given contype 2, conaffinity 3, the packaged models' bits since 0.4:
        robot-robot pairs allowed, MuJoCo's parent, weld and <exclude> filters unchanged, and
        every pair with other geoms as before (bits 1/1 scenery, 2/1 tools now also touch the
        robot); with the packaged exclusions, franka_description's SRDF pairs
  unfiltered  as self, but with only two exclusions, link0-link1 and the two fingers: the
        robot-robot pairs MuJoCo's own filters leave, which is what the SRDF list saves
Workload (bench/second_geom.py's): 8 open-loop rollouts of 2000 steps (1 ms) of joint targets
home + 0.4 sin(2 pi 0.5 t + k pi / 4 + j) on joints 1-7, the fingers' controls at the home
keyframe's; mujoco.rollout, one thread. Reported per case: whether the variants' trajectories are
bitwise equal to base (if not, self-collision changed the physics and each variant is timed on
its own trajectory), contacts per step and the robot-robot contacts among them, and the largest
finger joint excursion below its lower limit; the cost per step of each variant, and self / base,
unfiltered / base and self / unfiltered as the median ratio over rounds with a percentile
bootstrap 95% interval (10,000 resamples, seed 0). Per round the variants run in a rotated order;
the trial value is the median of 5 repetitions after 1 warmup.
"""

import json
import os
import platform
import sys
import time

import mj_franka
import mujoco
import numpy as np
from mujoco import rollout

T, N, REPS = 2000, 8, 5
ROBOT = ("link", "hand", "left_finger", "right_finger")


VARIANTS = ("base", "self", "unfiltered")
KEEP = ({"link0", "link1"}, {"left_finger", "right_finger"})  # unfiltered's exclusions


def model(robot, hand, scene, variant):
    spec = mujoco.MjSpec.from_file(str(mj_franka.models.path(robot, hand=hand)))
    self_collision = variant != "base"
    if variant == "unfiltered":
        for e in list(spec.excludes):
            if {e.bodyname1, e.bodyname2} not in KEEP:
                spec.delete(e)
    if scene == "table":
        spec.worldbody.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                                size=[0.2, 0.2, 0.245], pos=[0.55, 0, 0.245])
    for g in spec.geoms:
        if g.parent.name.startswith(ROBOT) and (g.contype or g.conaffinity):
            g.contype, g.conaffinity = 2, 3 if self_collision else 1
    return spec.compile()


def workload(m):
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    state = np.zeros(mujoco.mj_stateSize(m, mujoco.mjtState.mjSTATE_FULLPHYSICS))
    mujoco.mj_getState(m, d, state, mujoco.mjtState.mjSTATE_FULLPHYSICS)
    home = m.key("home").qpos
    t = np.arange(T) * m.opt.timestep
    ctrl = np.tile(m.key("home").ctrl, (N, T, 1))
    for k in range(N):
        for j in range(7):
            ctrl[k, :, j] = home[j] + 0.4 * np.sin(2 * np.pi * 0.5 * t + k * np.pi / 4 + j)
    return np.tile(state, (N, 1)), ctrl


def counts(m, init, ctrl):
    """Contacts and robot-robot contacts per step, and the fingers' deepest excursion below their
    lower limit, over all rollouts."""
    d = mujoco.MjData(m)
    robot = {b for b in range(m.nbody) if m.body(b).name.startswith(ROBOT)}
    fingers = [m.joint(n) for n in ("finger_joint1", "finger_joint2")
               if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n) >= 0]
    c = s = 0
    below = 0.0
    for k in range(N):
        mujoco.mj_setState(m, d, init[k], mujoco.mjtState.mjSTATE_FULLPHYSICS)
        for i in range(T):
            d.ctrl[:] = ctrl[k, i]
            mujoco.mj_step(m, d)
            c += d.ncon
            s += sum(m.geom_bodyid[x.geom[0]] in robot and m.geom_bodyid[x.geom[1]] in robot
                     for x in d.contact[: d.ncon])
            for j in fingers:
                below = max(below, j.range[0] - d.qpos[j.qposadr[0]])
    return {"contacts_per_step": c / (N * T), "self_contacts_per_step": s / (N * T),
            "finger_below_limit_m": float(below)}


def boot(x, n=10000):
    x = np.asarray(x)
    rng = np.random.default_rng(0)
    meds = np.median(x[rng.integers(0, len(x), (n, len(x)))], axis=1)
    return [float(np.median(x)), float(np.percentile(meds, 2.5)), float(np.percentile(meds, 97.5))]


def main():
    rounds, out = int(sys.argv[1]), sys.argv[2]
    quick = "--quick" in sys.argv
    if os.path.exists(out):
        sys.exit(f"{out} exists")
    cases = {}
    for robot in ("panda", "fr3"):
        for hand in (True, False):
            for scene in ("floor", "table"):
                ms = [model(robot, hand, scene, v) for v in VARIANTS]
                init, ctrl = workload(ms[0])
                traj = [rollout.rollout(m, mujoco.MjData(m), init, ctrl)[0] for m in ms]
                key = f"{robot}/{'hand' if hand else 'bare'}/{scene}"
                cases[key] = {"models": ms, "init": init, "ctrl": ctrl,
                              "equal": {v: bool(np.array_equal(traj[0], t))
                                        for v, t in zip(VARIANTS[1:], traj[1:])},
                              "counts": {v: counts(m, init, ctrl) for v, m in zip(VARIANTS, ms)},
                              "times": {v: [] for v in VARIANTS}}
                print(f"{key}: bitwise equal to base {cases[key]['equal']}; "
                      f"counts {cases[key]['counts']}", flush=True)
                if quick:
                    break
    for r in range(rounds):
        order = VARIANTS[r % 3:] + VARIANTS[: r % 3]
        for c in cases.values():
            for v in order:
                m = c["models"][VARIANTS.index(v)]
                d = mujoco.MjData(m)
                ts = []
                for _ in range(1 + REPS):
                    t0 = time.perf_counter()
                    rollout.rollout(m, d, c["init"], c["ctrl"])
                    ts.append(time.perf_counter() - t0)
                c["times"][v].append(float(np.median(ts[1:])) / (N * T))
        print(f"round {r + 1}/{rounds} load {os.getloadavg()[0]:.2f}", flush=True)
    res = {"host": platform.node(), "mujoco": mujoco.__version__,
           "mj_franka": mj_franka.__version__, "rounds": rounds, "cases": {}}
    for key, c in cases.items():
        t = {v: np.array(c["times"][v]) for v in VARIANTS}
        res["cases"][key] = {
            "bitwise_equal_to_base": c["equal"], "counts": c["counts"],
            "us_per_step": {v: float(np.median(t[v]) * 1e6) for v in VARIANTS},
            "self_over_base": boot(t["self"] / t["base"]),
            "unfiltered_over_base": boot(t["unfiltered"] / t["base"]),
            "self_over_unfiltered": boot(t["self"] / t["unfiltered"])}
        r_ = res["cases"][key]
        print(f"{key:16s} us/step " + ", ".join(f"{v} {r_['us_per_step'][v]:6.3f}" for v in VARIANTS)
              + f"; self/base {r_['self_over_base']}; unfiltered/base "
              f"{r_['unfiltered_over_base']}; self/unfiltered {r_['self_over_unfiltered']}")
    with open(out + ".tmp", "w") as f:
        json.dump(res, f, indent=1)
    os.replace(out + ".tmp", out)


if __name__ == "__main__":
    main()
