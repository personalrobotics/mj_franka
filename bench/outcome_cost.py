"""#101's remaining performance report, beside bench/trace_cost.py's times (docs/outcomes.md,
"Performance"). Reported, not gated.

    python bench/outcome_cost.py <robot.xml> <panda|fr3> <workers> <rounds> <out.json> [--smoke]

One process. Each timed value is the wall time of one call, the median over rounds after 2
warmup rounds, the configurations of a section rotating by round as in bench/trace_cost.py.

  memory       #105's batches (bench/trace_cost.py's scene: 32 candidates of 1000 periods, Pool
               100 ticks), in contact, for Pool, ImpedancePool, MotionPool (joint position) and
               TorquePool: the bytes each configuration's batch holds, from the arrays' nbytes:
               results (status, reason, periods, steps, stop_step, ids), the terminal record
               (with bodies, its block and batch.start's), the trace and its valid mask, and the
               children's checkpoints (world, control, controller, extra, law). Exact: no timing.
  terminate    the same batches, free and in contact: no callback; a callback that never stops
               (stop_in_region on a box no body reaches) checked every physics step, and only
               after each period's last step (every_step=False); and a contact stop
               (stop_on_contact between the robot's bodies and the obstacle, every step, in
               contact only). Time per call, its median ratio to no callback, and the physics
               steps actually executed against the horizon's (every candidate's requested
               periods times the steps per period).
  scoring      examples/scoring.py's functions on the README's scene (mj_franka.examples.
               sphere_reaches): ImpedancePool batches of n = 32 x 3500 periods and n = 4096 x 20,
               trace=["ee", "contact", "load"], bodies=["hand"]: the rollout's time, each
               function's and all seven's together, and their ratio to the rollout's.
  children     the n = 4096 x 20 batch with and without children=False: time, the children's
               bytes, and the process's resident memory held by the batch (Linux, from
               /proc/self/statm; null elsewhere).

--smoke runs every section at small sizes (8 x 350 and 256 x 20 for scoring, 256 x 20 for
children) to exercise the instrument in seconds; its numbers are not results.
"""

import gc
import importlib.util
import json
import os
import statistics
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import trace_cost  # noqa: E402  (its scene, kernels and keywords)


def median_time(calls, rounds):
    """{name: median seconds per call}, rotating the order by round after 2 warmup rounds; and
    {name: the last call's result}."""
    names = list(calls)
    t = {c: [] for c in names}
    last = {}
    for r in range(rounds + 2):
        k = r % len(names)
        for c in names[k:] + names[:k]:
            t0 = time.perf_counter()
            last[c] = calls[c]()
            dt = time.perf_counter() - t0
            if r >= 2:
                t[c].append(dt)
    return t, last


def checkpoint_bytes(c):
    return sum(np.asarray(getattr(c, a)).nbytes for a in ("world", "control", "controller",
                                                            "extra", "law"))


def batch_bytes(b):
    """The bytes a RolloutBatch holds, by part, from its arrays' nbytes."""
    out = {"results": sum(np.asarray(getattr(b, a)).nbytes
                          for a in ("status", "reason", "periods", "steps", "stop_step", "ids")),
           "terminal": 0, "trace": 0, "valid": 0, "children": 0}
    for rec in (b.terminal, b.start):
        if rec is None:
            continue
        for a in ("time", "q", "dq", "ee", "load", "contact", "cause", "cause_index",
                  "cause_value", "app_reason"):
            if hasattr(rec, a):
                out["terminal"] += np.asarray(getattr(rec, a)).nbytes
        if rec.bodies is not None:
            out["terminal"] += sum(np.asarray(getattr(rec.bodies, a)).nbytes
                                   for a in ("ids", "pos", "quat", "vel"))
    if b.trace is not None:
        out["trace"] = b.trace.nbytes
        out["valid"] = b.valid.nbytes
    if b.children is not None:
        out["children"] = sum(checkpoint_bytes(c) for c in b.children)
    out["total"] = sum(out.values())
    return out


def memory(mj, mujoco, xml, robot, workers):
    m, d, panda, q0, targets = trace_cost.scene(mj, mujoco, xml, robot, True)
    ks = trace_cost.kernels(mj, mujoco, m, d, panda, q0, targets, workers)
    res = {}
    for kname, call in ks.items():
        res[kname] = {}
        for c in ("bare", "terminal", "no-children", "ee", "ee+load", "default25", "bodies"):
            res[kname][c] = batch_bytes(call(**trace_cost.keywords(mj, m, c)))
        print(f"memory {kname}: " + ", ".join(f"{c} {v['total']} B" for c, v in res[kname].items()),
              flush=True)
    return res


def terminate(mj, mujoco, xml, robot, workers, rounds):
    res = {}
    for contact in (False, True):
        m, d, panda, q0, targets = trace_cost.scene(mj, mujoco, xml, robot, contact)
        ks = trace_cost.kernels(mj, mujoco, m, d, panda, q0, targets, workers)
        far = ([100.0] * 3, [101.0] * 3)
        kw = {"none": {},
              "never-step": dict(terminate=mj.stop_in_region(m, "hand", *far)),
              "never-period": dict(terminate=mj.stop_in_region(m, "hand", *far,
                                                               every_step=False))}
        if contact:
            robot_bodies = [m.body(i).name for i in range(1, m.nbody)]
            kw["contact-stop"] = dict(terminate=mj.stop_on_contact(m, robot_bodies, "obstacle"))
        for kname, call in ks.items():
            unit = f"{kname}-{'contact' if contact else 'free'}"
            t, last = median_time({c: (lambda k=k: call(**k)) for c, k in kw.items()}, rounds)
            free = last["none"]
            # Steps per period from a candidate that ran its whole horizon without a callback.
            complete = np.flatnonzero(np.asarray(free.status) == int(mj.RolloutStatus.COMPLETE))
            per = (int(free.steps[complete[0]]) // int(free.periods[complete[0]])
                   if len(complete) else None)
            requested = int(targets.shape[1]) if kname != "pool" else trace_cost.PERIODS // trace_cost.TICK
            horizon = None if per is None else per * requested * len(free.status)
            u = {"steps_per_period": per, "horizon_steps": horizon}
            for c in kw:
                b = last[c]
                steps = int(np.asarray(b.steps).sum())
                stopped_app = int((np.asarray(b.status) == int(mj.RolloutStatus.JUDGE)).sum() +
                                  (np.asarray(b.status) == int(mj.RolloutStatus.JUDGE_STEP)).sum())
                u[c] = {"median_s": statistics.median(t[c]),
                        "ratio_to_none": statistics.median(
                            [a / z for a, z in zip(t[c], t["none"], strict=True)]),
                        "steps_executed": steps,
                        "steps_fraction": None if not horizon else steps / horizon,
                        "stopped_by_callback": stopped_app,
                        "stopped_by_robot": int(len(b.status) - stopped_app -
                                                (np.asarray(b.status) ==
                                                 int(mj.RolloutStatus.COMPLETE)).sum())}
            res[unit] = u
            print(f"terminate {unit}: " + ", ".join(
                f"{c} {u[c]['ratio_to_none']:.3f}x, {u[c]['steps_executed']} steps" for c in kw)
                + f" of {horizon}", flush=True)
    return res


def load_scoring(examples):
    spec = importlib.util.spec_from_file_location("scoring", examples / "scoring.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def scoring(mj, workers, rounds, sizes, examples):
    from mj_franka.examples.sphere_reaches import reaches, scene

    sc = load_scoring(examples)
    panda, data, goal = scene()
    controller = mj.CartesianImpedance(panda)
    controller.start(data)
    pool = mj.make_pool(controller, workers=workers)
    parent = controller.capture(data)
    res = {}
    for n, periods in sizes:
        targets = reaches(controller.pose(data), goal, offsets=np.linspace(-0.3, 0.3, n),
                          periods=periods)
        reference = targets[..., :3, 3]
        roll = lambda: pool.rollout(parent, targets, trace=["ee", "contact", "load"],  # noqa: E731
                                    bodies=["hand"])
        t, last = median_time({"rollout": roll}, rounds)
        batch = last["rollout"]
        fns = {
            "ee_goal_distance": lambda: sc.ee_goal_distance(batch, goal),
            "body_goal_distance": lambda: sc.body_goal_distance(batch, 0, goal),
            "body_displacement": lambda: sc.body_displacement(batch, 0),
            "ee_path_length": lambda: sc.ee_path_length(batch),
            "peak_contact_force": lambda: sc.peak_contact_force(batch),
            "tracking_error": lambda: sc.tracking_error(batch, reference),
            "contact_fraction": lambda: sc.contact_fraction(batch),
        }
        fns["all_seven"] = lambda: sc.weighted(*(f() for f in list(fns.values())[:7]),
                                               weights=[1.0] * 7)
        ts, _ = median_time(fns, rounds)
        r = statistics.median(t["rollout"])
        u = {"candidates": n, "periods": periods, "rollout_s": r, "functions": {}}
        for name, v in ts.items():
            s = statistics.median(v)
            u["functions"][name] = {"median_s": s, "ratio_to_rollout": s / r}
        res[f"{n}x{periods}"] = u
        print(f"scoring {n} x {periods}: rollout {r * 1e3:.2f} ms, all seven "
              f"{u['functions']['all_seven']['median_s'] * 1e3:.3f} ms "
              f"({u['functions']['all_seven']['ratio_to_rollout']:.4f} of the rollout)", flush=True)
        del batch, last
    return res


def rss():
    try:
        pages = int(Path("/proc/self/statm").read_text().split()[1])
    except OSError:
        return None
    return pages * os.sysconf("SC_PAGE_SIZE")


def children(mj, workers, rounds, n, periods):
    from mj_franka.examples.sphere_reaches import reaches, scene

    panda, data, goal = scene()
    controller = mj.CartesianImpedance(panda)
    controller.start(data)
    pool = mj.make_pool(controller, workers=workers)
    parent = controller.capture(data)
    targets = reaches(controller.pose(data), goal, offsets=np.linspace(-0.3, 0.3, n),
                      periods=periods)
    t, last = median_time({"children": lambda: pool.rollout(parent, targets),
                           "no-children": lambda: pool.rollout(parent, targets, children=False)},
                          rounds)
    res = {"candidates": n, "periods": periods}
    for c in ("children", "no-children"):
        res[c] = {"median_s": statistics.median(t[c]), "bytes": batch_bytes(last[c])}
    res["ratio_no_children_to_children"] = statistics.median(
        [a / b for a, b in zip(t["no-children"], t["children"], strict=True)])
    res["children_bytes_saved"] = res["children"]["bytes"]["children"]
    del last
    held = {}
    for c, kw in (("no-children", dict(children=False)), ("children", {})):
        gc.collect()
        before = rss()
        b = pool.rollout(parent, targets, **kw)
        after = rss()
        held[c] = None if before is None else after - before
        del b
        gc.collect()
    res["rss_held_bytes"] = held
    print(f"children n = {n} x {periods}: {res['children']['median_s'] * 1e3:.2f} ms with, "
          f"{res['no-children']['median_s'] * 1e3:.2f} ms without; children "
          f"{res['children_bytes_saved']} B; resident memory held {held}", flush=True)
    return res


def main(xml, robot, workers, rounds, out, smoke=False):
    import mujoco

    import mj_franka as mj

    workers, rounds = int(workers), int(rounds)
    examples = HERE.parent / "examples"
    big = (256, 20) if smoke else (4096, 20)
    sizes = [(8, 350), big] if smoke else [(32, 3500), big]
    res = {"instrument": "bench/outcome_cost.py", "robot": robot, "workers": workers,
           "rounds": rounds, "smoke": smoke, "mujoco": mujoco.__version__,
           "mj_franka": mj.__version__, "numpy": np.__version__,
           "load_before": list(os.getloadavg())}
    t0 = time.time()
    res["memory"] = memory(mj, mujoco, xml, robot, workers)
    res["terminate"] = terminate(mj, mujoco, xml, robot, workers, rounds)
    res["scoring"] = scoring(mj, workers, rounds, sizes, examples)
    res["children"] = children(mj, workers, rounds, *big)
    res["load_after"] = list(os.getloadavg())
    res["wall_s"] = time.time() - t0
    tmp = Path(out + ".tmp")
    tmp.write_text(json.dumps(res, indent=1) + "\n")
    tmp.rename(out)


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if a != "--smoke"]
    if len(args) != 5:
        sys.exit(__doc__)
    main(*args, smoke="--smoke" in sys.argv[1:])
