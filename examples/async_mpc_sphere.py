"""#38's sphere reach, planned in Python while the arm moves, through the native executor mf.Mpc
(docs/async_mpc.md, example 1; issue #102). Simulation only; needs only the installed package.

    python examples/async_mpc_sphere.py                  # the Panda
    python examples/async_mpc_sphere.py --robot fr3      # the FR3: the profile's name alone
    python examples/async_mpc_sphere.py --out run.json   # also the run's record, as JSON

The same task as examples/mpc_sphere.py, whose planner is SphereMpc's, compiled. Here every
task-specific part is this program's, in NumPy: the 15 arcs from the last committed target, #38's
score and its stall rejection. The library supplies the rest:
  - mf.Mpc's executor steps the arm every 1 ms on its own native thread;
  - each decision observes it at tick k and hands plan(request) the state it predicts at
    T = k + 100, request.checkpoint, while the arm keeps executing its committed targets;
  - plan() branches the arcs there in one batch (make_pool's pool), scores them and returns the
    winner, or None;
  - the executor switches to it at T if it arrived by T and the arm is where the prediction said;
  - mf.stop_near ends the run once the tool is within 10 mm of the goal.
The planner's time is a declared 40 ms per decision (the deterministic clock), so the run is the
same on any host.

Exits 1 unless the run ends at the goal (terminated by stop_near, its final checkpoint
branchable), every decision handed off switched, and every switched plan's executed ticks equal
its rollout's trace bitwise, some of them in contact. The report holds no wall time: two runs on
one host are byte-identical. NumPy's arcs and sums differ from SphereMpc's native ones in the
last bits, so this run is not SphereMpc's bit for bit; tests/test_async_mpc.py checks that parity
with the native arcs.
"""

import argparse
import json
import sys

import mujoco
import numpy as np

import mj_franka as mf

LEAD, DELAY, HORIZON = 0.1, 0.04, 3.5  # s: observation to handoff; planning; each arc
APPROACH, HOLD = 1500, 2000            # periods: to the start, then holding it
MAX_TICKS = 20000                      # at most 20 s: wait() is bounded
TRACE = ["ee", "contact", "load"]


def setup(robot):
    task = mf.SphereTask()                              # #38's scene, arcs and weights
    model = mf.sphere_scene(task, robot)
    panda = mf.Panda(model, mf.models.config(robot))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    config = mf.ImpedanceConfig()
    config.stiffness, config.damping = mf.compliance_gains([300.0] * 3, [10.0] * 3)
    controller = mf.CartesianImpedance(panda, config)
    controller.start(data)
    return task, controller, data


def arcs(task, T0, r0):
    """The 15 candidates (tests/mpc_reference.py's): arcs from r0 to the goal, each bulging
    sideways by its offset, at the task's speed along the arc; the orientation is T0's."""
    goal, offsets, H = np.array(task.goal()), np.array(task.offsets), task.horizon
    chord = goal - r0                                   # at the goal: every arc holds it
    u = chord / max(np.linalg.norm(chord), 1e-12)
    normal = np.array([-u[1], u[0], 0.0]) / max(np.hypot(u[0], u[1]), 1e-12)
    x = np.linspace(0.0, 1.0, 201)[:, None]
    targets = np.tile(T0, (len(offsets), H, 1, 1))
    for i, b in enumerate(offsets):
        length = np.linalg.norm(np.diff(r0 + x * chord + b * np.sin(np.pi * x) * normal, axis=0),
                                axis=1).sum()
        s = np.minimum(np.arange(1, H + 1) * 0.001 * task.speed / max(length, 1e-12),
                       1.0)[:, None]
        targets[i, :, :3, 3] = r0 + s * chord + b * np.sin(np.pi * s) * normal
    return targets


def cost(task, batch):
    """#38's score, lower is better: distance left / 0.1 m, the mean contact force, the path;
    and its stall rejection (the arc does not get closer to the goal by task.stall)."""
    goal = np.array(task.goal())
    n, ee, valid = batch.periods, batch.series("ee"), batch.valid
    force = np.linalg.norm(batch.series("load")[..., 7:10], axis=-1)
    end = np.linalg.norm(ee[np.arange(len(n)), np.maximum(n - 1, 0)] - goal, axis=1)
    path = np.where(valid[:, 1:], np.linalg.norm(np.diff(ee, axis=1), axis=-1), 0).sum(1)
    mean_force = np.where(valid, force, 0).sum(1) / np.maximum(n, 1)
    stall = (end > task.goal_tolerance) & (
        np.linalg.norm(batch.start.ee[:3, 3] - goal) - end < task.stall)
    return end / 0.1 + task.w_contact * mean_force + task.w_motion * path, stall


def run(robot, workers):
    task, controller, data = setup(robot)
    pool = mf.make_pool(controller, workers=workers)
    T0 = controller.pose(data)                          # every target keeps this orientation
    goal = np.array(task.goal())
    plans = {}

    def plan(request):
        """Your planner: arcs from the last committed target, branched at the predicted
        handoff state, scored, and the best returned (stops and stalls rejected)."""
        targets = arcs(task, T0, request.committed[-1, :3, 3])
        batch = pool.rollout(request.checkpoint, targets, trace=TRACE)
        score, stall = cost(task, batch)
        best = batch.select(score, accept=batch.eligible() & ~stall)
        plans[request.decision] = {
            "tick": request.tick, "handoff": request.handoff,
            "winner": None if best is None else int(best),
            "stopped": int((~batch.eligible()).sum()), "stalled": int(stall.sum()),
            "trace": None if best is None else batch.trace[best].copy()}
        return None if best is None else targets[best]

    # The approach: 1.5 s to the start, then 2 s holding it; the first decision hands off as it
    # ends.
    f = np.sin(np.pi / 2 * np.minimum(np.arange(1, APPROACH + HOLD + 1), APPROACH) / APPROACH) ** 2
    approach = np.tile(T0, (APPROACH + HOLD, 1, 1))
    approach[:, :3, 3] = T0[:3, 3] + f[:, None] * (np.array(task.start()) - T0[:3, 3])

    mpc = mf.Mpc(controller, planner=plan, lead=LEAD, horizon=HORIZON, fallback="hold",
                 terminate=mf.stop_near(controller, goal, task.goal_tolerance),
                 trace=TRACE, clock=mf.MpcClock.DETERMINISTIC, delay=DELAY, max_ticks=MAX_TICKS)
    mpc.start(controller.capture(data), approach)
    parts = []
    while not mpc.wait(0.1):                            # releases the GIL; drain the logs
        parts.append((mpc.ticks(), mpc.events()))
    parts.append((mpc.ticks(), mpc.events()))
    if not mpc.wait_planner(60.0):  # plan() writes plans, which the checks read (#219)
        raise RuntimeError("the planner did not return within 60 s of the run's end")
    ticks = {k: np.concatenate([p[0][k] for p in parts]) for k in parts[0][0]}
    events = {k: np.concatenate([p[1][k] for p in parts]) for k in parts[0][1]}
    return mpc, task, plans, ticks, events


def checks(mpc, task, plans, ticks, events):
    K = mf.MpcEventKind
    kinds = [K(int(k)) for k in events["kind"]]
    result = mpc.final_result()
    contact = list(mpc.trace_columns).index("contact")
    switched, replayed, in_contact = 0, True, 0
    for kind, n, t in zip(kinds, events["decision"], events["tick"]):
        if kind != K.SWITCHED:
            continue
        switched += 1
        rows = np.flatnonzero((ticks["decision"] == n) & (ticks["tick"] >= t))
        i = ticks["index"][rows]
        replayed &= bool(len(rows) and np.array_equal(ticks["row"][rows],
                                                      plans[int(n)]["trace"][i]))
        in_contact += bool((ticks["row"][rows, contact] > 0).any())
    tool = ticks["row"][-1, :3] if len(ticks["tick"]) else np.full(3, np.nan)
    left = float(np.linalg.norm(tool - np.array(task.goal())))
    return {
        "goal": mpc.status == mf.MpcStatus.TERMINATED and mpc.reason == 1 and
        result.status == mf.RolloutStatus.JUDGE and mf.branchable(result.status) and
        left <= task.goal_tolerance,
        "on_time": all(k in (K.SWITCHED, K.CANCELLED) for k in kinds) and switched > 0,
        "replayed": replayed and in_contact > 0,
    }, {"switched": switched, "in_contact": in_contact, "left_m": left}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--robot", choices=mf.models.ROBOTS, default="panda")
    ap.add_argument("--workers", type=int, default=15)
    ap.add_argument("--out", help="write the run's record here, as JSON")
    args = ap.parse_args(argv)
    mpc, task, plans, ticks, events = run(args.robot, args.workers)
    ok, counts = checks(mpc, task, plans, ticks, events)
    n = len(ticks["tick"])
    print(f"{args.robot}: {mpc.status.name.lower()} (reason {mpc.reason}) after {n} ticks "
          f"({n / 1000:.3f} s), {counts['left_m'] * 1000:.1f} mm from the goal; "
          f"{len(plans)} decisions planned in Python, {counts['switched']} switched, "
          f"{counts['in_contact']} of them executing in contact")
    for name, passed in ok.items():
        print(f"  {'PASS' if passed else 'FAIL'} {name}")
    if args.out:
        record = {
            "robot": args.robot, "mj_franka": mf.__version__, "status": mpc.status.name.lower(),
            "reason": mpc.reason, "ticks": n, "final": mpc.final_result().status.name.lower(),
            "left_m": counts["left_m"], "checks": ok,
            "events": [[mf.MpcEventKind(int(k)).name.lower(), int(d), int(t)]
                       for k, d, t in zip(events["kind"], events["decision"], events["tick"])],
            "decisions": [{k: v for k, v in p.items() if k != "trace"} | {"decision": d}
                          for d, p in sorted(plans.items())]}
        with open(args.out, "w") as f:
            json.dump(record, f, indent=1)
            f.write("\n")
    return 0 if all(ok.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
