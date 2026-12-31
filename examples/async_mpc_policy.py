"""A learned policy's proposals, simulated, scored and executed in part while the arm moves,
through the native executor mf.Mpc (docs/async_mpc.md, example 3; issue #102). Simulation only;
needs only the installed package.

    python examples/async_mpc_policy.py                  # the Panda
    python examples/async_mpc_policy.py --robot fr3      # the FR3: the profile's name alone
    python examples/async_mpc_policy.py --out run.json   # also the run's record, as JSON

The control is a joint position motion generator (Motion, libfranka's rate limiter and checks).
Every 100 ms the executor observes the arm and hands plan(request) the state it predicts 50 ms
later, request.checkpoint. A policy, here a fixed random linear map of the predicted state and
the goal (a NumPy stub: any function of the request will do), proposes 64 joint velocity
profiles with noise from a generator seeded by the decision's id. Each proposal continues the
last committed command and its velocity, so the motion's discontinuity checks accept it. The
pool rolls them out for 0.3 s without children (children=False keeps a batch of 64 cheap), the
planner scores the end effector's terminal distance to the goal and its speed, and returns the
best. The executor runs at most 150 ms of a plan (execute=0.15): a decision that misses its
handoff leaves the motion's own stop to bring the arm to rest (fallback="stop"), rather than
executing more of an old proposal. mf.stop_near ends the run within 1 cm of the goal.

Exits 1 unless the run ends at the goal (terminated by stop_near, its final checkpoint
branchable), every decision handed off switched, and every proposal of every decision ran to its
end, none stopped by a motion fault (each continued the committed command). The planner's time
is a declared delay per decision (the deterministic clock), so the run is the same on any host;
the report holds no wall time.
"""

import argparse
import json
import sys

import mujoco
import numpy as np

import mj_franka as mf

GOAL = np.array([0.45, 0.20, 0.35])  # m, in the base frame
LEAD, PERIOD, HORIZON, EXECUTE, DELAY = 0.05, 0.1, 0.3, 0.15, 0.02  # s
PROPOSALS, DT = 64, 0.001
MAX_TICKS = 30000                    # at most 30 s: wait() is bounded


def setup(robot):
    model = mf.models.load(robot)
    panda = mf.Panda(model, mf.models.config(robot))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    controller = mf.Motion(panda, mf.MotionConfig(mf.MotionType.JOINT_POSITION))
    controller.start(data)
    return controller, data


W = np.random.default_rng(0).normal(scale=0.1, size=(17, 7))   # an illustrative policy


def propose(request, k=PROPOSALS, steps=int(round(HORIZON / DT))):
    """k joint position proposals of 0.3 s: velocities from the policy plus noise, blended in
    over 0.1 s from the committed velocity, integrated from the last committed command."""
    rng = np.random.default_rng(request.decision)              # reproducible per decision
    obs = np.concatenate([request.start.q, request.start.dq, GOAL])
    v = np.tanh(obs @ W) * 0.5 + 0.2 * rng.standard_normal((k, 7))   # rad/s
    q0 = request.committed[-1]                                 # the last committed command, not q
    v0 = (request.committed[-1] - request.committed[-2]) / DT
    blend = np.minimum(np.arange(1, steps + 1) * DT / 0.1, 1.0)[None, :, None]
    return q0 + np.cumsum((v0 + blend * (v[:, None, :] - v0)) * DT, axis=1)


def run(robot, workers):
    controller, data = setup(robot)
    pool = mf.make_pool(controller, workers=workers)
    decisions = {}

    def plan(request):
        """Your planner: the policy's proposals from the predicted handoff state, scored on
        their terminal records, the best returned."""
        proposals = propose(request)
        batch = pool.rollout(request.checkpoint, proposals, children=False)
        reach = np.linalg.norm(batch.terminal.ee[:, :3, 3] - GOAL, axis=1)
        best = batch.select(reach + 0.01 * np.linalg.norm(batch.terminal.dq, axis=1))
        decisions[request.decision] = {
            "tick": request.tick, "handoff": request.handoff,
            "winner": None if best is None else int(best),
            "eligible": int(batch.eligible().sum()),
            "reach_m": None if best is None else float(reach[best])}
        return None if best is None else proposals[best]

    mpc = mf.Mpc(controller, planner=plan, lead=LEAD, period=PERIOD, horizon=HORIZON,
                 execute=EXECUTE, fallback="stop",            # a motion decelerates to rest
                 terminate=mf.stop_near(controller, GOAL, 0.01), trace=["ee"],
                 clock=mf.MpcClock.DETERMINISTIC, delay=DELAY, max_ticks=MAX_TICKS)
    mpc.start(controller.capture(data), np.tile(data.qpos[:7], (100, 1)))   # 100 ms at rest
    parts = []
    while not mpc.wait(0.1):                                  # releases the GIL
        parts.append((mpc.ticks(), mpc.events()))
    parts.append((mpc.ticks(), mpc.events()))
    if not mpc.wait_planner(60.0):  # plan() writes decisions, which the record reads (#219)
        raise RuntimeError("the planner did not return within 60 s of the run's end")
    ticks = {k: np.concatenate([p[0][k] for p in parts]) for k in parts[0][0]}
    events = {k: np.concatenate([p[1][k] for p in parts]) for k in parts[0][1]}
    return mpc, decisions, ticks, events


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--robot", choices=mf.models.ROBOTS, default="panda")
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--out", help="write the run's record here, as JSON")
    args = ap.parse_args(argv)
    mpc, decisions, ticks, events = run(args.robot, args.workers)
    K = mf.MpcEventKind
    kinds = [K(int(k)) for k in events["kind"]]
    result = mpc.final_result()
    n = len(ticks["tick"])
    left = float(np.linalg.norm(ticks["row"][-1, :3] - GOAL)) if n else float("nan")
    switched = kinds.count(K.SWITCHED)
    ok = {"goal": mpc.status == mf.MpcStatus.TERMINATED and mpc.reason == 1 and
          result.status == mf.RolloutStatus.JUDGE and mf.branchable(result.status) and
          left <= 0.01,
          "on_time": switched > 0 and all(k in (K.SWITCHED, K.CANCELLED) for k in kinds),
          "continuous": all(d["eligible"] == PROPOSALS for d in decisions.values())}
    print(f"{args.robot}: {mpc.status.name.lower()} (reason {mpc.reason}) after {n} ticks "
          f"({n / 1000:.3f} s), {left * 1000:.1f} mm from the goal; {len(decisions)} decisions, "
          f"{switched} switched, {PROPOSALS} proposals each")
    for name, passed in ok.items():
        print(f"  {'PASS' if passed else 'FAIL'} {name}")
    if args.out:
        record = {
            "robot": args.robot, "mj_franka": mf.__version__, "status": mpc.status.name.lower(),
            "reason": mpc.reason, "ticks": n, "final": result.status.name.lower(),
            "left_m": left, "checks": ok,
            "events": [[K(int(k)).name.lower(), int(d), int(t)]
                       for k, d, t in zip(events["kind"], events["decision"], events["tick"])],
            "decisions": [p | {"decision": d} for d, p in sorted(decisions.items())]}
        with open(args.out, "w") as f:
            json.dump(record, f, indent=1)
            f.write("\n")
    return 0 if all(ok.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
