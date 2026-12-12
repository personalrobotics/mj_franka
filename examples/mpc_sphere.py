"""Model-predictive control around a sphere while the arm moves (docs/mpc.md, issues #38, #52).
Simulation only.

    python examples/mpc_sphere.py                      # prints one line per decision
    python examples/mpc_sphere.py --robot fr3          # the same scene with the FR3 (docs/fr3.md)
    python examples/mpc_sphere.py --stiffness 400      # the same scene with stiffer gains
    python examples/mpc_sphere.py --w-contact 0.5      # contact costs ten times more
    python examples/mpc_sphere.py --realtime           # 1 ms ticks on the wall clock
    python examples/mpc_sphere.py --out run.json       # also the log, and run.npz: every
                                                       # candidate's trace, for the viewer

A Panda (or, with --robot fr3, an FR3) reaches toward a goal on the far side of a fixed sphere, and keeps moving while it plans.
mj_franka.SphereMpc runs two native threads. The executor steps the arm every 1 ms tick, applying
one committed target per tick. The planner takes the executor's state at a snapshot tick k,
predicts the state at the handoff tick T = k + lead by running the committed targets once in
private, branches 15 candidate arcs there in one ImpedancePool batch (each running the same
CartesianImpedance controller for a 3.5 s horizon), scores what happened in each, and delivers the
winner's targets to start at T. The executor switches to them at T only if they arrived by then
and the state it measures at T is the predicted one, bit for bit; otherwise it keeps its committed
targets. The next snapshot is taken as soon as a decision is resolved.

The planner's time is a declared delay in ticks by default (the deterministic clock: the same run
on any host); --realtime makes it the host's. Each candidate's behavior is read from its trace
(stop: the control ended, e.g. the collision reflex; slide: a long contact during which the tool
advanced; touch: other contact; clear: no contact), and its score is the distance left to the goal,
the mean contact force and the tool's path length; stops and stalls are rejected
(tests/mpc_reference.py holds the rule in numpy).

Exits 1 unless it reaches the goal, every switched plan's executed ticks equal its scored trace
bitwise (at least one of them in contact), some decision shows a reflex stop, a slide and a clear
among its candidates, and (on the deterministic clock) every decision handed off before the end
switched.
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np

import mj_franka as mf

BEHAVIORS = ("stop", "slide", "touch", "clear")
TRACE_COLUMNS = 12  # kept for the viewer: time, q, tool position, arm contact


def config(args):
    c = mf.MpcConfig()
    c.impedance.stiffness, c.impedance.damping = mf.compliance_gains([args.stiffness] * 3,
                                                                     [10.0] * 3)
    c.task.w_contact = args.w_contact
    c.timing.lead = args.lead
    if args.realtime:
        c.clock = mf.MpcClock.REAL_TIME
    if args.out:  # every candidate's trace, drained as the run goes (each about 10 MB)
        c.record_traces, c.decision_log = True, 16
    return c


def collect(mpc):
    """Run until the end, copying the bounded logs out as they fill."""
    ticks, events, decisions, traces = [], [], [], []

    def drain():
        ticks.append(mpc.ticks())
        events.append(mpc.events())
        for d in mpc.decisions():
            if "traces" in d:
                traces.append(d.pop("traces")[:, :, :TRACE_COLUMNS].astype(np.float32))
            decisions.append(d)

    mpc.start()
    while not mpc.wait(0.01):
        drain()
    drain()
    if mpc.dropped_ticks or mpc.dropped_events or mpc.dropped_decisions:
        raise RuntimeError("a log dropped entries")
    cat = lambda parts: {k: np.concatenate([p[k] for p in parts]) for k in parts[0]}  # noqa: E731
    return cat(ticks), cat(events), decisions, traces


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--robot", choices=mf.models.ROBOTS, default="panda",
                    help="the robot profile and packaged model")
    ap.add_argument("--stiffness", type=float, default=300.0, help="translational, N/m")
    ap.add_argument("--w-contact", type=float, default=mf.SphereTask().w_contact,
                    help="the contact term's weight")
    ap.add_argument("--lead", type=int, default=mf.MpcTiming().lead,
                    help="ticks from a snapshot to its handoff: the planner's time")
    ap.add_argument("--realtime", action="store_true", help="the wall clock, 1 ms ticks")
    ap.add_argument("--out", type=Path, help="write the log (JSON) and the traces (.npz)")
    args = ap.parse_args(argv)

    c = config(args)
    task = c.task
    panda = mf.Panda(mf.sphere_scene(task, robot=args.robot), mf.models.config(args.robot))
    mpc = mf.SphereMpc(panda, c)
    T, E, D, traces = collect(mpc)
    status, end = mpc.status, len(T["tick"])

    outcome = {}  # per generation: its event (a republished stale copy aside)
    for i in range(len(E["kind"])):
        kind = mf.MpcEventKind(int(E["kind"][i]))
        if kind != mf.MpcEventKind.STALE:
            outcome[int(E["generation"][i])] = (kind.name.lower(), int(E["tick"][i]))
    log = {"robot": args.robot, "scene": {"center": list(task.center), "radius": task.radius,
                     "start": list(task.start()), "goal": list(task.goal())},
           "controller": {"stiffness": args.stiffness, "rotational": 10.0},
           "plan": {"candidates": len(task.offsets), "offsets": list(task.offsets),
                    "horizon": task.horizon, "lead": c.timing.lead, "w_contact": task.w_contact,
                    "clock": "realtime" if args.realtime else "deterministic",
                    "workers": c.workers},
           "decisions": []}
    bitwise, in_contact, three = True, [], []
    for d in D:
        g, w = int(d["generation"]), int(d["winner"])
        kind, tick = outcome.get(g, ("pending", None))
        executed = None
        if kind == "switched":  # its ticks until the next switch: the winner's trace, bitwise
            k = np.flatnonzero(T["generation"] == g)
            executed = len(k)
            bitwise &= bool(np.array_equal(T["row"][k], d["winner_trace"][:len(k)]))
            if T["row"][k, 11].any():
                in_contact.append(g)
        behaviors = [BEHAVIORS[b] for b in d["behavior"]]
        reflex = any(s == int(mf.MotionStatus.REFLEX) for s in d["status"])
        if reflex and {"slide", "clear"} <= set(behaviors):
            three.append(g)
        log["decisions"].append({
            "decision": g, "snapshot": int(d["snapshot"]), "handoff": int(d["handoff"]),
            "delivered": int(d["delivered"]), "outcome": kind, "outcome_tick": tick,
            "executed_ticks": executed, "selected": w if w >= 0 else None,
            "planning_ms": (d["wall_ready_ns"] - d["wall_snapshot_ns"]) * 1e-6,
            "candidates": [{"id": i, "offset": task.offsets[i], "behavior": behaviors[i],
                            "status": mf.MotionStatus(int(d["status"][i])).name.lower(),
                            "periods": int(d["periods"][i]), "score": float(d["score"][i]),
                            "rejected": [None, "stop", "stall"][int(d["rejected"][i])]}
                           for i in range(len(behaviors))]})
        kinds = ", ".join(f"{behaviors.count(b)} {b}" for b in BEHAVIORS if b in behaviors)
        chosen = (f"selected {behaviors[w]} {task.offsets[w] * 100:+.0f} cm "
                  f"(score {d['score'][w]:.3f})" if w >= 0 else "every candidate rejected")
        when = "" if tick is None else f" at {tick}"
        print(f"decision {g}: snapshot {int(d['snapshot'])}, handoff {int(d['handoff'])} | "
              f"{kinds} | {chosen} | {kind}{when}")

    switched = sum(k == "switched" for k, _ in outcome.values())
    late = sum(k == "late" for k, _ in outcome.values())
    due = sum(int(d["handoff"]) < end for d in D)
    on_time = args.realtime or (switched == due and late == 0)
    reached = status == mf.MpcStatus.REACHED
    goal = np.linalg.norm(T["row"][-1, 8:11] - np.array(task.goal()))
    print(f"{'reached' if reached else 'did not reach (' + status.name.lower() + ')'} the goal "
          f"({goal * 1000:.1f} mm) at tick {end}: {len(D)} decisions, {switched} switched, "
          f"{late} late; executed ticks {'all equal' if bitwise else 'DO NOT all equal'} the "
          f"scored traces bitwise, {len(in_contact)} plans in contact; reflex, slide and clear "
          f"together at decisions {three}")
    log.update(status=status.name.lower(), ticks=end, switched=switched, late=late,
               executed_bitwise=bitwise, executed_in_contact=in_contact, three_behaviors=three)
    if args.out:
        args.out.write_text(json.dumps(log) + "\n")
        np.savez_compressed(args.out.with_suffix(".npz"), ticks=T["row"],
                            generation=T["generation"], flags=T["flags"], target=T["target"],
                            traces=np.stack(traces) if traces else np.zeros((0,)))
    return 0 if reached and bitwise and in_contact and three and on_time else 1


if __name__ == "__main__":
    sys.exit(main())
