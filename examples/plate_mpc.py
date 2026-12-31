"""Hold a force while sliding along a sprung plate, through the native executor mf.Mpc
(docs/plate.md, issue #104). Simulation only; needs only the installed package.

    python examples/plate_mpc.py                         # the Panda
    python examples/plate_mpc.py --robot fr3             # the FR3: the profile's name alone
    python examples/plate_mpc.py --out run.json          # also the run's record, as JSON
    python examples/plate_mpc.py --cpp plate-mpc.json    # also compare with the C++ consumer's

The task of examples/plate_slide.py (mj_franka.examples.plate: the scene, the press, the
candidate family and the objective), planned in Python while the arm keeps moving:
  - the arm presses into contact with #29's approach and press, on your own control;
  - mf.Mpc then runs its native executor from that state, on the deterministic clock. Each
    decision observes the arm at tick k and hands this program's plan(request) the state it
    predicts at T = k + 50, request.checkpoint;
  - plan() branches 31 candidates there in one batch, scores them in NumPy and returns the best,
    or None if none is eligible;
  - the executor switches to it at T, if it arrived by T and the arm is where the prediction
    said; otherwise the committed commands continue.
Decision 10's answer is delivered one tick after its T (late), and decision 20's family only
presses too hard (no eligible candidate). Exits 1 unless every check in docs/plate.md's executor
section passes; with --cpp, also unless the C++ consumer's run (examples/downstream/plate_mpc.cpp)
is the same: its events, decisions, winners and force extremes bitwise, its sums (RMS, scores)
to 1e-12. The report holds no wall
time: two runs on one host are byte-identical.
"""

import argparse
import json
import sys

import mujoco
import numpy as np

import mj_franka as mf
from mj_franka.examples import plate as task  # the scene, press, candidates and objective

ROBOTS = ("panda", "fr3")
LEAD = PERIOD = 0.05  # s: observation to handoff; the least time between observations
INITIAL = 100         # periods: the first committed commands, the slide's first 100 periods
LATE_AT, REFUSE_AT = 10, 20
MAX_TICKS = 4000      # the run's tick budget; the slide needs about 3300
SETTLED = 500


def run(robot, workers):
    home, model, data, control = task.setup(robot)
    pressed, press = task.press(control, data)
    parent, r_press = control.capture(data), pressed["target"][-1]
    initial = task.candidates(r_press, 0, np.array([0.0]))[0, :INITIAL]
    pool = mf.make_pool(control, workers=workers)
    forbidden = mf.stop_on_contact(model, task.FORBIDDEN, "plate", reason=2)
    decisions = {}

    def plan(request):
        """Your planner: candidates from the last committed target, branched at the predicted
        handoff state, scored, and the best returned."""
        refuse = request.decision == REFUSE_AT
        deltas = task.REFUSE_DELTAS if refuse else task.DELTAS
        targets = task.candidates(request.committed[-1], request.handoff, deltas)
        batch = pool.rollout(request.checkpoint, targets, trace=True, terminate=forbidden,
                             children=False)
        scores = task.force_error(batch)
        best = batch.select(scores)  # complete candidates only
        status = [mf.RolloutStatus(int(s)).name.lower() for s in batch.status]
        reflex = batch.status == int(mf.RolloutStatus.REFLEX)
        decisions[request.decision] = {
            "decision": request.decision, "k": request.tick, "T": request.handoff,
            "family": "refusal" if refuse else "default",
            "status": {s: status.count(s) for s in sorted(set(status))},
            "forbidden": int(np.sum(batch.reason == 2)),
            "selected": -1 if best is None else int(best),
            "delta": 0.0 if best is None else float(deltas[best]),
            "score": 0.0 if best is None else float(scores[best]),
            "shallowest_reflex": float(deltas[reflex].min()) if reflex.any() else None,
            "rows": None if best is None else batch.trace[best].copy(),
        }
        return None if best is None else targets[best]

    delay = [0.001] * REFUSE_AT  # s after k: one period, except decision 10's, after T
    delay[LATE_AT - 1] = LEAD + 0.001
    mpc = mf.Mpc(control, planner=plan, lead=LEAD, period=PERIOD,
                 horizon=task.HORIZON * task.DT, fallback="hold",
                 clock=mf.MpcClock.DETERMINISTIC, delay=delay, max_ticks=MAX_TICKS)
    ticks, events = [], []
    mpc.start(parent, initial)
    while True:
        ended = mpc.wait(0.05)
        ticks.append(mpc.ticks())
        events.append(mpc.events())
        if ended:
            break
    if not mpc.wait_planner(60.0):  # plan() writes decisions, which the report reads (#219)
        raise RuntimeError("the planner did not return within 60 s of the run's end")
    cat = lambda parts: {k: np.concatenate([p[k] for p in parts]) for k in parts[0]}  # noqa: E731
    ticks, events = cat(ticks), cat(events)
    return home, press, mpc, ticks, events, decisions


def measure(robot, workers):
    home, press, mpc, ticks, events, decisions = run(robot, workers)
    rows = ticks["row"]
    fz = rows[:, 12 + 9]  # load's force along +z
    past = np.flatnonzero(rows[:, 8] >= home[0, 3] + task.LENGTH)
    end_tick = int(past[0]) if len(past) else -1
    f = fz[:end_tick + 1] if end_tick >= 0 else fz
    err = np.abs(f - task.WANT)
    kinds = [mf.MpcEventKind(int(k)).name.lower() for k in events["kind"]]
    kind_of = dict(zip((int(d) for d in events["decision"]), kinds))
    replayed = bool(np.array_equal(ticks["tick"], np.arange(len(rows))))
    for t in np.flatnonzero(ticks["decision"] > 0):
        x = decisions.get(int(ticks["decision"][t]))
        i = int(ticks["index"][t])
        replayed &= (x is not None and x["rows"] is not None and i < len(x["rows"])
                     and np.array_equal(rows[t], x["rows"][i]))
    default = [x for x in decisions.values() if x["family"] == "default"]
    last = max(decisions)
    handoffs = ("invalid" not in kinds and "stale" not in kinds and kind_of.get(LATE_AT) == "late"
                and all(kind_of.get(n) == "switched" or (n == last and kind_of.get(n) == "cancelled")
                        for n, x in decisions.items() if x["selected"] >= 0 and n != LATE_AT))
    refusal = decisions.get(REFUSE_AT, {})
    final = mpc.final_result()
    report = {
        "robot": robot, "mujoco": mujoco.__version__, "press": press,
        "run": {"status": mpc.status.name.lower(),
                "robot_status": mf.RolloutStatus(int(final.status)).name.lower(),
                "ticks": len(rows), "end_tick": end_tick},
        "force": {"rms": float(np.sqrt(np.mean(err ** 2))), "max": float(err.max()),
                  "max_tick": int(np.argmax(err)), "max_settled": float(err[SETTLED:].max()),
                  "min_force": float(f.min())},
        "events": {k: kinds.count(k) for k in sorted(set(kinds))},
        "decisions": [dict({k: v for k, v in x.items() if k != "rows"},
                           event=kind_of.get(n, "none")) for n, x in sorted(decisions.items())],
    }
    report["checks"] = {
        "press": press["status"] == "running" and press["peak_reflex_use"] < 1.0,
        "ends": report["run"]["status"] == "exhausted"
        and report["run"]["robot_status"] == "complete" and end_tick >= 0,
        "contact": report["force"]["min_force"] >= task.WANT / 2,
        "force": report["force"]["rms"] <= 0.5 and report["force"]["max_settled"] <= 1.0,
        "reflex_prunes": min(x["status"].get("reflex", 0) for x in default) >= 1,
        "replayed": replayed,
        "handoffs": handoffs,
        "refusal": refusal.get("selected") == -1
        and refusal.get("status") == {"reflex": len(task.REFUSE_DELTAS)}
        and kind_of.get(REFUSE_AT) == "no_winner",
    }
    return report


def same_as_cpp(r, cpp):
    """The C++ consumer's run, from its --out report: equal wherever the two programs compute the
    same thing, and within 1e-12 where they sum in another order (the RMS and the scores)."""
    close = lambda a, b: abs(a - b) <= 1e-12  # noqa: E731
    ok = cpp["robot"] == r["robot"] and cpp["events"] == r["events"]
    ok &= all(cpp["run"][k] == r["run"][k] for k in ("status", "robot_status", "ticks", "end_tick"))
    ok &= all(cpp["press"][k] == r["press"][k] for k in ("periods", "first_force", "end_force"))
    ok &= all(cpp["force"][k] == r["force"][k] for k in ("max", "max_settled", "min_force"))
    ok &= close(cpp["force"]["rms"], r["force"]["rms"])
    ok &= len(cpp["decisions"]) == len(r["decisions"])
    for a, b in zip(cpp["decisions"], r["decisions"]):
        ok &= all(a[k] == b[k] for k in ("decision", "k", "T", "family", "event", "selected",
                                          "delta", "status", "forbidden", "shallowest_reflex"))
        ok &= close(a["score"], b["score"])
    return bool(ok)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--robot", choices=ROBOTS, default="panda")
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--out", help="write the run's record as JSON")
    ap.add_argument("--cpp", help="the C++ consumer's report for the same arm, to compare")
    args = ap.parse_args()
    r = measure(args.robot, args.workers)
    if args.cpp:
        with open(args.cpp) as f:
            r["checks"]["same_as_cpp"] = same_as_cpp(r, json.load(f))
    run, f = r["run"], r["force"]
    print(f"{args.robot}: run {run['status']} after {run['ticks']} ticks, the tool past "
          f"{task.LENGTH * 100:.0f} cm at tick {run['end_tick']}; force error RMS {f['rms']:.3f} "
          f"N, max {f['max']:.3f} N at tick {f['max_tick']} ({f['max_settled']:.3f} N after "
          f"{SETTLED} ticks); events: " + ", ".join(f"{k} {v}" for k, v in r["events"].items()))
    failed = [k for k, ok in r["checks"].items() if not ok]
    print("checks: " + ("all pass" if not failed else "FAIL " + ", ".join(failed)))
    if args.out:
        with open(args.out, "w") as out:
            json.dump(r, out, indent=1, sort_keys=True)
            out.write("\n")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
