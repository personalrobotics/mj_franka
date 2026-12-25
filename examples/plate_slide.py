"""Hold a contact force while sliding along a sprung plate (docs/plate.md, issue #104).
Simulation only; needs only the installed package.

    python examples/plate_slide.py                 # the Panda: one line per phase, then the checks
    python examples/plate_slide.py --robot fr3     # the same task on the FR3
    python examples/plate_slide.py --out run.json  # also every decision, as JSON

A tool, a 1 cm sphere below the hand, presses on a plate and slides 15 cm along it, holding a
10 N vertical contact force. The plate is tilted 5 degrees, so its surface rises along the slide,
and it is sprung along the slide. The planner knows neither: it reads the force from each
candidate's simulated future.

The arm runs the configured profile with its collision reflex enabled (20 N on every channel).
It first reaches contact with #29's approach-and-press protocol (docs/impedance.md): an approach
to 5 mm above the plate, a 3 s settle, then a press at 2 mm/s, so that first contact is not an
impact. Then a receding-horizon loop, every 50 ms:
  - capture the running control at the state the arm is in, in contact;
  - branch 31 candidates there in one batch: the slide continues, and each candidate moves the
    target's height by its own amount, from 6 cm up to 9 cm down, over 0.2 s of a 0.5 s horizon;
  - the reflex stops a candidate that presses too hard, and a compiled callback stops one that
    touches the plate with anything but the tool;
  - score each candidate by its RMS force error and select the lowest among the complete ones;
  - execute the winner's first 50 periods on the arm, and plan again from where it is.
If no candidate is eligible, the arm continues the plan it is executing. Decision 20 exercises
that once, with a family of candidates that all press too hard.

The run ends when the tool passes the end of the slide. Exits 1 unless every check in
docs/plate.md passes.
"""

import argparse
import json
import sys

import mujoco
import numpy as np

import mj_franka as mf
from mj_franka.examples import plate as task  # the scene, press, candidates and objective

ROBOTS = ("panda", "fr3")

# The planner.
EXECUTE = 50          # periods of each plan executed before the next decision
REFUSE_AT = 20        # this decision's family only presses too hard (task.REFUSE_DELTAS)
MAX_DECISIONS = 100   # 5 s; the slide takes about 3.3 s
SETTLED = 500         # periods: the force window starts this long after the slide does


def plan_and_execute(control, data, pool, forbidden, r0, x_end, plate):
    """The receding-horizon loop. Returns each decision's record and the executed rows."""
    decisions, executed = [], []
    plan = plan_rows = None  # the plan executing: its targets and its rollout's traced rows
    offset, j = 0, 0
    for n in range(MAX_DECISIONS):
        parent, plate_x = control.capture(data), float(data.qpos[plate])
        deltas = task.REFUSE_DELTAS if n == REFUSE_AT else task.DELTAS
        targets = task.candidates(r0, j, deltas)
        batch = pool.rollout(parent, targets, trace=["q", "load"], terminate=forbidden,
                             children=False)
        scores = task.force_error(batch)
        best = batch.select(scores)  # complete candidates only: reflex and judge stops lose
        if best is not None:
            plan, offset = targets[best], 0
            plan_rows = {"q": batch.series("q")[best], "load": batch.series("load")[best]}
        elif plan is not None:  # none eligible: the plan executing continues
            offset += EXECUTE
        else:
            raise RuntimeError("no eligible candidate at the first decision")
        rows = control.run(data, plan[offset:offset + EXECUTE])
        k = len(rows["load"])
        status = [mf.RolloutStatus(int(s)).name.lower() for s in batch.status]
        reflex = batch.status == int(mf.RolloutStatus.REFLEX)
        decisions.append({
            "decision": n, "period": j, "family": "refusal" if n == REFUSE_AT else "default",
            "plate_x": plate_x,
            "status": {s: status.count(s) for s in sorted(set(status))},
            "forbidden": int(np.sum(batch.reason == 2)),
            "selected": None if best is None else int(best),
            "delta": None if best is None else float(deltas[best]),
            "score": None if best is None else float(scores[best]),
            "shallowest_reflex": float(deltas[reflex].min()) if reflex.any() else None,
            "plan_offset": offset,
            # the executed periods equal the plan's rollout, bitwise
            "replayed": all(np.array_equal(rows[g], plan_rows[g][offset:offset + k])
                            for g in ("q", "load")),
        })
        executed.append(rows)
        r0 = plan[offset + k - 1]
        j += k
        if control.status != mf.MotionStatus.RUNNING or control.pose(data)[0, 3] >= x_end:
            break
    return decisions, executed


def baseline(control, data, start, r0, periods):
    """The same slide at the pressed depth, open loop: what the plan corrects."""
    control.restore(data, start)
    targets = np.tile(r0, (periods, 1, 1))
    targets[:, 0, 3] = r0[0, 3] + task.slide_x(np.arange(1, periods + 1))
    return control.run(data, targets)["load"][:, 9], control.status


def force_measures(fz):
    err = np.abs(fz - task.WANT)
    return {"rms": float(np.sqrt(np.mean(err ** 2))), "max": float(err.max()),
            "rms_settled": float(np.sqrt(np.mean(err[SETTLED:] ** 2))),
            "max_settled": float(err[SETTLED:].max()), "min_force": float(fz.min())}


def run(robot, workers):
    home, model, data, control = task.setup(robot)
    pool = mf.make_pool(control, workers=workers)
    forbidden = mf.stop_on_contact(model, task.FORBIDDEN, "plate", reason=2)
    x_end = home[0, 3] + task.LENGTH

    pressed, approach = task.press(control, data)
    start, r0 = control.capture(data), pressed["target"][-1]
    plate = model.jnt_qposadr[model.joint("plate_x").id]
    decisions, executed = plan_and_execute(control, data, pool, forbidden, r0, x_end, plate)
    end_status, end_x = control.status, control.pose(data)[0, 3]
    load = np.concatenate([e["load"] for e in executed])
    use = np.concatenate([pressed["reflex_use"]] + [e["reflex_use"] for e in executed])
    open_loop, open_status = baseline(control, data, start, r0, len(load))

    refused = [d["decision"] for d in decisions if d["selected"] is None]
    default = [d for d in decisions if d["family"] == "default"]
    slide = force_measures(load[:, 9])
    report = {
        "robot": robot, "mujoco": mujoco.__version__, "press": approach,
        "slide": {"decisions": len(decisions), "periods": len(load),
                  "status": end_status.name.lower(), "end_x": float(end_x - home[0, 3]),
                  "peak_reflex_use": float(use.max()), "force": slide,
                  "refused": refused,
                  "reflex_candidates": [min(d["status"].get("reflex", 0) for d in default),
                                        max(d["status"].get("reflex", 0) for d in default)],
                  "forbidden_candidates": sum(d["forbidden"] for d in decisions),
                  "plate_x": [min(d["plate_x"] for d in decisions),
                              max(d["plate_x"] for d in decisions)]},
        "baseline": {"status": open_status.name.lower(), "force": force_measures(open_loop)},
        "decisions": decisions,
    }
    report["checks"] = checks(report)
    return report


def checks(r):
    """docs/plate.md's success, refusal and force checks, declared before results were recorded."""
    s, d = r["slide"], r["decisions"]
    refusal = d[REFUSE_AT] if len(d) > REFUSE_AT else None
    return {
        "press": r["press"]["status"] == "running" and r["press"]["peak_reflex_use"] < 1.0,
        "ends": s["status"] == "running" and s["end_x"] >= task.LENGTH,
        "contact": s["force"]["min_force"] >= task.WANT / 2,
        "force": s["force"]["rms"] <= 0.5 and s["force"]["max_settled"] <= 1.0,
        "reflex_on": s["peak_reflex_use"] < 1.0,
        "reflex_prunes": s["reflex_candidates"][0] >= 1,
        "replayed": all(x["replayed"] for x in d),
        "refusal": refusal is not None and refusal["selected"] is None
        and refusal["status"] == {"reflex": len(task.REFUSE_DELTAS)}
        and refusal["plan_offset"] == EXECUTE,
        "refused_once": s["refused"] == [REFUSE_AT],
        "beats_open_loop": s["force"]["rms"] < r["baseline"]["force"]["rms"],
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--robot", choices=ROBOTS, default="panda")
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--out", help="write the run's record as JSON")
    args = ap.parse_args()
    r = run(args.robot, args.workers)
    p, s, b = r["press"], r["slide"], r["baseline"]
    print(f"{args.robot} press: first contact at {p['first_contact_s']:.3f} s, "
          f"{p['first_force']:.3f} N; ends at {p['end_force']:.3f} N after {p['periods']} "
          f"periods; peak reflex use {p['peak_reflex_use']:.3f}")
    print(f"slide: {s['decisions']} decisions, {s['periods']} periods, {s['status']}, "
          f"{s['end_x'] * 100:.2f} cm; refused {s['refused']}; reflex stops "
          f"{s['reflex_candidates'][0]}-{s['reflex_candidates'][1]} of {len(task.DELTAS)} "
          f"candidates a decision; forbidden-contact stops {s['forbidden_candidates']}; the plate's "
          f"spring at {s['plate_x'][0] * 1000:.3f} to {s['plate_x'][1] * 1000:.3f} mm")
    for name, f in (("plan", s["force"]), ("open loop", b["force"])):
        print(f"force, {name}: RMS error {f['rms']:.3f} N, max {f['max']:.3f} N; after "
              f"{SETTLED} periods {f['rms_settled']:.3f} N, max {f['max_settled']:.3f} N; "
              f"least force {f['min_force']:.3f} N")
    failed = [k for k, ok in r["checks"].items() if not ok]
    print("checks: " + ("all pass" if not failed else "FAIL " + ", ".join(failed)))
    if args.out:
        with open(args.out, "w") as f:
            json.dump(r, f, indent=1, sort_keys=True)
            f.write("\n")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
