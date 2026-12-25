"""Score once, re-weight without rerunning physics: the sphere MPC's first decision with the batch API
(docs/futures.md, docs/mpc.md). Simulation only.

    python examples/mpc_weights.py [report.json] [--traces traces.npz]

A Panda reaches toward a goal on the far side of a fixed sphere (mj_franka.SphereTask, the scene of
examples/mpc_sphere.py). This example rebuilds that demo's first decision from the public API:
  1. the approach to the start, on a standalone CartesianImpedance, and a checkpoint at its end;
  2. the 15 candidate arcs of SphereMpc.candidates, run from the checkpoint in one ImpedancePool
     batch with a selective trace (ee, contact, load) and the terminal record;
  3. every score term computed once, in NumPy, from the batch's arrays: the distance left to the
     goal, the mean and the peak contact force, the tool's path length and its tracking error;
  4. several weightings selected from those same terms. No candidate is simulated again.

The three responsibilities stay apart:
  robot termination        the collision reflex stops six candidates. It is always active, and
                           batch.status and batch.terminal.cause report it. No weight changes it.
  application termination  none here: nothing makes it wasteful to finish a candidate, so every
                           judgement is made afterwards.
  scoring                  ordinary NumPy after the rollout. A stop is rejected whatever its
                           score, and so is a stall (the rule of docs/mpc.md).

With the demo's weights the selected arc is a slide 9 cm wide of the sphere; with 100 times the
weight on contact force it is a clear path 20 cm wide, as in the README's figure.

Last, the same decision as SphereMpc itself records it (MpcConfig.record_traces) must agree: the
checkpoint, the targets and every candidate's trace bitwise, and the behaviors, rejections, scores
(within 1e-9) and winners for both contact weights. SphereMpc's rule is checked against #38's
reference (tests/mpc_reference.py) by tests/test_mpc.py; --traces writes this batch's default trace
so that tests/check_mpc_weights.py can apply that reference to these candidates directly.

Needs only the installed package. Writes the report when given a path, and exits 1 if a check
fails.
"""

import argparse
import json
import math
import sys

import mujoco
import numpy as np

import mj_franka as mjf

FAILURES = []
BEHAVIORS = ("stop", "slide", "touch", "clear")  # SphereMpc's behavior codes 0-3
APPROACH = 3500  # SphereMpc's approach: 1.5 s to the start, then 2 s holding it


def check(ok, what):
    print(f"  {'ok  ' if ok else 'FAIL'} {what}")
    if not ok:
        FAILURES.append(what)


def approach_targets(T0, start):
    """SphereMpc's approach: the reference eases from the home pose to the start (sin^2, 1.5 s)."""
    out = np.repeat(T0[None], APPROACH, axis=0)
    for k in range(1, APPROACH + 1):
        v = math.sin(math.pi / 2 * min(k, 1500) / 1500)
        f = v * v  # as SphereMpc computes it: v ** 2 can differ in the last bit
        out[k - 1, :3, 3] = T0[:3, 3] + f * (start - T0[:3, 3])
    return out


def behaviors(batch, task, reach):
    """docs/mpc.md's behavior per candidate, from its contact column and tool path: stop, slide (a
    merged contact episode of at least slide_periods in which the tool advanced slide_progress
    along the reach), touch (other contact) or clear (no contact)."""
    contact = batch.series("contact")[..., 0] == 1.0
    ee = batch.series("ee")
    out = []
    for i in range(len(batch)):
        if batch.status[i] != mjf.RolloutStatus.COMPLETE:
            out.append("stop")
            continue
        episode, first, last = None, None, None  # the longest, gaps of contact_gap merged
        for k in np.flatnonzero(contact[i, :batch.periods[i]]):
            if last is not None and k - last <= task.contact_gap:
                last = k
            else:
                first = last = k
            if episode is None or last - first > episode[1] - episode[0]:
                episode = (first, last)
        if episode is None:
            out.append("clear")
        elif (episode[1] - episode[0] + 1 >= task.slide_periods
              and (ee[i, episode[1]] - ee[i, episode[0]]) @ reach >= task.slide_progress):
            out.append("slide")
        else:
            out.append("touch")
    return out


def terms(batch, targets, goal):
    """Every score term, once per candidate, over each candidate's valid rows only (a stopped
    candidate has fewer). SI units."""
    valid = batch.valid
    ee = batch.series("ee")
    force = np.linalg.norm(batch.series("load")[..., 7:10], axis=-1)    # the reflex site's force
    step = np.linalg.norm(np.diff(ee, axis=1), axis=-1)                # sample to sample
    error = np.linalg.norm(ee - targets[..., :3, 3], axis=-1)          # tool minus its target
    rows = valid.sum(axis=1)
    return {
        "goal_m": np.linalg.norm(batch.terminal.ee[:, :3, 3] - goal, axis=1),
        "mean_force_n": np.where(valid, force, 0).sum(axis=1) / rows,
        "peak_force_n": np.where(valid, force, 0).max(axis=1),
        "path_m": np.where(valid[:, 1:], step, 0).sum(axis=1),
        "tracking_m": np.sqrt(np.where(valid, error**2, 0).sum(axis=1) / rows),
    }


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("report", nargs="?", help="write the report (JSON) here")
    ap.add_argument("--traces", help="also write the batch's default trace (.npz)")
    args = ap.parse_args(argv)

    config = mjf.MpcConfig()  # the demo's gains: 300 N/m, 10 N m/rad; the Panda's reflex
    task = config.task
    model = mjf.sphere_scene(task)
    panda = mjf.Panda(model, mjf.models.config("panda"))
    goal = np.array(task.goal())

    # 1. The approach on a standalone control, then the checkpoint every candidate starts from.
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    control = mjf.CartesianImpedance(panda, config.impedance)
    control.start(data)
    approach = approach_targets(control.pose(data), np.array(task.start()))
    for target in approach:
        control.step(data, target)
    parent = control.capture(data)

    # 2. One batch of the demo's 15 arcs, each tracing only the groups the scores read.
    reference = approach[-1, :3, 3]  # the last committed target: where the arcs begin
    targets = mjf.SphereMpc(panda, config).candidates(reference)   # 15 x 3500 x 4 x 4
    pool = mjf.make_pool(control, workers=8)
    batch = pool.rollout(parent, targets, trace=["ee", "contact", "load"])
    offsets = np.array(task.offsets)

    # 3. Score terms, once. Rejections: a robot stop, or a stall (docs/mpc.md).
    start = batch.start.ee[:3, 3]
    reach = (goal - start) / np.linalg.norm(goal - start)
    kinds = behaviors(batch, task, reach)
    t = terms(batch, targets, goal)
    stall = (t["goal_m"] > task.goal_tolerance) & (
        np.linalg.norm(start - goal) - t["goal_m"] < task.stall)
    rejected = np.where(~batch.branchable(), "stop", np.where(stall, "stall", ""))
    keep = rejected == ""
    print("decision 1: " + ", ".join(f"{kinds.count(b)} {b}" for b in BEHAVIORS if b in kinds))
    for i in range(len(batch)):
        cause = mjf.RolloutCause(int(batch.terminal.cause[i])).name
        print(f"  {offsets[i] * 100:+5.0f} cm  {kinds[i]:5s} {cause:6s} goal {t['goal_m'][i]:.3f} m"
              f"  force mean {t['mean_force_n'][i]:5.2f} peak {t['peak_force_n'][i]:5.1f} N"
              f"  path {t['path_m'][i]:.3f} m  tracking {t['tracking_m'][i] * 1000:5.1f} mm"
              + (f"  rejected: {rejected[i]}" if rejected[i] else ""))
    check(all(kinds[i] == "stop" for i in np.flatnonzero(batch.status == mjf.RolloutStatus.REFLEX)),
          "every reflex stop is a robot termination, cause REFLEX, rejected")

    # 4. Re-weight: each a sum of weight times term. Only NumPy runs here, not physics.
    weightings = {
        "demo (w_contact 0.05)": {"goal_m": 1 / 0.1, "mean_force_n": task.w_contact,
                                  "path_m": task.w_motion},
        "contact x100 (w_contact 5)": {"goal_m": 1 / 0.1, "mean_force_n": 100 * task.w_contact,
                                       "path_m": task.w_motion},
        "peak force": {"goal_m": 1 / 0.1, "peak_force_n": 0.05, "path_m": task.w_motion},
        "tracking": {"goal_m": 1 / 0.1, "tracking_m": 100.0, "path_m": task.w_motion},
    }
    selected = {}
    for name, w in weightings.items():
        score = sum(weight * t[term] for term, weight in w.items())
        best = batch.select(score, accept=keep)
        selected[name] = {"weights": w, "winner": best, "score": score}
        print(f"{name}: selects {offsets[best] * 100:+.0f} cm, a {kinds[best]}"
              if best is not None else f"{name}: every candidate rejected")
    demo, heavy = selected["demo (w_contact 0.05)"]["winner"], \
        selected["contact x100 (w_contact 5)"]["winner"]
    check(demo is not None and heavy is not None and kinds[demo] == "slide"
          and kinds[heavy] == "clear",
          "the demo's weights select a slide, and heavy contact weight a clear path")

    # The same decision as SphereMpc records it, for both contact weights.
    print("against SphereMpc's own record of this decision:")
    records = {}
    for name, w_contact in (("demo (w_contact 0.05)", task.w_contact),
                            ("contact x100 (w_contact 5)", 100 * task.w_contact)):
        c = mjf.MpcConfig()
        c.task.w_contact, c.record_traces, c.decision_log = w_contact, True, 4
        records[name] = first_decision(panda, c)
    r = records["demo (w_contact 0.05)"]
    check(np.array_equal(parent.world, r["branched"]), "the checkpoint is its branch state, bitwise")
    check(np.array_equal(reference, r["reference"]), "the arcs start at its reference, bitwise")
    check(bool(np.all(batch.periods == r["periods"])) and all(
        np.array_equal(batch.series(g)[i, :n], r["traces"][i, :n, cols])
        for g, cols in (("ee", slice(8, 11)), ("contact", slice(11, 12)), ("load", slice(12, 25)))
        for i, n in enumerate(batch.periods)), "every candidate's trace is its trace, bitwise")
    check([BEHAVIORS[b] for b in r["behavior"]] == kinds, "the same behaviors")
    check(list(rejected) == [["", "stop", "stall"][k] for k in r["rejected"]],
          "the same rejections")
    for name, rec in records.items():
        score, best = selected[name]["score"], selected[name]["winner"]
        close = float(np.max(np.abs(score - rec["score"])[keep], initial=0.0))
        won = "none" if best is None else f"{offsets[best] * 100:+.0f} cm"
        check(close <= 1e-9 and best is not None and best == int(rec["winner"]),
              f"{name}: the same winner ({won}), scores within 1e-9")

    report = {
        "mujoco": mujoco.__version__, "mj_franka": mjf.__version__,
        "offsets_m": offsets.tolist(),
        "candidates": [{"offset_m": float(offsets[i]),
                        "status": mjf.RolloutStatus(int(batch.status[i])).name.lower(),
                        "cause": mjf.RolloutCause(int(batch.terminal.cause[i])).name.lower(),
                        "periods": int(batch.periods[i]), "behavior": kinds[i],
                        "rejected": rejected[i] or None,
                        "terms": {k: float(v[i]) for k, v in t.items()}}
                       for i in range(len(batch))],
        "selected": {name: {"weights": s["weights"], "winner": s["winner"],
                            "offset_m": None if s["winner"] is None else float(offsets[s["winner"]])}
                     for name, s in selected.items()},
        "failures": FAILURES,
    }
    if args.report:
        with open(args.report, "w") as f:
            json.dump(report, f, indent=1, sort_keys=True)
            f.write("\n")
    if args.traces:  # the 25 default columns, as SphereMpc's judge and #38's reference read them
        full = pool.rollout(parent, targets, trace=True)
        np.savez(args.traces, trace=full.trace, status=full.status, periods=full.periods,
                 start=batch.start.ee[:3, 3], offsets=offsets,
                 w_contact=[task.w_contact, 100 * task.w_contact])
    print("FAIL" if FAILURES else "all checks passed")
    return 1 if FAILURES else 0


def first_decision(panda, config):
    """SphereMpc's first decision on the deterministic clock, with every candidate's trace."""
    mpc = mjf.SphereMpc(panda, config)
    mpc.start()
    decisions = []
    while not decisions:
        mpc.wait(0.01)
        decisions += mpc.decisions()
    mpc.stop()
    mpc.wait()
    return decisions[0]


if __name__ == "__main__":
    sys.exit(main())
