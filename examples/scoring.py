"""Scoring functions for a RolloutBatch: plain NumPy over the arrays a batch returns
(docs/futures.md, "How do I write my own scoring function?"). Copy this file and edit it.

    python examples/scoring.py [report.json]      # runs every function on one batch

mj_franka has no scoring API. It simulates, stops a candidate only for the robot's own reasons
(status and cause) or for a compiled callback you pass (terminate=), and returns arrays. A score
is ordinary code you write afterwards, here as small functions of the batch:

    ee_goal_distance(batch, goal)          m   the terminal end effector to a 3-vector goal
    body_goal_distance(batch, body, goal)  m   a requested body's terminal position to its goal
    body_displacement(batch, body)         m   a requested body, from batch.start to the terminal
    ee_path_length(batch)                  m   parent to first sample, then sample to sample
    peak_contact_force(batch)              N   the largest force at the reflex site
    tracking_error(batch, reference)       m   RMS of the end effector minus a reference path
    contact_fraction(batch)                1   the share of valid periods with arm contact
    weighted(*terms, weights)                  the sum of weight times term, per candidate

Each takes the batch and returns one value per candidate (an n array). The rules they follow:
  masking      a trace has a row per period, and a candidate that stopped early has fewer valid
               rows: batch.valid (n x T) marks them, and the rows after are NaN. Reduce over the
               valid rows only, with np.where(batch.valid, x, 0), never with np.nansum or the NaN
               padding as a value.
  lengths      a stopped candidate's sums cover fewer periods. Each function says whether its
               result is comparable across lengths: a path length is not, a peak force is.
  units        each returns SI units. weighted() takes the weights explicitly, so normalizing is
               visible: a goal distance over a workspace size of 0.5 m is weights=[1 / 0.5, ...].
  what to ask  trace=[...] lists the groups a function reads (ee, contact, load, ...), and
               bodies=[...] the scene bodies. Ask for only those: each costs time and memory.

Writing your own, from scratch: contact_fraction (below) answers "how long was each candidate in
contact with something?".
  1. Find the data. The trace group "contact" has one column, 1 when any contact involves an arm
     body after the period: batch.series("contact")[..., 0] is n x T. The rollout must ask for it
     with trace=[..., "contact", ...].
  2. Mask it. Rows past a candidate's end are NaN, so count only valid rows:
     in_contact = np.where(batch.valid, contact == 1.0, False).
  3. Reduce per candidate: in_contact.sum(axis=1) periods in contact.
  4. Decide comparability. A count of periods grows with the candidate's length; dividing by its
     valid rows, batch.valid.sum(axis=1), gives a fraction that compares a stopped candidate with
     a complete one. A candidate with no valid row (zero periods) gets 0, not a division by zero.
  5. State the unit in the docstring (here: a fraction, 0 to 1), and add it to weighted(...).

When the batch was run without children=False, select a candidate with
batch.select(score, accept=batch.branchable()) and continue from batch.children[best].

Run as a program, it rolls out 25 reaches past a sphere (the README's scene), applies every
function, checks the properties the functions promise, and writes the report. Needs only the
installed package; exits 1 if a check fails.
"""

import json
import sys

import mujoco
import numpy as np

import mj_franka as mjf


def ee_goal_distance(batch, goal):
    """m: the end effector's terminal position to a 3-vector goal. Needs the terminal record
    (terminal=True, the default). Comparable across lengths: it describes where each ended."""
    return np.linalg.norm(batch.terminal.ee[:, :3, 3] - np.asarray(goal), axis=1)


def body_goal_distance(batch, body, goal):
    """m: a requested body's terminal position to its goal. body is its index in the rollout's
    bodies=[...] list. Comparable across lengths."""
    return np.linalg.norm(batch.terminal.bodies.pos[:, body] - np.asarray(goal), axis=1)


def body_displacement(batch, body):
    """m: how far a requested body moved, from the parent (batch.start) to the terminal state.
    Comparable across lengths."""
    return np.linalg.norm(batch.terminal.bodies.pos[:, body] - batch.start.bodies.pos[body], axis=1)


def ee_path_length(batch):
    """m: the end effector's path, from the parent to the first sample, then sample to sample
    over valid rows. Needs trace=["ee", ...]. Not comparable across lengths: a candidate stopped
    early has a shorter path."""
    ee = batch.series("ee")                                     # n x T x 3, NaN past the end
    first = np.linalg.norm(ee[:, 0] - batch.start.ee[:3, 3], axis=1)
    steps = np.linalg.norm(np.diff(ee, axis=1), axis=-1)       # n x (T - 1)
    path = np.where(batch.valid[:, 0], first, 0) + np.where(batch.valid[:, 1:], steps, 0).sum(axis=1)
    return path


def peak_contact_force(batch):
    """N: the largest norm of the force at the reflex site over valid rows (the load group's
    columns 7-9, what the environment applies to the arm). Needs trace=["load", ...]. Comparable
    across lengths: a peak is a peak."""
    force = np.linalg.norm(batch.series("load")[..., 7:10], axis=-1)
    return np.where(batch.valid, force, 0).max(axis=1, initial=0)


def tracking_error(batch, reference):
    """m: the RMS distance of the end effector from a reference path over valid rows. reference
    is T x 3 or n x T x 3 positions in the base frame, one per period (for example the targets'
    positions, targets[..., :3, 3]). Needs trace=["ee", ...]. Comparable across lengths as a
    mean, though a stopped candidate is judged only on its first periods."""
    error = np.linalg.norm(batch.series("ee") - np.asarray(reference), axis=-1) ** 2
    rows = batch.valid.sum(axis=1)
    return np.sqrt(np.where(batch.valid, error, 0).sum(axis=1) / np.maximum(rows, 1))


def contact_fraction(batch):
    """A fraction, 0 to 1: the share of each candidate's valid periods with arm contact. Needs
    trace=["contact", ...]. Comparable across lengths. Written step by step in the module's
    docstring."""
    in_contact = np.where(batch.valid, batch.series("contact")[..., 0] == 1.0, False)
    rows = batch.valid.sum(axis=1)
    return np.where(rows > 0, in_contact.sum(axis=1) / np.maximum(rows, 1), 0.0)


def weighted(*terms, weights):
    """The sum of weight times term, per candidate. Each term is an n array; weights has one
    number per term."""
    if len(terms) != len(weights):
        raise ValueError(f"{len(terms)} terms but {len(weights)} weights")
    return sum(w * np.asarray(t, dtype=float) for t, w in zip(terms, weights))


# ---- the demonstration: the README's sphere scene -------------------------------------------

FAILURES = []


def check(ok, what):
    print(f"  {'ok  ' if ok else 'FAIL'} {what}")
    if not ok:
        FAILURES.append(what)


def demo_batch():
    """25 arcs from the home pose past a sphere to a goal, as the README rolls them out, with the
    groups and the body every function above reads."""
    task = mjf.SphereTask()
    task.center, task.half = [0.55, 0.2, 0.45], 0.15
    model = mjf.sphere_scene(task)
    panda = mjf.Panda(model, mjf.models.config("panda"))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    controller = mjf.CartesianImpedance(panda)
    controller.start(data)
    pool = mjf.make_pool(controller, workers=8)
    parent = controller.capture(data)
    goal = np.array(task.goal())
    offsets = np.linspace(-0.3, 0.3, 25)
    pose = controller.pose(data)
    start, up, periods = pose[:3, 3], np.array([0.0, 0.0, 1.0]), 3500
    targets = np.tile(pose, (len(offsets), periods, 1, 1))
    for i, b in enumerate(offsets):  # each arc at 10 cm/s: a wider one is still on its way
        arc = lambda s: start + s * (goal - start) + np.sin(np.pi * s) * b * up  # noqa: E731
        length = np.linalg.norm(np.diff(arc(np.linspace(0, 1, 201)[:, None]), axis=0), axis=1).sum()
        targets[i, :, :3, 3] = arc(np.minimum(np.arange(1, periods + 1) * 1e-4 / length, 1)[:, None])
    batch = pool.rollout(parent, targets, trace=["ee", "contact", "load"], bodies=["hand"])
    return batch, targets, goal, offsets


def main():
    batch, targets, goal, offsets = demo_batch()
    terms = {
        "ee_goal_distance_m": ee_goal_distance(batch, goal),
        "hand_goal_distance_m": body_goal_distance(batch, 0, goal),
        "hand_displacement_m": body_displacement(batch, 0),
        "ee_path_length_m": ee_path_length(batch),
        "peak_contact_force_n": peak_contact_force(batch),
        "tracking_error_m": tracking_error(batch, targets[..., :3, 3]),
        "contact_fraction": contact_fraction(batch),
    }
    cost = weighted(terms["ee_goal_distance_m"], terms["peak_contact_force_n"],
                    weights=[1.0, 0.002])
    best = batch.select(cost, accept=batch.branchable())
    stopped = ~batch.branchable()
    print(f"{len(batch)} candidates, {int(stopped.sum())} stopped by the robot "
          f"({', '.join(sorted({mjf.RolloutCause(int(c)).name for c in batch.terminal.cause[stopped]}))})")
    for name, value in terms.items():
        print(f"  {name:22s} min {value.min():8.4f}  max {value.max():8.4f}")
    print(f"distance + 0.002 m/N x peak force selects the arc at {offsets[best]:+.3f} m")

    check(all(bool(np.all(np.isfinite(v))) for v in terms.values()),
          "every function is finite for every candidate: no NaN padding used as a value")
    check(bool(np.all(terms["ee_path_length_m"] >= np.linalg.norm(
        batch.terminal.ee[:, :3, 3] - batch.start.ee[:3, 3], axis=1) - 1e-12)),
        "each path is at least the straight line from the parent to the end")
    check(bool(np.all(terms["peak_contact_force_n"][stopped] > 0)),
          "every candidate the reflex stopped saw a contact force")
    check(bool(np.all((terms["contact_fraction"] >= 0) & (terms["contact_fraction"] <= 1))),
          "contact_fraction is a fraction")
    check(best is not None and batch.branchable()[best], "the selected candidate can be continued")

    report = {"mujoco": mujoco.__version__, "mj_franka": mjf.__version__,
              "status": [mjf.RolloutStatus(int(s)).name.lower() for s in batch.status],
              "terms": {k: v.tolist() for k, v in terms.items()},
              "selected": best, "failures": FAILURES}
    if len(sys.argv) > 1:
        with open(sys.argv[1], "w") as f:
            json.dump(report, f, indent=1, sort_keys=True)
            f.write("\n")
    print("FAIL" if FAILURES else "all checks passed")
    return 1 if FAILURES else 0


if __name__ == "__main__":
    sys.exit(main())
