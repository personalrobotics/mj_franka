"""Score a learned policy's proposals in one batch (docs/futures.md, #101).

    python examples/policy_batch.py [report.json]

A policy proposes many short actions from the robot's current state. A batch simulates all of
them from one checkpoint, a value function scores what happened, and only the chosen action is
simulated again, to obtain the checkpoint to continue from. Here the "policy" is a seeded Gaussian
over joint displacements and the value function a few lines of NumPy, so the example needs no
learning framework; replace both with your own.

Three things can decide a proposal's fate, and each has its place:
  robot termination        mj_franka's reflexes, limits and faults. Always active, in C++; reported
                           in batch.status and batch.terminal.cause. Here, proposals that press the
                           hand into the table meet the collision reflex, and the largest
                           exceed a monitored limit.
  application termination  optional: a compiled callback, terminate=, with your own reason code
                           (JUDGE or JUDGE_STEP, and terminal.app_reason). Not used here: every
                           proposal is only 20 ticks long, so stopping one early would save little.
  scoring                  the value function: ordinary vectorized NumPy over the arrays the batch
                           returns, after the rollout.
Stop a candidate early only when continuing is wasteful or meaningless; otherwise let it run and
score it afterwards, as here.

The batch:
  4096 proposals of 20 ticks (0.2 s) of timed joint targets, on Pool, from home, with a table 1 cm
  below the fingertips;
  children=False: no child checkpoint is copied, which large scoring-only batches do not need;
  the terminal record (on by default) and a trace of the end effector alone (trace=["ee"]).
The value function rewards the end effector's progress toward a goal 6 cm to the side and 3 cm
up, and penalizes its path length, its final joint speed and contact. Robot stops are ineligible
(rank's default accepts complete and finished). The best five are ranked; the best one is run
again alone, with its id and children=True. Its terminal record equals the first batch's,
bitwise, and its child is the state to continue from: a second, smaller batch branches from it.

Writes the report (status counts, the ranked ids and values, digests) when given a path, and exits
1 if a check fails.
"""

import hashlib
import json
import sys

import mujoco
import numpy as np

import mj_franka

FAILURES = []
RS = mj_franka.RolloutStatus
N, TICKS, SEED = 4096, 20, 101


def check(ok, what):
    print(f"  {'ok  ' if ok else 'FAIL'} {what}")
    if not ok:
        FAILURES.append(what)


def scene():
    """The Panda with a table whose top is 1 cm below the end effector at home."""
    bare = mujoco.MjModel.from_xml_path(str(mj_franka.models.path("panda")))
    d = home(bare)
    x, y, z = mj_franka.Controller(mj_franka.Panda(bare, mj_franka.models.config("panda"))) \
        .pose(d)[:3, 3]
    top = z - 0.01
    spec = mujoco.MjSpec.from_file(str(mj_franka.models.path("panda")))
    spec.worldbody.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                            size=[0.3, 0.3, top / 2], pos=[x, y, top / 2])
    return spec.compile()


def home(model):
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    return data


def policy(rng, q, n):
    """n proposals: joint displacements (rad), each eased in over the 20 ticks (a cosine ramp, so
    the reference starts and ends at rest)."""
    delta = rng.normal(0.0, 0.03, size=(n, 7))
    ramp = (0.5 - 0.5 * np.cos(np.pi * np.arange(1, TICKS + 1) / TICKS))[None, :, None]
    return q[None, None] + ramp * delta[:, None, :]


def value(batch, goal):
    """An illustrative value function, higher is better: per candidate, from the terminal record
    and the ee trace's valid rows. It never reads the NaN rows past a stopped candidate's end."""
    start = batch.start.ee[:3, 3]
    end = batch.terminal.ee[:, :3, 3]
    progress = np.linalg.norm(goal - start) - np.linalg.norm(goal - end, axis=1)        # m
    ee = batch.series("ee")                                                              # n x T x 3
    steps = np.linalg.norm(np.diff(ee, axis=1, prepend=np.broadcast_to(start, (len(ee), 1, 3))), axis=-1)       # n x T
    path = np.where(batch.valid, steps, 0.0).sum(axis=1)                                 # m
    speed = np.linalg.norm(batch.terminal.dq, axis=1)                                    # rad/s
    return progress - 0.2 * path - 0.002 * speed - 0.01 * batch.terminal.contact


def digest(*arrays):
    return hashlib.sha256(b"".join(np.ascontiguousarray(a).tobytes() for a in arrays)).hexdigest()[:16]


def main():
    model = scene()
    panda = mj_franka.Panda(model, mj_franka.models.config("panda"))
    data = home(model)
    q = data.qpos[:7].copy()
    control = mj_franka.Controller(panda)
    control.reset(q)
    parent = mj_franka.Checkpoint.capture(panda, data, control)
    goal = control.pose(data)[:3, 3] + [0.0, 0.06, 0.03]
    pool = mj_franka.make_pool(control, workers=8)
    report = {"mujoco": mujoco.__version__, "mj_franka": mj_franka.__version__,
              "proposals": N, "ticks": TICKS, "seed": SEED}

    print(f"{N} proposals of {TICKS} ticks, children=False:")
    rng = np.random.default_rng(SEED)
    actions = policy(rng, q, N)
    ids = np.arange(1000, 1000 + N, dtype=np.int64)   # the policy's own sample ids
    batch = pool.rollout(parent, actions, ids=ids, trace=["ee"], children=False)
    counts = {RS(s).name.lower(): int(np.sum(batch.status == s)) for s in np.unique(batch.status)}
    print(f"  statuses {counts}")
    check(batch.children is None, "no child checkpoints were copied")
    check(counts.get("reflex", 0) > 0, "some proposals press into the table and meet the reflex")

    v = value(batch, goal)
    check(bool(np.all(np.isfinite(v))), "the value function is finite for every proposal, "
          "stopped ones included (it masks with batch.valid)")
    top = batch.rank(v, maximize=True)[:5]            # complete or finished only, by default
    check(len(top) == 5 and all(batch.status[i] == RS.COMPLETE for i in top),
          "the best five are proposals that ran to their end")
    for k, i in enumerate(top):
        print(f"  {k + 1}. id {int(batch.ids[i])}  value {v[i]:+.4f}  "
              f"ee {np.round(batch.terminal.ee[i, :3, 3] - batch.start.ee[:3, 3], 4).tolist()}")
    if len(top) == 0:  # every proposal stopped: nothing to choose, so nothing to index
        print("no proposal ran to its end: keep the parent and replan\nFAIL")
        return 1
    best = int(top[0])
    check(batch.select(v, maximize=True) == best, "select is rank's first")

    # Only the chosen action again, with its id and a child to continue from.
    again = pool.rollout(parent, actions[best:best + 1], ids=ids[best:best + 1])
    t, t1 = batch.terminal, again.terminal
    same = all(np.array_equal(getattr(t, f)[best], getattr(t1, f)[0])
               for f in ("time", "q", "dq", "ee", "load", "contact"))
    check(bool(same and again.status[0] == batch.status[best]),
          "rerun alone, the chosen proposal's terminal record equals the batch's, bitwise")
    child = again.children[0]
    check(bool(again.branchable()[0]), "its child may be branched from")

    # The next decision: the same policy from the child, around the chosen action's last target
    # (the controller's reference there, which a timed target continues from).
    nxt = pool.rollout(child, policy(rng, actions[best, -1], 256), trace=["ee"], children=False)
    v2 = value(nxt, goal)
    best2 = nxt.select(v2, maximize=True)
    check(best2 is not None, "the next decision branches from the child")
    if best2 is None:
        print("no proposal from the child ran to its end: replan\nFAIL")
        return 1
    c2 = {RS(s).name.lower(): int(np.sum(nxt.status == s)) for s in np.unique(nxt.status)}
    print(f"  next decision from the child: 256 proposals, statuses {c2}, best id "
          f"{int(nxt.ids[best2])}, value {v2[best2]:+.4f}")

    report.update(statuses=counts, top_ids=[int(batch.ids[i]) for i in top],
                  top_values=[float(v[i]) for i in top],
                  terminal_digest=digest(t.time, t.q, t.dq, t.ee, t.load, t.contact),
                  chosen_child=hashlib.sha256(child.world.tobytes()
                                              + child.controller.tobytes()).hexdigest()[:16],
                  next={"statuses": c2, "best_id": int(nxt.ids[best2]), "best_value": float(v2[best2])},
                  failures=FAILURES)
    if len(sys.argv) > 1:
        with open(sys.argv[1], "w") as f:
            json.dump(report, f, indent=1, sort_keys=True)
            f.write("\n")
    print("FAIL" if FAILURES else "all checks passed")
    return 1 if FAILURES else 0


if __name__ == "__main__":
    raise SystemExit(main())
