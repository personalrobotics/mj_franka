"""The sphere reach's candidate family and scoring rule in numpy: #38's examples/mpc_sphere.py
(commit 39ddc32), kept as the independent reference that the native SphereMpc is checked against
(tests/test_mpc.py, docs/mpc.md).

    import mpc_reference as ref
    targets = ref.candidates(T0, r0, task)          # n x horizon x 4 x 4
    verdict = ref.judge(trace, status, periods, start, task)

T0 is the tool pose at the home keyframe (every target keeps its orientation); task is a
mj_franka.SphereTask. Each candidate's behavior is read from its trace:
  stop    the control ended: the collision reflex, or another stop
  slide   a contact episode (arm contacts, gaps of at most contact_gap periods merged) of at least
          slide_periods, during which the tool advanced slide_progress along the reach
  touch   contact, but not a slide
  clear   no contact over the horizon
Score (lower is better), on the realized states:
  goal     the tool's distance to the goal at the horizon's end / 0.1 m
  contact  w_contact * mean |estimated external force| over the horizon / 1 N
  motion   w_motion * the tool's path length over the horizon / 1 m
Rejected, whatever the score: a stop, and a stall (the tool ends less than stall closer to the goal
while it is still outside the goal tolerance).
"""

import numpy as np

import mj_franka

DT = 0.001
BEHAVIORS = ("stop", "slide", "touch", "clear")  # SphereMpc's behavior codes 0-3
LOAD, EE, CONTACT = slice(12, 25), slice(8, 11), 11  # trace columns


def candidates(T0, r0, task):
    """Each offset's arc from reference r0 to the goal, at task.speed, then held."""
    goal, offsets = np.array(task.goal()), np.array(task.offsets)
    chord = goal - r0
    u = chord / max(np.linalg.norm(chord), 1e-12)
    normal = np.array([-u[1], u[0], 0.0]) / max(np.hypot(u[0], u[1]), 1e-12)
    x = np.linspace(0.0, 1.0, 201)
    H = task.horizon
    out = np.repeat(T0[None, None], len(offsets), 0).repeat(H, 1).copy()
    for i, b in enumerate(offsets):
        path = r0 + x[:, None] * chord + (b * np.sin(np.pi * x))[:, None] * normal
        length = np.linalg.norm(np.diff(path, axis=0), axis=1).sum()
        s = np.minimum(np.arange(1, H + 1) * DT * task.speed / max(length, 1e-12), 1.0)
        out[i, :, :3, 3] = r0 + s[:, None] * chord + (b * np.sin(np.pi * s))[:, None] * normal
    return out


def judge(trace, status, periods, start, task):
    """Behavior, score terms and rejection of one candidate from its trace."""
    goal = np.array(task.goal())
    t = trace[:periods]
    p = t[:, EE]
    c = t[:, CONTACT] == 1.0
    reach = goal - start
    reach /= np.linalg.norm(reach)
    out = {"status": mj_franka.MotionStatus(status).name.lower(), "periods": int(periods)}
    episode, first, last = None, None, None  # the longest merged contact episode
    for k in np.flatnonzero(c):
        if last is not None and k - last <= task.contact_gap:
            last = k
        else:
            first = last = k
        if episode is None or last - first > episode[1] - episode[0]:
            episode = (int(first), int(last))
    if episode:
        out["contact"] = {"first": episode[0], "last": episode[1],
                          "periods": episode[1] - episode[0] + 1,
                          "progress_m": float((p[episode[1]] - p[episode[0]]) @ reach),
                          "point": p[episode[0]].tolist()}
    if status != int(mj_franka.MotionStatus.RUNNING):
        out["behavior"] = "stop"
    elif episode is None:
        out["behavior"] = "clear"
    elif (out["contact"]["periods"] >= task.slide_periods and
          out["contact"]["progress_m"] >= task.slide_progress):
        out["behavior"] = "slide"
    else:
        out["behavior"] = "touch"
    force = np.linalg.norm(t[:, LOAD][:, 7:10], axis=1)
    end = np.linalg.norm(p[-1] - goal)
    terms = {"goal": end / 0.1, "contact": task.w_contact * force.mean(),
             "motion": task.w_motion * np.linalg.norm(np.diff(p, axis=0), axis=1).sum()}
    out["terms"] = {k: float(v) for k, v in terms.items()}
    out["score"] = float(sum(terms.values()))
    gained = np.linalg.norm(start - goal) - end
    out["rejected"] = ("stop" if out["behavior"] == "stop" else
                       "stall" if end > task.goal_tolerance and gained < task.stall else None)
    return out


def winner(verdicts):
    """The lowest score among the candidates not rejected (None if every one is)."""
    ok = [i for i, v in enumerate(verdicts) if v["rejected"] is None]
    return min(ok, key=lambda i: verdicts[i]["score"]) if ok else None
