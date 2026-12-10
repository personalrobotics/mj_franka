"""Model-predictive control around a sphere with the native Cartesian impedance controller
(docs/mpc.md, issue #38). Simulation only.

    python examples/mpc_sphere.py                      # prints one line per decision
    python examples/mpc_sphere.py --stiffness 400      # the same scene with stiffer gains
    python examples/mpc_sphere.py --out run.json       # also writes the log (and run.npz: traces)

A Panda reaches toward a goal on the far side of a fixed sphere. At each decision, one
ImpedancePool batch branches CANDIDATES tool-reference arcs from the same checkpoint (the whole
simulator and controller state): from the current reference toward the goal, bulging sideways by
OFFSETS. Every candidate runs the same controller (mj_franka.CartesianImpedance, libfranka 0.9.2's
example law, one gain setting) for HORIZON periods of 1 ms and is scored on its realized states.
The arm executes the winner's first PREFIX periods, standalone, from the same checkpoint, and every
executed period must equal the scored trace bitwise. Then it decides again, until the tool is
within GOAL_TOLERANCE of the goal. Exits 1 unless it reaches the goal, every replay is bitwise, at
least one executed prefix is in contact, and some decision shows a collision-reflex stop, a slide
and a clear among its candidates.

Each candidate's behavior is read from its trace:
  stop    the control ended: the collision reflex, or another stop (its reason is logged)
  slide   a contact episode (arm contacts, gaps under CONTACT_GAP periods merged) of at least
          SLIDE_PERIODS, during which the tool advanced SLIDE_PROGRESS along the reach
  touch   contact, but not a slide
  clear   no contact over the horizon
Score (lower is better), on the realized states:
  goal     the tool's distance to the goal at the horizon's end / 0.1 m
  contact  W_CONTACT * mean |estimated external force| over the horizon / 1 N
  motion   W_MOTION * the tool's path length over the horizon / 1 m
Rejected, whatever the score: a stop, and a stall (the tool ends less than STALL closer to the goal
while it is still outside the goal tolerance).
"""

import argparse
import json
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

import mj_franka

DT = 0.001
CENTER = np.array([0.55, 0.0, 0.40])  # the sphere, between the start and the goal (m)
RADIUS = 0.09
SPHERE_SOLREF = (0.05, 1.0)  # a soft sphere: contact time constant 50 ms (see docs/mpc.md)
SPHERE_FRICTION = 0.1
HALF = 0.25  # start and goal: CENTER -/+ HALF along the reach's heading
HEADING = np.radians(90.0)  # the reach's direction in the horizontal plane, from +x
SPEED = 0.10  # the reference's speed along a candidate (m/s)
STIFFNESS = 300.0  # translational, N/m; rotational 10 N m/rad; damping 2 sqrt(k)
OFFSETS = np.array([0.0, 0.03, -0.03, 0.06, -0.06, 0.09, -0.09, 0.12, -0.12, 0.16, -0.16,
                    0.20, -0.20, 0.25, -0.25])  # sideways bulge of each arc at its middle (m)
HORIZON, PREFIX = 3500, 500  # periods
GOAL_TOLERANCE = 0.01  # m
CONTACT_GAP, SLIDE_PERIODS, SLIDE_PROGRESS = 50, 300, 0.03
STALL = 0.02
W_CONTACT, W_MOTION = 0.05, 1.0
MAX_DECISIONS = 40
LOAD, EE, CONTACT = slice(12, 25), slice(8, 11), 11  # trace columns


def scene():
    spec = mujoco.MjSpec.from_file(str(mj_franka.models.path("panda")))
    g = spec.worldbody.add_geom(name="sphere", type=mujoco.mjtGeom.mjGEOM_SPHERE,
                                size=[RADIUS, 0, 0], pos=CENTER, rgba=[0.85, 0.35, 0.25, 1])
    g.contype, g.conaffinity = 1, 2  # the arm's collision geoms: contype 2, conaffinity 1
    g.priority = 1  # its own contact parameters, not a mix with the arm's
    g.solref = list(SPHERE_SOLREF)
    g.friction = [SPHERE_FRICTION, 0.005, 0.0001]
    return spec.compile()


class Demo:
    def __init__(self, stiffness=STIFFNESS, heading=HEADING, speed=SPEED, workers=None):
        self.m = scene()
        self.d = mujoco.MjData(self.m)
        self.speed = speed
        self.panda = mj_franka.Panda(self.m, mj_franka.models.config("panda"))
        self.config = mj_franka.ImpedanceConfig()
        self.config.stiffness, self.config.damping = mj_franka.compliance_gains(
            [stiffness] * 3, [10.0] * 3)
        self.control = mj_franka.CartesianImpedance(self.panda, self.config)
        self.pool = mj_franka.ImpedancePool(self.panda, self.config,
                                            workers or min(16, len(OFFSETS)))
        u = np.array([np.cos(heading), np.sin(heading), 0.0])
        self.start_p, self.goal = CENTER - HALF * u, CENTER + HALF * u

    def start(self):
        """From the home keyframe, the reference moves to the start (sin^2, 1.5 s) and holds 2 s.
        Returns the checkpoint there."""
        mujoco.mj_resetDataKeyframe(self.m, self.d, self.m.key("home").id)
        mujoco.mj_forward(self.m, self.d)
        self.control.start(self.d)
        self.T0 = self.control.forward(self.d.qpos[:7].copy())
        k = np.arange(1, 3501)
        s = np.sin(np.pi / 2 * np.minimum(k, 1500) / 1500) ** 2
        targets = np.repeat(self.T0[None], len(k), 0)
        targets[:, :3, 3] = self.T0[:3, 3] + s[:, None] * (self.start_p - self.T0[:3, 3])
        self.control.run(self.d, targets)
        if self.control.status != mj_franka.MotionStatus.RUNNING:
            raise RuntimeError(f"reaching the start: {self.control.reason}")
        self.reference = self.start_p.copy()
        return self.control.capture(self.d)

    def candidates(self, r0):
        """Each offset's arc from reference r0 to the goal, at SPEED, then held: n x HORIZON x 4x4."""
        chord = self.goal - r0
        u = chord / max(np.linalg.norm(chord), 1e-12)
        normal = np.array([-u[1], u[0], 0.0]) / max(np.hypot(u[0], u[1]), 1e-12)
        x = np.linspace(0.0, 1.0, 201)
        out = np.repeat(self.T0[None, None], len(OFFSETS), 0).repeat(HORIZON, 1).copy()
        for i, b in enumerate(OFFSETS):
            path = r0 + x[:, None] * chord + (b * np.sin(np.pi * x))[:, None] * normal
            length = np.linalg.norm(np.diff(path, axis=0), axis=1).sum()
            s = np.minimum(np.arange(1, HORIZON + 1) * DT * self.speed / max(length, 1e-12), 1.0)
            out[i, :, :3, 3] = (r0 + s[:, None] * chord +
                                (b * np.sin(np.pi * s))[:, None] * normal)
        return out

    def judge(self, trace, status, periods, start):
        """Behavior, score terms and rejection of one candidate from its trace."""
        t = trace[:periods]
        p = t[:, EE]
        c = t[:, CONTACT] == 1.0
        reach = self.goal - start
        reach /= np.linalg.norm(reach)
        out = {"status": mj_franka.MotionStatus(status).name.lower(), "periods": int(periods)}
        episode, first, last = None, None, None  # the longest merged contact episode
        for k in np.flatnonzero(c):
            if last is not None and k - last <= CONTACT_GAP:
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
        elif (out["contact"]["periods"] >= SLIDE_PERIODS and
              out["contact"]["progress_m"] >= SLIDE_PROGRESS):
            out["behavior"] = "slide"
        else:
            out["behavior"] = "touch"
        force = np.linalg.norm(t[:, LOAD][:, 7:10], axis=1)
        end = np.linalg.norm(p[-1] - self.goal)
        terms = {"goal": end / 0.1, "contact": W_CONTACT * force.mean(),
                 "motion": W_MOTION * np.linalg.norm(np.diff(p, axis=0), axis=1).sum()}
        out["terms"] = {k: float(v) for k, v in terms.items()}
        out["score"] = float(sum(terms.values()))
        gained = np.linalg.norm(start - self.goal) - end
        out["rejected"] = ("stop" if out["behavior"] == "stop" else
                           "stall" if end > GOAL_TOLERANCE and gained < STALL else None)
        return out

    def decide(self, checkpoint, ee):
        targets = self.candidates(self.reference)
        t = time.perf_counter()
        batch = self.pool.rollout(checkpoint, targets, trace=True)
        planning = time.perf_counter() - t
        judged = [self.judge(batch["trace"][i], int(batch["status"][i]),
                             int(batch["periods"][i]), ee) for i in range(len(OFFSETS))]
        ok = [i for i, j in enumerate(judged) if j["rejected"] is None]
        winner = min(ok, key=lambda i: judged[i]["score"]) if ok else None
        return targets, batch, judged, winner, planning

    def execute(self, checkpoint, targets, row):
        """The winner's prefix, standalone from the checkpoint; True if every period equals the
        scored trace bitwise."""
        self.control.restore(self.d, checkpoint)
        run = self.control.run(self.d, targets[:PREFIX])
        n = len(run["q"])
        ee = np.array([self.control.forward(q)[:3, 3] for q in run["q"]])
        same = bool(n == PREFIX and np.array_equal(run["time"], row[:n, 0]) and
                    np.array_equal(run["q"], row[:n, 1:8]) and
                    np.array_equal(ee, row[:n, EE]) and
                    np.array_equal(run["load"], row[:n, LOAD]))
        return run, ee, same


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--stiffness", type=float, default=STIFFNESS)
    ap.add_argument("--out", type=Path)
    args = ap.parse_args(argv)
    demo = Demo(args.stiffness)
    checkpoint = demo.start()
    ee = demo.control.forward(demo.d.qpos[:7].copy())[:3, 3]
    log = {"scene": {"center": CENTER.tolist(), "radius": RADIUS, "solref": SPHERE_SOLREF,
                     "friction": SPHERE_FRICTION, "start": demo.start_p.tolist(),
                     "goal": demo.goal.tolist()},
           "controller": {"stiffness": args.stiffness, "rotational": 10.0, "speed": demo.speed},
           "plan": {"candidates": len(OFFSETS), "offsets": OFFSETS.tolist(), "horizon": HORIZON,
                    "prefix": PREFIX, "timestep": DT, "workers": demo.pool.workers},
           "decisions": []}
    traces, ok, dist = [], True, np.inf
    for n in range(MAX_DECISIONS):
        targets, batch, judged, winner, planning = demo.decide(checkpoint, ee)
        traces.append(batch["trace"])
        entry = {"decision": n, "time": float(demo.d.time), "reference": demo.reference.tolist(), "tool": ee.tolist(),
                 "planning_ms": planning * 1000, "selected": winner,
                 "candidates": [dict(id=i, offset=float(OFFSETS[i]), **j)
                                for i, j in enumerate(judged)]}
        log["decisions"].append(entry)
        kinds = ", ".join(f"{sum(j['behavior'] == b for j in judged)} {b}"
                          for b in ("stop", "slide", "touch", "clear"))
        if winner is None:
            print(f"decision {n}: every candidate rejected ({kinds})")
            ok = False
            break
        run, executed, same = demo.execute(checkpoint, targets[winner],
                                           batch["trace"][winner])
        entry["executed"] = {"q": run["q"].tolist(), "tool": executed.tolist(),
                             "contact_periods": int(batch["trace"][winner, :PREFIX,
                                                                   CONTACT].sum()),
                             "replay_bitwise": same}
        ok &= same
        checkpoint = demo.control.capture(demo.d)
        demo.reference = targets[winner, PREFIX - 1, :3, 3].copy()
        ee = executed[-1]
        dist = float(np.linalg.norm(ee - demo.goal))
        print(f"decision {n}: {kinds}; selected {winner} ({judged[winner]['behavior']}, offset "
              f"{OFFSETS[winner]:+.2f}, score {judged[winner]['score']:.3f}), planning "
              f"{planning * 1000:.0f} ms, contact {entry['executed']['contact_periods']} of "
              f"{PREFIX} periods, replay {'bitwise' if same else 'DIFFERENT'}, "
              f"goal {dist * 1000:.1f} mm")
        if dist <= GOAL_TOLERANCE:
            break
    reached = bool(log["decisions"][-1].get("executed")) and dist <= GOAL_TOLERANCE
    three = [e["decision"] for e in log["decisions"]
             if {"reflex", "running"} <= {c["status"] for c in e["candidates"]} and
             {"slide", "clear"} <= {c["behavior"] for c in e["candidates"]} and
             any(c["status"] == "reflex" for c in e["candidates"])]
    in_contact = [e["decision"] for e in log["decisions"]
                  if e.get("executed", {}).get("contact_periods", 0) > 0]
    log.update(reached=reached, replays_bitwise=ok, three_behaviors=three,
               executed_in_contact=in_contact)
    print(f"{'reached' if reached else 'did not reach'} the goal within "
          f"{GOAL_TOLERANCE * 1000:.0f} mm after {len(log['decisions'])} decisions; replays "
          f"{'all bitwise' if ok else 'NOT all bitwise'}, {len(in_contact)} of them in contact; "
          f"reflex, slide and clear together at decisions {three}")
    if args.out:
        args.out.write_text(json.dumps(log) + "\n")
        np.savez_compressed(args.out.with_suffix(".npz"), *traces)
    return 0 if reached and ok and three and in_contact else 1


if __name__ == "__main__":
    sys.exit(main())
