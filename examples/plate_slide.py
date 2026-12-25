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

ROBOTS = ("panda", "fr3")

# The scene (docs/plate.md, "The scene").
TOOL_RADIUS, TOOL_OFFSET = 0.01, 0.03  # m: the tool sphere; its center below the hand's EE
GAP = 0.03            # m: from the tool to the plate's surface at home
TILT = np.radians(5)  # the plate's surface rises along +x
PLATE_STIFFNESS, PLATE_DAMPING, PLATE_MASS = 2000.0, 40.0, 2.0  # N/m, N s/m, kg: along x
FORBIDDEN = ["link5", "link6", "hand", "left_finger", "right_finger"]  # may not touch the plate
# #29's contact: frictionless (condim 1), with the packaged arm's solver parameters.
CONTACT = dict(condim=1, solref=[0.004, 1.0], solimp=[0.99, 0.999, 0.0005, 0.5, 2.0])

# The controller: #29's gains (docs/impedance.md), in the base frame; D = 2 sqrt(K).
K_TRANSLATION, K_ROTATION = [600.0, 600.0, 150.0], [10.0] * 3  # N/m, N m/rad

# The task.
WANT = 10.0           # N: the vertical contact force to hold
SPEED = 0.05          # m/s along +x
LENGTH = 0.15         # m: the run ends when the tool has passed this far from home
STANDOFF, PRESS_SPEED = 0.005, 0.002  # #29: approach to 5 mm above touching, press at 2 mm/s
APPROACH, SETTLE = 1000, 3000         # periods

# The planner.
EXECUTE = 50          # periods of each plan executed before the next decision
HORIZON = 500         # periods per candidate
BLEND = 200           # periods over which a candidate reaches its height change
DELTAS = np.linspace(-0.06, 0.09, 31)                       # m, + is down: 5 mm apart
REFUSE_AT, REFUSE_DELTAS = 20, np.linspace(0.10, 0.15, 11)  # the all-rejected decision
MAX_DECISIONS = 100   # 5 s; the slide takes about 3.3 s
SETTLED = 500         # periods: the force window starts this long after the slide does

DT = 1e-3


def config():
    """The controller's configuration: #29's gains, with the end effector at the tool's center."""
    c = mf.ImpedanceConfig()
    c.stiffness, c.damping = mf.compliance_gains(K_TRANSLATION, K_ROTATION)
    tool = np.eye(4)
    tool[2, 3] = TOOL_OFFSET
    c.NE_T_EE = tool
    return c


def home_pose(robot):
    """The end effector (the tool's center) at home, on the packaged model."""
    m = mf.models.load(robot)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    mujoco.mj_forward(m, d)
    return mf.CartesianImpedance(mf.Panda(m, mf.models.config(robot)), config()).pose(d)


def scene(robot, home):
    """The packaged arm with the tool on link7 and the sprung, tilted plate."""
    spec = mf.models.spec(robot)
    # The tool: its own massless body on link7 (the flange, 0.107 m, then the hand's 0.1034 m to
    # its EE, then TOOL_OFFSET), so the arm's dynamics are the packaged ones. Only the plate
    # collides with it.
    tool = spec.body("link7").add_body(name="tool", pos=[0, 0, 0.107 + 0.1034 + TOOL_OFFSET])
    tool.add_geom(name="tool", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[TOOL_RADIUS, 0, 0],
                  density=0, contype=4, conaffinity=0, **CONTACT)
    # The plate: its surface GAP below the tool at home, tilted about the y axis through the
    # point under the tool, from 15 cm behind it to 35 cm ahead. It slides along world x on a
    # spring: the joint's axis is in the plate's tilted frame.
    x0, top = home[0, 3], home[2, 3] - TOOL_RADIUS - GAP
    q = np.zeros(4)
    mujoco.mju_axisAngle2Quat(q, [0, 1, 0], -TILT)
    plate = spec.worldbody.add_body(name="plate", pos=[x0, 0.0, top], quat=q)
    plate.add_joint(name="plate_x", type=mujoco.mjtJoint.mjJNT_SLIDE,
                    axis=[np.cos(TILT), 0.0, -np.sin(TILT)],
                    stiffness=PLATE_STIFFNESS, damping=PLATE_DAMPING)
    plate.add_geom(name="plate", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.25, 0.15, 0.01],
                   pos=[0.1, 0.0, -0.01], mass=PLATE_MASS, contype=1, conaffinity=2 | 4,
                   **CONTACT)
    for key in spec.keys:  # the plate starts at its spring's rest
        key.qpos = list(key.qpos) + [0.0]
    return spec.compile()


def slide_x(j):
    """The slide's x offset at period j after it starts: the speed ramps up over BLEND."""
    t, ramp = np.asarray(j, float) * DT, BLEND * DT
    return np.where(t < ramp, SPEED * t * t / (2 * ramp), SPEED * (t - ramp / 2))


def press_targets(T0, past):
    """#29's protocol: approach, settle, then press to `past` beyond the touching height."""
    k = np.arange(1, APPROACH + 1)
    reach = GAP - STANDOFF
    approach = reach * np.sin(np.pi / 2 * k / APPROACH) ** 2
    n = int(round((GAP + past - reach) / PRESS_SPEED / DT))
    press = np.minimum(reach + PRESS_SPEED * DT * np.arange(1, n + 1), GAP + past)
    depth = np.concatenate([approach, np.full(SETTLE, reach), press])
    targets = np.tile(T0, (len(depth), 1, 1))
    targets[:, 2, 3] = T0[2, 3] - depth
    return targets


def candidates(r0, j, deltas):
    """The candidate family: from the last target r0, at slide period j, one plan per height
    change. Each continues the slide and blends to its height with a smoothstep."""
    s = np.arange(1, HORIZON + 1)
    blend = np.minimum(s / BLEND, 1.0)
    blend = blend * blend * (3 - 2 * blend)
    targets = np.tile(r0, (len(deltas), HORIZON, 1, 1))
    targets[:, :, 0, 3] = r0[0, 3] + slide_x(j + s) - slide_x(j)
    targets[:, :, 2, 3] = r0[2, 3] - deltas[:, None] * blend[None, :]
    return targets


def force_error(batch):
    """The objective: per candidate, the RMS error of the vertical contact force over the
    periods it ran, N. The force is the reflex's wrench estimate along +z (load[9])."""
    fz = batch.series("load")[..., 9]
    err = np.where(batch.valid, (fz - WANT) ** 2, 0.0).sum(1)
    return np.sqrt(err / np.maximum(batch.periods, 1))


def setup(robot):
    home = home_pose(robot)
    model = scene(robot, home)
    panda = mf.Panda(model, mf.models.config(robot))  # the profile, reflex enabled
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    control = mf.CartesianImpedance(panda, config())
    control.start(data)
    return home, model, data, control


def press(control, data):
    """Approach and press to the depth the controller's z stiffness predicts for WANT."""
    rows = control.run(data, press_targets(control.pose(data), WANT / K_TRANSLATION[2]))
    fz = rows["load"][:, 9]
    first = int(np.argmax(fz > 0))
    return rows, {"periods": len(fz), "status": control.status.name.lower(),
                  "first_contact_s": first * DT, "first_force": float(fz[first]),
                  "peak_force": float(fz.max()), "end_force": float(fz[-1]),
                  "peak_reflex_use": float(rows["reflex_use"].max())}


def plan_and_execute(control, data, pool, forbidden, r0, x_end, plate):
    """The receding-horizon loop. Returns each decision's record and the executed rows."""
    decisions, executed = [], []
    plan = plan_rows = None  # the plan executing: its targets and its rollout's traced rows
    offset, j = 0, 0
    for n in range(MAX_DECISIONS):
        parent, plate_x = control.capture(data), float(data.qpos[plate])
        deltas = REFUSE_DELTAS if n == REFUSE_AT else DELTAS
        targets = candidates(r0, j, deltas)
        batch = pool.rollout(parent, targets, trace=["q", "load"], terminate=forbidden,
                             children=False)
        scores = force_error(batch)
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
    targets[:, 0, 3] = r0[0, 3] + slide_x(np.arange(1, periods + 1))
    return control.run(data, targets)["load"][:, 9], control.status


def force_measures(fz):
    err = np.abs(fz - WANT)
    return {"rms": float(np.sqrt(np.mean(err ** 2))), "max": float(err.max()),
            "rms_settled": float(np.sqrt(np.mean(err[SETTLED:] ** 2))),
            "max_settled": float(err[SETTLED:].max()), "min_force": float(fz.min())}


def run(robot, workers):
    home, model, data, control = setup(robot)
    pool = mf.make_pool(control, workers=workers)
    forbidden = mf.stop_on_contact(model, FORBIDDEN, "plate", reason=2)
    x_end = home[0, 3] + LENGTH

    pressed, approach = press(control, data)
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
        "ends": s["status"] == "running" and s["end_x"] >= LENGTH,
        "contact": s["force"]["min_force"] >= WANT / 2,
        "force": s["force"]["rms"] <= 0.5 and s["force"]["max_settled"] <= 1.0,
        "reflex_on": s["peak_reflex_use"] < 1.0,
        "reflex_prunes": s["reflex_candidates"][0] >= 1,
        "replayed": all(x["replayed"] for x in d),
        "refusal": refusal is not None and refusal["selected"] is None
        and refusal["status"] == {"reflex": len(REFUSE_DELTAS)}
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
          f"{s['reflex_candidates'][0]}-{s['reflex_candidates'][1]} of {len(DELTAS)} candidates "
          f"a decision; forbidden-contact stops {s['forbidden_candidates']}; the plate's "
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
