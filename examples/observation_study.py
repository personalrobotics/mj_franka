"""The replay study of docs/observations.md (#103): the same tasks planned from exact checkpoints
and from timestamped observations, on the deterministic clock. Simulation only; needs only the
installed package.

    python examples/observation_study.py --out study.json            # both tasks, both arms
    python examples/observation_study.py --task plate --robot fr3     # one of each

Tasks: docs/async_mpc.md's example 1, the sphere reach (examples/async_mpc_sphere.py: the arm
alone, in contact with a fixed sphere), and example 2, the sprung plate (mj_franka.examples.plate:
an object with state, seen by a camera). Each on the Panda and the FR3. The planner, its scoring
and the application's estimator are Python; the executor, the sensor and the predictor are
native. Every arm runs the same task, planner, commands and seeds:

  A   exact        #102's exact checkpoint (prediction="exact")
  B   ideal        records with no delay and no noise; the plate's camera every tick, no delay
  B5  ideal, late  as B with the arm's records and the camera's frames 5 ms late
  C   zero delay   records with no delay and the declared noise; the camera every 33 ms
  D1, D5, D20      as C with the arm's records 1, 5 or 20 ms late; the camera 50 ms late
  E1, E5, E20      offline, from D's requests: the estimate advanced through the committed
                   commands alone (lead periods from m), ignoring the applied history

and on top of D5, the corruptions: missing records (runs of 1, 10 and 50 ticks), a one-record
timestamp glitch and a persistent step, unmodeled contact (a push on the plate, or on the hand for
the sphere, and a strike on the hand during the tick before a handoff), and model mismatch (a
0.5 kg payload the planner does not know, as a persistent force on the hand).

Numerical checks (they gate; exit 1 if one fails), apart from the estimation measures:
  exact          A: every switched plan's executed ticks equal its rollout's trace bitwise
  estimate       B: every request's estimate has the oracle's x(k) arm and hand joints, velocities,
                 time, controller and control blocks bitwise, the plate's joint within 1e-12, a
                 zero warm start; the estimator called again on the record gives it bitwise
  conversion     B and B5: the prediction at T against the oracle's x(T), every decision: q 2e-7
                 rad, dq 2e-6 rad/s, the plate 1e-9 m and 1e-6 m/s (measured, reported); in B5 the
                 prediction runs through the applied history
  history        B5 and D5: every request's history is the commands the tick log shows applied
                 over [m, k), bitwise
  open_loop      B's records replayed with no executor: the estimate at each request's record m,
                 rolled through the commands applied over [m, m + lead), against the record at
                 m + lead, within the conversion bound
  complete       no log dropped an entry, and every arm planned
Measures (reported, never gated), per task, profile and arm: the prediction error at T (median,
p95, max of q, dq and the plate's slide), refusals by reason, deferrals, late and declined
decisions, predicted against true contact at T (the joint-contact flag of the policy's load
thresholds; observed arms), the decisions whose prediction ended in a reflex (declined),
the truth's reflex stop, and the task's own outcome. D5's records are also replayed open loop and
their error reported. The prediction error of B is the numerical replay error e_num; that of C,
D and E is the total, e_num plus the estimation error e_est, of which e_num is bounded by B's.

The report holds no wall time: two runs on one host are byte-identical.
"""

import argparse
import json
import os
import sys

import mujoco
import numpy as np

import mj_franka as mf
from mj_franka.examples import plate as plate_task

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import async_mpc_sphere as sphere_task  # noqa: E402  (docs/async_mpc.md's example 1)

ROBOTS, TASKS = ("panda", "fr3"), ("sphere", "plate")
DT = 0.001
SEED = 103

# Predeclared: fixed before any outcome was recorded (docs/observations.md, "The replay study").
NOISE = {"q": 1e-4, "dq": 1e-3}                # rad, rad/s: one standard deviation per joint
BODY_NOISE = {"position": 5e-4, "velocity": 5e-3}  # m, m/s: the camera's
CAMERA = {"period": 0.033, "delay": 0.05}      # s: arms C and D (B: every tick, no delay)
DELAYS = (0.001, 0.005, 0.02)                  # s: arm D's record delays
CHECK = {"q": 2e-3, "dq": 5e-2}                # the handoff check, rad and rad/s
BODY_CHECK = {"position": 3e-3, "orientation": 2e-2}  # m, rad: the plate's, when its frame is fresh
# The conversion bound, fixed from arms B and B5 on both tasks and profiles (docs/observations.md):
# the cold warm start costs up to 5.8e-8 rad and 5.8e-7 rad/s over the sphere's lead in contact.
BOUND = {"q": 2e-7, "dq": 2e-6, "slide": 1e-9, "slide_v": 1e-6}
MISSING = (1, 10, 50)                          # ticks: runs ending at a handoff's T - 5 (below)
GLITCH, STEP = 3, -20                          # ticks: a one-record glitch; a persistent step
PUSH, STRIKE, PAYLOAD = 20.0, 30.0, 0.5        # N, N, kg


# ---- the two tasks ----

def plate_env(robot, workers):
    home, model, data, control = plate_task.setup(robot)
    pressed, _ = plate_task.press(control, data)
    pool = mf.make_pool(control, workers=workers)
    forbidden = mf.stop_on_contact(model, plate_task.FORBIDDEN, "plate", reason=2)
    b, j = model.body("plate").id, model.joint("plate_x").id
    rot = np.zeros(9)
    mujoco.mju_quat2Mat(rot, model.body_quat[b])
    axis, p0 = rot.reshape(3, 3) @ model.jnt_axis[j], model.body_pos[b].copy()

    def candidates(request):
        targets = plate_task.candidates(request.committed[-1], request.handoff, plate_task.DELTAS)
        batch = pool.rollout(request.checkpoint, targets, trace=True, terminate=forbidden,
                             children=False)
        return targets, batch, batch.select(plate_task.force_error(batch))

    def estimator(record):
        """The application's estimate: the slide from the newest camera frame, advanced to the
        record's tick at the frame's velocity; none: decline."""
        frame = record.bodies[0]
        if not frame.valid:
            return None
        v = float(np.dot(frame.velocity[:3], axis))
        x = float(np.dot(frame.position - p0, axis)) + v * (record.tick - frame.tick) * DT
        return mf.estimate(control, record, joints={"plate_x": (x, v)})

    def outcome(rows, mpc):
        fz = rows[:, 12 + 9]
        past = np.flatnonzero(rows[:, 8] >= home[0, 3] + plate_task.LENGTH)
        end = int(past[0]) if len(past) else -1
        f = fz[:end + 1] if end >= 0 else fz
        return {"region_reached": end >= 0, "end_tick": end,
                "force_rms": float(np.sqrt(np.mean((f - plate_task.WANT) ** 2)))}

    return dict(task="plate", robot=robot, model=model, control=control, pool=pool,
                parent=control.capture(data), candidates=candidates, estimator=estimator,
                initial=plate_task.candidates(pressed["target"][-1], 0, np.array([0.0]))[0, :100],
                lead=0.05, period=0.05, horizon=plate_task.HORIZON * DT, delay=DT,
                max_ticks=4000, terminate=None, trace=True, bodies=["plate"],
                slide=(model.jnt_qposadr[j], model.jnt_dofadr[j]), push_body=b,
                push=[PUSH, 0.0, 0.0], outcome=outcome)


def sphere_env(robot, workers):
    task, control, data = sphere_task.setup(robot)
    model = control.panda.model
    pool = mf.make_pool(control, workers=workers)
    T0, goal = control.pose(data), np.array(task.goal())

    def candidates(request):
        targets = sphere_task.arcs(task, T0, request.committed[-1, :3, 3])
        batch = pool.rollout(request.checkpoint, targets, trace=sphere_task.TRACE)
        score, stall = sphere_task.cost(task, batch)
        return targets, batch, batch.select(score, accept=batch.eligible() & ~stall)

    A, H = sphere_task.APPROACH, sphere_task.HOLD
    f = np.sin(np.pi / 2 * np.minimum(np.arange(1, A + H + 1), A) / A) ** 2
    approach = np.tile(T0, (A + H, 1, 1))
    approach[:, :3, 3] = T0[:3, 3] + f[:, None] * (np.array(task.start()) - T0[:3, 3])

    def outcome(rows, mpc):
        cols = list(mpc.trace_columns)
        ee, load = cols.index("x") if "x" in cols else 0, cols.index("load7")
        force = np.linalg.norm(rows[:, load:load + 3], axis=1)
        return {"goal_reached": mpc.status == mf.MpcStatus.TERMINATED and mpc.reason == 1,
                "end_tick": len(rows) - 1, "mean_force": float(force.mean()),
                "left_m": float(np.linalg.norm(rows[-1, ee:ee + 3] - goal))}

    return dict(task="sphere", robot=robot, model=model, control=control, pool=pool,
                parent=control.capture(data), candidates=candidates,
                estimator=lambda record: mf.estimate(control, record), initial=approach,
                lead=sphere_task.LEAD, period=0, horizon=sphere_task.HORIZON,
                delay=sphere_task.DELAY, max_ticks=sphere_task.MAX_TICKS,
                terminate=mf.stop_near(control, goal, task.goal_tolerance),
                trace=sphere_task.TRACE, bodies=None, slide=None,
                push_body=model.body("hand").id, push=[0.0, PUSH, 0.0], outcome=outcome)


# ---- one run ----

def sensor_for(env, arm, delay=0.0, drop=None, clock=None):
    """The arm's ObservationModel, its noise from the arm's own seeded stream."""
    N = env["max_ticks"] + 1
    rng = np.random.default_rng([SEED, ROBOTS.index(env["robot"]), TASKS.index(env["task"]),
                                 int(round(delay * 1000))])
    noisy = arm != "B"
    kw = dict(delay=delay, drop=drop, clock=clock)
    if noisy:
        kw["noise"] = {k: s * rng.standard_normal((N, 7)) for k, s in NOISE.items()}
    if env["bodies"]:
        kw.update(bodies=env["bodies"], body_period=DT if not noisy else CAMERA["period"],
                  body_delay=delay if arm == "B" else 0.0 if arm == "C" else CAMERA["delay"])
        if noisy:
            F = N // int(round(CAMERA["period"] / DT)) + 2
            table = np.zeros((F, 1, 13))
            table[:, 0, :3] = BODY_NOISE["position"] * rng.standard_normal((F, 3))
            table[:, 0, 7:10] = BODY_NOISE["velocity"] * rng.standard_normal((F, 3))
            kw["body_noise"] = table
    return mf.ObservationModel(**kw)


def run(env, prediction="observed", sensor=None, max_age=None, faults=None, body_check=True):
    requests, plans, traces = [], {}, {}

    def plan(request):
        targets, batch, best = env["candidates"](request)
        requests.append(request)
        plans[request.decision] = None if best is None else targets[best]
        traces[request.decision] = None if best is None else batch.trace[best].copy()
        return plans[request.decision]

    kw = {}
    if prediction == "observed":
        check = dict(CHECK)
        if env["bodies"] and body_check:
            check.update(bodies=env["bodies"], **BODY_CHECK)
        kw = dict(observe=sensor, estimator=env["estimator"], check=mf.HandoffCheck(**check),
                  policy=mf.ObservationPolicy(max_age=max_age or 0.01))
    mpc = mf.Mpc(env["control"], planner=plan, lead=env["lead"], period=env["period"],
                 horizon=env["horizon"], fallback="hold", prediction=prediction,
                 terminate=env["terminate"], trace=env["trace"], clock=mf.MpcClock.DETERMINISTIC,
                 delay=env["delay"], max_ticks=env["max_ticks"], _faults=faults, **kw)
    mpc.start(env["parent"], env["initial"])
    obs = []
    while True:
        ended = mpc.wait(0.05)
        if prediction == "observed":
            obs += mpc.observations()
        if ended:
            break
    if not mpc.wait_planner(60.0):  # plan() uses env["pool"], which the next run reuses (#219)
        raise RuntimeError("the planner did not return within 60 s of the run's end")
    if prediction == "observed":
        obs += mpc.observations()
    return dict(mpc=mpc, requests=requests, plans=plans, traces=traces, obs=obs,
                ticks=mpc.ticks(), events=mpc.events(), decisions=mpc.decisions(),
                oracle=mpc.oracle() if prediction == "observed" else [],
                status=mpc.status.name.lower(), dropped=int(mpc.dropped),
                final=mf.RolloutStatus(int(mpc.final_result().status)).name.lower())


# ---- evaluation ----

def same_bits(a, b):
    a, b = np.asarray(a), np.asarray(b)
    return a.shape == b.shape and a.dtype == b.dtype and a.tobytes() == b.tobytes()


class Decode:
    """A checkpoint's joints, velocities and time, through a scratch MjData."""

    def __init__(self, env):
        self.model, self.data = env["model"], mujoco.MjData(env["model"])
        self.slide = env["slide"]

    def __call__(self, ck):
        mujoco.mj_setState(self.model, self.data, np.asarray(ck.world),
                           mujoco.mjtState.mjSTATE_INTEGRATION)
        d = self.data
        return {"q": d.qpos[:7].copy(), "dq": d.qvel[:7].copy(), "qpos": d.qpos.copy(),
                "qvel": d.qvel.copy(), "time": d.time, "warm": d.qacc_warmstart.copy(),
                "slide": None if self.slide is None else d.qpos[self.slide[0]],
                "slide_v": None if self.slide is None else d.qvel[self.slide[1]]}


def error(dec, a, b):
    x, y = dec(a), dec(b)
    e = {"q": float(np.abs(x["q"] - y["q"]).max()), "dq": float(np.abs(x["dq"] - y["dq"]).max())}
    if x["slide"] is not None:
        e["slide"] = float(abs(x["slide"] - y["slide"]))
        e["slide_v"] = float(abs(x["slide_v"] - y["slide_v"]))
    return e


def stats(values):
    if not values:
        return None
    v = np.asarray(values)
    return {"median": float(np.median(v)), "p95": float(np.percentile(v, 95)),
            "max": float(v.max()), "n": len(v)}


def oracle_of(r):
    return {(int(d), int(t)): s for d, t, s in r["oracle"]}


def applied(env, r):
    """The command the executor applied at each tick, from the tick log's (decision, index)."""
    plans = {0: np.asarray(env["initial"])}
    plans.update({n: np.asarray(c) for n, c in r["plans"].items() if c is not None})
    return {int(t): plans[int(n)][min(int(i), len(plans[int(n)]) - 1)]
            for t, n, i in zip(r["ticks"]["tick"], r["ticks"]["decision"], r["ticks"]["index"])}


def prediction_errors(env, r, dec, *, ignore_history=False):
    """Per decision with an oracle x(T): the prediction at T against it. ignore_history: arm E's
    prediction, the estimate advanced through lead committed commands alone."""
    oracle, L = oracle_of(r), int(round(env["lead"] / DT))
    out = []
    for q in r["requests"]:
        truth = oracle.get((q.decision, q.handoff))
        if truth is None:
            continue
        pred = q.checkpoint
        if ignore_history:
            batch = env["pool"].rollout(q.estimate, np.asarray(q.committed)[None, :L],
                                        children=True)
            if not batch.children:
                continue
            pred = batch.children[0]
        out.append(error(dec, pred, truth))
    return out


def open_loop(env, r, dec):
    """Recorded observations replayed with no executor: at each request's record m, the
    application's estimate, rolled through the commands applied over [m, m + lead), against the
    record at m + lead (q and dq)."""
    L = int(round(env["lead"] / DT))
    cmds = applied(env, r)
    arm = {}
    for o in r["obs"]:
        if o.arm and o.verdict == mf.ObservationVerdict.ACCEPTED:
            arm.setdefault(int(o.tick), o)
    errs = []
    for q in r["requests"]:
        m, later = int(q.record.tick), arm.get(int(q.record.tick) + L)
        if later is None or any(t not in cmds for t in range(m, m + L)):
            continue
        ck = env["estimator"](q.record)
        batch = env["pool"].rollout(ck, np.array([cmds[t] for t in range(m, m + L)])[None],
                                    children=True)
        if not batch.children:
            continue
        x = dec(batch.children[0])
        errs.append({"q": float(np.abs(x["q"] - later.q).max()),
                     "dq": float(np.abs(x["dq"] - later.dq).max())})
    return errs


def within(errs, bound):
    return bool(errs) and all(e[k] <= bound[k] for e in errs for k in e)


def largest(errs):
    return {k: max(e[k] for e in errs) for k in errs[0]} if errs else None


def measures(env, r, dec, errs):
    e, d = r["events"], r["decisions"]
    kinds = [mf.MpcEventKind(int(k)).name.lower() for k in e["kind"]]
    reasons = [mf.MpcReason(int(x)).name.lower() for x in e.get("reason", [0] * len(kinds))]
    refusals = {}
    for k, why in zip(kinds, reasons):
        if why != "none":
            refusals[f"{k}:{why}"] = refusals.get(f"{k}:{why}", 0) + 1
    issued = {int(n): int(t) for n, t in zip(d["decision"], d["tick"])}
    deferral = [issued.get(int(n), int(t)) - int(t)
                for k, n, t in zip(kinds, e["decision"], e["tick"]) if k == "deferred"]
    rows = r["ticks"]["row"]
    cols = list(r["mpc"].trace_columns)
    load = cols.index("load0")
    thresholds = np.asarray(env["control"].panda.config.reflex_thresholds)[:7]
    by_tick = {int(t): i for i, t in enumerate(r["ticks"]["tick"])}
    kind_of = {int(n): k for k, n in zip(kinds, e["decision"])}
    contact_wrong = switched_wrong = compared = 0
    observed = bool(r["obs"])  # exact mode's flag is the exact check's own: not compared
    for n, T, c in zip(d["decision"], d["handoff"], d["contact"]) if observed else ():
        i = by_tick.get(int(T) - 1)
        if i is None:
            continue
        truth = bool((np.abs(rows[i, load:load + 7]) > thresholds).any())
        compared += 1
        if bool(c) != truth:
            contact_wrong += 1
            switched_wrong += kind_of.get(int(n)) == "switched"
    out = {
        "status": r["status"], "robot_status": r["final"], "ticks": len(rows),
        "events": {k: kinds.count(k) for k in sorted(set(kinds))},
        "refusals": dict(sorted(refusals.items())),
        "deferred": len(deferral), "deferral_ticks": int(sum(deferral)),
        "late": kinds.count("late"), "declined": kinds.count("no_winner"),
        "contact": {"compared": compared, "wrong": contact_wrong,
                    "switched_wrong": switched_wrong} if observed else None,
        "reflex": {"truth": r["final"] == "reflex",
                   "predicted_stopped": int(np.sum(~np.asarray(d["running"], bool)))},
        "outcome": env["outcome"](rows, r["mpc"]),
    }
    if errs is not None:
        out["prediction_error"] = {k: stats([x[k] for x in errs]) for k in
                                   (errs[0] if errs else {})}
    return out


def study(env):
    dec = Decode(env)
    runs, report, checks = {}, {}, {}
    runs["A"] = run(env, "exact")
    runs["B"] = run(env, sensor=sensor_for(env, "B"))
    runs["B5"] = run(env, sensor=sensor_for(env, "B", 0.005), max_age=0.015)
    runs["C"] = run(env, sensor=sensor_for(env, "C"))
    for s in DELAYS:
        name = f"D{int(round(s * 1000))}"
        runs[name] = run(env, sensor=sensor_for(env, "D", s), max_age=s + 0.01)
    N = env["max_ticks"] + 1
    d5 = dict(delay=0.005)
    # The corruptions are placed by D5's handoffs H (after the sphere's approach, or the plate's
    # first 1000 ticks), at the record each handoff's fresh evidence is measured at, H - 5.
    H = [int(t) for t in runs["D5"]["decisions"]["handoff"] if t > 1000]

    def corrupt(name, faults=None, **kw):
        runs[name] = run(env, sensor=sensor_for(env, "D", **d5, **kw), max_age=0.015,
                         faults=faults)

    for n in MISSING:  # every fifth handoff, the n records measured up to its H - 5
        drop = np.zeros(N, bool)
        for t in H[::5]:
            drop[t - 4 - n:t - 4] = True
        corrupt(f"D5+missing{n}", drop=drop)
    clock = np.zeros(N, np.int64)
    clock[H[2] - 5] = GLITCH
    corrupt("D5+glitch", clock=clock)
    clock = np.zeros(N, np.int64)
    clock[H[4] - 5:] = STEP
    corrupt("D5+step", clock=clock)
    hand = env["model"].body("hand").id
    corrupt("D5+push", faults=(env["push_body"], env["push"], H[2], H[2] + 500))
    corrupt("D5+strike", faults=(hand, [-STRIKE, 0.0, 0.0], H[3] - 1, H[3]))
    corrupt("D5+payload", faults=(hand, [0.0, 0.0, -9.81 * PAYLOAD], H[0], N))

    # the numerical checks
    A, B, D5 = runs["A"], runs["B"], runs["D5"]
    exact_ok, switched = True, 0
    for k, n, t in zip(A["events"]["kind"], A["events"]["decision"], A["events"]["tick"]):
        if mf.MpcEventKind(int(k)) != mf.MpcEventKind.SWITCHED or t > A["ticks"]["tick"][-1]:
            continue  # (a switch at the tick the run ended on executed nothing)
        switched += 1
        sel = np.flatnonzero((A["ticks"]["decision"] == n) & (A["ticks"]["tick"] >= t))
        tr = A["traces"][int(n)]
        exact_ok &= bool(len(sel)) and np.array_equal(A["ticks"]["row"][sel],
                                                      tr[A["ticks"]["index"][sel]])
    checks["exact"] = bool(exact_ok and switched > 0)

    oracle = oracle_of(B)
    est_ok, slide_err = bool(B["requests"]), 0.0
    for q in B["requests"]:
        truth = oracle.get((q.decision, q.tick))
        if truth is None:
            est_ok = False
            continue
        x, y = dec(q.estimate), dec(truth)
        arm = slice(0, 9)  # the arm's and the hand's joints
        est_ok &= (same_bits(x["qpos"][arm], y["qpos"][arm]) and same_bits(x["qvel"][arm],
                   y["qvel"][arm]) and x["time"] == y["time"] and not x["warm"].any()
                   and same_bits(np.asarray(q.estimate.controller), np.asarray(truth.controller))
                   and same_bits(np.asarray(q.estimate.control), np.asarray(truth.control))
                   and same_bits(np.asarray(q.estimate.extra), np.asarray(truth.extra))
                   and same_bits(np.asarray(env["estimator"](q.record).world),
                                 np.asarray(q.estimate.world)))
        if x["slide"] is not None:
            slide_err = max(slide_err, abs(x["slide"] - y["slide"]),
                            abs(x["slide_v"] - y["slide_v"]))
    checks["estimate"] = bool(est_ok and slide_err <= 1e-12)

    errs = {name: prediction_errors(env, r, dec) for name, r in runs.items() if name != "A"}
    checks["conversion"] = within(errs["B"], BOUND) and within(errs["B5"], BOUND)

    hist_ok = True
    for r in (runs["B5"], D5):
        cmds = applied(env, r)
        hist_ok &= bool(r["requests"])
        for q in r["requests"]:
            m, h = int(q.record.tick), np.asarray(q.history)
            want = [cmds.get(t) for t in range(m, q.tick)]
            hist_ok &= (len(h) == q.tick - m == 5 and all(w is not None for w in want)
                        and same_bits(h, np.array(want)))
    checks["history"] = hist_ok

    ol_B, ol_D5 = open_loop(env, B, dec), open_loop(env, D5, dec)
    checks["open_loop"] = within(ol_B, {"q": BOUND["q"], "dq": BOUND["dq"]})
    checks["complete"] = (all(r["dropped"] == 0 for r in runs.values())
                          and all(runs[a]["requests"] for a in ("A", "B", "B5", "C", "D1", "D5",
                                                                "D20")))

    for s in DELAYS:
        name = f"D{int(round(s * 1000))}"
        errs[f"E{name[1:]}"] = prediction_errors(env, runs[name], dec, ignore_history=True)
    for name, r in runs.items():
        report[name] = measures(env, r, dec, errs.get(name))
    for s in DELAYS:
        e = errs[f"E{int(round(s * 1000))}"]
        report[f"E{int(round(s * 1000))}"] = {
            "from": f"D{int(round(s * 1000))}",
            "prediction_error": {k: stats([x[k] for x in e]) for k in (e[0] if e else {})}}
    numerical = {"conversion_largest": largest(errs["B"]), "conversion_bound": BOUND,
                 "conversion_B5_largest": largest(errs["B5"]),
                 "estimate_slide_largest": slide_err, "exact_switched": switched,
                 "open_loop_B_largest": largest(ol_B), "open_loop_B_replays": len(ol_B),
                 "history_requests": len(D5["requests"])}
    report["open_loop_D5"] = {k: stats([x[k] for x in ol_D5]) for k in (ol_D5[0] if ol_D5 else {})}
    return checks, numerical, report


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--robot", choices=ROBOTS, action="append")
    ap.add_argument("--task", choices=TASKS, action="append")
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--out", help="write the report here, as JSON")
    args = ap.parse_args(argv)
    out, failed = {"mujoco": mujoco.__version__, "mj_franka": mf.__version__, "declared": {
        "noise": NOISE, "body_noise": BODY_NOISE, "camera": CAMERA, "delays": DELAYS,
        "check": CHECK, "body_check": BODY_CHECK, "bound": BOUND, "missing": MISSING,
        "glitch": GLITCH, "step": STEP, "push": PUSH, "strike": STRIKE, "payload": PAYLOAD,
        "seed": SEED}}, []
    for task in args.task or TASKS:
        for robot in args.robot or ROBOTS:
            env = (plate_env if task == "plate" else sphere_env)(robot, args.workers)
            checks, numerical, report = study(env)
            out[f"{task}-{robot}"] = {"checks": checks, "numerical": numerical, "arms": report}
            for k, ok in checks.items():
                print(f"{task:6s} {robot:5s} {k:10s} {'ok' if ok else 'FAILED'}")
                if not ok:
                    failed.append(f"{task}-{robot}:{k}")
            for name in ("A", "B", "B5", "C", "D1", "D5", "D20", "E5"):
                p = report[name].get("prediction_error") or {}
                q = (p.get("q") or {}).get("max")
                print(f"  {name:4s} " + (f"q error at T max {q:.2e} rad" if q is not None
                                         else "exact") +
                      ("" if name.startswith("E") else
                       f"; {report[name]['status']}, events {report[name]['events']}"))
    if args.out:
        with open(args.out, "w") as f:
            json.dump(out, f, indent=1, sort_keys=True)
            f.write("\n")
    print("checks: " + ("all pass" if not failed else "FAILED " + ", ".join(failed)))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
