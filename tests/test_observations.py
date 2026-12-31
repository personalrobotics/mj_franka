"""Observation mode of mf.Mpc (docs/observations.md, #103), from an installed wheel, on the
deterministic clock. The checks were declared before the first run.

    python tests/test_observations.py <report.json>

Every run is docs/plate.md's sprung-plate task (mj_franka.examples.plate), pressed into contact and
then planned through mf.Mpc with prediction="observed", on the Panda and the FR3. The scene also
has a canary: a mocap body whose pose in the executor's world is set to a sentinel value that no
model default, physics or record holds. The planner and the estimator are Python; the executor and
the sensor are native.

  estimate    mf.estimate is a pure function of the record and its inputs: the same arguments give
              the same checkpoint bitwise. From a zero-delay, noise-free record with the plate's
              joint supplied from the oracle, its arm, hand and plate joints, time and controller
              and control blocks equal the oracle's x(k) bitwise, and its warm start is zero. It
              refuses the arm's own joint, a wrong size, a non-finite value and a camera entry.
  ideal       zero delay, no noise, a camera every tick: every handoff has fresh evidence and
              switches; the records' ticks equal the requests' k; no history; the prediction at T
              is within 1e-9 rad and 1e-6 rad/s of the oracle's x(T) (numerical replay: the cold
              warm start), reported.
  history     a 5 ms delay for the arm's records and the camera's: each request's record is from
              k - 5, its history is the 5 commands the executor applied over [k - 5, k), by the
              tick log's ids, bitwise, and each handoff compares a record measured at T - 5
              (fresh) within 1e-9 rad and 1e-6 rad/s of the prediction at that tick: the history
              advanced the estimate exactly but for the cold warm start; the handoffs switch.
  hidden      non-interference: run B delivers run A's records (ObservationModel.recorded) while
              its truth differs (a 15 N push on the plate that the records do not show). Every
              request (record, history, committed, estimate, checkpoint, start), plan, event and
              decision of B equals A's bitwise, while the two oracles differ. The same pair in
              exact mode differs at a request. The canary's sentinel appears in nothing the
              planner can reach in observation mode (requests, records, events, decisions), and
              does appear in exact mode's requests.
  withheld    during an observation-mode run, oracle() and ticks() raise RuntimeError; after it,
              both return, and the oracle holds x(k) and x(T) per switched decision.
  stale       the records measured over [326, 356) are dropped, around decision 6's handoff at
              tick 350: that handoff has no fresh record within 10 ms and is refused (invalid,
              stale, evidence none); decision 7, due then, is deferred once (deferred, stale),
              issued at 356 from the first record after the gap, and its plan switches: the
              stale state is caught, and the next valid record recovers.
  repeated    with lead 5 ms and the records over (295, 300] dropped, decision 5's handoff at 300
              has only its estimate's own record (295): refused (invalid, stale, repeated).
  bodies      a 33 ms camera 50 ms late: the plate's frame predates each prediction, so it is not
              compared (bodies_unchecked 1) and the arm decides; with a camera every tick and no
              delay it is compared (0).
  clock       a one-record forward timestamp glitch is discarded (verdict clock) and the run goes
              on; a persistent 20-period step makes every later record clock, the requests are
              deferred, and once the plan runs out the run ends unobserved, under hold.
  mismatch    a persistent 8 N push along x on the hand that the planner's model lacks: three drift
              refusals in a row, the third with reason mismatch, end the run mismatch through the
              control's stop.
  ids         every refusal and deferral names a record that arrived with that id and tick, and the
              command the tick log shows executing at its tick (at the tick the run stopped on,
              the command due there).
  requests    the same task planned from a requests() loop with the estimator: the same events as
              planner= gives.
  tick        observation mode on Controller's 10 ms tick with the default ObservationModel and
              ObservationPolicy, no camera bodies: the run is accepted and its handoffs switch
              (the camera's default 33 ms period, unused without a camera body, is not converted).
  gil         the real-time clock: a Python thread holds the GIL for 1 s while decision 3 is
              planned. The executor ticks through the stall and every arm record arrives at its
              tick (one per tick, none missing, none clock); decision 3 is refused as late at its
              delivery, after its handoff; the planner resumed at least 0.9 s after the stall
              began. Only pass or fail is reported (the run's ticks depend on the host).

The report holds no wall time: two runs on one host are byte-identical. Exits 1 if any check
failed.
"""

import argparse
import json
import sys
import threading
import time

import mujoco
import numpy as np

import mj_franka as mf
from mj_franka.examples import plate as task

ROBOTS = ("panda", "fr3")
SENTINEL = 7.0123456789012345  # the canary's x in the executor's world, m
LEAD, PERIOD, DT = 0.05, 0.05, 0.001
INITIAL = 100
CHECK = dict(q=2e-3, dq=5e-2)


def setup(robot):
    """The plate scene with a canary, pressed into contact; the parent's canary at the sentinel."""
    spec_of = mf.models.spec

    def with_canary(r):
        spec = spec_of(r)
        spec.worldbody.add_body(name="canary", mocap=True, pos=[0.0, 0.0, -5.0])
        return spec

    mf.models.spec = with_canary
    try:
        home, model, data, control = task.setup(robot)
    finally:
        mf.models.spec = spec_of
    pressed, _ = task.press(control, data)
    data.mocap_pos[0] = [SENTINEL, 0.0, -5.0]
    parent = control.capture(data)
    initial = task.candidates(pressed["target"][-1], 0, np.array([0.0]))[0, :INITIAL]
    env = dict(robot=robot, model=model, control=control, parent=parent, initial=initial,
               pool=mf.make_pool(control, workers=4), joint=model.joint("plate_x").id,
               plate=model.body("plate").id, hand=model.body("hand").id)
    b = env["plate"]
    rot = np.zeros(9)
    mujoco.mju_quat2Mat(rot, model.body_quat[b])
    env["axis"] = rot.reshape(3, 3) @ model.jnt_axis[env["joint"]]  # the slide, in world axes
    env["p0"] = model.body_pos[b].copy()
    return env


def estimator_for(env):
    """The application's estimate: the plate's slide from the newest camera frame (none: decline)."""
    def estimate(record):
        frame = record.bodies[0]
        if not frame.valid:
            return None
        x = float(np.dot(frame.position - env["p0"], env["axis"]))
        v = float(np.dot(frame.velocity[:3], env["axis"]))
        return mf.estimate(env["control"], record, joints={"plate_x": (x, v)})
    return estimate


def run(env, *, prediction="observed", sensor=None, policy=None, check=None, lead=LEAD,
        faults=None, max_ticks=800, loop=False, probe=None):
    """One run; everything the planner saw and answered, and the logs."""
    requests, plans = [], {}
    pool = env["pool"]

    def plan(request):
        requests.append(request)
        targets = task.candidates(request.committed[-1], request.handoff, task.DELTAS[::3])
        batch = pool.rollout(request.checkpoint, targets, trace=["load"], children=False)
        best = batch.select(task.force_error(batch))
        plans[request.decision] = None if best is None else targets[best]
        return plans[request.decision]

    observed = prediction == "observed"
    if observed and sensor is None:
        sensor = mf.ObservationModel(bodies=["plate"], body_period=DT, body_delay=0.0)
    kw = dict(lead=lead, period=PERIOD, horizon=task.HORIZON * DT, fallback="hold",
              prediction=prediction, clock=mf.MpcClock.DETERMINISTIC, delay=DT,
              max_ticks=max_ticks, _faults=faults)
    if observed:
        kw.update(observe=sensor, policy=policy or mf.ObservationPolicy(),
                  estimator=estimator_for(env),
                  check=check or mf.HandoffCheck(**CHECK))
    mpc = mf.Mpc(env["control"], planner=None if loop else plan, **kw)
    mpc.start(env["parent"], env["initial"])
    obs, withheld = [], {"oracle": None, "ticks": None}
    if loop:
        for request in mpc.requests():
            commands = plan(request)
            if commands is None:
                mpc.decline(request)
            else:
                mpc.submit(request, commands)
    while True:
        ended = mpc.wait(0.02)
        if observed:
            obs += mpc.observations()
            if not ended and withheld["oracle"] is None:
                for name, call in (("oracle", mpc.oracle), ("ticks", mpc.ticks)):
                    try:
                        call()
                        withheld[name] = False
                    except RuntimeError:
                        withheld[name] = True
        if ended:
            break
    if not mpc.wait_planner(60.0):  # plan() uses env["pool"], which the next run reuses (#219)
        raise RuntimeError("the planner did not return within 60 s of the run's end")
    if observed:
        obs += mpc.observations()
    ticks, events, decisions = mpc.ticks(), mpc.events(), mpc.decisions()
    return dict(mpc=mpc, requests=requests, plans=plans, obs=obs, ticks=ticks, events=events,
                decisions=decisions, status=mpc.status.name.lower(), dropped=mpc.dropped,
                oracle=mpc.oracle() if observed else [], withheld=withheld)


def kinds(r):
    return [mf.MpcEventKind(int(k)).name.lower() for k in r["events"]["kind"]]


def event_rows(r):
    """Each event as a tuple of every field (for equality and the report)."""
    e = r["events"]
    return [tuple([mf.MpcEventKind(int(e["kind"][i])).name.lower(),
                   mf.MpcReason(int(e["reason"][i])).name.lower(),
                   mf.MpcEvidence(int(e["evidence"][i])).name.lower()] +
                  [int(e[k][i]) for k in ("decision", "tick", "handoff", "record", "measured",
                                          "bodies_unchecked")] +
                  [int(x) for x in e["command"][i]] +
                  [float(e[k][i]) for k in ("q_error", "dq_error", "position_error")])
            for i in range(len(e["kind"]))]


def arrays_of(x):
    """The float values of a request, record, outcome or log, flattened."""
    out = []
    if isinstance(x, mf.Checkpoint):
        out += [np.asarray(x.world), np.asarray(x.controller), np.asarray(x.control),
                np.asarray(x.extra)]
    elif isinstance(x, mf.ObservationRecord):
        out += [x.q, x.dq, x.finger_q, x.finger_dq, x.load] + arrays_of(x.host)
        for b in x.bodies:
            out.append(b.values)
    elif isinstance(x, mf.PlanRequest):
        for v in (x.observed, x.record, x.checkpoint, x.estimate):
            if v is not None:
                out += arrays_of(v)
        for v in (x.committed, x.history):
            if v is not None:
                out.append(np.asarray(v))
        s = x.start
        out += [s.q, s.dq, s.ee, s.load]
    elif isinstance(x, dict):
        for v in x.values():
            if isinstance(v, np.ndarray) and v.dtype.kind == "f":
                out.append(v)
    return [np.asarray(a, dtype=np.float64).ravel() for a in out]


def same_bits(a, b):
    """Bitwise equality of two arrays (a NaN equals the same NaN)."""
    a, b = np.asarray(a), np.asarray(b)
    return a.shape == b.shape and a.dtype == b.dtype and a.tobytes() == b.tobytes()


def has_sentinel(things):
    return any(np.any(a == SENTINEL) for t in things for a in arrays_of(t))


def same_request(a, b):
    def ck(x, y):
        return (x is None and y is None) or (x is not None and y is not None and all(
            same_bits(p, q) for p, q in zip(arrays_of(x), arrays_of(y))))
    return (a.decision == b.decision and a.tick == b.tick and a.handoff == b.handoff
            and a.record.id == b.record.id and a.record.tick == b.record.tick
            and ck(a.record, b.record) and ck(a.estimate, b.estimate)
            and ck(a.checkpoint, b.checkpoint)
            and same_bits(np.asarray(a.history), np.asarray(b.history))
            and same_bits(np.asarray(a.committed), np.asarray(b.committed))
            and all(same_bits(p, q) for p, q in zip(arrays_of(a)[-4:], arrays_of(b)[-4:])))


def oracle_at(r, decision, tick):
    for d, t, state in r["oracle"]:
        if d == decision and t == tick:
            return state
    return None


def joints_of(model, ck):
    d = mujoco.MjData(model)
    mujoco.mj_setState(model, d, np.asarray(ck.world), mujoco.mjtState.mjSTATE_INTEGRATION)
    return d


def check_estimate(env, ideal):
    model, control = env["model"], env["control"]
    req = ideal["requests"][1]
    truth = oracle_at(ideal, req.decision, req.tick)
    d = joints_of(model, truth)
    j = env["joint"]
    qa, va = model.jnt_qposadr[j], model.jnt_dofadr[j]
    a = mf.estimate(control, req.record, joints={"plate_x": (d.qpos[qa], d.qvel[va])})
    b = mf.estimate(control, req.record, joints={"plate_x": (d.qpos[qa], d.qvel[va])})
    e = joints_of(model, a)
    same_parts = (same_bits(e.qpos, d.qpos) and same_bits(e.qvel, d.qvel)
                  and e.time == d.time
                  and same_bits(np.asarray(a.controller), np.asarray(truth.controller))
                  and same_bits(np.asarray(a.control), np.asarray(truth.control)))
    refusals = 0
    for bad in ({"joint1": (0.0, 0.0)}, {"plate_x": ([0.0, 0.0], 0.0)},
                {"plate_x": (float("nan"), 0.0)}):
        try:
            mf.estimate(control, req.record, joints=bad)
        except ValueError:
            refusals += 1
    camera = next(o for o in ideal["obs"] if not o.arm)
    try:
        mf.estimate(control, camera)
    except ValueError:
        refusals += 1
    return {"pure": all(same_bits(p, q) for p, q in zip(arrays_of(a), arrays_of(b))),
            "same_as_oracle": bool(same_parts),
            "warm_start_zero": bool(not np.any(e.qacc_warmstart)),
            "refusals": refusals}, (refusals == 4)


def executed_commands(r, env):
    """The command the executor applied at each tick, from the tick log's (decision, index)."""
    W = np.asarray(env["initial"]).reshape(len(env["initial"]), -1)
    plans = {0: W}
    for n, c in r["plans"].items():
        if c is not None:
            plans[n] = np.asarray(c).reshape(len(c), -1)
    out = {}
    for t, n, i in zip(r["ticks"]["tick"], r["ticks"]["decision"], r["ticks"]["index"]):
        p = plans[int(n)]
        out[int(t)] = p[min(int(i), len(p) - 1)]
    return out


def ids_ok(r):
    arrived = {(o.id, o.tick) for o in r["obs"] if o.arm}
    at = {int(t): (int(n), int(i)) for t, n, i in
          zip(r["ticks"]["tick"], r["ticks"]["decision"], r["ticks"]["index"])}
    ok, n = True, 0
    for row in event_rows(r):
        kind, reason = row[0], row[1]
        if reason == "none":
            continue
        n += 1
        tick, rec, measured, cmd = row[4], row[6], row[7], (row[9], row[10])
        ok &= rec < 0 or (rec, measured) in arrived
        # the command executing at that tick, or, at the tick the run stopped on, the one due
        last = int(r["ticks"]["tick"][-1])
        due = at.get(tick) if tick <= last else (at[last][0], at[last][1] + 1) if tick == last + 1 else None
        ok &= due == cmd
    return ok, n


def robot_checks(robot):
    env = setup(robot)
    checks, out = {}, {}
    base = dict(sensor=None)

    # ideal: zero delay, every frame
    ideal = run(env, **base)
    ev = event_rows(ideal)
    switched = [e for e in ev if e[0] == "switched"]
    q_err = max(e[11] for e in switched)
    dq_err = max(e[12] for e in switched)
    checks["ideal"] = (len(switched) >= 10 and all(e[2] == "fresh" for e in switched)
                       and all(r.record.tick == r.tick and len(np.asarray(r.history)) == 0
                               for r in ideal["requests"])
                       and q_err <= 1e-9 and dq_err <= 1e-6 and ideal["dropped"] == 0)
    out["ideal"] = {"switched": len(switched), "q_error_max": q_err, "dq_error_max": dq_err,
                    "status": ideal["status"]}
    out["estimate"], checks["estimate"] = check_estimate(env, ideal)
    checks["estimate"] = checks["estimate"] and all(out["estimate"][k] for k in
                                                    ("pure", "same_as_oracle", "warm_start_zero"))

    # withheld
    w = ideal["withheld"]
    checks["withheld"] = (w["oracle"] is True and w["ticks"] is True
                          and all(oracle_at(ideal, e[3], e[4]) is not None for e in switched))
    out["withheld"] = {k: v for k, v in w.items()}

    # history
    delayed = run(env, sensor=mf.ObservationModel(delay=0.005, bodies=["plate"],
                                                  body_period=DT, body_delay=0.005))
    applied = executed_commands(delayed, env)
    hist_ok = all(r.record.tick == r.tick - 5 and same_bits(
        np.asarray(r.history).reshape(5, -1), np.array([applied[r.tick - 5 + j] for j in range(5)]))
        for r in delayed["requests"])
    ev = event_rows(delayed)
    dq_err = max(e[12] for e in ev)
    q_err = max(e[11] for e in ev)
    checks["history"] = (hist_ok and all(e[2] == "fresh" and e[7] == e[4] - 5 for e in ev)
                         and kinds(delayed).count("switched") >= 10
                         and q_err <= 1e-9 and dq_err <= 1e-6)
    out["history"] = {"requests": len(delayed["requests"]), "q_error_max": q_err,
                      "dq_error_max": dq_err, "events": sorted(set(kinds(delayed)))}

    # hidden: non-interference and the canary
    a = run(env, sensor=mf.ObservationModel(delay=0.005, bodies=["plate"], body_period=0.002,
                                            body_delay=0.004,
                                            noise={"q": 1e-5 * np.sin(np.arange(7000)[:, None]
                                                                      + np.arange(7))}))
    plate_push = (env["plate"], [15.0, 0.0, 0.0], 150, 800)
    b = run(env, sensor=mf.ObservationModel.recorded(a["obs"], bodies=["plate"]),
            policy=mf.ObservationPolicy(latency=0.005), faults=plate_push)
    same = (len(a["requests"]) == len(b["requests"]) and all(
        same_request(x, y) for x, y in zip(a["requests"], b["requests"]))
            and event_rows(a) == event_rows(b)
            and all(same_bits(a["decisions"][k], b["decisions"][k]) for k in a["decisions"]
                    if not k.startswith("wall"))
            and all((a["plans"][n] is None and b["plans"][n] is None)
                    or same_bits(a["plans"][n], b["plans"][n]) for n in a["plans"]))
    truths_differ = any(not same_bits(np.asarray(x[2].world), np.asarray(y[2].world))
                        for x, y in zip(a["oracle"], b["oracle"]))
    ea = run(env, prediction="exact")
    eb = run(env, prediction="exact", faults=plate_push)
    exact_differ = any(not same_bits(np.asarray(x.checkpoint.world),
                                          np.asarray(y.checkpoint.world))
                       for x, y in zip(ea["requests"], eb["requests"]))
    reach = a["requests"] + a["obs"] + [a["events"], a["decisions"]]
    canary_hidden = not has_sentinel(reach)
    canary_exact = has_sentinel(ea["requests"])
    checks["hidden"] = same and truths_differ and exact_differ and canary_hidden and canary_exact
    out["hidden"] = {"requests": len(a["requests"]), "same": same, "truths_differ": truths_differ,
                     "exact_differ": exact_differ, "canary_hidden": canary_hidden,
                     "canary_in_exact": canary_exact}

    # stale, then recovered: records measured over [326, 356) dropped, around decision 6's handoff
    # at 350 (requested at 300)
    drop = np.zeros(2000, bool)
    drop[326:356] = True
    stale = run(env, sensor=mf.ObservationModel(drop=drop, bodies=["plate"], body_period=DT,
                                                body_delay=0.0))
    ev = event_rows(stale)
    refused = [e for e in ev if e[0] == "invalid" and e[4] == 350]
    deferred = [e for e in ev if e[0] == "deferred"]
    after = [r for r in stale["requests"] if r.tick > 300]
    recovered = after and after[0].tick == 356 and after[0].record.tick == 356 and any(
        e[0] == "switched" and e[3] == after[0].decision for e in ev)
    checks["stale"] = bool(refused and refused[0][1:3] == ("stale", "none") and recovered
                           and len(deferred) == 1 and deferred[0][1:3] == ("stale", "none")
                           and deferred[0][4] == 350)
    out["stale"] = {"refused": [list(e[:11]) for e in refused],
                    "deferred": [list(e[:11]) for e in deferred],
                    "recovered_request": after[0].tick if after else None}

    # repeated evidence: lead 5 ms (requests at 95, 145, ...), records measured over (295, 300]
    # dropped: decision 5's handoff at 300 has only its estimate's own record
    drop = np.zeros(2000, bool)
    drop[296:301] = True
    rep = run(env, lead=0.005, sensor=mf.ObservationModel(drop=drop, bodies=["plate"],
                                                          body_period=DT, body_delay=0.0))
    ev = event_rows(rep)
    at = [e for e in ev if e[4] == 300 and e[0] in ("invalid", "switched")]
    checks["repeated"] = bool(at and at[0][:3] == ("invalid", "stale", "repeated")
                              and at[0][7] == 295)
    out["repeated"] = [list(e[:11]) for e in at]

    # bodies outside and inside the predicted trajectory
    slow = run(env, sensor=mf.ObservationModel(bodies=["plate"], body_period=0.033,
                                               body_delay=0.05),
               check=mf.HandoffCheck(**CHECK, bodies=["plate"], position=1e-3, orientation=1e-2))
    fast = run(env, check=mf.HandoffCheck(**CHECK, bodies=["plate"], position=1e-3,
                                          orientation=1e-2))
    hs = [e for e in event_rows(slow) if e[0] in ("switched", "invalid")]
    hf = [e for e in event_rows(fast) if e[0] in ("switched", "invalid")]
    checks["bodies"] = bool(hs and all(e[8] == 1 for e in hs) and hf
                            and all(e[8] == 0 and e[0] == "switched" for e in hf)
                            and any(e[0] == "switched" for e in hs))
    out["bodies"] = {"slow_unchecked": sorted({e[8] for e in hs}),
                     "fast_unchecked": sorted({e[8] for e in hf}),
                     "slow_events": sorted(set(kinds(slow)))}

    # clock: a glitch, then a persistent step
    glitch = np.zeros(2000, np.int64)
    glitch[400] = 3
    g = run(env, sensor=mf.ObservationModel(clock=glitch, bodies=["plate"], body_period=DT,
                                            body_delay=0.0))
    clock_records = [o.id for o in g["obs"] if o.arm and o.verdict == mf.ObservationVerdict.CLOCK]
    step = np.zeros(4000, np.int64)
    step[400:] = -20
    s = run(env, sensor=mf.ObservationModel(clock=step, bodies=["plate"], body_period=DT,
                                            body_delay=0.0), max_ticks=3000)
    checks["clock"] = (clock_records == [401] and g["status"] == "exhausted"
                       and s["status"] == "unobserved" and "deferred" in kinds(s))
    out["clock"] = {"glitch_clock_records": clock_records, "glitch_status": g["status"],
                    "step_status": s["status"],
                    "step_ticks": int(s["ticks"]["tick"][-1]) + 1}

    # mismatch: an unmodeled push on the hand
    m = run(env, faults=(env["hand"], [8.0, 0.0, 0.0], 300, 4000), max_ticks=2000)
    ev = [e for e in event_rows(m) if e[0] == "invalid"]
    checks["mismatch"] = (m["status"] == "mismatch" and len(ev) >= 3
                          and [e[1] for e in ev[-3:]] == ["drift", "drift", "mismatch"])
    out["mismatch"] = {"status": m["status"], "refusals": [list(e[:11]) for e in ev]}

    # ids, over every run with refusals
    okn = [ids_ok(r) for r in (stale, rep, g, s, m)]
    checks["ids"] = all(o for o, _ in okn) and sum(n for _, n in okn) >= 5
    out["ids"] = {"refusals_checked": sum(n for _, n in okn)}

    # requests() with the estimator
    loop = run(env, loop=True)
    checks["requests"] = event_rows(loop) == event_rows(ideal)
    checks["tick"], out["tick"] = check_tick(robot)
    checks["gil"] = check_gil(env)
    return checks, out


def check_tick(robot):
    """Observation mode on Controller's 10 ms tick, every sensor and policy default, no camera."""
    model = mujoco.MjModel.from_xml_path(str(mf.models.path(robot)))
    panda = mf.Panda(model, mf.models.config(robot))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)
    control, q, H = mf.Controller(panda), data.qpos[:7].copy(), 100
    control.reset(q)
    for _ in range(3):
        control.tick(data, q)
    mpc = mf.Mpc(control, planner=lambda r: np.repeat(np.asarray(r.committed)[-1:], H, axis=0),
                 lead=0.05, period=0.05, horizon=H * 0.01, fallback="hold",
                 prediction="observed", observe=mf.ObservationModel(),
                 policy=mf.ObservationPolicy(), estimator=lambda r: mf.estimate(control, r),
                 check=mf.HandoffCheck(**CHECK), clock=mf.MpcClock.DETERMINISTIC, delay=0.01,
                 max_ticks=300)
    mpc.start(mf.Checkpoint.capture(panda, data, control), np.repeat(q[None], H, 0))
    mpc.wait()
    k = [mf.MpcEventKind(int(x)).name.lower() for x in mpc.events()["kind"]]
    out = {"status": mpc.status.name.lower(), "switched": k.count("switched"), "events": len(k)}
    return out["switched"] >= 5 and out["switched"] == out["events"], out


def check_gil(env):
    """Observation mode on the real-time clock, with the GIL held for 1 s by another thread."""
    lead, H = 0.2, 1000
    go, stall = threading.Event(), {}

    def plan(request):
        if request.decision == 3:
            go.set()  # the main thread takes the GIL while this decision is planned
            time.sleep(0.05)  # releases it; returns once this thread has it again
            stall["resumed"] = time.perf_counter()
        return np.repeat(np.asarray(request.committed)[-1:], H, axis=0)

    mpc = mf.Mpc(env["control"], planner=plan, lead=lead, horizon=H * DT, fallback="hold",
                 prediction="observed", observe=mf.ObservationModel(bodies=["plate"],
                                                                    body_period=DT,
                                                                    body_delay=0.0),
                 policy=mf.ObservationPolicy(), estimator=estimator_for(env),
                 check=mf.HandoffCheck(**CHECK), max_ticks=2500)
    before = time.perf_counter()
    mpc.start(env["parent"], env["initial"])
    after = time.perf_counter()
    old = sys.getswitchinterval()
    sys.setswitchinterval(10.0)  # keep the GIL once taken: no forced handoff to the planner
    if go.wait(10.0):
        stall["begin"] = time.perf_counter()
        x = 0
        while time.perf_counter() < stall["begin"] + 1.0:
            x += 1
        stall["end"] = time.perf_counter()
    sys.setswitchinterval(old)
    obs = []
    while not mpc.wait(0.05):
        obs += mpc.observations()
    obs += mpc.observations()
    if "begin" not in stall:
        return False
    T, E = mpc.ticks(), mpc.events()
    lo, hi = int((stall["begin"] - before) * 1e9), int((stall["end"] - after) * 1e9)
    inside = T["wall_ns"][(T["wall_ns"] >= lo) & (T["wall_ns"] <= hi)]
    arm = sorted(o.tick for o in obs if o.arm)
    every = (arm == list(range(arm[0], arm[0] + len(arm))) and len(arm) >= len(T["tick"]) - 1
             and all(o.verdict == mf.ObservationVerdict.ACCEPTED for o in obs if o.arm))
    ev = {int(n): (mf.MpcEventKind(int(k)), int(t), int(h))
          for n, k, t, h in zip(E["decision"], E["kind"], E["tick"], E["handoff"])}
    late = 3 in ev and ev[3][0] == mf.MpcEventKind.LATE and ev[3][1] > ev[3][2]
    held = stall.get("resumed", 0.0) - stall["begin"]
    print(f"gil: Python held the GIL {stall['end'] - stall['begin']:.3f} s; the executor ran "
          f"{len(inside)} ticks inside it; {len(arm)} arm records, every tick: {every}; "
          f"decision 3 {ev.get(3, ('?',))[0]!s}; the planner resumed after {held:.3f} s")
    return bool(len(inside) > 0 and every and late and held >= 0.9 and mpc.dropped == 0)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("report")
    args = ap.parse_args()
    report, failed = {"mujoco": mujoco.__version__}, []
    for robot in ROBOTS:
        checks, out = robot_checks(robot)
        report[robot] = {"checks": checks, "results": out}
        for k, v in checks.items():
            print(f"{robot:6s} {k:10s} {'ok' if v else 'FAILED'}")
            if not v:
                failed.append(f"{robot}:{k}")
    with open(args.report, "w") as f:
        json.dump(report, f, indent=1, sort_keys=True, default=float)
        f.write("\n")
    if failed:
        print("FAILED:", ", ".join(failed))
        sys.exit(1)
    print("all checks passed")


if __name__ == "__main__":
    main()
