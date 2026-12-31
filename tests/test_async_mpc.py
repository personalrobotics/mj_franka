"""mj_franka.Mpc, the task-independent executor with a planner in Python (docs/async_mpc.md, #102),
from an installed wheel. The checks and their tolerances were declared before the first run.

    python tests/test_async_mpc.py <report.json> --cpp mpc-handoff.json

--cpp is the log of the C++ example examples/downstream/mpc_handoff (SphereMpc's runs; CI builds
it against the same sources and runs it first).

Deterministic correctness (the deterministic clock):
  sphere     #38's sphere reach planned in Python: SphereMpc.candidates' arcs (the native ones:
             NumPy's, tests/mpc_reference.py's, differ in the last bits, and contact amplifies
             that past 1e-6 in the scores on Linux x86-64), rolled out with make_pool's pool from
             request.checkpoint, scored in NumPy and chosen with
             batch.select, on the deterministic clock as mpc_handoff's nominal run, ended by
             max_ticks at SphereMpc's goal tick. Against the C++ log: the same status ticks, the
             same events (kind, decision, tick, handoff, delivery, state errors), and at every
             decision the same observation and handoff ticks, winner and stop and stall
             rejections, with every score within 1e-9. Within the run: x̂(T) (request.start and
             handoff_time) equals the executor's state at T (the tick log's row at T - 1)
             bitwise, and every switched plan's executed ticks equal its rollout's trace bitwise.
  planner    planner='s answers: None declines (no_winner, the next request at that tick); an
             exception with on_error="stop" ends the run error and wait() re-raises it; with
             "continue" the decision is error and the next request, at that tick, switches. Times
             that are not whole periods, a missing fallback and a real-time delay are refused.
  ownership  requests(), submit and decline from the caller's thread: changing a submitted array
             after submit changes nothing (each switched plan executes the rollout of the
             commands as submitted, bitwise); every request is unchanged after its decision
             resolved and after the Mpc is destroyed, and its checkpoint is still a parent.
Every control, on the Panda and the FR3 (each model with a table under the hand and a free box
that touches nothing):
  controls   on Controller, Motion, CartesianMotion, TorqueControl, JointImpedance and
             CartesianImpedance, three decisions switch at their handoffs, each plan a smooth
             continuation of the committed commands in the control's Python form; every executed
             tick (a trace of every group the kernel has, with the bodies group) equals its
             plan's rollout row bitwise, on make_pool's pool from request.checkpoint, and the tick
             log's columns are the rollout's. The executor's control was restored once, at start,
             and never at a switch (a count the binding exposes for this check).
  precedence a press onto the table ends the run reflex (not on CartesianImpedance, which
             mpc_checks covers). terminate=stop_in_region on the hand, entered first at the
             reflex's step, loses to it: reflex, reason 0, as many ticks; entered at the tick
             before, it ends the run terminated there, reason 7, final_result judge.
  bodies     HandoffCheck(bodies=...) with the tests' force on the box in the executor's world
             alone: mpc_controls' push and strike cases, from Python (invalid with the box
             checked, its position error reported; switched without it or within tolerances; a
             strike invalid with velocity compared, switched without).
  refusals   hold with TorqueControl, Motion and CartesianMotion and a motion with an external
             torque at construction; under hold, a JointImpedance plan ending with dq_d not zero
             at submit (the run is then the same as without it) and at start; a wrong shape; a
             non-control (TypeError).
Shutdown without the planner, on both clocks:
  abandoned  a planner= blocked in plan(): stop() and wait(1.0) end the executor; nothing it then
             submits becomes active. wait_planner(0.0) and (0.05) then return False within 0.5 s,
             and once plan() returns, wait_planner(2.0) returns True with the thread ended (#219).
             Its request is whole after the Mpc is destroyed. Destruction alone ends the executor within 1 s while plan() is blocked. A
             requests() loop blocked likewise gets ENDED from its late submit, and its loop ends.
  exit       a subprocess whose planner= never returns, with no stop(), exits 0 within 10 s of its
             last statement, and the executor has ended (stopped) by then: the atexit hook. The
             planner blocks in Python, or loops on one-period rollouts (each releases the GIL and
             takes it back) through finalization, which then releases the GIL to flush stdout:
             exit 0 with no "terminate called" on stderr, three times.
GIL independence (the real-time clock; functional, whatever the host's speed):
  gil        a Python thread holds the GIL for 1 s while the planner plans decision 3. The
             executor ticks through the stall; decision 3 is refused as late at its delivery,
             after its handoff, and the committed commands continue through that handoff with no
             switch; decision 4 is requested at that tick and switches at its handoff, or is
             refused as late with the committed commands continuing through its handoff. The
             planner's own sleep returns at least 0.9 s after the stall began (the GIL was held).

The report holds no wall time and no real-time tick: two runs on one host are byte-identical.
Times are printed. Exits 1 if any check failed.
"""

import argparse
import gc
import json
import subprocess
import sys
import textwrap
import threading
import time
from pathlib import Path

import mujoco
import numpy as np

import mj_franka as mf
from mj_franka import hardware


FAILURES = []
DET = mf.MpcClock.DETERMINISTIC
RT = mf.MpcClock.REAL_TIME
K = mf.MpcEventKind


def check(ok, what):
    if not ok:
        FAILURES.append(what)
        print(f"  FAIL {what}")
    return bool(ok)


def cat(parts):
    return {k: np.concatenate([p[k] for p in parts]) for k in parts[0]} if parts else {}


def ended(mpc, timeout):
    """mpc.wait(timeout), with the planner's error that ended the run left for the caller."""
    try:
        return mpc.wait(timeout)
    except Exception:
        return True


def drain(mpc, until=None, timeout=120.0):
    """Drain the logs until the run ends (or until(events): then stop it). Bounded: a run still
    going after timeout is stopped, and that is a failure."""
    ticks, events, decisions = [], [], []

    def once():
        ticks.append(mpc.ticks())
        events.append(mpc.events())
        decisions.append(mpc.decisions())

    t0 = time.perf_counter()
    while not ended(mpc, 0.01):
        once()
        if until and until(cat(events)):
            mpc.stop()
        if not check(time.perf_counter() - t0 < timeout, f"a run did not end in {timeout} s"):
            mpc.stop()
            ended(mpc, 1.0)
            break
    once()
    check(mpc.dropped == 0, "a log dropped entries")
    return cat(ticks), cat(events), cat(decisions)


def digest(T):
    """FNV-1a over every tick's tick, decision, index, flags and row."""
    rec = np.zeros(len(T["tick"]), dtype=[("tick", "<i8"), ("decision", "<i8"), ("index", "<i8"),
                                          ("flags", "<u4"), ("row", "<f8", T["row"].shape[1])])
    for k in ("tick", "decision", "index", "flags", "row"):
        rec[k] = T[k]
    h = 1469598103934665603
    for b in rec.tobytes():
        h = ((h ^ b) * 1099511628211) & 0xFFFFFFFFFFFFFFFF
    return f"{h:016x}"


def executed_equal(T, n, handoff, trace):
    """Decision n's executed ticks (from its handoff, while it is active) equal its rollout's trace
    rows bitwise."""
    rows = np.flatnonzero((T["decision"] == n) & (T["tick"] >= handoff))
    i = T["index"][rows]
    ok = len(rows) > 0 and T["tick"][rows[0]] == handoff and (i == np.arange(len(i))).all()
    return bool(ok and np.array_equal(T["row"][rows], trace[i]))


class World:
    """The sphere scene, the Panda, a running CartesianImpedance with #38's gains at home, and
    #38's approach (1.5 s to the start, then 2 s holding it) as the initial commands."""

    def __init__(self):
        self.task = mf.SphereTask()
        self.panda = mf.Panda(mf.sphere_scene(self.task), mf.models.config("panda"))
        m = self.panda.model
        data = mujoco.MjData(m)
        mujoco.mj_resetDataKeyframe(m, data, m.key("home").id)
        mujoco.mj_forward(m, data)
        self.control = mf.CartesianImpedance(self.panda, mf.MpcConfig().impedance)
        self.control.start(data)
        self.parent = self.control.capture(data)
        self.T0 = self.control.forward(data.qpos[:7].copy())
        k = np.arange(1, 3501)
        f = np.sin(np.pi / 2 * np.minimum(k, 1500) / 1500) ** 2
        self.approach = np.tile(self.T0, (3500, 1, 1))
        self.approach[:, :3, 3] = self.T0[:3, 3] + f[:, None] * (np.array(self.task.start())
                                                                 - self.T0[:3, 3])

    def hold(self, request, n):
        """n commands holding the last committed target."""
        return np.repeat(request.committed[-1][None], n, 0)


# ---- the sphere, planned in Python ----

def sphere_cost(batch, task, start):
    """#38's score and rejections on the realized states (tests/mpc_reference.py's judge, in
    arrays): rejected 0 none, 1 stop, 2 stall."""
    goal = np.array(task.goal())
    n, valid = batch.periods, batch.valid
    ee = batch.series("ee")
    force = np.linalg.norm(batch.series("load")[..., 7:10], axis=-1)
    end = np.linalg.norm(ee[np.arange(len(n)), np.maximum(n - 1, 0)] - goal, axis=1)
    step = np.linalg.norm(np.diff(ee, axis=1), axis=-1)
    path = np.where(valid[:, 1:], step, 0.0).sum(1)
    mean_force = np.where(valid, force, 0.0).sum(1) / np.maximum(n, 1)
    score = end / 0.1 + task.w_contact * mean_force + task.w_motion * path
    stopped = batch.status != int(mf.RolloutStatus.COMPLETE)
    stall = (end > task.goal_tolerance) & (np.linalg.norm(start - goal) - end < task.stall)
    rejected = np.where(stopped, 1, np.where(stall, 2, 0))
    return score, rejected


def check_sphere(w, cpp):
    c = cpp["nominal"]
    task, lead = w.task, mf.MpcConfig().timing.lead
    pool = mf.make_pool(w.control, workers=mf.MpcConfig().workers, pin=False)
    arcs = mf.SphereMpc(w.panda, mf.MpcConfig()).candidates  # the generator only; never started
    mine = {}

    def plan(request):
        r0 = request.committed[-1, :3, 3]
        targets = arcs(r0)
        batch = pool.rollout(request.checkpoint, targets, trace=True)
        score, rejected = sphere_cost(batch, task, request.start.ee[:3, 3])
        best = batch.select(score, accept=rejected == 0)
        mine[request.decision] = {
            "tick": request.tick, "handoff": request.handoff, "reference": r0,
            "winner": -1 if best is None else int(best), "rejected": rejected, "score": score,
            "start_q": request.start.q, "start_time": request.start.time,
            "handoff_time": request.handoff_time,
            "trace": None if best is None else batch.trace[best].copy()}
        return None if best is None else targets[best]

    mpc = mf.Mpc(w.control, planner=plan, lead=lead * 0.001, horizon=task.horizon * 0.001,
                 fallback="hold", clock=DET, delay=mf.MpcConfig().default_delay_ticks * 0.001,
                 max_decisions=mf.MpcConfig().timing.max_decisions, max_ticks=c["ticks"])
    mpc.start(w.parent, w.approach)
    T, E, D = drain(mpc)
    status = mpc.status
    ok_status = check(status == mf.MpcStatus.EXHAUSTED and len(T["tick"]) == c["ticks"],
                      f"sphere: ended {status.name.lower()} after {len(T['tick'])} ticks, C++ "
                      f"{c['status']} after {c['ticks']}")
    # Events: the C++ log has no cancelled plan (SphereMpc ends at its goal).
    ev = [{"kind": K(int(E["kind"][i])).name.lower(), "generation": int(E["decision"][i]),
           "tick": int(E["tick"][i]), "handoff": int(E["handoff"][i]),
           "delivered": int(E["delivered"][i]), "q_error": float(E["q_error"][i]),
           "dq_error": float(E["dq_error"][i])}
          for i in range(len(E["kind"])) if E["kind"][i] != int(K.CANCELLED)]
    ok_events = check(ev == c["events"], "sphere: the events differ from the C++ log's")
    # Resolved decisions: those with an event other than stale or cancelled. (A run may end with
    # one outstanding, which either side may or may not have planned.)
    cd = {d["generation"]: d for d in c["decisions"]}
    resolved = sorted({e["generation"] for e in ev if e["kind"] != "stale"} |
                      {e["generation"] for e in c["events"] if e["kind"] != "stale"})
    worst, ref_worst, differ = 0.0, 0.0, []
    for n in resolved:
        a, b = mine.get(n), cd.get(n)
        same = a is not None and b is not None
        if same:
            same = (a["tick"] == b["snapshot"] and a["handoff"] == b["handoff"] and
                    a["winner"] == b["winner"] and a["rejected"].tolist() == b["rejected"])
            worst = max(worst, float(np.abs(a["score"] - np.array(b["score"])).max()))
            ref_worst = max(ref_worst, float(np.abs(a["reference"] - b["reference"]).max()))
        if not same:
            differ.append(n)
    ok_decisions = check(not differ and worst <= 1e-9,
                         f"sphere: decisions {differ} differ from the C++ log's; scores within "
                         f"{worst:.3g} (at most 1e-9)")
    # Within the run: the prediction at T, and the executed prefixes.
    switched = [(int(n), int(t)) for k, n, t in zip(E["kind"], E["decision"], E["tick"])
                if k == int(K.SWITCHED)]
    tick_at = {int(t): i for i, t in enumerate(T["tick"])}
    q_cols = slice(1, 8)
    pred_bad, exec_bad = [], []
    for n, t in switched:
        a = mine[n]
        row = T["row"][tick_at[t - 1]]
        if not (np.array_equal(row[q_cols], a["start_q"]) and row[0] == a["start_time"] and
                a["handoff_time"] == a["start_time"]):
            pred_bad.append(n)
        if not executed_equal(T, n, t, a["trace"]):
            exec_bad.append(n)
    ok_within = check(switched and not pred_bad and not exec_bad,
                      f"sphere: x̂(T) differs from the executor's state at T for {pred_bad}; "
                      f"executed ticks differ from the rollout for {exec_bad}")
    counts = {k.name.lower(): int((E["kind"] == int(k)).sum()) for k in (K.SWITCHED, K.CANCELLED)}
    print(f"sphere: {status.name.lower()} after {len(T['tick'])} ticks (C++ {c['status']} after "
          f"{c['ticks']}); {len(mine)} decisions planned in Python, {counts['switched']} switched, "
          f"{counts['cancelled']} cancelled at the end; {len(resolved)} resolved; events {'equal' if ok_events else 'DIFFER'}"
          f"; winners, rejections and ticks {'equal' if not differ else 'DIFFER'}, scores within "
          f"{worst:.3g}, references within {ref_worst:.3g} m; x̂(T) and every executed prefix "
          f"{'bitwise equal' if ok_within else 'DIFFER'}")
    return {"status": status.name.lower(), "ticks": len(T["tick"]), "digest": digest(T),
            "resolved": len(resolved), "switched": counts["switched"],
            "cancelled": counts["cancelled"], "status_equal": ok_status,
            "events_equal": ok_events, "decisions_equal": ok_decisions,
            "prediction_and_prefixes_bitwise": ok_within}


# ---- planner='s answers, and refusals ----

def check_planner(w):
    out = {}
    lead, H = 0.05, 300

    def run(plan, on_error):
        mpc = mf.Mpc(w.control, planner=plan, lead=lead, horizon=H * 0.001, fallback="hold",
                     on_error=on_error, clock=DET, delay=0.02, max_ticks=1500)
        mpc.start(w.parent, w.approach[:200])
        T, E, D = drain(mpc)
        return mpc, T, E, D

    def plan_with(failure):
        def plan(request):
            if request.decision == 2:
                return None
            if request.decision == 3:
                raise failure
            return w.hold(request, H)
        return plan

    # Decline at decision 2, then raise at 3, under both settings.
    failure = RuntimeError("planted planner error")
    mpc, T, E, D = run(plan_with(failure), "stop")
    try:
        mpc.wait()
        raised = None
    except RuntimeError as e:
        raised = e
    kinds = {int(n): K(int(k)) for n, k in zip(E["decision"], E["kind"])}
    at = {int(n): int(t) for n, t in zip(E["decision"], E["tick"])}
    out["stop"] = check(
        mpc.status == mf.MpcStatus.ERROR and raised is failure and
        kinds.get(2) == K.NO_WINNER and kinds.get(3) == K.ERROR and 4 not in kinds and
        "planted planner error" in mpc.error,
        f"planner: on_error='stop' ended {mpc.status.name.lower()}, wait() raised "
        f"{raised!r}, events {kinds}")
    mpc, T, E, D = run(plan_with(RuntimeError("planted planner error")), "continue")
    mpc.wait()
    kinds = {int(n): K(int(k)) for n, k in zip(E["decision"], E["kind"])}
    events = {int(n): (int(t), int(h)) for n, t, h in zip(E["decision"], E["tick"], E["handoff"])}
    first = {int(n): int(t) for n, t in zip(D["decision"], D["tick"])}  # each request's k
    out["continue"] = check(
        mpc.status == mf.MpcStatus.EXHAUSTED and kinds.get(2) == K.NO_WINNER and
        kinds.get(3) == K.ERROR and kinds.get(4) == K.SWITCHED and
        first.get(3) == events[2][0] and first.get(4) == events[3][0] and
        events[4][0] == events[4][1],
        f"planner: on_error='continue' ended {mpc.status.name.lower()}, events {kinds}, "
        f"requests at {first}")
    print(f"planner: a decline is no_winner and the next request comes at its tick; an error "
          f"ends the run with stop ({'ok' if out['stop'] else 'FAILED'}) and is skipped with "
          f"continue ({'ok' if out['continue'] else 'FAILED'})")

    refused = []
    for what, kwargs in (("lead 0.0505 s", {"lead": 0.0505, "horizon": 0.3, "fallback": "hold"}),
                         ("no fallback", {"lead": 0.05, "horizon": 0.3}),
                         ("fallback 'drift'", {"lead": 0.05, "horizon": 0.3, "fallback": "drift"}),
                         ("a real-time delay", {"lead": 0.05, "horizon": 0.3, "fallback": "hold",
                                                "delay": 0.02})):
        try:
            mf.Mpc(w.control, **kwargs)
            refused.append(False)
        except (ValueError, TypeError):
            refused.append(True)
    out["refusals"] = check(all(refused), f"planner: refusals {refused}")
    return out


# ---- ownership: requests(), submit, decline ----

def check_ownership(w):
    H = 400
    pool = mf.make_pool(w.control, workers=1, pin=False)
    mpc = mf.Mpc(w.control, lead=0.05, horizon=H * 0.001, fallback="hold", clock=DET, delay=0.03,
                 max_decisions=6)
    kept, submitted, statuses = [], {}, []

    def plan():
        for request in mpc.requests():
            kept.append((request, request.checkpoint.world.copy(), request.observed.world.copy(),
                         request.committed.copy(), request.start.q.copy()))
            if request.decision == 4:
                statuses.append(mpc.decline(request))
                continue
            commands = w.hold(request, H)
            commands[:, 2, 3] += 0.02 * np.linspace(0.0, 1.0, H) * (-1) ** request.decision
            submitted[request.decision] = (request.checkpoint, commands.copy())
            statuses.append(mpc.submit(request, commands))
            commands[:] = np.nan  # the caller's array, changed once submit returned

    thread = threading.Thread(target=plan, daemon=True)
    mpc.start(w.parent, w.approach[:300])
    thread.start()
    T, E, D = drain(mpc)
    thread.join(5.0)
    switched = [(int(n), int(t)) for k, n, t in zip(E["kind"], E["decision"], E["tick"])
                if k == int(K.SWITCHED)]
    bad = []
    for n, t in switched:
        parent, commands = submitted[n]
        batch = pool.rollout(parent, commands[None], trace=True)
        if not executed_equal(T, n, t, batch.trace[0]):
            bad.append(n)
    ok_copy = check(len(switched) == 5 and not bad and not thread.is_alive() and
                    all(s == mf.SubmitStatus.QUEUED for s in statuses),
                    f"ownership: {len(switched)} switched; executed differ from the submitted "
                    f"commands for {bad}; answers {statuses}")
    del mpc
    gc.collect()
    intact, parents = True, True
    for request, world, observed, committed, q in kept:
        intact &= bool(np.array_equal(request.checkpoint.world, world) and
                       np.array_equal(request.observed.world, observed) and
                       np.array_equal(request.committed, committed) and
                       np.array_equal(request.start.q, q))
    batch = pool.rollout([r for r, *_ in kept][-1].checkpoint, w.approach[None, :50])
    parents = bool(batch.status[0] == int(mf.RolloutStatus.COMPLETE))
    ok_kept = check(len(kept) == 6 and intact and parents,
                    f"ownership: {len(kept)} requests, unchanged after the Mpc is gone {intact}, "
                    f"a parent still {parents}")
    print(f"ownership: {len(switched)} plans switched, each executing its commands as submitted "
          f"although the caller's arrays were then overwritten with NaN: "
          f"{'bitwise equal' if not bad else 'DIFFER'}; {len(kept)} requests unchanged after the "
          f"Mpc was destroyed, and a parent: {intact and parents}")
    return {"switched": len(switched), "submitted_copied": ok_copy, "requests_kept": ok_kept}


# ---- shutdown without the planner ----

def check_abandoned(w, clock):
    name = clock.name.lower()
    out = {}
    # planner= blocked in plan(): stop() and wait(1.0).
    entered, release = threading.Event(), threading.Event()
    held = []

    def stuck(request):
        held.append(request)
        entered.set()
        release.wait()
        return w.hold(request, 300)

    mpc = mf.Mpc(w.control, planner=stuck, lead=0.05, horizon=0.3, fallback="hold", clock=clock)
    mpc.start(w.parent, w.approach[:200])
    got = entered.wait(10.0)
    t0 = time.perf_counter()
    mpc.stop()
    ended = mpc.wait(1.0)
    took = time.perf_counter() - t0
    thread = mpc._thread
    # wait() has returned with plan() still blocked: wait_planner's timeout returns False at once.
    t1 = time.perf_counter()
    early = (mpc.wait_planner(0.0), mpc.wait_planner(0.05))
    bounded = time.perf_counter() - t1
    release.set()
    joined = mpc.wait_planner(2.0)
    out["wait_planner"] = check(early == (False, False) and bounded < 0.5 and joined and
                                not thread.is_alive(),
                                f"abandoned ({name}): wait_planner(0.0), (0.05) {early} after "
                                f"{bounded:.4f} s with plan() blocked, then (2.0) {joined}")
    print(f"abandoned ({name}): after wait(), with plan() blocked, wait_planner(0.0) and (0.05) "
          f"returned {early} in {bounded * 1e3:.2f} ms; once plan() returned, wait_planner(2.0) "
          f"returned {joined}")
    T, E = mpc.ticks(), mpc.events()
    out["stop"] = check(got and ended and mpc.status == mf.MpcStatus.STOPPED and
                        not thread.is_alive() and not (T["decision"] == 1).any() and
                        not (E["decision"] == 1).any(),
                        f"abandoned ({name}): entered {got}, wait(1.0) {ended} after {took:.4f} s, "
                        f"{mpc.status.name.lower()}, planner thread alive {thread.is_alive()}, "
                        f"decision 1 executed {(T['decision'] == 1).any()}")
    print(f"abandoned ({name}): stop() with plan() blocked: wait(1.0) returned {ended} after "
          f"{took * 1e3:.2f} ms; the late answer was discarded and the planner thread ended")
    del mpc
    gc.collect()
    r = held[0]  # the stuck planner's request, after its Mpc is gone
    out["request_kept"] = check(
        r.decision == 1 and r.committed.shape == (50, 4, 4) and
        bool(np.isfinite(r.checkpoint.world).all()),
        f"abandoned ({name}): the stuck planner's request is not whole after its Mpc is gone")
    # planner= blocked until after destruction: destruction alone ends the executor.
    entered.clear()
    forever = threading.Event()

    def never(request):
        entered.set()
        forever.wait()
        return w.hold(request, 300)

    mpc = mf.Mpc(w.control, planner=never, lead=0.05, horizon=0.3, fallback="hold", clock=clock)
    mpc.start(w.parent, w.approach[:200])
    got = entered.wait(10.0)
    handle = mpc._native.handle()  # a planner's handle: shares the core, never stops it
    thread = mpc._thread
    t0 = time.perf_counter()
    del mpc  # the last reference: destroyed here
    took = time.perf_counter() - t0
    status, joined = handle.status, handle.wait(0.0)
    forever.set()  # its answer now: ENDED, discarded, and the thread ends
    thread.join(2.0)
    out["destroy"] = check(got and took < 1.0 and status == mf.MpcStatus.STOPPED and joined and
                           not thread.is_alive(),
                           f"abandoned ({name}): destruction took {took:.4f} s, then "
                           f"{status.name.lower()}; planner thread alive {thread.is_alive()}")
    print(f"abandoned ({name}): destruction while plan() was blocked ended the executor in "
          f"{took * 1e3:.2f} ms")
    del handle
    # requests() blocked: the late submit is ENDED, and the loop ends.
    entered.clear()
    release.clear()
    answers = []
    mpc = mf.Mpc(w.control, lead=0.05, horizon=0.3, fallback="hold", clock=clock)

    def loop():
        for request in mpc.requests():
            entered.set()
            release.wait()
            answers.append(mpc.submit(request, w.hold(request, 300)))

    thread = threading.Thread(target=loop, daemon=True)
    mpc.start(w.parent, w.approach[:200])
    thread.start()
    got = entered.wait(10.0)
    mpc.stop()
    ended = mpc.wait(1.0)
    release.set()
    thread.join(2.0)
    out["requests"] = check(got and ended and answers == [mf.SubmitStatus.ENDED] and
                            not thread.is_alive(),
                            f"abandoned ({name}): requests() loop answers {answers}, alive "
                            f"{thread.is_alive()}")
    del mpc
    return out


EXIT_SCRIPT = """
import atexit, sys, time
state = {}

def after():  # registered before mj_franka's hooks, so it runs after them
    try:
        m = state["mpc"]
        print("after exit hook:", m.status.name.lower(), m._native.wait(0.0), flush=True)
    except BaseException as e:
        print("after exit hook failed:", repr(e), flush=True)
    # Keep the GIL for 50 ms, so a planner between native calls is waiting to take it back, and
    # leave a line unflushed: finalization releases the GIL to write it.
    sys.setswitchinterval(100.0)
    t = time.perf_counter()
    while time.perf_counter() - t < 0.05:
        pass
    print("flushed at finalization")

atexit.register(after)
import threading
import mujoco
import numpy as np
import mj_franka as mf
from mj_franka import hardware

panda = mf.Panda(mujoco.MjModel.from_xml_path(str(mf.models.path("panda"))),
                 mf.models.config("panda"))
m = panda.model
data = mujoco.MjData(m)
mujoco.mj_resetDataKeyframe(m, data, m.key("home").id)
mujoco.mj_forward(m, data)
control = mf.CartesianImpedance(panda)
control.start(data)
entered = threading.Event()

pool = mf.make_pool(control, workers=1)
pose = np.tile(control.pose(data), (1, 1, 1, 1))

def never(request):
    entered.set()
    if {native}:  # one-period rollouts, each releasing the GIL and taking it back
        while True:
            pool.rollout(request.checkpoint, pose)
    threading.Event().wait()

clock = mf.MpcClock.{clock}
mpc = mf.Mpc(control, planner=never, lead=0.05, horizon=0.3, fallback="hold", clock=clock)
state["mpc"] = mpc
mpc.start(control.capture(data), np.tile(control.pose(data), (200, 1, 1)))
planned = entered.wait(10.0)
print("last statement", flush=True)
print("planner called:", planned, flush=True)
"""


def check_exit(clock):
    return all([exit_once(clock, False)] + [exit_once(clock, True) for _ in range(3)])


def exit_once(clock, native):
    name = f"{clock.name.lower()}, planner {'in rollouts' if native else 'blocked'}"
    script = EXIT_SCRIPT.replace("{clock}", clock.name).replace("{native}", str(native))
    p = subprocess.Popen([sys.executable, "-I", "-c", script],
                         stdout=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=0)
    first = b""  # unbuffered, a byte at a time: communicate() reads the rest from the pipe itself
    while not first.endswith(b"\n") and (c := p.stdout.read(1)):
        first += c
    t0 = time.perf_counter()
    try:
        rest, err = p.communicate(timeout=10.0)
        took, code = time.perf_counter() - t0, p.returncode
    except subprocess.TimeoutExpired:
        p.kill()
        rest, err = p.communicate()
        took, code = float("inf"), None
    first, rest, err = first.decode(), rest.decode(), err.decode()
    # nanobind lists the objects an abandoned daemon thread still holds at exit; the rest is kept.
    notes = "\n".join(line for line in err.splitlines() if not line.startswith(
        ("nanobind: leaked", " - ", "nanobind: this is likely", "See https://nanobind")))
    ok = check(first.strip() == "last statement" and code == 0 and took <= 10.0 and
               "planner called: True" in rest and "after exit hook: stopped True" in rest and
               "flushed at finalization" in rest and "terminate called" not in err,
               f"exit ({name}): exit status {code} {took:.2f} s after the last statement; "
               f"output {first + rest!r}; stderr {notes!r}")
    print(f"exit ({name}): a planner= that never returns, no stop(): exit status {code} "
          f"{took:.2f} s after the last statement; the executor had ended: "
          f"{'after exit hook: stopped True' in rest}")
    return ok


# ---- GIL independence ----

def check_gil(w):
    lead, H = 0.2, 1000
    go = threading.Event()
    stall = {}

    def plan(request):
        if request.decision == 3:
            go.set()  # the main thread takes the GIL while this decision is planned
            time.sleep(0.05)  # releases it; the sleep returns once this thread has it again
            stall["resumed"] = time.perf_counter()
        return w.hold(request, H)

    mpc = mf.Mpc(w.control, planner=plan, lead=lead, horizon=H * 0.001, fallback="hold",
                 clock=RT, max_ticks=20000)
    before = time.perf_counter()
    mpc.start(w.parent, w.approach[:500])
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
    T, E, D = drain(mpc, until=lambda e: len(e) and (e["decision"] >= 4).any(), timeout=60.0)
    if not check("begin" in stall, "gil: decision 3 was never planned"):
        return False
    # The native clock starts inside start(): w is certainly inside the stall if
    # before + w >= begin and after + w <= end.
    lo, hi = int((stall["begin"] - before) * 1e9), int((stall["end"] - after) * 1e9)
    inside = T["wall_ns"][(T["wall_ns"] >= lo) & (T["wall_ns"] <= hi)]
    gap = float(np.diff(inside).max() * 1e-6) if len(inside) > 1 else float("inf")
    held = stall.get("resumed", 0.0) - stall["begin"]  # how long the planner could not run
    ev = {int(n): (K(int(k)), int(t), int(h))
          for n, k, t, h in zip(E["decision"], E["kind"], E["tick"], E["handoff"])}
    req = {int(n): int(t) for n, t in zip(D["decision"], D["tick"])}

    def through(h):  # the committed commands continue through tick h with no switch
        i = np.flatnonzero(T["tick"] == h)
        return bool(len(i) and i[0] > 0 and not T["flags"][i[0]] & mf.MPC_SWITCH and
                    T["index"][i[0]] == T["index"][i[0] - 1] + 1)

    ok = 3 in ev and 4 in ev and 4 in req
    on_time = False
    if ok:
        kind3, tick3, h3 = ev[3]
        kind4, tick4, h4 = ev[4]
        on_time = kind4 == K.SWITCHED and tick4 == h4
        ok = (kind3 == K.LATE and tick3 > h3 and through(h3) and req[4] == tick3 and
              (on_time or (kind4 == K.LATE and tick4 > h4 and through(h4))))
    check(ok and len(inside) > 0 and held >= 0.9,
          f"gil: events {ev}, requests {req}; {len(inside)} ticks inside the stall, another "
          f"the planner resumed {held:.3f} s after the stall began")
    print(f"gil: Python held the GIL {stall['end'] - stall['begin']:.3f} s (the planner resumed "
          f"{held:.3f} s after it began) while decision 3 was planned; the executor ran "
          f"{len(inside)} ticks inside it, largest gap {gap:.1f} ms; decision 3 "
          f"{ev.get(3, ('?',))[0]!s} at {ev.get(3, (0, '?'))[1]} (handoff "
          f"{ev.get(3, (0, 0, '?'))[2]}), decision 4 requested at {req.get(4)} and "
          f"{'switched at its handoff' if on_time else 'handled as declared' if ok else 'NOT as declared'}")
    return bool(ok)


# ---- every control, both arms (PR 4's checks, through mf.Mpc) ----

CONTROLS = ("Controller", "Motion", "CartesianMotion", "TorqueControl", "JointImpedance",
            "CartesianImpedance")
TRACE, TRACED = ["t", "q", "dq", "ee", "ee_rotation", "contact", "load", "command", "bodies"], \
    ["box", "hand"]
# The groups only some kernels have: the applied torque and the motion generators' desired state.
EXTRA = {"Motion": ["tau", "desired"], "CartesianMotion": ["tau", "desired"],
         "TorqueControl": ["tau"], "JointImpedance": ["tau"], "CartesianImpedance": ["tau"]}
BOX = [0.0, 0.8, 0.4]


class Arm:
    """An arm's packaged model with a table under the hand (contype 1, conaffinity 2, as the
    sphere's) and a free box, gravity compensated and touching nothing, at the home keyframe."""

    def __init__(self, robot):
        self.robot = robot
        spec = mujoco.MjSpec.from_file(str(mf.models.path(robot)))
        g = spec.worldbody.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                                    size=[0.1, 0.1, 0.01], pos=[0.6, 0.0, 0.44])
        g.contype, g.conaffinity = 1, 2
        box = spec.worldbody.add_body(name="box", pos=BOX, gravcomp=1.0)
        box.add_freejoint()
        bg = box.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.03] * 3, mass=0.1)
        bg.contype = bg.conaffinity = 0
        for key in spec.keys:
            if len(key.qpos):
                key.qpos = list(key.qpos) + BOX + [1, 0, 0, 0]
            if len(key.qvel):
                key.qvel = list(key.qvel) + [0] * 6
        self.model = spec.compile()
        self.panda = mf.Panda(self.model, mf.models.config(robot))
        self.box = self.model.body("box").id

    def home(self):
        data = mujoco.MjData(self.model)
        mujoco.mj_resetDataKeyframe(self.model, data, self.model.key("home").id)
        mujoco.mj_forward(self.model, data)
        return data

    def control(self, kind):
        """The control, started at home, and its parent checkpoint."""
        data = self.home()
        if kind == "Controller":
            c = mf.Controller(self.panda)
            c.reset(data.qpos[:7].copy())
            return c, mf.Checkpoint.capture(self.panda, data, c), data
        c = {"Motion": lambda: mf.Motion(self.panda, mf.MotionConfig(mf.MotionType.JOINT_POSITION)),
             "CartesianMotion": lambda: mf.CartesianMotion(self.panda, mf.CartesianConfig()),
             "TorqueControl": lambda: mf.TorqueControl(self.panda),
             "JointImpedance": lambda: mf.JointImpedance(self.panda),
             "CartesianImpedance": lambda: mf.CartesianImpedance(self.panda)}[kind]()
        c.start(data)
        return c, c.capture(data), data


def smooth(x):
    """0 to 1 with zero velocity and acceleration at both ends (x clipped to [0, 1])."""
    x = np.clip(x, 0.0, 1.0)
    return x * x * x * (10 + x * (-15 + 6 * x))


def dsmooth(x):
    inside = (x > 0) & (x < 1)
    return np.where(inside, 30 * x * x * (1 - x) ** 2, 0.0)


class Bumps:
    """A control's commands at ticks t: its value at home plus smooth bumps, each from a handoff
    (so a plan continues the committed commands in value, velocity and acceleration)."""

    def __init__(self, kind, control, data, dt):
        self.kind, self.dt, self.bumps = kind, dt, []
        self.q0 = data.qpos[:7].copy()
        if kind in ("CartesianMotion", "CartesianImpedance"):
            self.T0 = control.pose(data)

    def add(self, n, start):
        """Decision n's bump, from tick start, over 60 periods: 4 mrad on a joint, 1 mm sideways
        (a pose), or 0.5 N m on a joint (a torque)."""
        sign = (-1) ** n
        if self.kind == "TorqueControl":
            v = np.zeros(7)
            v[n % 7] = 0.5 * sign
        elif self.kind in ("CartesianMotion", "CartesianImpedance"):
            v = np.array([0.0, 0.001 * sign, 0.0005])
        else:
            v = np.zeros(7)
            v[[1, 3, 5][n % 3]] = 0.004 * sign
        self.bumps.append((start, v))

    def __call__(self, ticks):
        x = np.zeros((len(ticks), len(self.bumps[0][1]) if self.bumps else 7))
        dx = np.zeros_like(x)
        for start, v in self.bumps:
            s = (ticks - start) / 60.0
            x += smooth(s)[:, None] * v
            dx += (dsmooth(s) / (60.0 * self.dt))[:, None] * v
        if self.kind == "TorqueControl":
            return x if self.bumps else np.zeros((len(ticks), 7))
        if self.kind in ("CartesianMotion", "CartesianImpedance"):
            poses = np.tile(self.T0, (len(ticks), 1, 1))
            if self.bumps:
                poses[:, :3, 3] += x[:, :3]
            return poses
        q = self.q0 + x
        if self.kind == "JointImpedance":
            return {"q_d": q, "dq_d": dx}
        return q


def groups(kind):
    return TRACE + EXTRA.get(kind, [])


def rollout(pool, kind, parent, commands):
    """One candidate's rollout with the tick log's trace."""
    if kind == "JointImpedance":
        return pool.rollout(parent, q_d=commands["q_d"][None], dq_d=commands["dq_d"][None],
                            trace=groups(kind), bodies=TRACED)
    return pool.rollout(parent, commands[None], trace=groups(kind), bodies=TRACED)


def check_controls(arm, kind):
    """Three decisions switch at their handoffs, each plan a smooth continuation of the committed
    commands; every executed tick equals its plan's rollout row bitwise, on the control's own pool
    from request.checkpoint; the tick log's columns are the rollout's; the executor's control was
    restored once, at start (docs/async_mpc.md, "Controller continuity across plan switches")."""
    control, parent, data = arm.control(kind)
    dt = arm.model.opt.timestep * (arm.panda.config.substeps if kind == "Controller" else 1)
    path = Bumps(kind, control, data, dt)
    pool = mf.make_pool(control, workers=1, pin=False)
    lead, H, L0 = 20, 80, 100
    plans = {}

    def plan(request):
        path.add(request.decision, request.handoff)
        commands = path(np.arange(request.handoff, request.handoff + H))
        if kind == "JointImpedance":  # the hold rule: the last command at rest
            commands["dq_d"][-1] = 0.0
        plans[request.decision] = (request.checkpoint, commands)
        return commands

    hold = kind in ("Controller", "JointImpedance", "CartesianImpedance")
    mpc = mf.Mpc(control, planner=plan, lead=lead * dt, horizon=H * dt,
                 fallback="hold" if hold else "stop", clock=DET, delay=10 * dt, max_decisions=3,
                 trace=groups(kind), bodies=TRACED)
    initial = path(np.arange(L0))
    if kind == "JointImpedance":
        initial["dq_d"][-1] = 0.0
    mpc.start(parent, initial)
    T, E, D = drain(mpc)
    name = f"controls ({arm.robot}, {kind})"
    switched = [(int(n), int(t)) for k, n, t, h in
                zip(E["kind"], E["decision"], E["tick"], E["handoff"]) if k == int(K.SWITCHED) and t == h]
    bad, columns = [], True
    for n, t in switched:
        checkpoint, commands = plans[n]
        batch = rollout(pool, kind, checkpoint, commands)
        columns &= list(batch.trace_columns) == list(mpc.trace_columns)
        if not executed_equal(T, n, t, batch.trace[0]):
            bad.append(n)
    restores = mpc._native._executor_restores
    result = mpc.final_result()
    ok = check(len(switched) == 3 and len(E["kind"]) == 3 and not bad and columns and
               restores == 1 and mpc.status == mf.MpcStatus.EXHAUSTED and
               result.status == mf.RolloutStatus.COMPLETE,
               f"{name}: {len(switched)} of {len(E['kind'])} switched at T, executed ticks differ "
               f"from the rollout for {bad}, columns equal {columns}, the executor's control "
               f"restored {restores} times, {mpc.status.name.lower()}, "
               f"{result.status.name.lower()}")
    return {"ticks": len(T["tick"]), "switched": len(switched), "digest": digest(T),
            "restores": restores, "bitwise": not bad, "ok": ok}


def check_precedence(arm, kind):
    """A press onto the table ends the run reflex at tick r. A Terminate (stop_in_region on the
    hand, entered first at the reflex's step) at the same step loses to it: reflex, reason 0, as
    many ticks. One entered at tick r - 1 ends the run terminated there, judge, reason 7."""
    control, parent, data = arm.control(kind)
    dt = arm.model.opt.timestep * (arm.panda.config.substeps if kind == "Controller" else 1)
    n = int(round(2.0 / dt))
    s = smooth(np.arange(1, n + 1) * dt / 1.5)
    q = data.qpos[:7] + s[:, None] * np.array([0, 0.3, 0, 0, 0, 0, 0])
    if kind == "TorqueControl":
        press = np.zeros((n, 7))
        press[:, 1] = 6.0 * s
    elif kind == "CartesianMotion":
        press = np.tile(control.pose(data), (n, 1, 1))
        press[:, 2, 3] -= 0.15 * s
    elif kind == "JointImpedance":
        press = {"q_d": q, "dq_d": np.gradient(q, dt, axis=0)}
    else:
        press = q
    hand = mf.Mpc(control, lead=dt, horizon=dt, fallback="stop", trace=["bodies"],
                  bodies=["hand"]).trace_columns.index("hand.z")

    def run(terminate):
        mpc = mf.Mpc(control, planner=lambda r: None, lead=10 * dt, horizon=10 * dt,
                     fallback="stop", clock=DET, delay=dt, max_ticks=n, terminate=terminate,
                     trace=["bodies"], bodies=["hand"])
        mpc.start(parent, press)
        T, E, D = drain(mpc)
        return mpc, T

    plain, T = run(None)
    name = f"precedence ({arm.robot}, {kind})"
    reflexed = plain.status == mf.MpcStatus.REFLEX and len(T["tick"]) > 2
    if not check(reflexed, f"{name}: the press ended {plain.status.name.lower()}"):
        return {"ok": False}
    z = T["row"][:, hand]
    r = len(z) - 1
    descending = bool(z[r - 1] > z[r] + 1e-6 and z[r - 2] > z[r - 1] + 1e-6)
    lo = [-np.inf] * 3

    def region(top):
        return mf.stop_in_region(arm.model, "hand", lo, [np.inf, np.inf, top], reason=7)

    same, Ts = run(region(z[r] + 1e-9))
    before, Tb = run(region(z[r - 1] + 1e-9))
    fs, fb = same.final_result(), before.final_result()
    ok = check(descending and same.status == mf.MpcStatus.REFLEX and same.reason == 0 and
               fs.status == mf.RolloutStatus.REFLEX and len(Ts["tick"]) == len(T["tick"]) and
               before.status == mf.MpcStatus.TERMINATED and before.reason == 7 and
               fb.status == mf.RolloutStatus.JUDGE and fb.reason == 7 and
               len(Tb["tick"]) == len(T["tick"]) - 1,
               f"{name}: hand descending {descending}; at the reflex's step "
               f"{same.status.name.lower()} reason {same.reason} after {len(Ts['tick'])} ticks "
               f"(reflex alone {len(T['tick'])}); a step before {before.status.name.lower()} "
               f"reason {before.reason}, {fb.status.name.lower()}, after {len(Tb['tick'])}")
    return {"reflex_tick": r, "same_step": same.status.name.lower(),
            "step_before": before.status.name.lower(), "final": fb.status.name.lower(), "ok": ok}


def check_bodies(arm):
    """The scene body at handoff, through HandoffCheck(bodies=["box"]): one decision (k 30,
    T 50), the box pushed by the tests' force on the executor's world alone (mpc_controls' cases).
    The arm is unchanged up to rounding (the solver iterates over the box's dofs too), so the arm
    is compared within 1e-9."""
    control, parent, data = arm.control("CartesianImpedance")
    T0 = control.pose(data)
    cases = (("push, box checked", ["box"], 0, 0, None, 35, 40, 0.2, K.INVALID),
             ("push, box not checked", None, 0, 0, None, 35, 40, 0.2, K.SWITCHED),
             ("push, below position tolerance", [arm.box], 1e-3, 1e-3, None, 35, 40, 0.2,
              K.SWITCHED),
             ("strike at T-1, velocity checked", ["box"], 1e-3, 1e-3, (0.005, 0.05), 49, 50, 1.0,
              K.INVALID),
             ("strike at T-1, velocity not checked", ["box"], 1e-3, 1e-3, None, 49, 50, 1.0,
              K.SWITCHED))
    out = {}
    for name, bodies, pos, ori, vel, t0, t1, force, want in cases:
        check_ = mf.HandoffCheck(q=1e-9, dq=1e-9, bodies=bodies, position=pos, orientation=ori,
                                 velocity=vel)
        mpc = mf.Mpc(control, planner=lambda r: np.tile(T0, (60, 1, 1)), lead=0.02, horizon=0.06,
                     fallback="hold", check=check_, clock=DET, delay=0.01, max_decisions=1,
                     max_ticks=60, _faults=(arm.box, (0.0, force, 0.0), t0, t1))
        mpc.start(parent, np.tile(T0, (50, 1, 1)))
        T, E, D = drain(mpc)
        e = {k: E[k][0] for k in E} if len(E["kind"]) else None
        ok = e is not None and K(int(e["kind"])) == want and e["tick"] == 50 and \
            e["q_error"] <= 1e-9 and e["dq_error"] <= 1e-9 and \
            ((e["position_error"] > 0) if bodies else (e["position_error"] == 0)) and \
            (e["velocity_error"][0] > vel[0] if vel else e["velocity_error"][0] == 0) and \
            (pos == 0 or (e["position_error"] < pos and e["orientation_error"] < ori))
        ok = check(ok, f"bodies ({arm.robot}, {name}): {None if e is None else e}")
        out[name] = {"event": K(int(e["kind"])).name.lower() if e is not None else None,
                     "position_error": float(e["position_error"]) if e is not None else None,
                     "velocity_error": [float(v) for v in e["velocity_error"]]
                     if e is not None else None, "ok": ok}
    return out


def check_refusals(arm):
    """The C++ refusals, from Python: hold with TorqueControl, Motion and CartesianMotion, and a
    motion with an external torque, at construction; under hold, a JointImpedance plan ending with
    dq_d not zero at submit (nothing changed: the run equals one without it) and at start; a
    wrong command shape; a non-control."""
    def refused(f, errors=(ValueError,)):
        try:
            f()
            return False
        except errors:
            return True

    out = {}
    for kind in ("TorqueControl", "Motion", "CartesianMotion"):
        control, _, _ = arm.control(kind)
        out[f"hold, {kind}"] = refused(lambda: mf.Mpc(control, lead=0.01, horizon=0.1,
                                                      fallback="hold"))
    law = hardware.JointImpedanceLaw()
    config = mf.MotionConfig(mf.MotionType.JOINT_POSITION)
    config.external_torque = True
    external = mf.Motion(arm.panda, config, law)
    out["external torque"] = refused(lambda: mf.Mpc(external, lead=0.01, horizon=0.1,
                                                    fallback="stop"))
    out["not a control"] = refused(lambda: mf.Mpc(arm.panda, lead=0.01, horizon=0.1,
                                                  fallback="stop"), (TypeError,))
    control, parent, data = arm.control("JointImpedance")
    q0 = data.qpos[:7].copy()
    rest = {"q_d": np.tile(q0, (60, 1)), "dq_d": np.zeros((60, 7))}
    moving = {"q_d": rest["q_d"].copy(), "dq_d": rest["dq_d"].copy()}
    moving["dq_d"][-1, 0] = 0.01

    def run(first):
        answers = []
        mpc = mf.Mpc(control, lead=0.02, horizon=0.06, fallback="hold", clock=DET, delay=0.01,
                     max_decisions=2, max_ticks=150)

        def loop():
            for request in mpc.requests():
                if first and request.decision == 1:
                    answers.append(refused(lambda: mpc.submit(request, moving)))
                answers.append(mpc.submit(request, rest))

        thread = threading.Thread(target=loop, daemon=True)
        mpc.start(parent, rest)
        thread.start()
        T, E, D = drain(mpc)
        thread.join(5.0)
        return answers, digest(T)

    answers, with_refusal = run(True)
    _, without = run(False)
    out["dq_d at submit"] = answers[:1] == [True] and with_refusal == without
    m = mf.Mpc(control, lead=0.02, horizon=0.06, fallback="hold")
    out["dq_d at start"] = refused(lambda: m.start(parent, moving)) and m.status == mf.MpcStatus.IDLE
    out["shape"] = refused(lambda: m.start(parent, np.zeros((10, 7))))
    check(all(out.values()), f"refusals ({arm.robot}): {out}")
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("report", type=Path)
    ap.add_argument("--cpp", type=Path, required=True, help="mpc_handoff's --out log")
    args = ap.parse_args()
    cpp = json.loads(args.cpp.read_text())
    report = {"mj_franka": mf.__version__}
    w = World()
    report["sphere"] = check_sphere(w, cpp)
    report["planner"] = check_planner(w)
    report["ownership"] = check_ownership(w)
    report["abandoned"] = {c.name.lower(): check_abandoned(w, c) for c in (RT, DET)}
    report["exit"] = {c.name.lower(): check_exit(c) for c in (RT, DET)}
    report["gil"] = check_gil(w)
    for robot in ("panda", "fr3"):
        before = len(FAILURES)
        arm = Arm(robot)
        report[f"controls {robot}"] = {k: check_controls(arm, k) for k in CONTROLS}
        report[f"precedence {robot}"] = {k: check_precedence(arm, k) for k in CONTROLS
                                         if k != "CartesianImpedance"}
        report[f"bodies {robot}"] = check_bodies(arm)
        report[f"refusals {robot}"] = check_refusals(arm)
        print(f"{robot}: every control's continuity and restores, precedence, scene bodies and "
              f"refusals: {len(FAILURES) - before} failed checks")
    report["failures"] = FAILURES
    args.report.write_text(json.dumps(report, indent=1) + "\n")
    print(f"{'FAIL' if FAILURES else 'PASS'}: {len(FAILURES)} failed checks; report "
          f"{args.report.name}")
    return 1 if FAILURES else 0


if __name__ == "__main__":
    sys.exit(main())
