"""SphereMpc from Python (docs/mpc.md, issue #52), from an installed wheel. The predictions and
tolerances below were declared before the first run.

    python tests/test_mpc.py <report.json> [--cpp mpc-handoff.json]

--cpp is the log of the C++ example examples/downstream/mpc_handoff (CI builds it against the same
sources and runs it first). Checks:

  candidates   the native candidate targets (SphereMpc.candidates) equal tests/mpc_reference.py's
               (#38's numpy code) for the start and for every reference the nominal run decided
               from: positions within 1e-12 m, orientations bitwise
  judge        the nominal run, every candidate's trace recorded: tests/mpc_reference.py's judge
               on each trace gives the native behavior and rejection exactly and its score within
               1e-9, and the same winner at every decision
  parity       nominal, schedule, stale and perturbed, configured as mpc_handoff configures them,
               from Python: the same status, ticks, digest (every tick's deterministic fields,
               bitwise), events (kind, ticks, prediction errors) and decisions (winner, behaviors,
               rejections, scores) as the C++ example's log. Not run without --cpp.
  gil          the real-time clock, lead 500 ticks: Python holds the GIL in a busy loop for 1 s,
               from 3.1 s after start() (the first handoff is at 3.5 s). Over the part of the stall
               that is certainly inside it on the native clock: no gap between consecutive
               executor ticks longer than 50 ms, at least one decision completed, at least one
               plan switched. A Python thread logging every millisecond must show a gap of at
               least 0.9 s (the stall did hold the GIL).
  late         the real-time clock, lead 500 ticks: the planner sleeps 700 ms more before
               delivering decision 2. It is refused as late, at its delivery tick (after its
               handoff); the committed targets continue through its handoff tick with no switch;
               decision 3 is snapshotted at that tick and switches at its handoff.
Writes the report and exits 1 if any check failed.
"""

import argparse
import json
import os
import platform
import sys
import threading
import time
from pathlib import Path

import mujoco
import numpy as np

import mj_franka as mf

sys.path.insert(0, str(Path(__file__).resolve().parent))
import mpc_reference as ref  # noqa: E402

FAILURES = []
KEEP = [8, 9, 10, 11, 19, 20, 21]  # the trace columns the judge reads: tool, contact, force


def check(ok, what):
    if not ok:
        FAILURES.append(what)
        print(f"  FAIL {what}")
    return ok


def run(panda, config, during=None, until=None):
    """Start a run and drain its logs until it ends (or until(events) is true: then stop it).
    Returns ticks, events (dicts of arrays), decisions (list) and the status."""
    mpc = mf.SphereMpc(panda, config)
    ticks, events, decisions = [], [], []

    def drain():
        ticks.append(mpc.ticks())
        events.append(mpc.events())
        for d in mpc.decisions():
            if "traces" in d:  # keep only what the judge reads
                d["traces"] = np.ascontiguousarray(d["traces"][:, :, KEEP])
            decisions.append(d)

    mpc.start()
    t0 = time.perf_counter()
    if during:
        during(t0)
    while not mpc.wait(0.01):
        drain()
        if until and until(cat(events)):
            mpc.stop()
    drain()
    check(mpc.dropped_ticks + mpc.dropped_events + mpc.dropped_decisions == 0,
          "a log dropped entries")
    return cat(ticks), cat(events), decisions, mpc.status


def cat(parts):
    return {k: np.concatenate([p[k] for p in parts]) for k in parts[0]} if parts else {}


def digest(T):
    """mpc_handoff's digest: FNV-1a over every tick's tick, generation, index, flags, target, row."""
    rec = np.zeros(len(T["tick"]), dtype=[("tick", "<i8"), ("generation", "<i8"),
                                          ("index", "<i8"), ("flags", "<u4"),
                                          ("target", "<f8", 3), ("row", "<f8", 25)])
    for k in ("tick", "generation", "index", "flags", "target", "row"):
        rec[k] = T[k]
    h = 1469598103934665603
    for b in rec.tobytes():
        h = ((h ^ b) * 1099511628211) & 0xFFFFFFFFFFFFFFFF
    return f"{h:016x}"


def event_list(E):
    return [{"kind": mf.MpcEventKind(int(E["kind"][i])).name.lower(),
             "generation": int(E["generation"][i]), "tick": int(E["tick"][i]),
             "handoff": int(E["handoff"][i]), "delivered": int(E["delivered"][i]),
             "q_error": float(E["q_error"][i]), "dq_error": float(E["dq_error"][i])}
            for i in range(len(E["kind"]))]


def decision_list(D):
    return [{"generation": int(d["generation"]), "snapshot": int(d["snapshot"]),
             "handoff": int(d["handoff"]), "delivered": int(d["delivered"]),
             "winner": int(d["winner"]), "contact": bool(d["contact"]),
             "reference": d["reference"].tolist(), "behavior": d["behavior"].tolist(),
             "rejected": d["rejected"].tolist(), "score": d["score"].tolist()} for d in D]


def check_candidates(mpc_obj, T0, task, references):
    worst_p, rot = 0.0, True
    for r0 in references:
        native = mpc_obj.candidates(r0)
        mine = ref.candidates(T0, np.array(r0), task)
        worst_p = max(worst_p, float(np.abs(native[..., :3, 3] - mine[..., :3, 3]).max()))
        rot &= bool(np.array_equal(native[..., :3, :3], mine[..., :3, :3]) and
                    np.array_equal(native[..., 3, :], mine[..., 3, :]))
    check(worst_p <= 1e-12 and rot,
          f"candidates: positions differ by {worst_p:.3g} m, orientations bitwise {rot}")
    print(f"candidates: {len(references)} references, positions within {worst_p:.3g} m of the "
          f"reference, orientations {'bitwise equal' if rot else 'DIFFERENT'}")
    return {"references": len(references), "max_position_m": worst_p, "orientation_bitwise": rot}


def check_judge(control, decisions, task):
    n, H = len(task.offsets), task.horizon
    worst, behavior_diff, rejected_diff, winner_diff = 0.0, 0, 0, 0
    for d in decisions:
        start = control.forward(d["q"])[:3, 3]
        verdicts = []
        for i in range(n):
            trace = np.zeros((H, mf.IMPEDANCE_TRACE_WIDTH))
            trace[:, KEEP] = d["traces"][i]
            v = ref.judge(trace, int(d["status"][i]), int(d["periods"][i]), start, task)
            verdicts.append(v)
            behavior_diff += ref.BEHAVIORS[d["behavior"][i]] != v["behavior"]
            code = {None: 0, "stop": 1, "stall": 2}[v["rejected"]]
            rejected_diff += int(d["rejected"][i]) != code
            worst = max(worst, abs(float(d["score"][i]) - v["score"]))
        w = ref.winner(verdicts)
        winner_diff += (-1 if w is None else w) != int(d["winner"])
    ok = behavior_diff == rejected_diff == winner_diff == 0 and worst <= 1e-9
    check(ok, f"judge: {behavior_diff} behaviors, {rejected_diff} rejections, {winner_diff} "
              f"winners differ; scores within {worst:.3g}")
    print(f"judge: {len(decisions)} decisions x {n} candidates: {behavior_diff} behaviors, "
          f"{rejected_diff} rejections and {winner_diff} winners differ from the reference; "
          f"scores within {worst:.3g}")
    return {"decisions": len(decisions), "behavior_differences": behavior_diff,
            "rejection_differences": rejected_diff, "winner_differences": winner_diff,
            "max_score_difference": worst}


def check_parity(name, T, E, D, status, cpp):
    c = cpp[name]
    mine = {"status": status.name.lower(), "ticks": len(T["tick"]), "digest": digest(T),
            "events": event_list(E), "decisions": decision_list(D)}
    same = {k: mine[k] == c[k] for k in ("status", "ticks", "digest", "events")}
    keys = ("generation", "snapshot", "handoff", "delivered", "winner", "contact", "reference",
            "behavior", "rejected", "score")
    same["decisions"] = (len(mine["decisions"]) == len(c["decisions"]) and
                         all(a[k] == b[k] for a, b in zip(mine["decisions"], c["decisions"])
                             for k in keys))
    check(all(same.values()), f"parity {name}: " + ", ".join(k for k, v in same.items() if not v)
          + " differ from C++")
    print(f"parity {name}: {mine['status']} at tick {mine['ticks']}, digest {mine['digest']}; "
          + ", ".join(f"{k} {'equal' if v else 'DIFFERENT'}" for k, v in same.items()))
    return {"digest": mine["digest"], **{f"{k}_equal": v for k, v in same.items()}}


def realtime(task, lead):
    c = mf.MpcConfig()
    c.task, c.clock = task, mf.MpcClock.REAL_TIME
    c.timing.lead = lead
    c.workers, c.pin = max(1, (os.cpu_count() or 2) - 1), False
    return c


def check_gil(panda, task):
    c = realtime(task, 500)
    c.timing.max_decisions = 3
    stall = {}
    beats = []
    alive = threading.Event()
    alive.set()

    def heart():  # a Python thread that runs whenever it can take the GIL
        while alive.is_set():
            beats.append(time.perf_counter())
            time.sleep(0.001)

    def during(t0):
        stall["t0"] = t0
        threading.Thread(target=heart, daemon=True).start()
        time.sleep(max(0.0, t0 + 3.1 - time.perf_counter()))  # releases the GIL
        old = sys.getswitchinterval()
        sys.setswitchinterval(10.0)  # keep the GIL: no forced handoff to the heart thread
        stall["begin"] = time.perf_counter()
        x = 0
        while time.perf_counter() < stall["begin"] + 1.0:
            x += 1
        stall["end"] = time.perf_counter()
        sys.setswitchinterval(old)

    before = time.perf_counter()
    T, E, D, status = run(panda, c, during=during,
                          until=lambda e: len(e) and (e["generation"] >= 3).any())
    alive.clear()
    # The native clock starts inside start(): between `before` and the drain loop's t0. A native
    # time w is certainly inside the stall if before + w >= begin and t0 + w <= end.
    lo = int((stall["begin"] - before) * 1e9)
    hi = int((stall["end"] - stall["t0"]) * 1e9)
    inside = (T["wall_ns"] >= lo) & (T["wall_ns"] <= hi)
    w = T["wall_ns"][inside]
    gap = float(np.diff(w).max() * 1e-6) if len(w) > 1 else float("inf")
    ready = [int(d["generation"]) for d in D if lo <= d["wall_ready_ns"] <= hi]
    switches = int(((T["flags"] & mf.MPC_SWITCH) > 0)[inside].sum())
    b = np.array(beats)
    heart_gap = float(np.diff(b[(b >= stall["begin"] - 0.1) & (b <= stall["end"] + 0.1)]).max())
    ok = (len(w) > 0 and gap <= 50.0 and ready and switches >= 1 and heart_gap >= 0.9)
    check(ok, f"gil: {len(w)} ticks inside, largest gap {gap:.1f} ms, decisions ready {ready}, "
              f"{switches} switches, the Python thread's gap {heart_gap:.3f} s")
    print(f"gil: Python held the GIL {stall['end'] - stall['begin']:.3f} s (another Python thread "
          f"stalled {heart_gap:.3f} s); inside it the executor ran {len(w)} ticks with no gap over "
          f"{gap:.1f} ms, decisions {ready} completed and {switches} plan(s) switched")
    return {"window_ms": (hi - lo) * 1e-6, "ticks_inside": int(len(w)), "max_gap_ms": gap,
            "decisions_ready_inside": ready, "switches_inside": switches,
            "python_thread_gap_s": heart_gap, "status": status.name.lower()}


def check_late(panda, task):
    c = realtime(task, 500)
    c.timing.max_decisions = 4
    c.delay = [0, 700]  # ms, before delivering decision 2 (index 1)
    T, E, D, status = run(panda, c, until=lambda e: len(e) and (e["generation"] >= 3).any() and
                          (e["kind"][e["generation"] == 3] != int(mf.MpcEventKind.STALE)).any())
    ev = {int(g): (mf.MpcEventKind(int(k)), int(t)) for g, k, t in
          zip(E["generation"], E["kind"], E["tick"])}
    d2 = next((d for d in D if d["generation"] == 2), None)
    d3 = next((d for d in D if d["generation"] == 3), None)
    ok = d2 is not None and d3 is not None and 2 in ev and 3 in ev
    if ok:
        kind2, tick2 = ev[2]
        h = int(d2["handoff"])
        through = (h < len(T["tick"]) and not (T["flags"][h] & mf.MPC_SWITCH) and
                   T["index"][h] == T["index"][h - 1] + 1)
        ok = (kind2 == mf.MpcEventKind.LATE and tick2 > h and through and
              int(d3["snapshot"]) == tick2 and ev[3][0] == mf.MpcEventKind.SWITCHED and
              ev[3][1] == int(d3["handoff"]))
        print(f"late: decision 2 (handoff {h}) refused as {kind2.name.lower()} at tick {tick2}; "
              f"no switch at its handoff: {through}; decision 3 snapshotted at {int(d3['snapshot'])}"
              f", {ev[3][0].name.lower()} at {ev[3][1]}")
    check(ok, "late: the missed deadline was not handled as declared")
    return {"events": {g: [k.name.lower(), t] for g, (k, t) in ev.items()}, "ok": bool(ok)}


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("report", type=Path)
    ap.add_argument("--cpp", type=Path, help="mpc_handoff's --out log")
    args = ap.parse_args()
    cpp = json.loads(args.cpp.read_text()) if args.cpp else None
    report = {"platform": platform.platform(), "mj_franka": mf.__version__}

    task = mf.SphereTask()
    panda = mf.Panda(mf.sphere_scene(task), mf.models.config("panda"))
    control = mf.CartesianImpedance(panda, mf.MpcConfig().impedance)
    home = panda.model
    data = mujoco.MjData(home)
    mujoco.mj_resetDataKeyframe(home, data, home.key("home").id)
    T0 = control.forward(data.qpos[:7].copy())

    nominal = mf.MpcConfig()
    nominal.record_traces, nominal.decision_log = True, 16
    T, E, D, status = run(panda, nominal)
    print(f"nominal: {status.name.lower()} at tick {len(T['tick'])}, {len(D)} decisions")
    probe = mf.SphereMpc(panda, mf.MpcConfig())
    report["candidates"] = check_candidates(probe, T0, task,
                                            [task.start()] + [d["reference"] for d in D])
    del probe
    report["judge"] = check_judge(control, D, task)

    if cpp:
        lead = mf.MpcConfig().timing.lead
        report["parity"] = {"nominal": check_parity("nominal", T, E, D, status, cpp)}
        schedule = mf.MpcConfig()
        schedule.delay = [40, lead, lead + 1, 40, 1200, 1200, 1200, 40]
        schedule.republish_stale_after = [3]
        stale = mf.MpcConfig()
        stale.stale = True
        perturbed = mf.MpcConfig()
        perturbed.perturb_force = [0, 0, 20]
        perturbed.perturb_from = int(D[2]["snapshot"]) + 1
        perturbed.perturb_to = perturbed.perturb_from + 50
        for name, c in (("schedule", schedule), ("stale", stale), ("perturbed", perturbed)):
            report["parity"][name] = check_parity(name, *run(panda, c), cpp)
    else:
        print("parity: not run (no --cpp log)")
    del T, E, D

    report["gil"] = check_gil(panda, task)
    report["late"] = check_late(panda, task)
    report["failures"] = FAILURES
    args.report.write_text(json.dumps(report, indent=1) + "\n")
    print(f"{'FAIL' if FAILURES else 'PASS'}: {len(FAILURES)} failed checks; report "
          f"{args.report.name}")
    return 1 if FAILURES else 0


if __name__ == "__main__":
    sys.exit(main())
