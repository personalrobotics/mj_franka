"""mj_franka.Mpc on the wall clock with #38's sphere planner in Python (docs/async_mpc.md,
"Qualification", #102 PR 7): bench/mpc_timing.cpp's measures, for the Python cases. Reported,
never gated.

    python bench/mpc_timing.py <out.json> [--reps N] [--cases a,b] [--ticks N]

The planner is tests/test_async_mpc.py's sphere planner on the real-time clock: SphereMpc's
candidate arcs, rolled out with make_pool's pool (15 workers) from request.checkpoint, scored in
NumPy and chosen with batch.select; lead 100 ms, horizon 3.5 s, the hold fallback, at most 100
decisions. A run ends when the tool is within the goal tolerance after a switched plan's period
(the main thread, which drains the logs every 10 ms, sees it in the tick rows and stops the run:
a few ticks after SphereMpc's own goal, which is checked every physics step), or after --ticks
ticks (default 20000: 20 s). Cases:
  py-w15              pinned (Linux): the pool's workers on the first CPUs the process may use
                      (make_pool's pin), the executor on the last (executor_cpu)
  py-w15-unpinned     nothing pinned
  py-w15-gil          as py-w15, with a second Python thread that runs pure Python for the whole
  py-w15-gil-unpinned run, holding the GIL as the interpreter's switch interval (5 ms) allows
Repetitions go round-robin over the cases, in one process. The measures are bench/mpc_timing.cpp's,
from the same native records (ticks, events, decisions), with the same definitions and quantiles
(linear interpolation), and the same output layout. Exits 1 if a run's records are not usable (a
log dropped entries, or the ticks are not consecutive).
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

K = mf.MpcEventKind
OUTCOMES = ("switched", "late", "stale", "invalid", "no_winner", "error", "cancelled",
            "unresolved")
CASES = {"py-w15": (True, False), "py-w15-unpinned": (False, False),
         "py-w15-gil": (True, True), "py-w15-gil-unpinned": (False, True)}
PERIOD_NS = 1_000_000


def last_cpu():
    try:
        return max(os.sched_getaffinity(0))
    except AttributeError:  # not Linux
        return None


def environment():
    """#105's environment record, as bench/mpc_timing.cpp writes it, plus Python's versions."""
    def first(path):
        try:
            return Path(path).read_text().splitlines()[0]
        except (OSError, IndexError):
            return ""
    cpu = next((line.split(":", 1)[1].strip() for line in first_lines("/proc/cpuinfo")
                if line.startswith("model name")), "")
    try:
        allowed = len(os.sched_getaffinity(0))
    except AttributeError:
        allowed = os.cpu_count()
    u = platform.uname()
    return {"host": u.node, "kernel": u.release, "machine": u.machine, "cpu": cpu,
            "hardware_concurrency": os.cpu_count(), "allowed_cpus": allowed,
            "executor_cpu_when_pinned": -1 if last_cpu() is None else last_cpu(),
            "governor": first("/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor"),
            "python": sys.version.split()[0], "numpy": np.__version__,
            "mujoco": mujoco.__version__, "mj_franka": mf.__version__,
            "switch_interval_s": sys.getswitchinterval()}


def first_lines(path):
    try:
        return Path(path).read_text().splitlines()
    except OSError:
        return []


def sphere_cost(batch, task, start):
    """#38's score and rejections on the realized states, as tests/test_async_mpc.py's."""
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
    return score, np.where(stopped, 1, np.where(stall, 2, 0))


class World:
    """The sphere scene, a running CartesianImpedance with #38's gains at home, and #38's approach
    (1.5 s to the start, then 2 s holding it), as tests/test_async_mpc.py's."""

    def __init__(self):
        self.config = mf.MpcConfig()
        self.task = self.config.task
        self.panda = mf.Panda(mf.sphere_scene(self.task), mf.models.config("panda"))
        m = self.panda.model
        data = mujoco.MjData(m)
        mujoco.mj_resetDataKeyframe(m, data, m.key("home").id)
        mujoco.mj_forward(m, data)
        self.control = mf.CartesianImpedance(self.panda, self.config.impedance)
        self.control.start(data)
        self.parent = self.control.capture(data)
        T0 = self.control.forward(data.qpos[:7].copy())
        k = np.arange(1, 3501)
        f = np.sin(np.pi / 2 * np.minimum(k, 1500) / 1500) ** 2
        self.approach = np.tile(T0, (3500, 1, 1))
        self.approach[:, :3, 3] = T0[:3, 3] + f[:, None] * (np.array(self.task.start()) - T0[:3, 3])
        generator = mf.MpcConfig()
        generator.workers, generator.pin = 1, False
        self.arcs = mf.SphereMpc(self.panda, generator).candidates  # the generator; never started


def cat(parts):
    return {k: np.concatenate([p[k] for p in parts]) for k in parts[0]}


def run(w, name, rep, max_ticks):
    pin, gil = CASES[name]
    task, lead = w.task, w.config.timing.lead
    pool = mf.make_pool(w.control, workers=w.config.workers, pin=pin)

    def plan(request):
        targets = w.arcs(request.committed[-1, :3, 3])
        batch = pool.rollout(request.checkpoint, targets, trace=True)
        score, rejected = sphere_cost(batch, task, request.start.ee[:3, 3])
        best = batch.select(score, accept=rejected == 0)
        return None if best is None else targets[best]

    cpu = last_cpu() if pin else None
    mpc = mf.Mpc(w.control, planner=plan, lead=lead * 0.001, horizon=task.horizon * 0.001,
                 fallback="hold", clock=mf.MpcClock.REAL_TIME,
                 max_decisions=w.config.timing.max_decisions, max_ticks=max_ticks,
                 executor_cpu=cpu)
    ee = slice(mpc.trace_columns.index("x"), mpc.trace_columns.index("z") + 1)
    goal = np.array(task.goal())
    done = threading.Event()

    def holder():  # pure Python: holds the GIL whenever the interpreter lets it
        x = 0
        while not done.is_set():
            x += 1

    other = threading.Thread(target=holder, daemon=True) if gil else None
    if other:
        other.start()
    ticks, events, decisions = [], [], []
    reached = False
    mpc.start(w.parent, w.approach)
    while True:
        ended = mpc.wait(0.01)
        t, e, d = mpc.ticks(), mpc.events(), mpc.decisions()
        ticks.append(t), events.append(e), decisions.append(d)
        if not ended and not reached and len(t["tick"]):
            executed = t["decision"] > 0
            if executed.any() and (np.linalg.norm(t["row"][executed, ee] - goal, axis=1)
                                   <= task.goal_tolerance).any():
                reached = True
                mpc.stop()
        if ended:
            break
    done.set()
    if other:
        other.join()
    T, E, D = cat(ticks), cat(events), cat(decisions)
    return summarize_run(name, rep, mpc, T, E, D, reached, cpu)


def summarize_run(name, rep, mpc, T, E, D, reached, cpu):
    n = len(T["tick"])
    late_ns = T["wall_ns"] - T["tick"] * PERIOD_NS
    wall = {int(k): int(x) for k, x in zip(T["tick"], T["wall_ns"])}
    resolved, stale = {}, 0
    for kind, dec, seen in zip(E["kind"], E["decision"], E["delivered"]):
        if int(kind) == int(K.STALE):
            stale += 1
        else:
            resolved[int(dec)] = (int(kind), int(seen))
    rows = []
    for i in range(len(D["decision"])):
        dec, h = int(D["decision"][i]), int(D["handoff"][i])
        snap, req, ans = (int(D[k][i]) for k in ("wall_snapshot_ns", "wall_request_ns",
                                                 "wall_answer_ns"))
        outcome, seen = resolved.get(dec, (-1, -1))
        submission = slack = None
        if seen in wall:
            submission = (wall[seen] - ans) * 1e-6
            slack = (h * PERIOD_NS - wall[seen]) * 1e-6
        rows.append([dec, int(D["tick"][i]), h, seen, int(D["answer"][i]), outcome,
                     (req - snap) * 1e-6, (ans - req) * 1e-6, submission, slack])
    return {"case": name, "rep": rep, "pinned": cpu is not None,
            "status": mpc.status.name.lower(), "reached": reached, "ticks": n, "stale": stale,
            "dropped": int(mpc.dropped), "overruns": int((late_ns >= PERIOD_NS).sum()),
            "_late_ms": late_ns * 1e-6,  # for the case's statistics; not written
            "consecutive": bool((T["tick"] == np.arange(n)).all()),
            "decisions": rows, "late_us": ((late_ns + 500) // 1000).tolist()}


def stats(v):
    v = np.asarray([x for x in v if x is not None] if isinstance(v, list) else v, dtype=float)
    if not len(v):
        return {"n": 0, "median": None, "p95": None, "p99": None, "max": None, "min": None}
    q = np.quantile(v, [0.5, 0.95, 0.99, 1.0, 0.0])  # linear, as bench/mpc_timing.cpp's
    return {"n": len(v), **{k: float(x) for k, x in zip(("median", "p95", "p99", "max", "min"), q)}}


def summarize_case(name, runs, workers):
    pin, gil = CASES[name]
    mine = [r for r in runs if r["case"] == name]
    col = lambda j: [d[j] for r in mine for d in r["decisions"]]  # noqa: E731
    outcomes = dict.fromkeys(OUTCOMES, 0)
    outcomes["stale"] = sum(r["stale"] for r in mine)
    for o in col(5):
        outcomes[OUTCOMES[7 if o < 0 else o]] += 1
    late_ms = np.concatenate([r["_late_ms"] for r in mine]) if mine else []
    return {"name": name, "planner": "python", "workers": workers, "pin": pin, "gil_holder": gil,
            "runs": len(mine), "reached": sum(r["reached"] for r in mine),
            "ticks": sum(r["ticks"] for r in mine), "outcomes": outcomes,
            "prediction_ms": stats(col(6)), "planning_ms": stats(col(7)),
            "submission_ms": stats(col(8)), "slack_ms": stats(col(9)),
            "tick_late_ms": stats(late_ms),
            "overruns": sum(r["overruns"] for r in mine)}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("out", type=Path)
    ap.add_argument("--reps", type=int, default=10)
    ap.add_argument("--cases", default=",".join(CASES))
    ap.add_argument("--ticks", type=int, default=20000)
    args = ap.parse_args()
    cases = [c for c in args.cases.split(",") if c]
    if not cases or any(c not in CASES for c in cases) or args.reps < 1 or args.ticks < 3500:
        sys.exit(f"cases are {', '.join(CASES)}; --reps at least 1, --ticks at least 3500")
    w = World()
    env = environment()
    load_before = list(os.getloadavg())
    print(json.dumps(env), f"\nload {load_before}, {args.reps} reps, at most {args.ticks} ticks a run",
          file=sys.stderr, flush=True)
    runs, failures = [], 0
    for rep in range(args.reps):
        for name in cases:
            t0 = time.time()
            r = run(w, name, rep, args.ticks)
            runs.append(r)
            d = r["decisions"]
            switched = sum(x[5] == int(K.SWITCHED) for x in d)
            late = sum(x[5] == int(K.LATE) for x in d)
            worst = max((x[6] + x[7] for x in d), default=0.0)
            print(f"{int(t0)} rep {rep} {name:19s} {r['status']}{' (goal)' if r['reached'] else ''}"
                  f" at tick {r['ticks']}, {len(d)} decisions ({switched} switched, {late} late), "
                  f"slowest snapshot to answer {worst:.1f} ms, tick lateness max "
                  f"{max(r['late_us']) * 1e-3:.3f} ms, pinned {int(r['pinned'])}",
                  file=sys.stderr, flush=True)
            if r["dropped"] or not r["consecutive"]:
                failures += 1
                print(f"FAIL {name} rep {rep}: dropped {r['dropped']}, consecutive "
                      f"{r['consecutive']}", file=sys.stderr, flush=True)
    summary = [summarize_case(c, runs, w.config.workers) for c in cases]
    for r in runs:
        del r["_late_ms"]
    for c in summary:
        o = c["outcomes"]
        print(f"{c['name']:19s} reached {c['reached']}/{c['runs']}; decisions: {o['switched']} "
              f"switched, {o['late']} late, {o['invalid']} invalid, {o['no_winner']} declined, "
              f"{o['error']} failed, {o['stale']} stale, {o['cancelled']} cancelled, "
              f"{o['unresolved']} unresolved")
        f = lambda s, k="median": "n/a" if s[k] is None else f"{s[k]:.3f}"  # noqa: E731
        print(f"{'':19s} median ms: prediction {f(c['prediction_ms'])}, planning "
              f"{f(c['planning_ms'])}, submission {f(c['submission_ms'])}; slack min "
              f"{f(c['slack_ms'], 'min')} ms; tick lateness median {f(c['tick_late_ms'])}, p99 "
              f"{f(c['tick_late_ms'], 'p99')}, max {f(c['tick_late_ms'], 'max')} ms, "
              f"{c['overruns']} overruns of {c['ticks']} ticks")
    t = w.config.timing
    out = {"instrument": "bench/mpc_timing.py", "planner": "python", "environment": env,
           "load_before": load_before, "load_after": list(os.getloadavg()), "lead_ms": t.lead,
           "horizon": w.task.horizon, "candidates": len(w.task.offsets),
           "max_decisions": t.max_decisions, "max_ticks": args.ticks, "reps": args.reps,
           "cases": summary, "runs": runs,
           "decision_columns": ["decision", "tick", "handoff", "seen", "answer", "outcome",
                                "prediction_ms", "planning_ms", "submission_ms", "slack_ms"],
           "outcome_names": list(OUTCOMES[:7]), "failures": failures}
    tmp = args.out.with_name(args.out.name + ".tmp")
    tmp.write_text(json.dumps(out) + "\n")
    tmp.rename(args.out)
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
