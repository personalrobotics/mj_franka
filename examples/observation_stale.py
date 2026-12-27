"""The stale-state failure case of docs/observations.md (#103): a sensing gap while the plate is
pushed, caught and recovered with the policy, and planned on the old state without it. Simulation
only, on the deterministic clock; needs only the installed package.

    python examples/observation_stale.py                 # both profiles
    python examples/observation_stale.py --out stale.json

docs/plate.md's sprung plate (mj_franka.examples.plate), pressed into contact, then planned through
mf.Mpc with prediction="observed": a request every 50 ms (k = 300, 350, ...), each handed off at
T = k + 50. The arm's records and the camera's frames are exact and immediate, except that both
are lost for the 30 ms measured over [326, 356), while a 20 N push along the slide acts on the
plate (the executor's world only). Two arms, the same task, planner and estimator:

  policy   max_age 10 ms, the plate's frame checked at the handoff (3 mm)
  lax      max_age 1 s, the plate's frame not checked

Exits 1 unless, on both profiles:
  policy   decision 6's handoff at 350 is refused (invalid, stale, no evidence); decision 7, due
           at 350, is deferred once (stale) and issued at 356 from the first record after the gap,
           record 356 and frame 356; its estimate's slide equals the oracle's x(356) within 1e-12 m
           (it includes the push); a plan switches within two decisions of the deferral
  lax      decision 6's handoff at 350 compares the record measured at 325 (after its estimate's
           300: fresh, 25 ms old), passes and switches; decision 7 is issued at 350 from record
           325 and frame 325, from before the push; its estimate's slide is more than 1 mm from
           the oracle's x(350); its plan, scored on the unpushed plate, switches at 400
The report lists the decision, record and command ids of each step and the force error over the
100 ticks after T = 400; it holds no wall time: two runs on one host are byte-identical.
"""

import argparse
import json
import os
import sys

import mujoco
import numpy as np

import mj_franka as mf

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import observation_study as study  # noqa: E402  (the plate's setup, estimator and run)

GAP = (326, 356)     # ticks: the records and frames measured here are lost
PUSH = 20.0          # N along the plate's slide, over the gap
REQUEST = 350        # the request due inside the gap (decision 7)
MAX_TICKS = 800


def arm(env, axis, lax):
    N = MAX_TICKS + 1
    drop = np.zeros(N, bool)
    drop[GAP[0]:GAP[1]] = True
    sensor = mf.ObservationModel(drop=drop, bodies=["plate"], body_period=study.DT,
                                 body_delay=0.0, body_drop=drop)
    push = (env["push_body"], list(PUSH * axis), GAP[0], GAP[1])
    return study.run(env, sensor=sensor, max_age=1.0 if lax else 0.01, faults=push,
                     body_check=not lax)


def steps(env, r, dec):
    """What happened at each step, with its ids."""
    e = r["events"]
    rows = []
    for i in range(len(e["kind"])):
        rows.append({"kind": mf.MpcEventKind(int(e["kind"][i])).name.lower(),
                     "reason": mf.MpcReason(int(e["reason"][i])).name.lower(),
                     "evidence": mf.MpcEvidence(int(e["evidence"][i])).name.lower(),
                     "decision": int(e["decision"][i]), "tick": int(e["tick"][i]),
                     "handoff": int(e["handoff"][i]), "record": int(e["record"][i]),
                     "measured": int(e["measured"][i]),
                     "command": [int(x) for x in e["command"][i]]})
    oracle = study.oracle_of(r)
    requests = []
    for q in r["requests"]:
        truth = oracle.get((q.decision, q.tick))
        x = dec(q.estimate)
        requests.append({"decision": q.decision, "tick": q.tick, "handoff": q.handoff,
                         "record": q.record.id, "record_tick": q.record.tick,
                         "frame_tick": int(q.record.bodies[0].tick),
                         "slide": float(x["slide"]),
                         "slide_error": None if truth is None
                         else float(abs(x["slide"] - dec(truth)["slide"]))})
    fz = r["ticks"]["row"][:, 12 + 9]
    t = {int(x): i for i, x in enumerate(r["ticks"]["tick"])}
    window = fz[t[400]:t[500]] if 400 in t and 500 in t else fz[:0]
    return rows, requests, (float(np.sqrt(np.mean((window - study.plate_task.WANT) ** 2)))
                            if len(window) else None)


def case(robot, workers):
    env = dict(study.plate_env(robot, workers), max_ticks=MAX_TICKS)
    model = env["model"]
    b, j = model.body("plate").id, model.joint("plate_x").id
    rot = np.zeros(9)
    mujoco.mju_quat2Mat(rot, model.body_quat[b])
    axis = rot.reshape(3, 3) @ model.jnt_axis[j]
    dec = study.Decode(env)
    out, checks = {}, {}
    for name in ("policy", "lax"):
        r = arm(env, axis, name == "lax")
        ev, req, rms = steps(env, r, dec)
        out[name] = {"status": r["status"], "events": ev, "requests": req,
                     "force_rms_400_500": rms}
        refused = [x for x in ev if x["handoff"] == REQUEST and x["kind"] == "invalid"]
        refused_ok = bool(refused) and (refused[0]["reason"], refused[0]["evidence"]) == (
            "stale", "none")
        after = [q for q in req if q["tick"] >= REQUEST]
        first = after[0] if after else {}
        switched = {x["decision"]: x["tick"] for x in ev if x["kind"] == "switched"}
        if name == "policy":
            deferred = [x for x in ev if x["kind"] == "deferred"]
            checks[name] = bool(
                refused_ok and len(deferred) == 1 and deferred[0]["tick"] == REQUEST
                and deferred[0]["reason"] == "stale"
                and first.get("tick") == GAP[1] and first.get("record_tick") == GAP[1]
                and first.get("frame_tick") == GAP[1]
                and first.get("slide_error") is not None and first["slide_error"] <= 1e-12
                and any(n in switched for n in (first["decision"], first["decision"] + 1)))
        else:
            old = [x for x in ev if x["handoff"] == REQUEST and x["kind"] == "switched"]
            checks[name] = bool(
                old and old[0]["measured"] == GAP[0] - 1 and old[0]["evidence"] == "fresh"
                and not any(x["kind"] == "deferred" for x in ev)
                and first.get("tick") == REQUEST and first.get("record_tick") == GAP[0] - 1
                and first.get("frame_tick") == GAP[0] - 1
                and first.get("slide_error") is not None and first["slide_error"] > 1e-3
                and switched.get(first["decision"]) == REQUEST + 50)
    return checks, out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--robot", choices=study.ROBOTS, action="append")
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--out", help="write the report here, as JSON")
    args = ap.parse_args(argv)
    report, failed = {"mujoco": mujoco.__version__, "gap": GAP, "push": PUSH}, []
    for robot in args.robot or study.ROBOTS:
        checks, out = case(robot, args.workers)
        report[robot] = {"checks": checks, "arms": out}
        for name, ok in checks.items():
            q = next((x for x in out[name]["requests"] if x["tick"] >= REQUEST), {})
            print(f"{robot:5s} {name:6s} {'ok' if ok else 'FAILED'}: decision "
                  f"{q.get('decision')} issued at {q.get('tick')} from record "
                  f"{q.get('record_tick')}, slide error {q.get('slide_error')}; force RMS over "
                  f"[400, 500) {out[name]['force_rms_400_500']}")
            if not ok:
                failed.append(f"{robot}:{name}")
    if args.out:
        with open(args.out, "w") as f:
            json.dump(report, f, indent=1, sort_keys=True)
            f.write("\n")
    print("checks: " + ("all pass" if not failed else "FAILED " + ", ".join(failed)))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
