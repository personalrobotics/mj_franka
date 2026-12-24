"""#154: compare two fidelity recordings (fidelity.py) of the same inputs, A (3.14.0) against B (4.2.0).

    python -I fidelity_compare.py <A dir> <B dir> <corpus> <out.json> [--sphere A.json B.json ...]

Per case and candidate it reports what PROTOCOL.md's fidelity tolerances (T1-T6) are stated over:
stops (status, tick or period, channel), contact onset and classification, the first divergence
(bitwise, then over 1e-9, 1e-6 and 1e-3 rad), trajectory and end-effector errors, reflex use and
tool-force peaks, the Push-T edge ends and the plan's pose-goal verdict, and the sphere MPC's
decisions when its logs are given. Writes <out.json>; prints the verdict per tolerance. It only
reads; it never decides a run's validity (fidelity.py's checks.json does that within an engine).
"""

import json
import sys
from pathlib import Path

import numpy as np

THRESH = (0.0, 1e-9, 1e-6, 1e-3)


def first_over(diff, t):
    """First index where diff (n x ...) exceeds t (> for t > 0, != for t == 0), or None."""
    over = np.isnan(diff) | (diff > t) if t > 0 else np.isnan(diff) | (diff != 0)
    over = over.reshape(len(diff), -1).any(axis=1)
    idx = np.flatnonzero(over)
    return int(idx[0]) if len(idx) else None


def channel(load):
    """The reflex channel: the component of the 13-value load with the largest |value|."""
    return int(np.nanargmax(np.abs(load))) if np.isfinite(load).any() else None


def imp_case(a, b):
    out, n = [], len(a["status"])
    for i in range(n):
        pa, pb = int(a["periods"][i]), int(b["periods"][i])
        k = min(pa, pb)
        ta, tb = a["trace"][i, :k], b["trace"][i, :k]
        dq = np.abs(ta[:, 1:8] - tb[:, 1:8])
        dee = np.linalg.norm(ta[:, 8:11] - tb[:, 8:11], axis=1)
        ca, cb = a["trace"][i, :pa, 11] > 0.5, b["trace"][i, :pb, 11] > 0.5
        use = lambda t, p: float(np.nanmax(np.abs(t[i, :p, 12:25])) / 20.0) if p else 0.0  # noqa: E731
        out.append({
            "status": [int(a["status"][i]), int(b["status"][i])], "periods": [pa, pb],
            "first_divergence": {str(t): first_over(dq, t) for t in THRESH},
            "max_dq_rad": float(dq.max()) if k else 0.0, "max_dee_m": float(dee.max()) if k else 0.0,
            "end_dee_m": float(dee[-1]) if k else 0.0,
            "contact": [bool(ca.any()), bool(cb.any())],
            "first_contact": [int(np.argmax(ca)) if ca.any() else None,
                              int(np.argmax(cb)) if cb.any() else None],
            "contact_period_mismatch": int((ca[:k] != cb[:k]).sum()),
            "peak_reflex_use": [use(a["trace"], pa), use(b["trace"], pb)],
            # The channel at each engine's last period: for a reflex stop, the one that tripped.
            "stop_channel": [channel(a["trace"][i, pa - 1, 12:25]), channel(b["trace"][i, pb - 1, 12:25])],
        })
    return out


def pool_case(a, b):
    out, n = [], len(a["stop"])
    for i in range(n):
        ka, kb = int(a["stop_tick"][i]), int(b["stop_tick"][i])
        k = min(ka, kb) + (1 if a["stop"][i] or b["stop"][i] else 0)
        dq = np.abs(a["qpos"][i, :k] - b["qpos"][i, :k])
        arm, fingers = dq[:, :7], dq[:, 7:9] if dq.shape[1] >= 9 else dq[:, 7:]
        out.append({
            "stop": [int(a["stop"][i]), int(b["stop"][i])], "stop_tick": [ka, kb],
            "stop_substep": [int(a["stop_substep"][i]), int(b["stop_substep"][i])],
            "first_divergence": {str(t): first_over(arm, t) for t in THRESH},
            "max_dq_arm_rad": float(np.nanmax(arm)) if k else 0.0,
            "max_dq_fingers_m": float(np.nanmax(fingers)) if k and fingers.size else 0.0,
            "end_fingers": [a["qpos"][i, max(ka - 1, 0), 7:9].tolist(), b["qpos"][i, max(kb - 1, 0), 7:9].tolist()],
            "ncon_mismatch_ticks": int((a["ncon"][i, :k] != b["ncon"][i, :k]).sum()),
            "max_ncon": [int(np.max(a["ncon"][i])), int(np.max(b["ncon"][i]))],
            "peak_reflex_use": [float(np.nanmax(a["reflex_use"][i])), float(np.nanmax(b["reflex_use"][i]))],
            "stop_channel": [channel(a["load"][i, ka]) if a["stop"][i] else None,
                             channel(b["load"][i, kb]) if b["stop"][i] else None],
        })
    return out


def wrap(x):
    return (x + np.pi) % (2 * np.pi) - np.pi


def pose_err(sa, sb):
    """Per row: tool px, then per T (px, rad)."""
    tool = np.linalg.norm(sa[..., :2] - sb[..., :2], axis=-1)
    tees = []
    for j in range(2, sa.shape[-1], 3):
        tees.append((np.linalg.norm(sa[..., j:j + 2] - sb[..., j:j + 2], axis=-1),
                     np.abs(wrap(sa[..., j + 2] - sb[..., j + 2]))))
    return tool, tees


def pusht_case(A, B, meta):
    a, b = np.load(A / "pusht_edges.npz"), np.load(B / "pusht_edges.npz")
    kinds = list(a["kinds"])
    edges = []
    for i in range(len(kinds)):
        sa, sb = a["state"][i], b["state"][i]
        ok = np.isfinite(sa).all(axis=1) & np.isfinite(sb).all(axis=1)
        last = int(np.flatnonzero(ok)[-1])
        tool, tees = pose_err(sa[last], sb[last])
        stA, stB = a["steps"][i], b["steps"][i]
        m = min(np.isfinite(stA[:, 0]).sum(), np.isfinite(stB[:, 0]).sum())
        edges.append({
            "kind": kinds[i], "stopped_tick": [int(a["stopped_tick"][i]), int(b["stopped_tick"][i])],
            "end_tool_px": float(tool), "end_tee_px": [float(t[0]) for t in tees],
            "end_tee_rad": [float(t[1]) for t in tees],
            "first_state_divergence_tick": first_over(np.abs(sa - sb), 0.0),
            "contact_step_agreement": float((stA[:m, 0] == stB[:m, 0]).mean()) if m else 1.0,
            "contact_steps": [int(np.nansum(stA[:, 0])), int(np.nansum(stB[:, 0]))],
            "peak_tool_force_N": [float(np.nanmax(stA[:, 1])), float(np.nanmax(stB[:, 1]))],
            "arm_contact_steps": [int(np.nansum(stA[:, 2])), int(np.nansum(stB[:, 2]))],
        })
    pa, pb = np.load(A / "pusht_plan.npz"), np.load(B / "pusht_plan.npz")
    goal, eps = np.array(meta["goal"]), np.array(meta["task_pose_epsilon"]) * meta["plan_goal_scale"]

    def verdict(s):
        out = []
        for j, e in enumerate(eps):
            c = 2 + 3 * j
            g = goal[c:c + 3]
            # mj_pusht's planner test (tests/check_plan.py `verdicts`): each axis within its own
            # epsilon, strictly. Not a Euclidean norm, which rejects a T within +-20 px on both axes.
            # The state here has no velocities, so the planner's rest test is not applied.
            out.append(bool(abs(s[c] - g[0]) < e[0] and abs(s[c + 1] - g[1]) < e[1]
                            and abs(wrap(s[c + 2] - g[2])) < e[2]))
        return out

    sa, sb = pa["state"], pb["state"]
    k = min(len(sa), len(sb))
    tool, tees = pose_err(sa[:k], sb[:k])
    plan = {
        "ticks": [len(sa) - 1, len(sb) - 1], "stopped_tick": [int(pa["stopped_tick"]), int(pb["stopped_tick"])],
        "pose_goal": [verdict(sa[-1]), verdict(sb[-1])],
        "end_tee_px": [float(t[0][-1]) for t in tees], "end_tee_rad": [float(t[1][-1]) for t in tees],
        "max_tee_px": [float(t[0].max()) for t in tees],
        "first_tick_tee_over_1px": min((first_over(t[0][:, None], 1.0) for t in tees), key=lambda x: (x is None, x)),
        "first_state_divergence_tick": first_over(np.abs(sa[:k] - sb[:k]), 0.0),
    }
    return edges, plan


def sphere_case(fa, fb):
    """examples/mpc_sphere.py's logs: T6 and the decisions side by side."""
    a, b = json.loads(Path(fa).read_text()), json.loads(Path(fb).read_text())
    sa, sb = summarize_sphere(a), summarize_sphere(b)
    da, db = a["decisions"][0], b["decisions"][0]
    first = next((i for i, (x, y) in enumerate(zip(sa["winners"], sb["winners"])) if x != y), None)
    d1 = [{"id": ca["id"], "behavior": [ca["behavior"], cb["behavior"]], "status": [ca["status"], cb["status"]],
           "periods": [ca["periods"], cb["periods"]], "score": [ca["score"], cb["score"]]}
          for ca, cb in zip(da["candidates"], db["candidates"])]
    t6 = (sa["status"] == sb["status"] == "reached"
          and [c["behavior"][0] for c in d1] == [c["behavior"][1] for c in d1]
          and da["selected"] == db["selected"]
          and abs(sb["ticks"] - sa["ticks"]) <= 0.05 * sa["ticks"])
    return {"A": sa, "B": sb, "T6": bool(t6), "first_winner_difference": first, "decision1": d1}


def summarize_sphere(j):
    dec = j["decisions"]
    return {
        "status": j["status"], "ticks": j["ticks"], "switched": j["switched"], "late": j["late"],
        "executed_bitwise": j["executed_bitwise"], "decisions": len(dec),
        "winners": [x["selected"] for x in dec],
        "stops_per_decision": [sum(c["behavior"] == "stop" for c in x["candidates"]) for x in dec],
        "behaviors_per_decision": [[c["behavior"] for c in x["candidates"]] for x in dec],
    }


def main(argv):
    A, B, corpus, out = Path(argv[1]), Path(argv[2]), Path(argv[3]), Path(argv[4])
    meta = json.loads((corpus / "corpus.json").read_text())
    res = {"A": json.loads((A / "checks.json").read_text()), "B": json.loads((B / "checks.json").read_text())}
    res["within_engine_pass"] = {"A": res["A"]["all_pass"], "B": res["B"]["all_pass"]}
    for robot in ("panda", "fr3"):
        for sc in ("free", "contact"):
            res[f"imp_{robot}_{sc}"] = imp_case(np.load(A / f"imp_{robot}_{sc}.npz"), np.load(B / f"imp_{robot}_{sc}.npz"))
            res[f"pool_{robot}_{sc}"] = pool_case(np.load(A / f"pool_{robot}_{sc}.npz"), np.load(B / f"pool_{robot}_{sc}.npz"))
    res["pusht_edges"], res["pusht_plan"] = pusht_case(A, B, meta)
    if "--sphere" in argv:
        k = argv.index("--sphere")
        files = argv[k + 1:]
        res["sphere"] = {Path(fa).stem: sphere_case(fa, fb) for fa, fb in zip(files[::2], files[1::2])}
    out.write_text(json.dumps(res, indent=1, default=lambda o: o.item() if hasattr(o, "item") else str(o)) + "\n")
    # A terse view.
    for key in [k for k in res if k.startswith(("imp_", "pool_"))]:
        rows = res[key]
        st = "status" if key.startswith("imp") else "stop"
        same_stop = sum(r[st][0] == r[st][1] for r in rows)
        bit = sum(r["first_divergence"]["0.0"] is None for r in rows)
        mx = max(r.get("max_dq_rad", r.get("max_dq_arm_rad", 0)) for r in rows)
        print(f"{key}: same stop {same_stop}/{len(rows)}, bitwise {bit}/{len(rows)}, max |dq| {mx:.3g} rad")
    e = res["pusht_edges"]
    print(f"pusht edges: same stop {sum(x['stopped_tick'][0] == x['stopped_tick'][1] for x in e)}/{len(e)}, "
          f"max end T {max(max(x['end_tee_px']) for x in e):.3g} px, "
          f"min contact agreement {min(x['contact_step_agreement'] for x in e):.4f}")
    print("pusht plan:", res["pusht_plan"]["pose_goal"], res["pusht_plan"]["end_tee_px"])
    for k, v in res.get("sphere", {}).items():
        print(f"{k}: T6 {v['T6']}, ticks {v['A']['ticks']}/{v['B']['ticks']}, decisions {v['A']['decisions']}/"
              f"{v['B']['decisions']}, first winner difference {v['first_winner_difference']}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
