"""#154: score the frozen predictions P1-P7 and tolerances T1-T6 from one run's outputs."""
import json, sys, statistics as st
from pathlib import Path
R = Path(sys.argv[1]); summ = json.loads((R / "summary.json").read_text()); f = json.loads((R / "fidelity.json").read_text())
t1, t2 = summ["t1"], summ["t2"]
out = {"run": summ["run"], "pairs": summ["pairs"]}
# P1
prim = {u: t1[u]["speedup"] for u in summ["primary"]["units"]}
out["P1"] = {"units": {u: [round(t1[u]["speedup"], 3), [round(c, 3) for c in t1[u]["ci95"]]] for u in prim},
             "median": st.median(prim.values()), "in_range": {u: 1.15 <= s <= 1.45 for u, s in prim.items()},
             "contact_ge_free": {k: (t1[f"{a}:{r}:{w}"]["speedup"], t1[f"{b}:{r}:{w}"]["speedup"])
                                 for a, b in (("pool-contact", "pool-free"), ("impedance-contact", "impedance-free"))
                                 for r in ("panda", "fr3") for w in (1, 16) for k in [f"{a.split('-')[0]}:{r}:{w}"]}}
out["P1"]["contact_ge_free"]["pusht:panda:1"] = (t1["pusht-contact:panda:1"]["speedup"], t1["pusht-free:panda:1"]["speedup"])
out["P1"]["contact_ge_free"]["pusht:panda:16"] = (t1["pusht-contact:panda:16"]["speedup"], t1["pusht-free:panda:16"]["speedup"])
out["P1"]["holds"] = all(out["P1"]["in_range"].values()) and all(a >= b for a, b in out["P1"]["contact_ge_free"].values())
# P2
cap = {u: t1[u]["speedup"] for u in t1 if u.startswith("capture")}
res = {u: t1[u]["speedup"] for u in t1 if u.startswith("restore")}
out["P2"] = {"capture": cap, "restore": res, "capture_holds": all(abs(s - 1) <= 0.03 for s in cap.values()),
             "restore_holds": all(1.05 <= s <= 1.30 for s in res.values())}
# P3
pv = summ["python_vs_native"]
out["P3"] = {"python_over_native": {u: v["python_over_native"] for u, v in pv.items()},
             "holds": all(abs(v["python_over_native"] - 1) <= 0.03 for v in pv.values())}
# P4
tr, wk = {}, {}
for u in t1:
    c, r, w = u.split(":")
    if c.endswith("-trace"):
        tr[u] = t1[u]["speedup"] / t1[f"{c[:-6]}:{r}:{w}"]["speedup"] - 1
    if w == "16":
        wk[u] = t1[u]["speedup"] / t1[f"{c}:{r}:1"]["speedup"] - 1
out["P4"] = {"trace_change": tr, "workers_change": wk, "trace_holds": all(abs(x) <= 0.05 for x in tr.values()),
             "workers_holds": all(abs(x) <= 0.05 for x in wk.values()),
             "workers_over_5pct": {u: round(x, 4) for u, x in wk.items() if abs(x) > 0.05}}
# T1-T4 on #105's scenes
def scene(k):
    cs = f[k]; pool = k.startswith("pool")
    if pool:
        stops = all(c["stop"][0] == c["stop"][1] and (not c["stop"][0] or abs(c["stop_tick"][0] - c["stop_tick"][1]) <= 1)
                    and c["stop_channel"][0] == c["stop_channel"][1] for c in cs)
        touch = [bool(c["max_ncon"][0]) == bool(c["max_ncon"][1]) and c["ncon_mismatch_ticks"] == 0 for c in cs]
        free = [c for c in cs if not c["max_ncon"][0] and not c["max_ncon"][1]]
        t3 = max((c["max_dq_arm_rad"] for c in free), default=0.0)
        fingers = max(c["max_dq_fingers_m"] for c in cs)
        return {"n": len(cs), "T1": stops, "T2": all(touch), "T3_max_dq_rad": t3, "T3": t3 <= 1e-6,
                "max_dq_arm_rad_all": max(c["max_dq_arm_rad"] for c in cs), "max_dq_fingers_m": fingers,
                "peak_reflex_use_rel": max(abs(c["peak_reflex_use"][0] - c["peak_reflex_use"][1]) / max(c["peak_reflex_use"][0], 1e-300) for c in cs if c["peak_reflex_use"][0]) if any(c["peak_reflex_use"][0] for c in cs) else 0.0,
                "stops": sum(bool(c["stop"][0]) for c in cs)}
    stops = all(c["status"][0] == c["status"][1] and abs(c["periods"][0] - c["periods"][1]) <= 10
                and c["stop_channel"][0] == c["stop_channel"][1] for c in cs)
    t2 = all(c["contact"][0] == c["contact"][1] and (not c["contact"][0] or abs(c["first_contact"][0] - c["first_contact"][1]) <= 5) for c in cs)
    free = [c for c in cs if not c["contact"][0] and not c["contact"][1]]
    con = [c for c in cs if c["contact"][0] or c["contact"][1]]
    t3dq = max((c["max_dq_rad"] for c in free), default=0.0); t3ee = max((c["max_dee_m"] for c in free), default=0.0)
    end = max((c["end_dee_m"] for c in con), default=0.0)
    use = max((abs(c["peak_reflex_use"][0] - c["peak_reflex_use"][1]) / c["peak_reflex_use"][0] for c in con if c["peak_reflex_use"][0]), default=0.0)
    return {"n": len(cs), "T1": stops, "T2": t2, "T3_max_dq_rad": t3dq, "T3_max_dee_m": t3ee, "T3": t3dq <= 1e-6 and t3ee <= 1e-6,
            "T4_end_dee_m": end, "T4_peak_use_rel": use, "T4": end <= 2e-3 and use <= 0.10,
            "max_dq_rad_all": max(c["max_dq_rad"] for c in cs), "in_contact": len(con),
            "stops": sum(c["status"][0] != 1 for c in cs)}
sc = {k: scene(k) for k in f if k.startswith(("imp_", "pool_"))}
out["scenes"] = sc
out["P5"] = all(v["T1"] and v["T2"] and v["T3"] and v.get("T4", True) for v in sc.values())
# T5
E = f["pusht_edges"]; pl = f["pusht_plan"]
t5 = {"edges": len(E), "kinds": {k: sum(e["kind"] == k for e in E) for k in ("free", "contact", "mixed")},
      "same_stop": sum(e["stopped_tick"][0] == e["stopped_tick"][1] for e in E),
      "tool_px_max": max(e["end_tool_px"] for e in E), "tee_px_max": max(max(e["end_tee_px"]) for e in E),
      "tee_deg_max": max(max(e["end_tee_rad"]) for e in E) * 57.29577951308232,
      "edges_within_1px_1deg": sum(e["end_tool_px"] <= 1 and max(e["end_tee_px"]) <= 1 and max(e["end_tee_rad"]) <= 0.01745 for e in E),
      "contact_agreement_min": min(e["contact_step_agreement"] for e in E),
      "edges_contact_agreement_ge_99": sum(e["contact_step_agreement"] >= 0.99 for e in E),
      "force_within_10pct": sum(abs(e["peak_tool_force_N"][0] - e["peak_tool_force_N"][1]) <= 0.1 * max(e["peak_tool_force_N"][0], 1e-300) or e["peak_tool_force_N"] == [0.0, 0.0] for e in E),
      "free_edges_end_px_max": max((max(e["end_tool_px"], *e["end_tee_px"]) for e in E if e["kind"] == "free"), default=0.0),
      "arm_contact_steps": sum(sum(e["arm_contact_steps"]) for e in E),
      "plan": pl}
t5["holds"] = (t5["same_stop"] == len(E) and t5["edges_within_1px_1deg"] == len(E) and t5["edges_contact_agreement_ge_99"] == len(E)
               and t5["force_within_10pct"] == len(E) and pl["pose_goal"][0] == pl["pose_goal"][1])
out["T5"] = t5; out["P6"] = not t5["holds"]
sp = f["sphere"]; out["T6"] = {k: {"T6": v["T6"], "ticks": [v["A"]["ticks"], v["B"]["ticks"]], "decisions": v["A"]["decisions"],
                                   "first_winner_difference": v["first_winner_difference"]} for k, v in sp.items()}
out["P7"] = all(v["T6"] for v in sp.values())
out["within_engine"] = f["within_engine_pass"]
json.dump(out, open(sys.argv[2], "w"), indent=1, default=float)
for k in ("P1", "P2", "P3", "P4"):
    print(k, {kk: vv for kk, vv in out[k].items() if "holds" in kk or kk in ("median", "workers_over_5pct")})
print("P1 out of range", [u for u, ok in out["P1"]["in_range"].items() if not ok], "contact<free", [k for k, (a, b) in out["P1"]["contact_ge_free"].items() if a < b])
print("P3 range", min(out["P3"]["python_over_native"].values()), max(out["P3"]["python_over_native"].values()))
print("P4 trace range", min(tr.values()), max(tr.values()))
for k, v in sc.items(): print(k, v)
print("P5", out["P5"]); print("T5", {k: v for k, v in t5.items() if k != "plan"}); print("P6", out["P6"]); print("T6", out["T6"], "P7", out["P7"])
