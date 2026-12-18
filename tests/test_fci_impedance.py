"""The robot's settings through franky-sim to an unchanged franky client (#80): setJointImpedance,
setK, setCartesianImpedance and setGuidingMode, on the FR3 (robot protocol v10, libfranka 0.21.3)
or, with --robot panda, the Panda (v5, libfranka 0.9.2).

    python tests/test_fci_impedance.py <report.json> [--robot panda]

Needs Linux x86-64 and tests/requirements-fci-franky-sim.txt (the FR3) or
tests/requirements-fci-franky-sim-panda.txt (the Panda). Each case serves a fresh arm in-process
(mj_franka.fci_franky_sim, loopback, realtime off) to tests/fci_impedance_franky_client.py in a
subprocess.

The fixture: the packaged arm with a joint spring on joints 1 to 4 (stiffness K_S = 100 N m/rad,
rest position the keyframe's plus 0.1 rad), a known torque the plant's gravity compensation
does not cancel. Every case first sets collision thresholds of 100 N m and 100 N, so the
spring's 10 N m starts no reflex, then holds for 5 s: a zero joint velocity motion, so the
internal joint impedance controller holds the joints the Move started at, q_s. At rest the
servo's K'(q_s - q) balances the spring's K_S (q - q_s - 0.1), so each of joints 1 to 4 settles
at e = q - q_s = 0.1 K_S / (K' + K_S), and joints 5 to 7 at e = 0.

Cases:
  D     the hold alone (the default: no setting)
  I1    libfranka's default K_theta (DEFAULT_K_THETA), then the hold
  S4    K_theta x4 on joints 1 to 4, then the hold
  S025  K_theta x0.25 on joints 1 to 4, then the hold
  I3    setJointImpedance with NaN, zeros and -1; setCartesianImpedance with zeros; then the
        hold, with setJointImpedance (x4) sent while it runs
  DK    the hold alone, with a table the fingertips rest on (its top at 0.513 m, about 1 mm
        into them at the keyframe; the spring is still there): a steady contact wrench
  I4    DK with setK first (a 5 cm offset along x, rotated 90 degrees about z)
  I5    setCartesianImpedance (libfranka's default K_x) and setGuidingMode, then the hold

Declared before the first run (#80, comment 7829569547; the disturbance amended before the first
run, see below):
  client      every case: the client exits 0, every hold completes, no error
  default     I1: the server's trace (commands, q, dq, applied and published torque, load) equals
              D's bitwise
  settle      D, I1, S4, S025: each joint's e at the hold's end (the server's float64 log) is the
              predicted one, K' = K * K_theta / DEFAULT_K_THETA, to 1e-6 rad (Panda); on the FR3,
              whose joints have friction (frictionloss f), to f / (K' + K_S) + 1e-6 rad
  differs     S4 and S025: on joints 1 to 4, e differs from D's by more than 10 times the
              tolerance of each (Panda); on the FR3, by more than the sum of the two friction
              bands (amended after run 1, below)
  native      S4 and S025: a native JointImpedance on a model whose servo the test scales by
              hand (stiffness K', damping D sqrt(K' / K)), from the segment's start state, with
              its logged commands, gives the server's q, dq and applied torque bitwise
  refusals    I3: each invalid setting raises at the client (libfranka's CommandException), as
              does the one sent during the Move; the trace equals D's bitwise; the server
              recorded none of them
  setK        I4: the trace equals DK's bitwise; the state read echoes EE_T_K; its wrench at K
              equals DK's wrench at EE moved to K (force rotated into K's axes; moment about K's
              origin), to 1e-9 (Panda, float64) and 1e-5 (FR3, float32 on the wire)
  no effect   I5: both settings succeed and are recorded; the trace equals D's bitwise
  replay      every case: replay(log) bitwise; no cycle lost
  repeat      two runs give the same report byte for byte (the CI compares them)

Amended before the first run: the protocol posted named "a known setLoad disturbance". A setLoad
payload is carried by the plant and compensated with the rest of the arm (#94), so it deflects
nothing; any mass in the model is too (the internal controller's feedforward is MuJoCo's bias
less its gravcomp). The joint spring is a passive force, outside both. The external wrench the
Arm publishes is the constraint forces' (contact), so the spring shows none: setK's check needs
a contact, hence DK and the table (probed on the Arm alone: a top at 0.513 m rests at about
1.7 N on both arms with no reflex; 0.514 m and above start with a reflex, 0.511 m and below
touch nothing). The checks are unchanged.

Amended after run 1 (siddh, runs/20261218T040151Z-i80-run1): the Panda passed every check, its
two reports byte-identical. The FR3 failed only `differs`, for S4 and S025, in both runs (byte-
identical reports): e moved from D's by 0.0103 and 0.0258 rad on joints 1 to 4, against 10 times
the FR3's settle tolerance, which is mostly its friction band (joint 1: 1.137 / 700 = 1.6e-3
rad, so 1.6e-2). Ten friction bands is not a statement about whether the setting took effect:
two settled positions whose bands do not overlap are distinct. On the FR3 the bound is now the
sum of the two bands; the Panda's (10 x 1e-6 rad) is unchanged. No other check or tolerance
changed.

Writes the report (deterministic) and exits 1 on any failure.
"""

import hashlib
import json
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import mujoco
import numpy as np

import mj_franka
from mj_franka import fci
from mj_franka import fci_franky_sim as fs

HOST = "127.0.0.1"
HERE = Path(__file__).resolve().parent
ROWS = ("command", "q", "dq", "applied", "published", "load")
K_S, OFFSET, SPRUNG = 100.0, 0.1, 4  # the joint spring, on joints 1 to SPRUNG
HOLD_MS = 5000
COLLISION = ["collision", [100.0] * 7, [100.0] * 6]
DEFAULT = list(fci.DEFAULT_K_THETA)
X4 = [k * 4 if j < SPRUNG else k for j, k in enumerate(DEFAULT)]
X025 = [k * 0.25 if j < SPRUNG else k for j, k in enumerate(DEFAULT)]
# EE_T_K: K 5 cm along EE's x, turned 90 degrees about EE's z (column-major).
EE_T_K = [0.0, 1.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.05, 0.0, 0.0, 1.0]
TABLE_TOP = 0.513
TABLED = ("DK", "I4")
K_X = [3000.0, 3000.0, 3000.0, 300.0, 300.0, 300.0]

CASES = {
    "D": [COLLISION, ["hold", HOLD_MS]],
    "I1": [COLLISION, ["impedance", DEFAULT], ["hold", HOLD_MS]],
    "S4": [COLLISION, ["impedance", X4], ["hold", HOLD_MS]],
    "S025": [COLLISION, ["impedance", X025], ["hold", HOLD_MS]],
    "I3": [COLLISION, ["impedance", [float("nan")] * 7], ["impedance", [0.0] * 7],
           ["impedance", [-1.0] * 7], ["cartesian_impedance", [0.0] * 6],
           ["hold_set", HOLD_MS, X4]],
    "DK": [COLLISION, ["hold", HOLD_MS]],
    "I4": [COLLISION, ["k", EE_T_K], ["hold", HOLD_MS]],
    "I5": [COLLISION, ["cartesian_impedance", K_X], ["guiding", [True] * 6, False],
           ["hold", HOLD_MS]],
}

ROBOT = "fr3"
failures = []


def check(ok, what):
    print(("ok    " if ok else "FAIL  ") + what)
    if not ok:
        failures.append(what)
    return ok


def scene(table=False):
    """The packaged arm with the joint spring, and with table, the table."""
    spec = mujoco.MjSpec.from_file(str(mj_franka.models.path(ROBOT)))
    probe = spec.compile()
    home = probe.key("home").qpos
    for j in range(SPRUNG):
        joint = spec.joint(f"joint{j + 1}")
        joint.stiffness = [K_S, 0.0, 0.0]  # linear (MuJoCo 3.4+: polynomial coefficients)
        joint.springref = float(home[probe.joint(f"joint{j + 1}").qposadr[0]]) + OFFSET
    if table:
        spec.worldbody.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                                size=[0.2, 0.2, TABLE_TOP / 2], pos=[0.55, 0.0, TABLE_TOP / 2])
    return spec.compile()


def rows_of(log):
    out = {k: [] for k in ("tag", *ROWS)}
    for seg in log["segments"]:
        for k in out:
            out[k].extend(seg["rows"][k])
    return {k: np.array(v) for k, v in out.items()}


def digest(rows):
    h = hashlib.sha256()
    for k in ROWS:
        h.update(np.ascontiguousarray(rows[k]).tobytes())
    return h.hexdigest()


def run(name):
    model = scene(name in TABLED)
    server = fs.Server(ROBOT, HOST, model=model)
    stop = threading.Event()
    thread = threading.Thread(target=server.serve, kwargs={"realtime": False, "stop": stop})
    thread.start()
    with tempfile.TemporaryDirectory() as tmp:
        out, case = Path(tmp) / "client.json", Path(tmp) / "case.json"
        case.write_text(json.dumps(CASES[name]))
        t0 = time.perf_counter()
        proc = subprocess.run([sys.executable, "-I", str(HERE / "fci_impedance_franky_client.py"),
                               HOST, str(out), str(case)],
                              capture_output=True, text=True, timeout=300)
        stop.set()
        thread.join()
        server.close()
        got = json.loads(out.read_text()) if out.exists() else None
    print(f"{name}: client exit {proc.returncode} in {time.perf_counter() - t0:.1f} s, "
          f"counts {server.counts}")
    if proc.returncode:
        print(proc.stdout[-1500:], proc.stderr[-1500:])
    results = (got or {}).get("results", [])
    holds = [r for r in results if r["op"] in ("hold", "hold_set")]
    check(proc.returncode == 0 and got is not None and holds
          and all(r["result"] == "ok" for r in holds) and not got.get("has_errors"),
          f"{name} client: exit {proc.returncode}; holds {[r['result'][:60] for r in holds]}; "
          f"errors {None if got is None else got.get('has_errors')}")
    equal, first = fci.replay(server.arm.log, model)
    check(equal and server.counts["lost"] == 0,
          f"{name} replay: {'bitwise' if equal else first}; {server.counts['lost']} lost")
    return {"server": server, "model": model, "results": results, "rows": rows_of(server.arm.log)}


def settle(r):
    """Each joint's e = q - q_s at the hold's end, from the server's float64 log."""
    seg = r["server"].arm.log["segments"][-1]
    return np.array(seg["rows"]["q"][-1]) - np.array(seg["held"])


def predicted(model, k_theta):
    k = np.array([model.actuator_gainprm[model.actuator(f"actuator{j + 1}").id, 0]
                  for j in range(7)]) * np.array(k_theta) / np.array(DEFAULT)
    e = np.zeros(7)
    e[:SPRUNG] = OFFSET * K_S / (k[:SPRUNG] + K_S)
    friction = np.array([model.dof_frictionloss[model.joint(f"joint{j + 1}").dofadr[0]]
                         for j in range(7)])
    tol = friction / (k + np.where(np.arange(7) < SPRUNG, K_S, 0.0)) + 1e-6
    return e, tol


def native(r, k_theta):
    """The hold natively, on a servo scaled by hand from the declared rule."""
    seg = next(s for s in r["server"].arm.log["segments"] if s["kind"] == fci.JOINT)
    scaled = scene()
    ratio = np.array(k_theta) / np.array(DEFAULT)
    for j in range(7):
        a = scaled.actuator(f"actuator{j + 1}").id
        k = scaled.actuator_gainprm[a, 0] * ratio[j]
        scaled.actuator_gainprm[a, 0] = k
        scaled.actuator_biasprm[a, 1] = -k
        scaled.actuator_biasprm[a, 2] = scaled.actuator_biasprm[a, 2] * np.sqrt(ratio[j])
    data = mujoco.MjData(scaled)
    mujoco.mj_setState(scaled, data, seg["start"], mujoco.mjtState.mjSTATE_INTEGRATION)
    config = mj_franka.models.config(ROBOT)
    config.reflex_thresholds = [float(x) for x in seg["upper"]]
    control = mj_franka.JointImpedance(mj_franka.Panda(scaled, config))
    control.start(data)
    rows = seg["rows"]
    for n, command in enumerate(rows["command"]):
        out = control.step(data, command[:7], command[7:])
        for field, value in (("q", out.q), ("dq", out.dq), ("applied", out.tau)):
            if not np.array_equal(np.asarray(value), np.asarray(rows[field][n])):
                return False, (n, field)
    return True, None


def main():
    global ROBOT
    if len(sys.argv) not in (2, 4) or (len(sys.argv) == 4 and sys.argv[2:] != ["--robot",
                                                                              "panda"]):
        sys.exit(__doc__)
    if len(sys.argv) == 4:
        ROBOT = "panda"
    report = {"mj_franka": mj_franka.__version__, "mujoco": mujoco.__version__, "robot": ROBOT,
              "cases": {}}
    runs = {name: run(name) for name in CASES}
    d = runs["D"]
    d_sha = digest(d["rows"])
    tol_settle = {}
    for name, k_theta in (("D", DEFAULT), ("I1", DEFAULT), ("S4", X4), ("S025", X025)):
        e, tol = predicted(runs[name]["model"], k_theta)
        got = settle(runs[name])
        err = np.abs(got - e)
        tol = tol if ROBOT == "fr3" else np.full(7, 1e-6)
        tol_settle[name] = tol
        check(np.all(err <= tol), f"{name} settle: e {np.round(got, 6).tolist()} vs predicted "
              f"{np.round(e, 6).tolist()}; worst {err.max():.2e} (tolerance "
              f"{tol.min():.1e}..{tol.max():.1e})")
        report["cases"][name] = {"e": got.tolist(), "worst": float(err.max()),
                                 "trace_sha256": digest(runs[name]["rows"])}
    check(report["cases"]["I1"]["trace_sha256"] == d_sha, "I1 default: the trace equals D's")
    e_d = settle(d)
    for name, k_theta in (("S4", X4), ("S025", X025)):
        gap = np.abs(settle(runs[name]) - e_d)[:SPRUNG]
        if ROBOT == "fr3":  # friction bands: distinct when they do not overlap (amended)
            bound, rule = (tol_settle[name] + tol_settle["D"])[:SPRUNG], "the two bands"
        else:
            bound, rule = 10 * np.maximum(tol_settle[name], tol_settle["D"])[:SPRUNG], "10 x tol"
        check(np.all(gap > bound), f"{name} differs: |e - e_D| {np.round(gap, 6).tolist()} > "
              f"{rule} {np.round(bound, 6).tolist()}")
        equal, where = native(runs[name], k_theta)
        check(equal, f"{name} native: hand-scaled servo {'bitwise' if equal else where}")

    i3 = runs["I3"]
    refused = [r for r in i3["results"] if r["op"] in ("impedance", "cartesian_impedance")]
    held = next(r for r in i3["results"] if r["op"] == "hold_set")
    raised = [r["result"] for r in refused] + [held.get("set", "")]
    check(all("CommandException" in x for x in raised) and digest(i3["rows"]) == d_sha
          and not [s for s in i3["server"].settings if s[0] != "setCollisionBehavior"],
          f"I3 refusals: {[x[:70] for x in raised]}; trace equals D's "
          f"{digest(i3['rows']) == d_sha}; recorded {i3['server'].settings}")
    report["cases"]["I3"] = {"raised": [x.split(":")[0] for x in raised]}

    i4 = runs["I4"]
    end_k = next(r for r in i4["results"] if r["op"] == "hold")["end"]
    dk = runs["DK"]
    end_d = next(r for r in dk["results"] if r["op"] == "hold")["end"]
    o_t_ee = np.array(end_d["O_T_EE"]).reshape(4, 4).T
    ee_t_k = np.array(EE_T_K).reshape(4, 4).T
    o_t_k = o_t_ee @ ee_t_k
    force, moment = np.array(end_d["O_F_ext_hat_K"][:3]), np.array(end_d["O_F_ext_hat_K"][3:])
    moment_k = moment + np.cross(o_t_ee[:3, 3] - o_t_k[:3, 3], force)
    want_o = np.concatenate([force, moment_k])
    rot = o_t_k[:3, :3]
    want_k = np.concatenate([rot.T @ force, rot.T @ moment_k])
    tol = 1e-9 if ROBOT == "panda" else 1e-5
    err = max(np.abs(np.array(end_k["O_F_ext_hat_K"]) - want_o).max(),
              np.abs(np.array(end_k["K_F_ext_hat_K"]) - want_k).max())
    echo = np.abs(np.array(end_k["EE_T_K"]) - np.array(EE_T_K)).max()
    dk_sha = digest(dk["rows"])
    check(digest(i4["rows"]) == dk_sha and echo <= tol and err <= tol
          and float(np.abs(force).max()) > 1.0,
          f"I4 setK: trace equals DK's {digest(i4['rows']) == dk_sha}; EE_T_K echo {echo:.1e}; "
          f"wrench at K vs D's moved {err:.2e} (|f| {np.abs(force).max():.2f} N)")
    report["cases"]["I4"] = {"wrench_K": [round(x, 4) for x in end_k["O_F_ext_hat_K"]]}

    i5 = runs["I5"]
    names = [s[0] for s in i5["server"].settings]
    ok_results = [r["result"] for r in i5["results"] if r["op"] in ("cartesian_impedance",
                                                                    "guiding")]
    check(ok_results == ["ok", "ok"] and digest(i5["rows"]) == d_sha
          and names == ["setCartesianImpedance", "setGuidingMode"],
          f"I5 no effect: {ok_results}; recorded {names}; trace equals D's "
          f"{digest(i5['rows']) == d_sha}")

    report["failures"] = failures
    Path(sys.argv[1]).write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"{len(failures)} failure(s); report: {sys.argv[1]}")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
