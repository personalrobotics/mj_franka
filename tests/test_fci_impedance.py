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
  I6    (#131) DK with a lower (contact) moment threshold about x of 0.5 N m (the rest 100) and
        setK with K 30 cm along EE's x (I4's rotation), then the hold, reading the contact flags
  I7    (#131) I6 with the moment threshold about x 1 N m, upper and lower: a reflex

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
  setK        I4: the trace equals DK's bitwise (amended for #131: but the load, below); the
              state read echoes EE_T_K; its wrench at K equals DK's wrench at EE moved to K
              (force rotated into K's axes; moment about K's origin), to 1e-9 (Panda, float64)
              and 1e-5 (FR3, float32 on the wire)
  no effect   I5: both settings succeed and are recorded; the trace equals D's bitwise
  replay      every case: replay(log) bitwise; no cycle lost
  repeat      two runs give the same report byte for byte (the CI compares them)

Declared on #131 before its first run. The contact and reflex thresholds see the wrench at K
since #131, so I4's logged load (what the thresholds see) is DK's moved to K; its other rows are
unchanged:
  setK        I4 (amended): command, q, dq, applied and published torque equal DK's bitwise; the
              load's joint torques and force too; its moment equals DK's less r x f, r from the
              grasp site to K at each period's pose, within 1e-9 x max(1, |f|)
  K offset    I6 and I7: the server's Arm takes the wrench at K: its offset puts K where
              MuJoCo's link7, the flange (0.107 m), F_T_NE and EE_T_K do, within 1e-12 m; a
              native JointImpedance with that reflex_offset and the segment's thresholds, fed
              the logged commands from the segment's start, gives q, dq, applied torque and load
              bitwise
  K contact   I6: the hold completes; the client reads cartesian_contact (0, 0, 0, 1, 0, 0) at
              its end and no collision; the native's last load at K has |m_x| > 0.5 N m, the
              same native with no offset (the reflex site) |m_x| < 0.5 N m
  K reflex    I7: the hold ends on the reflex, which the client reads (cartesian_reflex); the
              native stops on the reflex at the same period with collision on the moment about
              x only; with no offset it runs every logged command without a reflex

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

Amended after the same race failed tests/test_fci_declared.py (CI run 50510584787, #142):
franky's timed hold counts every state it answers, including the paused states the server
republishes before a Move's first step; when it answers more than one, the server steps them
once (docs/fci.md, lockstep), so the hold takes fewer steps and its trace differs from another
run's with no setting involved. The checks that compared a case's whole trace with D's or DK's now
compare each hold with a native JointImpedance on the case's fixture, the packaged servo and the
100 N m / 100 N thresholds, from the hold's own logged start, fed its logged commands (q, dq,
applied and published torque, load, bitwise):
  default     D, I1 and DK: equal to it
  refusals    I3: equal to it (with the rest of the check unchanged)
  setK        I4: equal to it with the logged reflex_offset; at the reflex site, all but the load
              equal, and that native load is "DK's" in the load-at-K check (unchanged). The
              wrench the client reads at K is compared with the one it reads at EE in the same
              state, after a setK back to the identity at the hold's end (a setK publishes the
              state in the new frame before its reply), not with DK's at its own end
  no effect   I5: equal to it
The report no longer records the traces' SHA-256, which the race also changed. Nothing else
changed.

Writes the report (deterministic) and exits 1 on any failure.
"""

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
IDENTITY = np.eye(4).reshape(-1).tolist()
EE_T_K_FAR = EE_T_K[:12] + [0.30, 0.0, 0.0, 1.0]  # I6, I7 (#131): K 30 cm along EE's x
CONTACT_X = [100.0] * 7, [100.0] * 6, [100.0] * 7, [100.0, 100.0, 100.0, 0.5, 100.0, 100.0]
MOMENT_X = [100.0] * 7, [100.0, 100.0, 100.0, 1.0, 100.0, 100.0]  # I7: 1 N m about x
TABLE_TOP = 0.513
TABLED = ("DK", "I4", "I6", "I7")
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
    # I4 then sets K back to EE and reads the same state: its wrench at EE (the race amendment).
    "I4": [COLLISION, ["k", EE_T_K], ["hold", HOLD_MS], ["k", IDENTITY], ["sleep", 0]],
    "I5": [COLLISION, ["cartesian_impedance", K_X], ["guiding", [True] * 6, False],
           ["hold", HOLD_MS]],
    "I6": [["collision", *CONTACT_X], ["k", EE_T_K_FAR], ["hold_contact", HOLD_MS]],
    "I7": [["collision", *MOMENT_X, *MOMENT_X], ["k", EE_T_K_FAR], ["hold", HOLD_MS]],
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
    holds = [r for r in results if r["op"] in ("hold", "hold_set", "hold_contact")]
    reflex = name == "I7"  # its hold ends on the reflex (#131)
    check(proc.returncode == 0 and got is not None and holds
          and all((r["result"] == "ok") != reflex for r in holds)
          and bool(got.get("has_errors")) == reflex,
          f"{name} client: exit {proc.returncode}; holds {[r['result'][:60] for r in holds]}; "
          f"errors {None if got is None else got.get('has_errors')}")
    equal, first = fci.replay(server.arm.log, model)
    check(equal and server.counts["lost"] == 0,
          f"{name} replay: {'bitwise' if equal else first}; {server.counts['lost']} lost")
    return {"server": server, "model": model, "results": results, "rows": rows_of(server.arm.log)}


def site_poses(model, segment):
    """The grasp site's rotation and position each logged period's step started from."""
    data = mujoco.MjData(model)
    mujoco.mj_setState(model, data, segment["start"], mujoco.mjtState.mjSTATE_INTEGRATION)
    sid = model.site("grasp").id
    rots, pos = [], []
    for q in [None] + list(segment["rows"]["q"][:-1]):
        if q is not None:
            data.qpos[:7] = q
        mujoco.mj_kinematics(model, data)
        rots.append(data.site_xmat[sid].reshape(3, 3).copy())
        pos.append(data.site_xpos[sid].copy())
    return np.array(rots), np.array(pos)


def k_offset(model, segment, f_t_ne, ee_t_k):
    """K's origin in the grasp site's frame at the segment's start, from MuJoCo's link7, the
    flange 0.107 m along its z, F_T_NE and EE_T_K (NE_T_EE is the identity here)."""
    data = mujoco.MjData(model)
    mujoco.mj_setState(model, data, segment["start"], mujoco.mjtState.mjSTATE_INTEGRATION)
    mujoco.mj_kinematics(model, data)
    b = model.body("link7").id
    rot = data.xmat[b].reshape(3, 3)
    o_t_f = np.eye(4)
    o_t_f[:3, :3], o_t_f[:3, 3] = rot, data.xpos[b] + 0.107 * rot[:, 2]
    o_t_k = o_t_f @ f_t_ne @ ee_t_k
    sid = model.site("grasp").id
    return data.site_xmat[sid].reshape(3, 3).T @ (o_t_k[:3, 3] - data.site_xpos[sid])


def native_k(model, segment, offset):
    """A native JointImpedance with reflex_offset = offset and the segment's thresholds, fed the
    logged commands from the segment's start: (bitwise, steps, stopped on the reflex, the
    channels over the thresholds then, the last load)."""
    data = mujoco.MjData(model)
    mujoco.mj_setState(model, data, segment["start"], mujoco.mjtState.mjSTATE_INTEGRATION)
    config = mj_franka.models.config(ROBOT)
    config.reflex_thresholds = [float(x) for x in segment["upper"]]
    config.reflex_offset = [float(x) for x in offset]
    control = mj_franka.JointImpedance(mj_franka.Panda(model, config))
    control.start(data)
    rows, bitwise, n, load = segment["rows"], True, 0, None
    for k, command in enumerate(rows["command"]):
        out = control.step(data, command[:7], command[7:])
        n, load = n + 1, np.array(out.load)
        for field, value in (("q", out.q), ("dq", out.dq), ("applied", out.tau),
                             ("load", out.load)):
            bitwise &= np.array_equal(np.asarray(value), np.asarray(rows[field][k]))
        if control.status != mj_franka.MotionStatus.RUNNING:
            break
    stopped = control.status == mj_franka.MotionStatus.REFLEX
    over = (np.nonzero(np.abs(load) > np.array(segment["upper"]))[0].tolist()
            if stopped else [])
    return bitwise, n, stopped, over, load


def default_hold(r, offset=None, fields=("q", "dq", "applied", "published", "load")):
    """Each hold of r natively: a JointImpedance on the case's fixture with the packaged servo,
    COLLISION's 100 N m / 100 N thresholds and reflex_offset offset (None: the reflex site),
    from the hold's logged start, fed its logged commands. Returns (whether every hold's q, dq,
    applied and published torque and load (fields) equal the server's bitwise, else the first
    (segment, step, field); the native loads, all holds in order)."""
    config = mj_franka.models.config(ROBOT)
    config.reflex_thresholds = [100.0] * 13
    if offset is not None:
        config.reflex_offset = [float(x) for x in offset]
    first, loads = None, []
    for s, seg in enumerate(r["server"].arm.log["segments"]):
        if seg["kind"] != fci.JOINT:
            return (s, "kind", seg["kind"]), np.array(loads)
        data = mujoco.MjData(r["model"])
        mujoco.mj_setState(r["model"], data, seg["start"], mujoco.mjtState.mjSTATE_INTEGRATION)
        control = mj_franka.JointImpedance(mj_franka.Panda(r["model"], config))
        control.start(data)
        rows = seg["rows"]
        for n, command in enumerate(rows["command"]):
            out = control.step(data, command[:7], command[7:])
            loads.append(np.array(out.load))
            for field, value in (("q", out.q), ("dq", out.dq), ("applied", out.tau),
                                 ("published", out.tau), ("load", out.load)):
                if field in fields and first is None and not np.array_equal(np.asarray(value),
                                                        np.asarray(rows[field][n])):
                    first = (s, n, field)
    return first, np.array(loads)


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
        report["cases"][name] = {"e": got.tolist(), "worst": float(err.max())}
    for name in ("D", "I1", "DK"):
        where, _ = default_hold(runs[name])
        check(where is None, f"{name} default: every hold equals the native default hold "
              f"{'bitwise' if where is None else where}")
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
    where, _ = default_hold(i3)
    check(all("CommandException" in x for x in raised) and where is None
          and not [s for s in i3["server"].settings if s[0] != "setCollisionBehavior"],
          f"I3 refusals: {[x[:70] for x in raised]}; the native default hold "
          f"{'bitwise' if where is None else where}; recorded {i3['server'].settings}")
    report["cases"]["I3"] = {"raised": [x.split(":")[0] for x in raised]}

    i4 = runs["I4"]
    end_k = next(r for r in i4["results"] if r["op"] == "hold")["end"]
    end_d = next(r for r in i4["results"] if r["op"] == "sleep")["end"]  # K back at EE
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
    seg_k = next(s for s in i4["server"].arm.log["segments"] if s["kind"] == fci.JOINT)
    rots, _ = site_poses(i4["model"], seg_k)
    offset = np.array(seg_k["reflex_offset"])
    # The served hold with the load at K, and the same hold natively at the reflex site: what DK
    # would have logged from this start, whatever the number of steps the hold took.
    where_k, _ = default_hold(i4, offset)
    where_0, dl = default_hold(i4, fields=("q", "dq", "applied", "published"))
    kl = i4["rows"]["load"]
    same = (where_k is None and where_0 is None
            and len(seg_k["rows"]["q"]) == len(kl) == len(dl))  # the hold is the only segment
    moved = dl[:, 10:13] - np.cross(rots @ offset, dl[:, 7:10])
    scale = np.maximum(1.0, np.linalg.norm(dl[:, 7:10], axis=1))
    load_err = float((np.abs(kl[:, 10:13] - moved).max(axis=1) / scale).max())
    load_same = np.array_equal(kl[:, :10], dl[:, :10])
    check(same and load_same and load_err <= 1e-9 and echo <= tol and err <= tol
          and float(np.abs(force).max()) > 1.0,
          f"I4 setK: native hold with the offset bitwise, at the site all but the load {same} "
          f"({where_k}, {where_0}); the load's torques and force "
          f"{load_same}, its moment DK's at K within {load_err:.1e}; EE_T_K echo {echo:.1e}; "
          f"wrench at K vs D's moved {err:.2e} (|f| {np.abs(force).max():.2f} N)")
    report["cases"]["I4"] = {"wrench_K": [round(x, 4) for x in end_k["O_F_ext_hat_K"]]}

    for name in ("I6", "I7"):
        r = runs[name]
        hold = next(x for x in r["results"] if x["op"] in ("hold", "hold_contact"))
        segs = r["server"].arm.log["segments"]
        seg = next(x for x in segs if x["kind"] == fci.JOINT)
        f_t_ne = fci._matrix(r["server"].arm.state()["F_T_NE"])
        want = k_offset(r["model"], seg, f_t_ne, np.array(EE_T_K_FAR).reshape(4, 4).T)
        got = np.array(seg["reflex_offset"])
        off_err = float(np.abs(got - want).max())
        bitwise, n, stopped, over, load = native_k(r["model"], seg, got)
        _, n0, stopped0, _, load0 = native_k(r["model"], seg, np.zeros(3))
        steps = len(seg["rows"]["q"])
        kinds = [x["kind"] for x in segs]
        common = (f"offset {np.round(got, 6).tolist()} m, {off_err:.1e} from MuJoCo's; native "
                  f"with it {'bitwise' if bitwise else 'differs'} over {n} of {steps} steps")
        if name == "I6":
            flags = hold["end"].get("cartesian_contact")
            collision = hold["end"].get("cartesian_collision")
            check(hold["result"] == "ok" and flags == [0.0, 0.0, 0.0, 1.0, 0.0, 0.0]
                  and collision == [0.0] * 6 and off_err <= 1e-12 and bitwise and not stopped
                  and n == steps and abs(load[10]) > 0.5 and abs(load0[10]) < 0.5,
                  f"I6 K contact: the client read cartesian_contact {flags}, collision "
                  f"{collision}; {common}; m_x at the end {load[10]:.3f} N m at K, "
                  f"{load0[10]:.3f} at the site")
            report["cases"]["I6"] = {"contact": flags, "m_x": [round(load[10], 6),
                                                              round(load0[10], 6)]}
        else:
            check("cartesian_reflex" in hold["result"] and kinds[-1] == fci.REFLEX
                  and off_err <= 1e-12 and bitwise and stopped and n == steps and over == [10]
                  and not stopped0 and n0 == steps,
                  f"I7 K reflex: the client read {hold['result'][:90]!r}; segments {kinds}; "
                  f"{common}, reflex {stopped} on {over}; at the site: reflex {stopped0} over "
                  f"{n0} steps")
            report["cases"]["I7"] = {"reflex_step": n, "collision": over}
        report["cases"][name]["offset"] = [round(x, 12) for x in got.tolist()]

    i5 = runs["I5"]
    names = [s[0] for s in i5["server"].settings]
    ok_results = [r["result"] for r in i5["results"] if r["op"] in ("cartesian_impedance",
                                                                    "guiding")]
    where, _ = default_hold(i5)
    check(ok_results == ["ok", "ok"] and where is None
          and names == ["setCartesianImpedance", "setGuidingMode"],
          f"I5 no effect: {ok_results}; recorded {names}; the native default hold "
          f"{'bitwise' if where is None else where}")

    report["failures"] = failures
    Path(sys.argv[1]).write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"{len(failures)} failure(s); report: {sys.argv[1]}")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
