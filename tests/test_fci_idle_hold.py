"""Holding the arm with physics running between Moves (#81), through franky-sim to an unchanged
franky client: the FR3 (robot protocol v10, libfranka 0.21.3) or, with --robot panda, the Panda
(v5, libfranka 0.9.2).

    python tests/test_fci_idle_hold.py <report.json> [--robot panda]

Needs Linux x86-64 and tests/requirements-fci-franky-sim.txt (the FR3) or
tests/requirements-fci-franky-sim-panda.txt (the Panda). Each case serves a fresh arm in-process
with fci_franky_sim.Server(idle="hold"), paced to the wall clock (serve(realtime=True)), to
tests/fci_impedance_franky_client.py in a subprocess. The client pauses between Moves for a set
time, sending nothing.

Cases:
  H1   a JointMotion (joints 1 and 7 by 0.1 rad), 1 s of nothing, the JointMotion back
  H1T  franky's CartesianImpedanceMotion (torque control) for 0.5 s, 1 s of nothing, a JointMotion
  H3   the bare flange with examples/mounted_tool.py's pusher, a setLoad payload (0.5 kg), then H1
  H4   a table 6 mm below the fingertips (top 0.505 m), contact thresholds of 1 N and 1 N m
       (reflex at 100), a slow JointMotion (joint 2 by 0.05 rad, franky's relative dynamics
       0.1) that presses the hand onto it, 1 s of nothing, a 0.5 s zero-velocity hold
  H5   tests/test_fci_impedance.py's joint spring (joints 1 to 4), a 0.5 s hold, 0.5 s of nothing,
       setJointImpedance x0.25 on joints 1 to 4, 1.5 s of nothing, the hold again

Declared before the first run (#81, comment 7829569864; amended before it, see below):
  client     every case: the client exits 0, every motion completes, no error
  replay     every case: replay(log) bitwise; no cycle lost; no reflex
  hold       H1, H3, H4, H5: every period of the gap holds the last desired joints of the Move
             before it, with zero desired velocity (the logged command), bitwise; H1T: the joints
             where the torque Move left the arm, bitwise
  next       every case: the Move after the gap starts from the state at the gap's end (its
             segment's start joints equal the gap's last measured joints, bitwise)
  lag        H1: joint 7's lag |q - q_d| at the gap's end is below its lag at the Move's end
  payload    H3: every gap period runs on the loaded plant (the segment's payload is the client's)
  contact    H4: every state published in the gap shows a Cartesian contact flag and no collision
  settle     H5: after the setting, joints 1 to 4 at the gap's end are at the hold's equilibrium
             for the new gains, q = (K' T + K_S R) / (K' + K_S) for the hold target T and the
             spring's rest position R, to 1e-3 rad (it settles over the 1.5 s gap); on the FR3
             within its friction band f / (K' + K_S) more; and the gap's segment has the gains
  time       every case: between consecutive published states the Arm's period advances by 0 or
             1, never more; by 1 for every idle step; by 0 only within a Move before its first
             command, or after a setting (a server publishes the state a setting changes)
  wall clock reported, not gated: the idle periods counted against the client's pauses
  pause      the default (idle="pause") is unchanged: every existing franky-sim report equals
             main's byte for byte (the CI's steps; the run comparing both commits)

The report records only what the wall clock does not change (the checks' outcomes and the
segments' kinds); the idle period counts go to the log.

Amended before the first run: the protocol posted named "a setLoad change during the gap (the
arm sags and settles)" for H5. A setLoad payload is carried and compensated by the plant at once
(#94), so nothing sags; the disturbance is now a change of gains with the joint spring of
tests/test_fci_impedance.py, which moves the hold's equilibrium. H1T (the hold after torque
control) and H4's contact thresholds were added.

Run 2 (siddh, runs/20261218T041416Z-i80-run2) crashed in every case at the server's start: with
the hold, the shim no longer set franky-sim's idle torque tracker, which franky-sim needs to
publish its first state. Fixed in the shim (6528282); no check changed.
Amended after run 3 (runs/20261218T042654Z-i80-run3): H1, H1T, H3 and H5 passed on the FR3, and
H1, H1T and H3 on the Panda, where H5's settle check then crashed on its own tolerance (a scalar
where the FR3's is per joint: a test bug, fixed). H4 failed on both arms, by its fixture: with
the hold, physics runs from the server's start, before the client sets its thresholds, and the
table the fingertips started in (0.513 m) struck them at 47 to 73 N on the Arm alone, a reflex
at the profile's 20 N. The table is now 6 mm below the fingertips and the client presses the
hand onto it after setting the thresholds (probed on the Arm alone: about 22 N, no reflex, on
both arms). The checks are unchanged.

Writes the report and exits 1 on any failure.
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

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "examples"))
import mounted_tool as tool  # noqa: E402  (the pusher's dimensions and inertia)

HOST = "127.0.0.1"
HERE = Path(__file__).resolve().parent
K_S, OFFSET, SPRUNG = 100.0, 0.1, 4  # as tests/test_fci_impedance.py's spring
TABLE_TOP = 0.505
DEFAULT = list(fci.DEFAULT_K_THETA)
X025 = [k * 0.25 if j < SPRUNG else k for j, k in enumerate(DEFAULT)]
SWING = [0.1, 0, 0, 0, 0, 0, 0.1]
BACK = [-x for x in SWING]
COLLISION = ["collision", [100.0] * 7, [100.0] * 6]
LOAD = ["load", 0.5, [0.0, 0.0, 0.05], [1e-3, 0, 0, 0, 1e-3, 0, 0, 0, 1e-3]]

CASES = {
    "H1": ("plain", [["joint", SWING], ["sleep", 1.0], ["joint", BACK]]),
    "H1T": ("plain", [["torque_hold", 500], ["sleep", 1.0], ["joint", SWING]]),
    "H3": ("pusher", [LOAD, ["joint", SWING], ["sleep", 1.0], ["joint", BACK]]),
    "H4": ("table", [["collision", [100.0] * 7, [100.0] * 6, [1.0] * 7, [1.0] * 6],
                     ["joint", [0, 0.05, 0, 0, 0, 0, 0], 0.1], ["sleep", 1.0], ["hold", 500]]),
    "H5": ("spring", [COLLISION, ["hold", 500], ["sleep", 0.5], ["impedance", X025],
                      ["sleep", 1.5], ["hold", 500]]),
}

ROBOT = "fr3"
failures = []


def check(ok, what):
    print(("ok    " if ok else "FAIL  ") + what)
    if not ok:
        failures.append(what)
    return ok


def scene(kind):
    spec = mujoco.MjSpec.from_file(str(mj_franka.models.path(ROBOT, kind != "pusher")))
    if kind == "pusher":
        flange = spec.site("flange")
        body = spec.body("link7").add_body(
            name="pusher", pos=flange.pos, quat=flange.quat, gravcomp=1, explicitinertial=True,
            mass=tool.MASS, ipos=tool.COM, inertia=tool.INERTIA)
        body.add_geom(name="pusher", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                      size=[tool.RADIUS, tool.LENGTH / 2, 0], pos=[0, 0, tool.LENGTH / 2],
                      contype=2, conaffinity=1)
        body.add_site(name="wrench_ref", pos=tool.WRENCH_POS, size=[0.002] * 3)
    if kind == "table":
        spec.worldbody.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                                size=[0.2, 0.2, TABLE_TOP / 2], pos=[0.55, 0.0, TABLE_TOP / 2])
    if kind == "spring":
        probe = spec.compile()
        home = probe.key("home").qpos
        for j in range(SPRUNG):
            joint = spec.joint(f"joint{j + 1}")
            joint.stiffness = [K_S, 0.0, 0.0]  # linear (MuJoCo 3.4+: polynomial coefficients)
            joint.springref = float(home[probe.joint(f"joint{j + 1}").qposadr[0]]) + OFFSET
    return spec.compile()


def run(name):
    kind, ops = CASES[name]
    model = scene(kind)
    published = []
    server = None

    def on_publish(message_id, state):
        rs = server._server
        published.append((message_id, state["_period"], rs.current_motion_id,
                          bool(np.any(state["cartesian_contact"])),
                          bool(np.any(state["cartesian_collision"]))
                          or bool(np.any(state["joint_collision"])), len(rs.settings)))

    pusher = kind == "pusher"
    server = fs.Server(ROBOT, HOST, model=model, hand=not pusher,
                       reflex_site="wrench_ref" if pusher else None, idle="hold",
                       on_publish=on_publish)
    stop = threading.Event()
    thread = threading.Thread(target=server.serve, kwargs={"realtime": True, "stop": stop})
    thread.start()
    with tempfile.TemporaryDirectory() as tmp:
        out, case = Path(tmp) / "client.json", Path(tmp) / "case.json"
        case.write_text(json.dumps(ops))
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
    moves = [r for r in results if r["op"] in ("joint", "hold", "torque_hold")]
    check(proc.returncode == 0 and got is not None and moves
          and all(r["result"] == "ok" for r in results) and not got.get("has_errors"),
          f"{name} client: exit {proc.returncode}; results {[r['result'][:50] for r in results]}")
    equal, first = fci.replay(server.arm.log, model)
    kinds = [s["kind"] for s in server.arm.log["segments"]]
    check(equal and server.counts["lost"] == 0 and server.counts["reflex_aborts"] == 0
          and "reflex" not in kinds,
          f"{name} replay: {'bitwise' if equal else first}; {server.counts['lost']} lost; "
          f"segments {kinds}")
    return {"server": server, "model": model, "results": results, "published": published,
            "kinds": kinds, "ops": ops}


def timeline(log):
    """Every logged step, in order: (segment index, row index, tag)."""
    out = []
    for s, seg in enumerate(log["segments"]):
        for n, tag in enumerate(seg["rows"]["tag"]):
            out.append((s, n, tag))
    return out


def runs_of(steps):
    """The steps grouped into runs of Move steps (tag >= 0) and idle steps (tag -1)."""
    groups = []
    for step in steps:
        moving = step[2] >= 0
        if not groups or groups[-1][0] != moving:
            groups.append((moving, []))
        groups[-1][1].append(step)
    return groups


def row(log, step, field):
    return np.asarray(log["segments"][step[0]]["rows"][field][step[1]])


def gaps(r):
    """For each Move followed by an idle run and another Move: (last Move step, idle steps,
    first step of the next Move)."""
    groups = runs_of(timeline(r["server"].arm.log))
    out = []
    for i in range(len(groups) - 2):
        if groups[i][0] and not groups[i + 1][0] and groups[i + 2][0]:
            out.append((groups[i][1][-1], groups[i + 1][1], groups[i + 2][1][0]))
    return out


def hold_checks(name, r, torque=False):
    log = r["server"].arm.log
    found = gaps(r)
    if not check(len(found) >= 1, f"{name} gaps: {len(found)} Move-gap-Move sequences"):
        return None
    last, idle, nxt = found[0]
    if torque:
        target = row(log, last, "q")  # where the torque Move left the arm
    else:
        target = row(log, last, "command")[:7]  # the Move's last q_d
    commands = np.array([row(log, s, "command") for s in idle])
    ok = (np.array_equal(commands[:, :7], np.broadcast_to(target, (len(idle), 7)))
          and not np.any(commands[:, 7:]))
    if name == "H5":  # the hold's target carries over the setting; it is the first Move's q_d
        ok = ok and len({s[0] for s in idle}) == 2
    check(ok, f"{name} hold: {len(idle)} gap periods hold "
          f"{'the joints the torque Move left' if torque else 'the last q_d'}, dq_d = 0")
    seg = log["segments"][nxt[0]]
    data = mujoco.MjData(r["model"])
    mujoco.mj_setState(r["model"], data, seg["start"], mujoco.mjtState.mjSTATE_INTEGRATION)
    start_q = data.qpos[:7].copy()
    check(nxt[1] == 0 and np.array_equal(start_q, row(log, idle[-1], "q")),
          f"{name} next: the Move after the gap starts from the gap's last state")
    return last, idle, nxt, target


def time_checks(name, r):
    pub = r["published"]
    bad, idle_steps = [], 0
    for a, b in zip(pub, pub[1:]):
        delta = b[1] - a[1]
        if delta == 1 and b[2] == 0:
            idle_steps += 1
        if delta not in (0, 1):
            bad.append((a, b))
        elif delta == 0 and b[2] == 0 and b[5] == a[5]:
            bad.append((a, b))  # idle, no setting between, and not stepped
    check(not bad, f"{name} time: {len(pub)} states; period steps of 0 or 1 only as declared "
          f"({len(bad)} violations{'; first ' + str(bad[0]) if bad else ''})")
    print(f"{name} wall clock: {r['server'].counts.get('idle')} idle periods; "
          f"{idle_steps} idle states published while connected; client pauses "
          f"{[op[1] for op in r['ops'] if op[0] == 'sleep']} s")


def main():
    global ROBOT
    if len(sys.argv) not in (2, 4) or (len(sys.argv) == 4 and sys.argv[2:] != ["--robot",
                                                                              "panda"]):
        sys.exit(__doc__)
    if len(sys.argv) == 4:
        ROBOT = "panda"
    report = {"mj_franka": mj_franka.__version__, "mujoco": mujoco.__version__, "robot": ROBOT,
              "cases": {}}
    for name in CASES:
        r = run(name)
        time_checks(name, r)
        h = hold_checks(name, r, torque=name == "H1T")
        log = r["server"].arm.log
        if h and name == "H1":
            last, idle, nxt, target = h
            lag_end = abs(row(log, last, "q")[6] - target[6])
            lag_gap = abs(row(log, idle[-1], "q")[6] - target[6])
            check(lag_gap < lag_end, f"H1 lag: joint 7 {lag_end:.2e} rad at the Move's end, "
                  f"{lag_gap:.2e} at the gap's end")
        if h and name == "H3":
            segs = {s[0] for s in h[1]}
            check(all(log["segments"][s]["payload"] is not None
                      and log["segments"][s]["payload"]["m_load"] == LOAD[1] for s in segs),
                  f"H3 payload: the gap's segments carry the {LOAD[1]} kg load")
        if h and name == "H4":
            # The state after the step of row n of a segment carries period start_period + n + 1.
            periods = {log["segments"][s]["start_period"] + n + 1 for s, n, _ in h[1]}
            span = [p for p in r["published"] if p[2] == 0 and p[1] in periods]
            check(span and all(p[3] and not p[4] for p in span),
                  f"H4 contact: {len(span)} gap states, contact flag in all "
                  f"{all(p[3] for p in span)}, collision in none {not any(p[4] for p in span)}")
        if h and name == "H5":
            last, idle, nxt, target = h
            seg = log["segments"][idle[-1][0]]
            model = r["model"]
            k = np.array([model.actuator_gainprm[model.actuator(f"actuator{j + 1}").id, 0]
                          for j in range(7)]) * np.array(X025) / np.array(DEFAULT)
            ref = np.array([model.qpos_spring[model.joint(f"joint{j + 1}").qposadr[0]]
                            for j in range(7)])
            want = (k * target + K_S * ref) / (k + K_S)
            got = row(log, idle[-1], "q")
            friction = np.array([model.dof_frictionloss[model.joint(f"joint{j + 1}").dofadr[0]]
                                 for j in range(7)])
            tol = 1e-3 + (friction / (k + K_S) if ROBOT == "fr3" else np.zeros(7))
            err = np.abs(got - want)[:SPRUNG]
            check(np.all(err <= tol[:SPRUNG]) and seg["gains"] is not None
                  and np.array_equal(seg["gains"], X025),
                  f"H5 settle: joints 1-4 {np.round(got[:SPRUNG], 5).tolist()} vs "
                  f"{np.round(want[:SPRUNG], 5).tolist()}, worst {err.max():.2e}; gains "
                  f"{None if seg['gains'] is None else seg['gains'][:SPRUNG].tolist()}")
        report["cases"][name] = {"segments": sorted(set(r["kinds"]))}

    report["failures"] = failures
    Path(sys.argv[1]).write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"{len(failures)} failure(s); report: {sys.argv[1]}")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
