"""Joint position and velocity motion generators through franky-sim, to unchanged clients
(#58, PR 5; design E3).

    python tests/test_fci_franky_sim_joint.py <report.json>

Needs Linux x86-64 and tests/requirements-fci-franky-sim.txt. Each case serves a fresh FR3 (the
packaged model, at home) in-process on loopback; each client runs in a subprocess and imports
nothing from mj_franka.

Cases (tests/fci_joint_libfranka_client.py, pylibfranka 0.21.3, unless noted):
  P   two joint position motions with libfranka's generate_joint_position_motion law (5 s each)
  P2  P again
  PR  P with the server paced to 1 ms (realtime on)
  V   one joint velocity motion with generate_joint_velocity_motion's law (2 s)
  X   first a joint position Move under the Cartesian impedance controller and a Cartesian pose
      Move, both of which the server must refuse; then one motion of P's
  W   franky 2.1.0's examples/waypoints.py (tests/fci_joint_franky_client.py): a joint waypoint
      motion, then a Cartesian waypoint motion (refused until Cartesian generators are served)
Negative controls, each a deliberate defect in the shim that the native check must detect:
  N1  P with each position command tracked as a hold (dq_d = 0)
  N2  V with q_d advanced from the measured q, as franky-sim's own echo does, not from the last
      q_d

The native reference. A native mj_franka Motion (the robot side of mj_franka's own joint
motions: no filter and no rate limiter, since the client shaped the command already), started
from each joint segment's logged start state and stepped with the commands the server received.

Declared before the first run. For P, P2, PR, V and X:
  client     exits 0; every motion completes (libfranka's Move succeeds) and the robot is Idle
             after it
  lockstep   no cycle lost; after a motion's first step, each step answers the state the step
             before it published; every step's command is the one the client sent for that
             message_id, bitwise
  segments   one joint segment per motion, each with the motion's generator
  native     each segment equals the native Motion bitwise at every step: q, dq, the applied
             torque, q_d and dq_d; the native Motion stays running (none of its limit checks
             trips)
  echo       every state the client read after a joint step carries the desired state the Arm
             tracked and the torque it applied, rounded to float32: q_d, dq_d, ddq_d, tau_J_d
  replay     mj_franka.fci.replay(log) bitwise
For X:
  refused    both Moves are aborted (libfranka's CommandException), and no step is taken before
             the motion that follows
For W:
  franky     the joint waypoint motion completes, ending within 1e-2 rad of its last waypoint
             on every joint; the Cartesian waypoint motion is refused; the robot reports no
             error
  server     no cycle lost; one joint segment; native and replay bitwise, as above
Together:
  repeat     P, P2 and PR give the same trace (commands, q, dq, applied torque, load), bitwise
  detected   N1 and N2 differ from the native Motion

Run 1 (siddh, runs/20261213T230131Z-pr5-test): the pylibfranka client crashed writing its
output (a variable named like the output path); W, repeat and the negative controls passed.
Run 2 (runs/20261213T230358Z-pr5-joint): the runner looked for client.out, but numpy wrote
client.out.npz. Checks unchanged.

Writes the report (deterministic: steps, hashes, outcomes) and exits 1 on any failure.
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
ROWS = ("command", "q", "dq", "applied", "load")
TYPE = {"position": mj_franka.MotionType.JOINT_POSITION,
        "velocity": mj_franka.MotionType.JOINT_VELOCITY}
LAST = np.array([0.4, -0.3, 0.1, -2.3, 0.0, 2.2, 0.5])  # waypoints.py's last joint waypoint

failures = []


def check(ok, what):
    print(("ok    " if ok else "FAIL  ") + what)
    if not ok:
        failures.append(what)
    return ok


def f32(x):
    return np.asarray(x, dtype=np.float32).astype(np.float64)


def rows_of(segments):
    out = {k: [] for k in ("tag", *ROWS)}
    for seg in segments:
        for k in out:
            out[k].extend(seg["rows"][k])
    return {k: np.array(v) for k, v in out.items()}


def digest(rows):
    h = hashlib.sha256()
    for k in ROWS:
        h.update(np.ascontiguousarray(rows[k]).tobytes())
    return h.hexdigest()


def track_as_hold(self, target_q):
    """N1's defect: a position command tracked with dq_d = 0."""
    self._tracked_state_components["tau_J_d"].set(self._time(), np.zeros(7))
    self.arm.track(target_q, np.zeros(7))


def q_d_from_measured(self, target_dq):
    """N2's defect: q_d = the measured q advanced 1 ms, as franky-sim's echo has it."""
    self._tracked_state_components["tau_J_d"].set(self._time(), np.zeros(7))
    self.arm.track(self.arm.state()["q"] + np.asarray(target_dq) * fci.DT, target_dq)


def run(name, client, args, realtime=False, defect=None):
    published = {}
    saved = {}
    if defect:
        saved = {k: getattr(fs._Robot, k) for k in defect}
        for k, v in defect.items():
            setattr(fs._Robot, k, v)
    try:
        server = fs.Server("fr3", HOST, on_publish=lambda m, s: published.__setitem__(m, s))
        stop = threading.Event()
        thread = threading.Thread(target=server.serve, kwargs={"realtime": realtime,
                                                               "stop": stop})
        thread.start()
        with tempfile.TemporaryDirectory() as tmp:
            franky = client.endswith("franky_client.py")
            out = Path(tmp) / ("client.json" if franky else "client.npz")  # savez adds .npz
            t0 = time.perf_counter()
            proc = subprocess.run([sys.executable, "-I", str(HERE / client), HOST, str(out),
                                   *args], capture_output=True, text=True, timeout=600)
            wall = time.perf_counter() - t0
            stop.set()
            thread.join()
            server.close()
            got = None
            if out.exists():
                got = (json.loads(out.read_text()) if franky
                       else dict(np.load(out, allow_pickle=False)))
    finally:
        for k, v in saved.items():
            setattr(fs._Robot, k, v)
    joint = [s for s in server.arm.log["segments"] if s["kind"] == fci.JOINT]
    print(f"{name}: client exit {proc.returncode} in {wall:.1f} s, counts {server.counts}, "
          f"segments {[(s['kind'], s.get('generator')) for s in server.arm.log['segments']]}")
    if proc.returncode or got is None:
        print(proc.stdout[-1500:], proc.stderr[-1500:])
    check(proc.returncode == 0 and got is not None, f"{name} client: exits 0 and reports")
    return {"server": server, "published": published, "client": got, "joint": joint,
            "rows": rows_of(server.arm.log["segments"])}


def native(segment, model, mode):
    """The native Motion on the segment's received commands. Returns (equal, first)."""
    data = mujoco.MjData(model)
    mujoco.mj_setState(model, data, segment["start"], fci._STATE)
    mujoco.mj_forward(model, data)
    config = mj_franka.MotionConfig(TYPE[mode])
    config.cutoff_frequency, config.limit_rate = 1000.0, False
    motion = mj_franka.Motion(fci._panda(model, "fr3", segment["upper"], True), config)
    motion.start(data)
    rows = {k: np.array(v) for k, v in segment["rows"].items()}
    for k, command in enumerate(rows["command"]):
        p = motion.step(data, command[:7] if mode == "position" else command[7:], False)
        if p.status != mj_franka.MotionStatus.RUNNING:
            return False, (k, f"native status {p.status}")
        for field, value, ref in (("q", p.q, rows["q"][k]), ("dq", p.dq, rows["dq"][k]),
                                  ("applied", p.tau, rows["applied"][k]),
                                  ("q_d", p.q_d, command[:7]), ("dq_d", p.dq_d, command[7:])):
            if not np.array_equal(np.asarray(value), ref):
                return False, (k, field)
    return True, None


def native_all(r, mode):
    model = r["server"].arm.model
    for i, seg in enumerate(r["joint"]):
        equal, first = native(seg, model, mode)
        if not equal:
            return False, (i, *first)
    return bool(r["joint"]), None if r["joint"] else "no joint segment"


def libfranka_case(name, case, realtime=False, defect=None):
    r = run(name, "fci_joint_libfranka_client.py", [json.dumps(case)], realtime, defect)
    if defect:
        return r
    c, rows, pub, mode = r["client"], r["rows"], r["published"], case["mode"]
    if c is None:
        return r
    outcomes = json.loads(str(c["outcomes"]))
    done = all(outcomes.get(f"motion{k}") == "completed" and outcomes.get(f"mode{k}") == "Idle"
               for k in range(case["motions"]))
    check(done, f"{name} motions: {outcomes}")

    tags = rows["tag"]
    sent = {int(m): c["sent"][i] for i, m in enumerate(c["message_id"])}
    motion_of = {int(m): int(k) for m, k in zip(c["message_id"], c["motion"])}
    motions = np.array([motion_of.get(int(t), -1) for t in tags])
    steps = [int(np.sum(motions == k)) for k in range(case["motions"])]
    consecutive = all(np.all(np.diff(tags[motions == k][1:]) == 1) for k in range(len(steps)))
    column = slice(0, 7) if mode == "position" else slice(7, 14)
    matched = all(int(t) in sent and np.array_equal(sent[int(t)], rows["command"][j, column])
                  for j, t in enumerate(tags))
    check(r["server"].counts["lost"] == 0 and consecutive and matched and sum(steps) == len(tags),
          f"{name} lockstep: {r['server'].counts['lost']} lost; steps per motion {steps}; "
          f"consecutive {consecutive}; commands matched {matched}")
    generators = [s.get("generator") for s in r["joint"]]
    check(len(r["server"].arm.log["segments"]) == case["motions"]
          and generators == [mode] * case["motions"],
          f"{name} segments: {len(r['server'].arm.log['segments'])}, generators {generators}")
    equal, first = native_all(r, mode)
    check(equal, f"{name} native: Motion bitwise" + ("" if equal else f"; first difference "
                                                     f"{first}"))
    bad, checked = [], 0
    for i, m in enumerate(c["message_id"]):
        s = pub[int(m)]
        if s["_segment"] != fci.JOINT or s["_desired"] is None:
            continue
        checked += 1
        expect = dict(zip(("q_d", "dq_d", "ddq_d"), s["_desired"]), tau_J_d=s["_published"])
        for f, v in expect.items():
            if not np.array_equal(c[f][i], f32(v)):
                bad.append((int(m), f))
    check(checked > 0 and not bad, f"{name} echo: {checked} states after a joint step, "
          f"{len(bad)} mismatches" + (f", first {bad[0]}" if bad else ""))
    equal, first = fci.replay(r["server"].arm.log, r["server"].arm.model)
    check(equal, f"{name} replay: bitwise" + ("" if equal else f"; first difference {first}"))
    if case.get("refuse"):
        refused = [outcomes.get(k, "") for k in ("cartesian_impedance", "cartesian_pose")]
        first_tag = int(tags[0]) if len(tags) else -1
        check(all("CommandException" in o and "abort" in o.lower() for o in refused)
              and motion_of.get(first_tag) == 0,
              f"{name} refused: {refused}")
    return r


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    report = {"mj_franka": mj_franka.__version__, "mujoco": mujoco.__version__, "cases": {}}
    position = {"mode": "position", "motions": 2}
    hashes = {}
    for name, realtime in (("P", False), ("P2", False), ("PR", True)):
        r = libfranka_case(name, position, realtime)
        hashes[name] = digest(r["rows"])
        report["cases"][name] = {"steps": int(len(r["rows"]["tag"])),
                                 "trace_sha256": hashes[name]}
    check(len(set(hashes.values())) == 1, f"repeat: P, P2 and PR traces {hashes}")

    r = libfranka_case("V", {"mode": "velocity", "motions": 1})
    report["cases"]["V"] = {"steps": int(len(r["rows"]["tag"])),
                            "trace_sha256": digest(r["rows"])}
    r = libfranka_case("X", {"mode": "position", "motions": 1, "refuse": True})
    report["cases"]["X"] = {"steps": int(len(r["rows"]["tag"]))}

    r = run("W", "fci_joint_franky_client.py", [])
    c = r["client"] or {}
    q = np.array(c.get("q_after_joint", [np.nan] * 7))
    error = float(np.max(np.abs(q - LAST)))
    check(c.get("joint") == "completed" and error <= 1e-2
          and "abort" in c.get("cartesian", "").lower() and c.get("has_errors") is False,
          f"W franky: joint motion {c.get('joint')}, max |q - last waypoint| {error:.2e} rad; "
          f"Cartesian motion {c.get('cartesian', '')[:80]!r}; errors {c.get('has_errors')}")
    generator = r["joint"][0].get("generator") if r["joint"] else None
    equal, first = native_all(r, generator) if generator else (False, "no joint segment")
    replayed, where = fci.replay(r["server"].arm.log, r["server"].arm.model)
    check(r["server"].counts["lost"] == 0 and len(r["joint"]) == 1 and equal and replayed,
          f"W server: {r['server'].counts['lost']} lost; joint segments {len(r['joint'])} "
          f"({generator}); native {'bitwise' if equal else first}; replay "
          f"{'bitwise' if replayed else where}")
    report["cases"]["W"] = {"joint": c.get("joint"), "generator": generator,
                            "steps": int(len(r["rows"]["tag"]))}

    for name, case, defect in (
            ("N1", position, {"_joint_position_control": track_as_hold}),
            ("N2", {"mode": "velocity", "motions": 1},
             {"_joint_velocity_control": q_d_from_measured})):
        r = libfranka_case(name, case, defect=defect)
        segs = [s for s in r["server"].arm.log["segments"] if s["kind"] == fci.JOINT]
        r["joint"] = segs
        equal, first = native_all(r, case["mode"])
        check(not equal and bool(segs), f"detected {name}: native Motion differs at {first}")
        report["cases"][name] = {"detected": not equal}

    report["failures"] = failures
    Path(sys.argv[1]).write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"{len(failures)} failure(s); report: {sys.argv[1]}")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
