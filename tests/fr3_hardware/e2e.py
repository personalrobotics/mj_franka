"""mj_franka_hardware, built against libfranka 0.21.3, end to end against an FR3 served by
mj_franka.fci_franky_sim (issue #95, P3).

    python tests/fr3_hardware/e2e.py <fr3_e2e> <report.json> <timing.json>

Needs Linux x86-64, libfranka 0.21.3 (the pinned .deb), fr3_e2e built from
tests/fr3_hardware/e2e.cpp against the installed mj_franka_hardware, and
tests/requirements-fci-franky-sim.txt (franky-sim) in this interpreter. Each case serves a fresh
FR3 in this process (loopback, lockstep, realtime off) and runs fr3_e2e in a subprocess: the
client is C++ alone, FrankaRobot(host, robot, enforce_realtime = false). e2e.cpp describes the
cases: timed, timed_stop, reflex (with recover() and a second session), joint_position,
joint_velocity, cartesian_pose, cartesian_velocity, impedance, panda and identity.

Declared before the first run. For every case that connects:
  client      fr3_e2e exits 0; FrankaInfo: server version 10, served robot "fr3"; the session
              statuses: timed finished; timed_stop stopped; reflex: reflex, then finished;
              the motions and impedance finished. No trace row dropped.
  lockstep    no cycle lost.
  float32     every trace row's q and dq equal the state the server published for that row's
              message (the row's time in ms: libfranka's RobotState::time is the message id),
              rounded to float32, exactly.
  replay      mj_franka.fci.replay(log) repeats the served run natively, bitwise.
For the torque sessions (timed, timed_stop, reflex, impedance):
  shaping     every step of the session's Moves answers one of its trace rows, and the command
              the server received for it equals libfranka 0.21.3's shaping of the row's tau
              (rate limiter against the row's tau_J_d, filter off: the sessions' settings;
              tests/fci_franky_sim_client.py's shape), bitwise; at most 2 rows per session took
              no step (a paused state answered before the first step, or the state that ended a
              reflex), reported.
  server      the torque the server's TorqueControl published equals the command received,
              bitwise: the server shapes nothing.
  recorded    (timed sessions) run_recorded on the trace's own observations gives the trace's
              tau, bitwise (e2e.cpp): the callback keeps no state the trace does not show.
  coriolis    reported only: |trace coriolis - MuJoCo's FR3 with the hand rigid| (qfrc_bias at
              dq less at rest). The client's model is franky-sim's URDF, not the packaged FR3
              (#25), so they differ.
Profile and identity, before any command:
  panda       FrankaRobot(host, "panda") with this build throws std::invalid_argument; the
              server sees no Move, no setCollisionBehavior and no step.
  identity    against a server whose URDF names the robot "ur5", FrankaRobot(host, "fr3")
              throws std::runtime_error naming "ur5"; no Move, no setCollisionBehavior, no step.
Planted defects on the timed case, each of which a check above must flag:
  N1 gravity added: franky-sim's own torque path (pinocchio's gravity added): shaping.
  N2 a second filter in the server (TorqueControl at 100 Hz): server.
  N3 a stale observation: the server serializes the previous state: float32.
Amended after the first runs (CI runs 50218271631, 50219930079):
- run 50218271631: the Cartesian and impedance sessions were refused at start: the FR3's float32
  F_T_NE was 1.2e-8 from the session's, over CartesianSession's 1e-9; fixed in the library
  (cartesian_session.hpp, frame_difference), the checks unchanged.
- run 50219930079: every check passed, but the two reports differed in every trace hash. The
  hash included each row's time, libfranka's message id, which counts the paused states the
  server published before each Move: a wall-clock count (the server's "unstepped"). The hash now
  leaves the time out; the float32 and shaping checks still use it to pair rows with states.
Missed periods: in lockstep a cycle is lost only after 0.5 s; the period gaps libfranka reported
are in the timing file (P2's fixtures carry the gating check).

The report (deterministic: statuses, row and step counts, trace hashes, check outcomes; not the
timed_stop case's counts, which depend on when the other thread stopped it) is byte-identical
across runs on one host. The timing file (callback durations, success rate, period gaps,
allocations counted while running, rows that took no step, wall time) is never compared. Exits 1
if any check fails.
"""

import contextlib
import hashlib
import json
import re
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

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import fci_franky_sim_client as client  # noqa: E402  (libfranka's torque shaping)
import test_fci_franky_sim as served  # noqa: E402  (the server-side planted defects)

HOST = "127.0.0.1"
COLUMNS = 48
TORQUE_CASES = ("timed", "timed_stop", "reflex", "impedance")
EXPECTED = {"timed": ["finished"], "timed_stop": ["stopped"], "reflex": ["reflex", "finished"],
            "joint_position": ["finished"], "joint_velocity": ["finished"],
            "cartesian_pose": ["finished"], "cartesian_velocity": ["finished"],
            "impedance": ["finished"]}
failures = []

# Every setCollisionBehavior and Move the server handles, for the refusal cases.
SEEN = {"collision": 0, "moves": 0}
_collision, _start_motion = fs._SetCollisionBehavior.handle, fs._RobotServer.start_motion


def _count_collision(self, server):
    SEEN["collision"] += 1
    _collision(self, server)


def _count_move(self, *args):
    SEEN["moves"] += 1
    _start_motion(self, *args)


fs._SetCollisionBehavior.handle = _count_collision
fs._RobotServer.start_motion = _count_move


def check(ok, what):
    print(("ok    " if ok else "FAIL  ") + what, flush=True)
    if not ok:
        failures.append(what)
    return bool(ok)


def f32(x):
    return np.asarray(x, dtype=np.float32).astype(np.float64)


def scene(table):
    """The packaged FR3, with tests/test_fci_franky_sim_contact.py's table for the press."""
    spec = mujoco.MjSpec.from_file(str(mj_franka.models.path("fr3")))
    if table:
        spec.worldbody.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                                size=[0.2, 0.2, 0.245], pos=[0.55, 0.0, 0.245])
    return spec.compile()


@contextlib.contextmanager
def renamed_urdf(name):
    """The served URDF's <robot name> replaced (the identity case)."""
    import franky_sim.franka_robot_protocol as protocol
    saved = protocol.FR3_URDF, protocol.FR3_URDF_WITHOUT_ACCELEROMETERS
    rename = lambda u: re.sub(r'(<robot\s[^>]*?\bname\s*=\s*")[^"]*"', rf'\g<1>{name}"', u,  # noqa: E731
                              count=1)
    protocol.FR3_URDF, protocol.FR3_URDF_WITHOUT_ACCELEROMETERS = map(rename, saved)
    try:
        yield
    finally:
        protocol.FR3_URDF, protocol.FR3_URDF_WITHOUT_ACCELEROMETERS = saved


@contextlib.contextmanager
def stale_state():
    """Planted N3: each serialized state is the one before it."""
    original = fs._Robot.state

    def stale(self):
        current = original.fget(self)
        previous = getattr(self, "_e2e_previous", current)
        self._e2e_previous = current
        return previous
    fs._Robot.state = property(stale)
    try:
        yield
    finally:
        fs._Robot.state = original


def run(binary, name, table=False, defect=contextlib.nullcontext):
    published = {}
    SEEN.update(collision=0, moves=0)
    model = scene(table)
    with defect():
        server = fs.Server("fr3", HOST, model=model,
                           on_publish=lambda m, s: published.__setitem__(m, s))
        stop = threading.Event()
        thread = threading.Thread(target=server.serve, kwargs={"realtime": False, "stop": stop})
        thread.start()
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "case"
            client_name = name.split("/")[0]
            t0 = time.perf_counter()
            proc = subprocess.run([str(binary), HOST, client_name, str(out)],
                                  capture_output=True, text=True, timeout=600)
            wall = time.perf_counter() - t0
            stop.set()
            thread.join()
            server.close()
            got = json.loads(out.with_suffix(".json").read_text()) if out.with_suffix(
                ".json").exists() else None
            timing = json.loads(Path(f"{out}-timing.json").read_text()) if Path(
                f"{out}-timing.json").exists() else None
            raw = out.with_suffix(".f64").read_bytes() if out.with_suffix(".f64").exists() else b""
    rows = np.frombuffer(raw, dtype="<f8").reshape(-1, COLUMNS)
    if proc.returncode:
        print(proc.stdout[-2000:], proc.stderr[-2000:])
    print(f"{name}: client exit {proc.returncode} in {wall:.2f} s, server {server.counts}, "
          f"seen {dict(SEEN)}", flush=True)
    return {"name": name, "server": server, "model": model, "published": published,
            "client": got, "timing": timing, "rows": rows, "returncode": proc.returncode,
            "wall": wall, "seen": dict(SEEN)}


def torque_steps(log):
    """tag -> (command, published) over the log's torque segments."""
    out = {}
    for seg in log["segments"]:
        if seg["kind"] != fci.TORQUE:
            continue
        for t, c, p in zip(seg["rows"]["tag"], seg["rows"]["command"], seg["rows"]["published"]):
            out[int(t)] = (np.asarray(c)[:7], np.asarray(p))
    return out


def trace_digest(r):
    h = hashlib.sha256()
    for seg in r["server"].arm.log["segments"]:
        for k in ("q", "dq", "command"):
            h.update(np.ascontiguousarray(np.asarray(seg["rows"][k], dtype=np.float64)).tobytes())
    rows = np.delete(r["rows"], 1, axis=1)  # the time (message id) counts wall-clock paused states
    h.update(np.ascontiguousarray(rows).tobytes())
    return h.hexdigest()


def rigid_coriolis_error(rows):
    m = mj_franka.models.load("fr3")
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    worst = 0.0
    for row in rows:
        q, dq, cor = row[4:11], row[11:18], row[41:48]
        d.qpos[:7], d.qvel[:] = q, 0.0
        d.qvel[:7] = dq
        mujoco.mj_forward(m, d)
        moving = d.qfrc_bias[:7].copy()
        d.qvel[:] = 0.0
        mujoco.mj_forward(m, d)
        worst = max(worst, float(np.max(np.abs(cor - (moving - d.qfrc_bias[:7])))))
    return worst


def verify(r, deterministic=True):
    """The checks of a connecting case. Returns (report entry, timing entry, outcomes)."""
    name, c, rows, pub = r["name"], r["client"], r["rows"], r["published"]
    base = name.split("/")[0]
    outcome = {}
    ok = r["returncode"] == 0 and c is not None and c.get("exception") is None
    statuses = [s["status"] for s in c["sessions"]] if ok else []
    info = c.get("info", {}) if c else {}
    outcome["client"] = check(
        ok and statuses == EXPECTED[base] and info.get("server_version") == 10
        and info.get("served_robot") == "fr3"
        and all(s["dropped"] == 0 for s in c["sessions"]),
        f"{name} client: exit {r['returncode']}, statuses {statuses} (expected "
        f"{EXPECTED[base]}), reasons {[s['reason'] for s in c['sessions']] if ok else None}, "
        f"info {info}, exception {c and c.get('exception')}")
    outcome["lockstep"] = check(r["server"].counts["lost"] == 0,
                                f"{name} lockstep: {r['server'].counts['lost']} cycles lost")
    ids = np.rint(rows[:, 1] * 1000).astype(int) if len(rows) else np.zeros(0, int)
    bad = [int(m) for m, row in zip(ids, rows)
           if m not in pub or not (np.array_equal(row[4:11], f32(pub[m]["q"]))
                                   and np.array_equal(row[11:18], f32(pub[m]["dq"])))]
    outcome["float32"] = check(len(rows) > 0 and not bad,
                               f"{name} float32: {len(rows)} rows, {len(bad)} differ from the "
                               f"published state" + (f", first message {bad[0]}" if bad else ""))
    equal, first = fci.replay(r["server"].arm.log, r["model"])
    outcome["replay"] = check(equal, f"{name} replay: bitwise" +
                              ("" if equal else f"; first difference {first}"))
    entry = {"statuses": statuses, "info": info}
    timing = {"wall_s": round(r["wall"], 3), "server": dict(r["server"].counts),
              "client": r["timing"]}
    if base in TORQUE_CASES:
        steps = torque_steps(r["server"].arm.log)
        sessions = rows[:, 0].astype(int) if len(rows) else np.zeros(0, int)
        mismatched, unstepped, answered = [], [], set()
        for k in sorted(set(sessions.tolist())):
            sel = sessions == k
            none = 0
            for m, row in zip(ids[sel], rows[sel]):
                if m not in steps:
                    none += 1
                    continue
                answered.add(m)
                want = client.shape(row[25:32], row[18:25], client.MAX_CUTOFF, True)
                if not np.array_equal(steps[m][0], want):
                    mismatched.append(m)
            unstepped.append(none)
        orphan = sorted(set(steps) - answered)
        outcome["shaping"] = check(
            not mismatched and not orphan and all(n <= 2 for n in unstepped) and steps,
            f"{name} shaping: {len(steps)} steps; {len(mismatched)} commands differ from "
            f"libfranka's shaping of the session's tau" +
            (f" (first message {mismatched[0]})" if mismatched else "") +
            f"; {len(orphan)} steps answer no trace row; rows with no step per session "
            f"{unstepped}")
        differ = sum(1 for c_, p in steps.values() if not np.array_equal(c_, p))
        outcome["server"] = check(differ == 0, f"{name} server: published differs from the "
                                  f"command at {differ} of {len(steps)} steps")
        timing["rows_without_step"] = unstepped
        if base != "impedance":
            rec = [s["recorded"] for s in c["sessions"]] if ok else []
            outcome["recorded"] = check(rec and all(x and x["equal"] for x in rec),
                                        f"{name} recorded: {rec}")
        cor = rigid_coriolis_error(rows)
        print(f"{name} coriolis (reported): max |trace - MuJoCo rigid hand| {cor:.3g} N m")
        entry["coriolis_vs_mujoco_rigid"] = float(f"{cor:.3g}")
    if deterministic:
        entry["rows"] = int(len(rows))
        entry["steps"] = int(r["server"].counts["steps"])
        entry["trace_sha256"] = trace_digest(r)
    entry["checks"] = {k: ("pass" if v else "fail") for k, v in outcome.items()}
    return entry, timing, outcome


def refusal(r, expected_type, needle):
    c = r["client"]
    e = c.get("exception") if c else None
    quiet = r["seen"]["moves"] == 0 and r["seen"]["collision"] == 0 and \
        r["server"].counts["steps"] == 0 and not r["server"].arm.log["segments"]
    ok = check(r["returncode"] == 0 and e is not None and e["type"] == expected_type
               and needle in e["what"] and quiet,
               f"{r['name']}: {e}; server saw {r['seen']}, {r['server'].counts['steps']} steps")
    return {"exception": e, "check": "pass" if ok else "fail"}


def main():
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    binary, report_path, timing_path = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
    report = {"test": "fr3_e2e", "issue": 95, "mujoco": mujoco.__version__,
              "mj_franka": mj_franka.__version__, "cases": {}, "planted": {}}
    timing = {"cases": {}}
    for name in ("timed", "timed_stop", "reflex", "joint_position", "joint_velocity",
                 "cartesian_pose", "cartesian_velocity", "impedance"):
        r = run(binary, name, table=name == "reflex")
        entry, t, _ = verify(r, deterministic=name != "timed_stop")
        report["cases"][name], timing["cases"][name] = entry, t

    report["cases"]["panda"] = refusal(run(binary, "panda"), "std::invalid_argument",
                                       "needs libfranka 0.9.2")
    with renamed_urdf("ur5"):
        report["cases"]["identity"] = refusal(run(binary, "identity"), "std::runtime_error",
                                              '"ur5"')

    planted = (("N1", "shaping", served.stock_gravity),
               ("N2", "server", lambda: served.server_torque_config(cutoff_frequency=100.0)),
               ("N3", "float32", stale_state))
    for label, flagged_by, defect in planted:
        r = run(binary, f"timed/{label}", defect=defect)
        before = len(failures)
        _, _, outcome = verify(r, deterministic=False)
        del failures[before:]  # the defect's own failures are expected
        detected = outcome.get(flagged_by) is False
        check(detected, f"planted {label}: flagged by {flagged_by} "
              f"({ {k: v for k, v in outcome.items()} })")
        report["planted"][label] = {"flagged_by": flagged_by,
                                    "detected": "yes" if detected else "no"}

    report["failures"] = failures
    report_path.write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    timing_path.write_text(json.dumps(timing, indent=1, sort_keys=True) + "\n")
    print(f"{len(failures)} failure(s); report {report_path}; timing {timing_path}")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
