"""What franky-sim's server accepts with no effect, declared (#98): each such setting is served,
logged once per server, and changes nothing; the constant feedback fields hold their documented
values; and --idle-hold with --no-realtime is refused. The FR3 (robot protocol v10, franky 2.1.0
with libfranka 0.21.3) or, with --robot panda, the Panda (v5, franky 2.1.0+libfranka.0.9.2, and
tests/fci_declared_libfranka092_client.cpp for setFilters, which franky does not expose).

    python tests/test_fci_declared.py <report.json> [--robot panda <declared client binary>]

Needs Linux x86-64 and tests/requirements-fci-franky-sim.txt (the FR3) or
tests/requirements-fci-franky-sim-panda.txt (the Panda; the binary built by
tests/build_fci_libfranka092_client.sh <venv> <binary> tests/fci_declared_libfranka092_client.cpp).
Each case serves a fresh arm in-process (mj_franka.fci_franky_sim, loopback, realtime off) to a
client in a subprocess: tests/fci_impedance_franky_client.py (franky), or the C++ client.

The fixture is tests/test_fci_impedance.py's: the packaged arm with a joint spring on joints 1
to 4 (100 N m/rad, rest 0.1 rad from the keyframe), so the internal joint impedance controller
holds against a known torque and a changed gain moves the arm. Collision thresholds of
100 N m and 100 N throughout, so the spring starts no reflex.

Cases (franky unless marked; a hold is a 1 s zero joint velocity Move under the internal joint
impedance controller):
  D    setCollisionBehavior, hold, hold
  G    setCollisionBehavior, setGuidingMode, hold, setGuidingMode (another mode), hold
  A    setCollisionBehavior with acceleration thresholds of 1 N m and 1 N (lower) and 2 N m and
       2 N (upper), nominal ones as D's; hold; the same again; hold. Applied, the upper ones
       would stop the arm on a reflex under the spring's 10 N m
  C    setCollisionBehavior, setCartesianImpedance (twice libfranka's default K_x), hold, the
       same again, hold
  T    setCollisionBehavior, franky's CartesianImpedanceMotion (torque control) for 0.3 s, twice:
       on the Panda, an external controller Move with a joint velocity generator, whose
       velocities are not applied (docs/fci.md, "A motion generator with an external torque")
  DF   Panda, C++: setCollisionBehavior, a hold of 1000 commands
  F    Panda, C++: setCollisionBehavior, setFilters twice, the hold of DF

Checks:
  accepted   every client call succeeds; every hold completes; no error; replay(log) bitwise;
             no cycle lost
  logged     each NO_EFFECT line (mj_franka.fci_franky_sim.NO_EFFECT) appears exactly as often
             as the case declares: once for the setting the case sends twice, once for the
             acceleration thresholds (every case sets collision behavior), none otherwise
  no effect  every hold the server ran in D, G, A, C, DF and F equals, bitwise (q, dq, applied
             torque, load), a native JointImpedance hold on the fixture with the packaged servo
             and the 100 N m / 100 N reflex thresholds, from the hold's logged start state, fed
             its logged commands: no setting changed the servo, the thresholds or the plant.
             F's trace also equals DF's (the C++ client counts its commands from the first state
             that moved, so its step count does not depend on the wall clock)
  constant   every state sent: theta and dtheta 0, control_command_success_rate 1; the FR3's
             accelerometers (v10) zero, the Panda's (v5) not on the wire
  refused    `python -m mj_franka.fci_franky_sim --idle-hold --no-realtime` exits 2 before
             serving, naming the conflict; Server(idle="hold").serve(realtime=False) raises
             ValueError and steps nothing
  repeat     two runs give the same report byte for byte (the CI compares them): it records
             the outcomes, the lines logged and DF's and F's trace SHA-256, not what the wall
             clock changes (the states republished while paused; how many steps a franky hold
             takes, below)

Amended after a CI failure (run 50510584787, the Panda's second repetition): "no effect" first
compared G's, A's and C's whole trace with D's, bitwise. franky's timed hold counts every state it
answers, including the paused states the server republishes before a Move's first step; when it
answers more than one, the server steps them once (docs/fci.md, lockstep), so the hold takes
fewer steps and the trace differs with no setting involved (reproduced on siddh by delaying a
Move's first command: k extra answers, k fewer steps, the same command count). The check now
compares each hold with the native one from its own start, which does not depend on how many
steps it takes. Nothing else changed.

Writes the report (deterministic) and exits 1 on any failure.
"""

import hashlib
import json
import logging
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import mujoco
import numpy as np
from franky_sim.franka_robot_protocol import ROBOT_PROTOCOL_VERSIONS
from franky_sim.franka_robot_state import _state_fields, _state_struct

import mj_franka
from mj_franka import fci
from mj_franka import fci_franky_sim as fs

HOST = "127.0.0.1"
HERE = Path(__file__).resolve().parent
ROWS = ("command", "q", "dq", "applied", "published", "load")
K_S, OFFSET, SPRUNG = 100.0, 0.1, 4  # tests/test_fci_impedance.py's joint spring
HOLD_MS, HOLD_STEPS, TORQUE_MS = 1000, 1000, 300
COLLISION = ["collision", [100.0] * 7, [100.0] * 6]
ACC = ["collision_acc", [1.0] * 7, [2.0] * 7, [100.0] * 7, [100.0] * 7,
       [1.0] * 6, [2.0] * 6, [100.0] * 6, [100.0] * 6]
K_X = [2 * k for k in (3000.0, 3000.0, 3000.0, 300.0, 300.0, 300.0)]
HOLD = ["hold", HOLD_MS]
GUIDING, FILTERS, ACCEL, CART, V5 = fs.NO_EFFECT  # the declared settings, in their order

# Each case: its client (operations for franky, or "filters"/"none" for the C++ client), the
# NO_EFFECT lines it must log once (every other: none), and the case whose trace it must equal
# (the C++ client's only: its step count does not depend on the wall clock).
CASES = {
    "D": ([COLLISION, HOLD, HOLD], {ACCEL}, None),
    "G": ([COLLISION, ["guiding", [True] * 6, False], HOLD,
           ["guiding", [False, False, True, False, False, False], True], HOLD],
          {ACCEL, GUIDING}, None),
    "A": ([ACC, HOLD, ACC, HOLD], {ACCEL}, None),
    "C": ([COLLISION, ["cartesian_impedance", K_X], HOLD, ["cartesian_impedance", K_X], HOLD],
          {ACCEL, CART}, None),
    "T": ([COLLISION, ["torque_hold", TORQUE_MS], ["torque_hold", TORQUE_MS]], {ACCEL}, None),
    "DF": ("none", {ACCEL}, None),
    "F": ("filters", {ACCEL, FILTERS}, "DF"),
}

ROBOT, CLIENT = "fr3", None  # main() sets the Panda's from the command line
failures = []


def check(ok, what):
    print(("ok    " if ok else "FAIL  ") + what)
    if not ok:
        failures.append(what)
    return ok


def scene():
    spec = mujoco.MjSpec.from_file(str(mj_franka.models.path(ROBOT)))
    probe = spec.compile()
    home = probe.key("home").qpos
    for j in range(SPRUNG):
        joint = spec.joint(f"joint{j + 1}")
        joint.stiffness = [K_S, 0.0, 0.0]
        joint.springref = float(home[probe.joint(f"joint{j + 1}").qposadr[0]]) + OFFSET
    return spec.compile()


def digest(log):
    rows = {k: [] for k in ROWS}
    for seg in log["segments"]:
        for k in rows:
            rows[k].extend(seg["rows"][k])
    h = hashlib.sha256()
    for k in ROWS:
        h.update(np.ascontiguousarray(np.array(rows[k])).tobytes())
    return h.hexdigest()


def native(log, model):
    """Whether every hold in log equals a native default hold from its start, bitwise; else
    (segment, step, field) of the first difference."""
    config = mj_franka.models.config(ROBOT)
    config.reflex_thresholds = [100.0] * 13
    for s, seg in enumerate(log["segments"]):
        if seg["kind"] != fci.JOINT:
            return False, (s, "kind", seg["kind"])
        data = mujoco.MjData(model)
        mujoco.mj_setState(model, data, seg["start"], mujoco.mjtState.mjSTATE_INTEGRATION)
        control = mj_franka.JointImpedance(mj_franka.Panda(model, config))
        control.start(data)
        rows = seg["rows"]
        for n, command in enumerate(rows["command"]):
            out = control.step(data, command[:7], command[7:])
            for field, value in (("q", out.q), ("dq", out.dq), ("applied", out.tau),
                                 ("load", out.load)):
                if not np.array_equal(np.asarray(value), np.asarray(rows[field][n])):
                    return False, (s, n, field)
    return True, None


class Lines(logging.Handler):
    """The server's log, as messages."""

    def __init__(self):
        super().__init__(logging.INFO)
        self.messages = []

    def emit(self, record):
        self.messages.append(record.getMessage())

    def count(self, setting):
        return sum(m.startswith(setting + ": accepted, no effect in simulation: ")
                   for m in self.messages)


class Constants:
    """Every state sent, decoded: theta, dtheta, control_command_success_rate, accelerometers."""

    def __init__(self, server):
        self.protocol = ROBOT_PROTOCOL_VERSIONS[fs.PROTOCOLS[ROBOT]]
        self.struct = _state_struct(self.protocol)
        self.slices, at = {}, 0
        n = self.protocol.num_errors
        for name, size in (*_state_fields(self.protocol), ("motion_generator_mode", 1),
                           ("controller_mode", 1), ("errors", n), ("reflex_reason", n),
                           ("robot_mode", 1), ("control_command_success_rate", 1)):
            self.slices[name] = slice(at, at + size)
            at += size
        self.states, self.first = 0, None
        rs = server._server
        serialize = rs._get_state_bytes

        def wrapped():
            data = serialize()
            self.add(self.struct.unpack(data))
            return data
        rs._get_state_bytes = wrapped

    def add(self, values):
        want = {"theta": 0.0, "dtheta": 0.0, "control_command_success_rate": 1.0}
        if self.protocol.has_accelerometers:
            want.update(accelerometer_top=0.0, accelerometer_bottom=0.0)
        for name, value in want.items():
            got = np.asarray(values[self.slices[name]], dtype=float)
            if self.first is None and not np.all(got == value):
                self.first = (self.states, name, got.tolist())
        self.states += 1


def run(name):
    client, declared, _ = CASES[name]
    model = scene()
    server = fs.Server(ROBOT, HOST, model=model)
    lines = Lines()
    fs.logger.addHandler(lines)
    constants = Constants(server)
    stop = threading.Event()
    thread = threading.Thread(target=server.serve, kwargs={"realtime": False, "stop": stop})
    thread.start()
    with tempfile.TemporaryDirectory() as tmp:
        out, case = Path(tmp) / "client.json", Path(tmp) / "case.json"
        if isinstance(client, str):
            command = [CLIENT, HOST, str(out), client, str(HOLD_STEPS)]
        else:
            case.write_text(json.dumps(client))
            command = [sys.executable, "-I", str(HERE / "fci_impedance_franky_client.py"), HOST,
                       str(out), str(case)]
        t0 = time.perf_counter()
        proc = subprocess.run(command, capture_output=True, text=True, timeout=300)
        stop.set()
        thread.join()
        server.close()
        got = json.loads(out.read_text()) if out.exists() else None
    fs.logger.removeHandler(lines)
    print(f"{name}: client exit {proc.returncode} in {time.perf_counter() - t0:.1f} s, "
          f"counts {server.counts}")
    if proc.returncode:
        print(proc.stdout[-1500:], proc.stderr[-1500:])
    if isinstance(client, str):
        results = (got or {}).get("filters", []) + [(got or {}).get("hold")]
        errors = False
    else:
        results = [r["result"] for r in (got or {}).get("results", [])]
        errors = (got or {}).get("has_errors")
    check(proc.returncode == 0 and got is not None and results and errors is False
          and all(r == "ok" for r in results),
          f"{name} accepted: exit {proc.returncode}; results {[str(r)[:60] for r in results]}; "
          f"errors {errors}")
    equal, first = fci.replay(server.arm.log, model)
    check(equal and server.counts["lost"] == 0 and server.counts["reflex_aborts"] == 0,
          f"{name} replay: {'bitwise' if equal else first}; {server.counts['lost']} lost; "
          f"{server.counts['reflex_aborts']} reflex aborts")
    counts = {s: lines.count(s) for s in fs.NO_EFFECT}
    want = {s: int(s in declared) for s in fs.NO_EFFECT}
    check(counts == want, f"{name} logged: {counts} (want {want})")
    check(constants.states > 0 and constants.first is None,
          f"{name} constant: {constants.states} states sent; first differing "
          f"{constants.first}")
    # Only what the wall clock does not change: how many paused states are republished does,
    # and so does how many steps a franky hold or torque Move takes.
    out = {"logged": sorted(s for s in counts if counts[s])}
    if name != "T":
        equal, where = native(server.arm.log, model)
        check(equal, f"{name} no effect: every hold equals the native default hold "
              f"{'bitwise' if equal else where}")
        out["native"] = equal
    if isinstance(client, str):
        out["trace_sha256"] = digest(server.arm.log)
    return out


def refused():
    """--idle-hold with --no-realtime, from the command line and from the API."""
    proc = subprocess.run([sys.executable, "-I", "-m", "mj_franka.fci_franky_sim", "--host", HOST,
                           "--robot", ROBOT, "--idle-hold", "--no-realtime"],
                          capture_output=True, text=True, timeout=120)
    cli = (proc.returncode == 2 and "--idle-hold needs the wall clock" in proc.stderr
           and "served at" not in proc.stderr)
    check(cli, f"refused cli: exit {proc.returncode}; {proc.stderr.strip().splitlines()[-1:]}")
    server = fs.Server(ROBOT, HOST, idle="hold")
    try:
        server.serve(realtime=False, stop=threading.Event())
        api = "served"
    except ValueError as e:
        api = f"ValueError: {e}"
    finally:
        server.close()
    steps = server.counts["steps"]
    check(api.startswith("ValueError") and steps == 0, f"refused api: {api}; {steps} steps")
    return {"cli_exit": proc.returncode, "api": api.split(":")[0], "steps": steps}


def main():
    global ROBOT, CLIENT
    if len(sys.argv) not in (2, 5) or (len(sys.argv) == 5 and sys.argv[2:4] != ["--robot",
                                                                              "panda"]):
        sys.exit(__doc__)
    if len(sys.argv) == 5:
        ROBOT, CLIENT = "panda", sys.argv[4]
    fs.logger.setLevel(logging.INFO)
    names = [n for n in CASES if ROBOT == "panda" or not isinstance(CASES[n][0], str)]
    if ROBOT == "panda":  # the Panda's torque control is the v5 Move whose velocities are unused
        CASES["T"][1].add(V5)
    report = {"mj_franka": mj_franka.__version__, "mujoco": mujoco.__version__, "robot": ROBOT,
              "cases": {name: run(name) for name in names}}
    for name in names:
        base = CASES[name][2]
        if base is not None:
            same = report["cases"][name]["trace_sha256"] == report["cases"][base]["trace_sha256"]
            check(same, f"{name} no effect: the trace equals {base}'s {same}")
    report["refused"] = refused()
    report["failures"] = failures
    Path(sys.argv[1]).write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"{len(failures)} failure(s); report: {sys.argv[1]}")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
