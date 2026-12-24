"""franky-sim serving mj_franka's FR3, in lockstep, to an unchanged libfranka client (#58).

    python tests/test_fci_franky_sim.py <report.json>

Needs Linux x86-64 and the pinned optional packages (tests/requirements-fci-franky-sim.txt):
franky-sim, and pylibfranka 0.21.3 as the client (robot protocol v10). The server runs in this
process (mj_franka.fci_franky_sim.Server, loopback); the client, tests/fci_franky_sim_client.py,
runs in a subprocess and imports nothing from mj_franka.

Cases. Each starts a fresh server at the FR3's home keyframe; each client connects once.
  A  two torque motions, each of 1500 commands once the arm moves (so 1 + 1500 steps), a joint
     impedance law, no client shaping, the server stepping as soon as each command arrives
     (realtime off)
  A2 A again
  A3 A with motion 1's finishing command delivered to the server again once Move 2 has started,
     before any command for Move 2 is read: the race of #85 (libfranka's repeat of a finishing
     command arriving late), made deterministic
  B  A with the server paced to 1 ms (realtime on) and the client waiting a random 0-2 ms
     before each command
  C  A with libfranka's shaping in the client: its 100 Hz low-pass filter and its torque rate
     limiter, against the echoed tau_J_d
  G  one motion of 3000 zero-torque commands (it never moves, so the paused states the client
     answers before the first step are counted, and the steps are 3000 less those)
Negative controls, each a deliberate defect the checks must detect:
  N1 G with franky-sim's own torque path restored: pinocchio's gravity added to the command
  N2 A with a second low-pass filter in the server (mj_franka's TorqueControl at 100 Hz)
  N3 A with a second rate limiter in the server (TorqueControl's limit_rate)

Declared before the first run. For A, A2, B, C and G:
  client       the client exits 0
  lockstep     no cycle is lost; each motion steps 1 + 1500 times (G: at least 2990); after a
               motion's first step, each step answers the state the step before it published
               (consecutive message_ids); every step's command is the one the client sent for
               that message_id, bitwise; the client read every state a step published
  float32      every state the client read equals the state the server serialized, rounded to
               float32, exactly: q, dq, tau_J, O_T_EE, tau_ext_hat_filtered, O_F_ext_hat_K;
               tau_J_d is the command of the last step before the state was published, rounded
               (0 before any)
  shaping      the torque TorqueControl published (after its own filter and rate limiter)
               equals the command received, bitwise, at every step: the server neither filters
               nor limits; the torque MuJoCo applied is within 1e-9 N m of it; every command is
               inside the FR3's torque limits
  replay       mj_franka.fci.replay(log) repeats the steps natively, bitwise
  closed loop  a native run of the same client law through a transport model (state rounded
               to float32, the command applied at the next step, tau_J_d echoed) gives the
               server's trace, bitwise; for C, the model shapes once, and shaping twice must
               differ (the comparison can see a second filter)
For the cases together:
  stale        A3: the server drops the delivered command (its stale count is at least 1) and
               A3 passes every check above, so Move 2 starts on its own first command and
               completes
  repeat       A, A2, A3 and B give the same trace (commands, q, dq, applied torque, load), bitwise:
               the wall clock changes when steps happen, not what they compute
  gravity      G: every published torque is 0, bitwise, every applied torque within 1e-9 N m
               of 0, and q stays within 1e-8 rad of its start (MuJoCo's gravcomp compensates
               gravity once)
  detected     N1 moves q by more than 1e-3 rad; N2 and N3 make a published torque differ from
               its command
  base         importing mj_franka and mj_franka.fci imports no franky_sim

Run 1 (siddh, Linux x86-64): lockstep, float32, replay and closed loop passed in every case,
and N1-N3 were detected. Two declared checks were wrong as oracles and were amended:
- shaping, and gravity's "every applied torque is 0", compared MuJoCo's applied torque (actuator
  force plus qfrc_applied) with the command bitwise. That torque rounds in the servo split: a
  zero command applied -7.9e-31 N m. The exact place to look is TorqueControl's published
  torque, the output of its own filter and rate limiter, so the checks compare that bitwise and
  bound the applied torque at 1e-9 N m. N2 and N3 were rerun against the new oracle.
- repeat failed for B: delayed by the jitter, the client answered 7 paused states before the
  first step and counted them, so B stepped 1496 and 1497 times. libfranka returns the newest
  state on the socket, and how many paused states precede the first step depends on the wall
  clock. The server now steps a motion's first command whichever paused state it answers
  (they are the same arm), and the client counts from the first state that moved.
Run 2: repeat passed (A, A2 and B bitwise equal), and the amended shaping and gravity checks
passed. Two checks failed in B only, where the client answered a paused state first; both
assumed the old rule that every step answers the latest state:
- lockstep required consecutive message_ids from a motion's first step. That step answers a
  paused state, so the second step's message_id is more than 1 later. It now requires them
  after the first step.
- float32 matched tau_J_d to "message m - 1 was a step", but under the new rule a paused state
  can follow that message. It now uses the step count the state was published at.
Since #58 PR 5 the server starts a fresh control at each Move, as a native start() does, so
the closed-loop model calls Arm.begin() at each motion too. And it applies a motion's finishing
command for one period, as libfranka documents ("last command to be executed before the motion
terminates"): each motion steps 1 + 1500 + 1 times, the client records the finishing (zero)
torque as sent, the model applies it last, and the state after it, which libfranka reads inside
finishMotion, is not required among the client's reads.

#85: case A failed once in CI (run 49200929147): the client raised "Unexpected reply to a Move
command" in motion 2, after 1503 steps. Inferred: libfranka's repeat of motion 1's finishing
command arrived after Move 2 had started, was stepped as Move 2's first command, and franky-sim
ended Move 2 on it. A3 was added with the fix; against the server without it, A3 fails in the
same way (recorded in the pull request).

2026-12-24: case B failed once in CI (run 51544545507): "every stepped state read" was False,
every other check passed, and B's trace equalled A's. The check took the state a step published
to be message tag + 1. That holds after a motion's first step, which answers the latest state,
but not at it: the first step answers whichever paused state the client read, and when the
client's command arrives after the server has published more paused states, the step's state
comes after them. The client, reading the newest state on the socket, then skips the paused
state at tag + 1. The check now finds the state each step published by its period. A probe of
30 jittered seeds on siddh (recorded in the pull request) found the first step's state at
tag + 2 or tag + 3 in about half the motion starts, and the old check failing once (seed 28);
the new check held in all of them. No client delay forces the skip: a delayed first command
arrives with the next one, and the server steps the later.

#134: the served Arm now runs the robot's torque rate check, which A's law failed at each
motion's first command (30 N m from rest). Its goal now leaves the first q over RAMP periods
(tests/fci_franky_sim_client.py's target), so A, A2, A3, B and C start and run within the
rate, the commands still unshaped (A) or shaped once (C); their traces changed. The closed-loop
model ramps the same way and is checked too. N3's second limiter changes only a command past
the rate, so N3 keeps the unramped law, with the served Arm's checks off; N1's added gravity is
itself such a step, refused before it moves the arm, so N1's server is unchecked too.

Writes the report (deterministic: steps, hashes, checks; G's step count is not, and is printed)
and exits 1 on any failure. Wall-clock figures (unstepped states, stale answers, commands per
second) are printed, not reported.
"""

import contextlib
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

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fci_franky_sim_client as client  # noqa: E402  (the law and the shaping)

HOST = "127.0.0.1"
CLIENT = Path(__file__).resolve().parent / "fci_franky_sim_client.py"
OFFSETS = [[0.05, -0.05, 0.05, -0.05, 0.04, 0.06, 0.2],
           [-0.03, 0.04, -0.03, 0.04, -0.03, -0.04, -0.1]]
RAMP = 100  # periods over which a motion's goal leaves its first q (#134)
FR3_TAU_MAX = np.array([87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0])
FIELDS32 = ("q", "dq", "tau_J", "O_T_EE", "tau_ext_hat_filtered", "O_F_ext_hat_K")
ROWS = ("command", "q", "dq", "applied", "published", "load")

failures = []


def check(ok, what):
    print(("ok    " if ok else "FAIL  ") + what)
    if not ok:
        failures.append(what)
    return ok


def f32(x):
    return np.asarray(x, dtype=np.float32).astype(np.float64)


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


@contextlib.contextmanager
def server_torque_config(**overrides):
    """A deliberate defect: the server's TorqueControl with shaping turned on."""
    original = mj_franka.TorqueConfig
    mj_franka.TorqueConfig = lambda **kw: original(**{**kw, **overrides})
    try:
        yield
    finally:
        mj_franka.TorqueConfig = original


@contextlib.contextmanager
def stock_gravity():
    """A deliberate defect: franky-sim's own torque path, which adds pinocchio's gravity."""
    saved = fs._Robot.torque_control, fs._Robot._torque_control
    fs._Robot.torque_control = fs.BaseRobot.torque_control
    fs._Robot._torque_control = lambda self, tau: self.arm.torque(np.asarray(tau))
    try:
        yield
    finally:
        fs._Robot.torque_control, fs._Robot._torque_control = saved


@contextlib.contextmanager
def stale_repeat(delivered):
    """#85's race: the last finishing command the server received is handled again on the
    server's first poll after each later Move starts, before that poll reads the socket. No
    state in the new Move's mode has been answered yet, so no command for it can come first.
    delivered collects the message_ids handed in."""
    base = fs._RobotServer

    class Repeating(base):
        finishing, pending = None, False

        def _handle_udp_command(self, data):
            c = fs.UDPCommand.from_bytes(data, self.protocol)
            if c.message_id > 0 and (c.motion_generation_finished or c.torque_command_finished):
                self.finishing = data
            super()._handle_udp_command(data)

        def start_motion(self, *args):
            super().start_motion(*args)
            self.pending = self.finishing is not None

        def process_commands(self):
            if self.pending:
                self.pending = False
                delivered.append(fs.UDPCommand.from_bytes(self.finishing, self.protocol)
                                 .message_id)
                self._handle_udp_command(self.finishing)
            super().process_commands()

    fs._RobotServer = Repeating
    try:
        yield
    finally:
        fs._RobotServer = base


def run(name, case, realtime=False, defect=contextlib.nullcontext, checks=True):
    """checks=False turns the served Arm's checks off: N1 and N3 only, whose torques step past
    the robot's torque rate (#134)."""
    published = {}
    with defect():
        server = fs.Server("fr3", HOST, on_publish=lambda m, s: published.__setitem__(m, s))
        server.arm.check_commands = checks
        stop = threading.Event()
        thread = threading.Thread(target=server.serve, kwargs={"realtime": realtime,
                                                               "stop": stop})
        thread.start()
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "client.npz"
            t0 = time.perf_counter()
            proc = subprocess.run([sys.executable, "-I", str(CLIENT), HOST, str(out),
                                   json.dumps(case)], capture_output=True, text=True,
                                  timeout=300)
            wall = time.perf_counter() - t0
            stop.set()
            thread.join()
            server.close()
            got = dict(np.load(out)) if out.exists() else None
    rows = rows_of(server.arm.log)
    print(f"{name}: client exit {proc.returncode}, {len(rows['tag'])} steps in {wall:.2f} s, "
          f"counts {server.counts}")
    if proc.returncode:
        print(proc.stderr[-2000:])
    return {"server": server, "published": published, "client": got, "rows": rows,
            "returncode": proc.returncode}


def native(case, motion_steps, shapes=1):
    """The client's law against a native Arm through the transport model."""
    arm = fci.Arm("fr3")
    echo = np.zeros(7)
    for offset, n in zip(case["offsets"], motion_steps):
        arm.begin()  # the server starts a fresh control at each Move (since #58 PR 5)
        start, counted = None, 0
        for i in range(n):
            s = arm.state()
            q, dq = f32(s["q"]), f32(s["dq"])
            if start is None:
                start = q
            if counted or case.get("zero", False) or not np.array_equal(q, start):
                counted += 1
            goal = client.target(start, offset, counted, case.get("ramp", 0))
            tau = client.law(q, dq, goal, case.get("zero", False))
            for _ in range(shapes):
                tau = client.shape(tau, f32(echo), case["cutoff"], case["limit_rate"])
            if i == n - 1:
                tau = np.zeros(7)  # the motion's finishing command, applied as it was sent
            arm.torque(tau)
            arm.step()
            echo = tau
    return rows_of(arm.log)


def verify(name, case, r, model, expect_steps):
    """The per-case checks. Returns the deterministic summary."""
    c, rows, pub = r["client"], r["rows"], r["published"]
    check(r["returncode"] == 0 and c is not None, f"{name} client: exits 0")
    if c is None:
        return {}
    tags = rows["tag"]
    sent = {int(m): c["sent"][i] for i, m in enumerate(c["message_id"])
            if not np.isnan(c["sent"][i]).any()}
    motion_of = {int(m): int(k) for m, k in zip(c["message_id"], c["motion"])}
    motions = np.array([motion_of.get(int(t), -1) for t in tags])
    steps = [int(np.sum(motions == k)) for k in range(len(case["offsets"]))]
    consecutive = all(np.all(np.diff(tags[motions == k][1:]) == 1) for k in range(len(steps)))
    matched = all(int(t) in sent and np.array_equal(sent[int(t)], rows["command"][j, :7])
                  for j, t in enumerate(tags))
    read_ids = set(c["message_id"].tolist())
    # The state after a motion's finishing step is read inside libfranka's finishMotion, which
    # the client does not see.
    finishing = {int(c["message_id"][np.flatnonzero(c["motion"] == k)[-1]])
                 for k in range(len(case["offsets"]))}
    # The state a step published is the first one at its period (rows are periods, from 1).
    # After a motion's first step that is message tag + 1, but not always at it: the first step
    # answers whichever paused state the client read, and paused states published before its
    # command arrived come between them.
    after = {}
    for m in sorted(pub):
        after.setdefault(pub[m]["_period"], m)
    reads_ok = all(after.get(j + 1) in read_ids for j, t in enumerate(tags)
                   if int(t) not in finishing)
    count_ok = expect_steps(steps)
    check(r["server"].counts["lost"] == 0 and count_ok and consecutive and matched and reads_ok
          and sum(steps) == len(tags),
          f"{name} lockstep: {r['server'].counts['lost']} lost; steps per motion {steps}; "
          f"consecutive {consecutive}; commands matched {matched}; every stepped state read "
          f"{reads_ok}")
    stale = sum(1 for m in sent if m not in set(tags.tolist()))
    print(f"{name}: {stale} command(s) answered a state no step followed (motion start)")

    bad32 = []
    for i, m in enumerate(c["message_id"]):
        s = pub[int(m)]
        for f in FIELDS32:
            if not np.array_equal(c[f][i], f32(s[f])):
                bad32.append((int(m), f))
        # tau_J_d echoes the command of the last step before the state was published.
        p = s["_period"]
        echo = f32(rows["command"][p - 1, :7]) if p else np.zeros(7)
        if not np.array_equal(c["tau_J_d"][i], echo):
            bad32.append((int(m), "tau_J_d"))
    check(not bad32, f"{name} float32: {len(c['message_id'])} states read, "
          f"{len(bad32)} field mismatches" + (f", first {bad32[0]}" if bad32 else ""))

    inside = bool(np.all(np.abs(rows["command"][:, :7]) < FR3_TAU_MAX))
    unshaped = bool(np.array_equal(rows["published"], rows["command"][:, :7]))
    rounding = float(np.max(np.abs(rows["applied"] - rows["published"])))
    check(inside and unshaped and rounding <= 1e-9,
          f"{name} shaping: published == received at all {len(tags)} steps {unshaped}; "
          f"max |applied - published| {rounding:.1e} N m; commands inside the torque limits "
          f"{inside}")

    equal, first = fci.replay(r["server"].arm.log, model)
    check(equal, f"{name} replay: bitwise" + ("" if equal else f"; first difference {first}"))

    ref = native(case, steps)
    same = all(np.array_equal(ref[k], rows[k]) for k in ROWS)
    detail = "" if same else "; first difference " + next(
        f"{k} step {int(np.argmax(np.any(ref[k] != rows[k], axis=1)))}"
        for k in ROWS if ref[k].shape != rows[k].shape or not np.array_equal(ref[k], rows[k]))
    check(same, f"{name} closed loop: the native transport model gives the server's trace, "
          f"bitwise{detail}")
    summary = {"steps": steps, "trace_sha256": digest(rows)}
    if case["cutoff"] < client.MAX_CUTOFF or case["limit_rate"]:
        twice = native(case, steps, shapes=2)
        differs = not all(np.array_equal(twice[k], rows[k]) for k in ROWS)
        check(differs, f"{name} closed loop: shaping twice in the model differs from the server")
    return summary


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    probe = subprocess.run([sys.executable, "-I", "-c",
                            "import sys, mj_franka, mj_franka.fci; "
                            "print(sorted({m.split('.')[0] for m in sys.modules} & "
                            "{'franky_sim', 'franky', 'pylibfranka'}))"],
                           capture_output=True, text=True)
    check(probe.stdout.strip() == "[]", f"base: mj_franka and mj_franka.fci import "
          f"{probe.stdout.strip() or probe.stderr[-300:]}")

    model = mj_franka.models.load("fr3")
    law = {"offsets": OFFSETS, "steps": 1500, "cutoff": 1000.0, "limit_rate": False,
           "ramp": RAMP}
    shaped = {**law, "cutoff": 100.0, "limit_rate": True}
    jitter = {**law, "jitter": 0.002, "seed": 7}
    zero = {"offsets": [[0.0] * 7], "steps": 3000, "cutoff": 1000.0, "limit_rate": False,
            "zero": True}
    report = {"mj_franka": mj_franka.__version__, "mujoco": mujoco.__version__, "cases": {}}

    results = {}
    moved = lambda steps: steps == [law["steps"] + 2] * len(law["offsets"])  # noqa: E731
    for name, case, realtime in (("A", law, False), ("A2", law, False), ("B", jitter, True),
                                 ("C", shaped, False)):
        results[name] = run(name, case, realtime)
        report["cases"][name] = verify(name, case, results[name], model, moved)
    delivered = []
    results["A3"] = run("A3", law, defect=lambda: stale_repeat(delivered))
    report["cases"]["A3"] = verify("A3", law, results["A3"], model, moved)
    stale = results["A3"]["server"].counts.get("stale", 0)
    check(len(delivered) == 1 and stale >= 1,
          f"stale: A3 delivered motion 1's finishing command (message {delivered}) after Move 2 "
          f"started; the server dropped {stale} stale command(s)")
    results["G"] = run("G", zero)
    verify("G", zero, results["G"], model, lambda steps: steps[0] >= 2990)
    report["cases"]["G"] = "checked; its step count depends on the start (printed)"

    hashes = {n: report["cases"][n].get("trace_sha256") for n in ("A", "A2", "A3", "B")}
    check(len(set(hashes.values())) == 1 and None not in hashes.values(),
          f"repeat: A, A2, A3 and B traces {hashes}")

    q0 = fci.Arm("fr3", record=False).state()["q"]
    g = results["G"]["rows"]
    drift = float(np.max(np.abs(g["q"] - q0))) if len(g["q"]) else float("nan")
    applied = float(np.max(np.abs(g["applied"]))) if len(g["q"]) else float("nan")
    check(len(g["q"]) >= 2990 and not np.any(g["published"]) and applied <= 1e-9
          and drift <= 1e-8,
          f"gravity: {len(g['q'])} zero-torque steps, published all zero "
          f"{not np.any(g['published'])}, max |applied| {applied:.1e} N m, max |q - q0| "
          f"{drift:.3e} rad")

    # The gravity N1 adds is itself a step past the torque rate, which the served Arm refuses
    # before it can move the arm: N1's server is unchecked, as N3's (#134).
    n1 = run("N1", zero, defect=stock_gravity, checks=False)["rows"]
    n1_drift = float(np.max(np.abs(n1["q"] - q0))) if len(n1["q"]) else 0.0
    check(n1_drift > 1e-3, f"detected N1 (pinocchio gravity added too): max |q - q0| "
          f"{n1_drift:.3e} rad over {len(n1['q'])} steps")
    report["cases"]["N1"] = "detected" if n1_drift > 1e-3 else "missed"
    for name, overrides in (("N2", {"cutoff_frequency": 100.0}), ("N3", {"limit_rate": True})):
        # A second limiter changes only a command past the rate, which a valid client never
        # sends: N3's client is unramped, and its server unchecked (#134).
        case, checks = (law, True) if name == "N2" else ({**law, "ramp": 0}, False)
        rows = run(name, case, defect=lambda o=overrides: server_torque_config(**o),
                   checks=checks)["rows"]
        differ = int(np.sum(np.any(rows["published"] != rows["command"][:, :7], axis=1)))
        check(differ > 0, f"detected {name} (server shaping {overrides}): published differs "
              f"from the command at {differ} of {len(rows['tag'])} steps")
        report["cases"][name] = {"differing_steps": differ}

    report["failures"] = failures
    Path(sys.argv[1]).write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"{len(failures)} failure(s); report: {sys.argv[1]}")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
