"""Contact, collision thresholds, the reflex, error bits, recovery and a subsequent motion,
through franky-sim to unchanged libfranka clients (#58, PR 4).

    python tests/test_fci_franky_sim_contact.py <report.json> [--robot panda <client>]

Needs Linux x86-64 and tests/requirements-fci-franky-sim.txt (franky-sim, pylibfranka 0.21.3,
franky-control 2.1.0). Each case serves a fresh FR3 in-process (mj_franka.fci_franky_sim,
loopback, realtime off), with a table under the hand (tests/test_fci_core.py's: top at 0.49 m,
the fingertips 2.3 cm above at home). Each client runs in a subprocess; pylibfranka and franky
cannot share one.

Cases:
  R   pylibfranka: thresholds lower 5, upper 20 (N m and N); a joint impedance press onto the
      table; then a Move before recovery, automaticErrorRecovery, a lift, a reconnect and a
      small motion
  R2  R again
  H   R's client with upper thresholds of 200 N m and 300 N (lower 5)
  F   franky (the acceptance test): an impedance motion 6 cm down with franky's force reaction
      (FORCE_Z < -5 N), then a lift
  F0  F without the table (negative control)

With --robot panda (#24): the same cases on the Panda, served at robot protocol v5, with the
same table. R, R2 and H run <client>, tests/fci_libfranka092_client.cpp's contact mode (libfranka
0.9.2, the same commands and report); F and F0 run the same franky client, here franky-control
2.1.0+libfranka.0.9.2 (tests/requirements-fci-franky-sim-panda.txt). The same checks.

Declared before the first run:
  thresholds   R: the Arm's thresholds are the client's (lower and upper, 13 each); H likewise
  reflex       R: the press ends with libfranka's exception naming the reflex
               ("cartesian_reflex" or "joint_reflex"); contact flags were raised before it;
               the state after it has robot mode Reflex, that bit in current_errors and in
               last_motion_errors, and the collision flags of the channel that tripped
  refused      R: a Move before recovery is aborted
  recovery     R: afterwards robot mode Idle, no current error, collision flags clear
  subsequent   R: the lift completes; after a reconnect the mode is Idle with no error, and the
               small motion completes
  no reflex    H: the same press completes with no reflex and no collision flag, with contact
               flags raised (so the thresholds, not the press, decide)
  server       R, H, F, F0: no cycle lost; replay(log) bitwise; R: segments torque, reflex,
               torque and one reflex abort; H, F, F0: no reflex abort (since #58 PR 5 each Move
               starts its own segment: R torque, reflex, torque, torque; H three torque
               segments; F and F0 two)
  repeat       R and R2 give the same trace (commands, q, dq, published and applied torque,
               load), bitwise, and the same reflex period
  franky       F: the force reaction fires and the time reaction does not; the force it saw
               was below -5 N (libfranka's sign: the hand pushing down on the table); no
               error; the lift completes and ends above where the hand met the table
  control      F0: the force reaction never fires; the time reaction does; no error

Amended after run 1 (runs/20261213T222011Z-pr4-test), checks unchanged:
- The press was a step goal of 0.12 rad. The hand reached the table fast, and the impact
  crossed both thresholds in its first period, even 200 N m and 300 N: no contact flag came
  first. The client's goal now moves at 0.05 rad/s.
- After automaticErrorRecovery the arm still published Reflex: Arm.recover() did not publish,
  and a paused server republishes the last state. It publishes now.
- The franky client could not write rel_time, a franky Duration; it writes seconds.
Amended after run 2 (runs/20261213T222152Z-pr4-test), checks unchanged:
- A read straight after automaticErrorRecovery still saw Reflex: the reply reached libfranka
  before the next idle publish, and libfranka takes the newest state it has. The server now
  publishes the recovered state before replying.
- franky's "down" went up 5.3 cm: a Relative target is in the end effector's frame, whose z
  points down. The client's targets are now absolute, in the base frame.
Amended after run 3 (runs/20261213T222321Z-pr4-test), checks unchanged: franky's target
jumped 6 cm, and the hand reached the table in 0.2 s; the impact crossed franky's own thresholds
(20 N m, 30 N) in one period, before any -5 N state. The target now eases down through franky's
target filter (time constant 1.5 s), as run 2 slowed the pylibfranka press.
Amended for #117, checks unchanged: `repeat` failed intermittently under CPU contention (CI run
49943763142; runs/20261217T005835Z-i114-flake-contended). Before a motion's first step the
client sometimes read the paused state twice and sent two commands, which the server handled
together and stepped once; the client's goal advanced per command sent, so it ran a period
ahead. Contended, every failure had such a pair, 7 of 30 runs
(runs/20261217T053713Z-i117-probe2). The goal now advances per state read after the arm first
moved: 0 of 30 failed there, every trace the usual one, bitwise.

Amended for #112, checks unchanged: R's press failed `reflex` in CI (run 50130549959): no contact
flag came before the reflex. The press was marginal on every hand model. Probed on fci.Arm with
the client's law (without the shim's libfranka path), at 0.05 rad/s the hand's impact on the table
peaked, in its first period of contact, at 20.06 (Panda) and 19.73 (FR3) against the threshold of
20 on the earlier hand model, whose fingertips sank up to 10 mm past their limit, and at 21.72
and 20.78 with the fingers at their limit. The client now presses at 0.01 rad/s, the rate of
tests/test_fci_core.py's press, which its comment already claimed: there the impact peaks at 4.0
to 8.6 and the reflex comes from the sustained press, between periods 6915 and 7088, on both
robots and both hand models. The press runs 9000 commands instead of 3000, so that it reaches the
reflex.

Writes the report (deterministic: steps, periods, hashes, outcomes) and exits 1 on any failure.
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
LOW = [[5.0] * 7, [20.0] * 7, [5.0] * 6, [20.0] * 6]
HIGH = [[5.0] * 7, [200.0] * 7, [5.0] * 6, [300.0] * 6]

failures = []


def check(ok, what):
    print(("ok    " if ok else "FAIL  ") + what)
    if not ok:
        failures.append(what)
    return ok


ROBOT, CLIENT = "fr3", None  # main() sets the Panda's from the command line


def scene(table=True):
    spec = mujoco.MjSpec.from_file(str(mj_franka.models.path(ROBOT)))
    if table:
        spec.worldbody.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                                size=[0.2, 0.2, 0.245], pos=[0.55, 0.0, 0.245])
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


def run(name, client, args, table=True):
    model = scene(table)
    server = fs.Server(ROBOT, HOST, model=model)
    # Its client steps the torque past the robot's rate (1000 N m/s) at a torque Move's zero
    # finish, which a robot refuses (controller_torque_discontinuity, #134). This test checks
    # contact, the reflex and recovery, so the Arm's checks are off and its traces are main's; the
    # rate check is tests/test_fci_franky_sim_limits.py --torque-rate.
    server.arm.check_commands = False
    stop = threading.Event()
    thread = threading.Thread(target=server.serve, kwargs={"realtime": False, "stop": stop})
    thread.start()
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "client.json"
        t0 = time.perf_counter()
        command = ([CLIENT, "contact"] if client == "fci_contact_libfranka_client.py" and CLIENT
                   else [sys.executable, "-I", str(HERE / client)])
        proc = subprocess.run([*command, HOST, str(out), *args],
                              capture_output=True, text=True, timeout=300)
        stop.set()
        thread.join()
        server.close()
        got = json.loads(out.read_text()) if out.exists() else None
    print(f"{name}: client exit {proc.returncode} in {time.perf_counter() - t0:.1f} s, "
          f"counts {server.counts}")
    if proc.returncode:
        print(proc.stdout[-1500:], proc.stderr[-1500:])
    check(proc.returncode == 0 and got is not None, f"{name} client: exits 0 and reports")
    rows = rows_of(server.arm.log)
    equal, first = fci.replay(server.arm.log, model)
    kinds = [s["kind"] for s in server.arm.log["segments"]]
    print(f"{name}: segments {kinds}, steps {len(rows['tag'])}")
    return {"server": server, "client": got or {}, "rows": rows, "replay": (equal, first),
            "kinds": kinds, "model": model}


def server_checks(name, r, kinds, aborts):
    s = r["server"]
    equal, first = r["replay"]
    check(s.counts["lost"] == 0 and equal and r["kinds"] == kinds
          and s.counts["reflex_aborts"] == aborts,
          f"{name} server: {s.counts['lost']} lost; replay {'bitwise' if equal else first}; "
          f"segments {r['kinds']} (expected {kinds}); {s.counts['reflex_aborts']} reflex aborts")


def thresholds_reached(name, r, thresholds):
    seg = next(x for x in r["server"].arm.log["segments"] if x["kind"] == "torque")
    upper = np.concatenate([thresholds[1], thresholds[3]])
    lower = np.concatenate([thresholds[0], thresholds[2]])
    ok = np.array_equal(seg["upper"], upper) and np.array_equal(r["server"].arm._lower, lower)
    check(ok, f"{name} thresholds: the Arm's are the client's (upper {seg['upper'][:1]}..., "
          f"lower {r['server'].arm._lower[:1]}...)")


def libfranka_case(name, thresholds):
    case = {"thresholds": thresholds, "steps": 9000}
    return run(name, "fci_contact_libfranka_client.py", [json.dumps(case)])


def main():
    global ROBOT, CLIENT
    if len(sys.argv) not in (2, 5) or (len(sys.argv) == 5 and sys.argv[2:4] != ["--robot",
                                                                               "panda"]):
        sys.exit(__doc__)
    report = {"mj_franka": mj_franka.__version__, "mujoco": mujoco.__version__, "cases": {}}
    if len(sys.argv) == 5:
        ROBOT, CLIENT = "panda", sys.argv[4]
        report["robot"] = ROBOT

    # R and R2: the reflex, recovery, a subsequent motion, a reconnect.
    results = {}
    for name in ("R", "R2"):
        r = results[name] = libfranka_case(name, LOW)
        c = r["client"]
        thresholds_reached(name, r, LOW)
        press = c.get("press", ["", 0, 0.0, None])
        after = c.get("after_press", {})
        tripped = sorted(set(after.get("current_errors", [])) & {"joint_reflex",
                                                                  "cartesian_reflex"})
        check("reflex" in press[0] and any(t in press[0] for t in tripped) and press[2] > 0
              and after.get("mode") == "Reflex" and tripped
              and set(tripped) <= set(after.get("last_motion_errors", []))
              and any(after.get("joint_collision", [])) + any(after.get("cartesian_collision",
                                                                         [])) > 0,
              f"{name} reflex: press -> {press[0][:120]!r} after {press[1]} commands; contact "
              f"flag seen {press[2]}; mode {after.get('mode')}; current {after.get('current_errors')}"
              f"; last motion {after.get('last_motion_errors')}")
        before = c.get("before_recovery", [""])
        check("abort" in before[0].lower(), f"{name} refused: {before[0][:100]!r}")
        rec = c.get("after_recovery", {})
        check(rec.get("mode") == "Idle" and not rec.get("current_errors")
              and not any(rec.get("joint_collision", [1])) and not any(rec.get("cartesian_collision", [1])),
              f"{name} recovery: mode {rec.get('mode')}, current errors {rec.get('current_errors')}")
        lift, again, recon = c.get("lift", [""]), c.get("again", [""]), c.get("reconnect", {})
        check(lift[0] == "completed" and again[0] == "completed" and recon.get("mode") == "Idle"
              and not recon.get("current_errors"),
              f"{name} subsequent: lift {lift[0][:60]}; reconnect mode {recon.get('mode')}, errors "
              f"{recon.get('current_errors')}; small motion {again[0][:60]}")
        server_checks(name, r, ["torque", "reflex", "torque", "torque"], 1)
        reflex_seg = next((x for x in r["server"].arm.log["segments"] if x["kind"] == "reflex"),
                          None)
        report["cases"][name] = {"press_commands": press[1], "tripped": tripped,
                                 "reflex_period": None if reflex_seg is None
                                 else int(reflex_seg["start_period"]),
                                 "steps": int(len(r["rows"]["tag"])),
                                 "trace_sha256": digest(r["rows"])}
    a, b = report["cases"]["R"], report["cases"]["R2"]
    check(a["trace_sha256"] == b["trace_sha256"] and a["reflex_period"] == b["reflex_period"],
          f"repeat: R and R2 traces {a['trace_sha256'][:16]} / {b['trace_sha256'][:16]}, reflex "
          f"periods {a['reflex_period']} / {b['reflex_period']}")

    # H: the same press under high thresholds.
    r = libfranka_case("H", HIGH)
    c = r["client"]
    thresholds_reached("H", r, HIGH)
    press, after = c.get("press", ["", 0, 0.0, None]), c.get("after_press", {})
    check(press[0] == "completed" and press[2] > 0 and after.get("mode") == "Idle"
          and not any(after.get("joint_collision", [1]))
          and not any(after.get("cartesian_collision", [1])),
          f"H no reflex: press {press[0][:80]}; contact flag seen {press[2]}; mode "
          f"{after.get('mode')}; O_F_ext_hat_K z at its end {press[3]}")
    server_checks("H", r, ["torque"] * 3, 0)
    report["cases"]["H"] = {"press": press[0], "steps": int(len(r["rows"]["tag"])),
                            "trace_sha256": digest(r["rows"])}

    # F and F0: franky reacting to the simulated contact force, and without a table.
    for name, table in (("F", True), ("F0", False)):
        r = run(name, "fci_contact_franky_client.py", [], table=table)
        c = r["client"]
        fired = [x["reaction"] for x in c.get("fired", [])]
        force = [x for x in c.get("fired", []) if x["reaction"] == "force"]
        print(f"{name}: {json.dumps({k: v for k, v in c.items() if k != 'fired'})}; fired "
              f"{c.get('fired')}")
        if table:
            check(fired == ["force"] and force[0]["O_F_ext_hat_K"][2] < -5.0
                  and not c.get("has_errors") and c.get("down") == "completed"
                  and c.get("up") == "completed" and c.get("z_end", 0) > c.get("z_after_down", 1),
                  f"F franky: reactions fired {fired}; force seen "
                  f"{force[0]['O_F_ext_hat_K'][2] if force else None} N; errors "
                  f"{c.get('has_errors')}; z start {c.get('z_start')}, at contact "
                  f"{c.get('z_after_down')}, after the lift {c.get('z_end')}")
        else:
            check(fired == ["time"] and not c.get("has_errors"),
                  f"F0 control: reactions fired {fired}; errors {c.get('has_errors')}")
        server_checks(name, r, ["torque"] * 2, 0)
        report["cases"][name] = {"fired": fired}

    report["failures"] = failures
    Path(sys.argv[1]).write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"{len(failures)} failure(s); report: {sys.argv[1]}")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
