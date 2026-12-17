"""setLoad through franky-sim to an unchanged libfranka client (#94).

    python tests/test_fci_franky_sim_load.py <report.json>

Needs Linux x86-64 and tests/requirements-fci-franky-sim.txt (franky-sim, pylibfranka 0.21.3).
Serves the packaged FR3 in-process (mj_franka.fci_franky_sim, loopback, realtime off); the
client, tests/fci_load_libfranka_client.py, runs in a subprocess.

The client reads the state, sets L1 (tests/test_payload.py's), reads, tries an invalid load
(negative mass), reads, runs a 300-command torque motion holding still and tries L2 at its 10th
command, reads, clears the load (mass 0), reads.

Declared before the first run (issue #94, protocol comment):
  accepted   setLoad L1 is accepted; m_load, F_x_Cload and I_load read back as L1 rounded to
             float32
  wrench     the change in tau_J the client reads across setLoad L1 (the arm idle, not moving)
             equals J_F^T [f; r x f] for L1 at the arm's joints within float32 rounding (half
             a float32 ulp of each reading, plus 1e-9 N m); and across the clear, its negative
  invalid    the invalid load raises CommandException naming an invalid argument; the load read
             afterwards is still L1
  motion     setLoad during the motion raises CommandException (not possible); the motion
             completes; the load read afterwards is still L1, and the motion's segment ran
             under L1
  clear      setLoad with mass 0 is accepted; m_load reads 0
  server     no cycle lost; replay(log) bitwise across the load changes
Reported, not checked: libfranka's m_total, F_x_Ctotal and I_total against tests/test_payload.py's
reimplementation of its formulas on the float32 fields; the client versions.

Writes the report (deterministic) and exits 1 on any failure.
"""

import importlib.metadata
import json
import subprocess
import sys
import tempfile
import threading
from pathlib import Path

import mujoco
import numpy as np

import mj_franka
from mj_franka import fci_franky_sim as fs

HOST = "127.0.0.1"
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import test_payload as tp  # noqa: E402

failures = []


def check(ok, what):
    print(("ok    " if ok else "FAIL  ") + what)
    if not ok:
        failures.append(what)
    return ok


def as_list(load):
    return [float(load[0]), [float(x) for x in load[1]], [float(x) for x in load[2]]]


def f32(x):
    return np.asarray(x, dtype=np.float32).astype(float)


def bound(a, b):
    """Half a float32 ulp of each of two float32 readings, plus 1e-9."""
    return (np.spacing(np.abs(f32(a)).astype(np.float32)).astype(float)
            + np.spacing(np.abs(f32(b)).astype(np.float32)).astype(float)) / 2 + 1e-9


def version(name):
    try:
        return importlib.metadata.version(name)
    except importlib.metadata.PackageNotFoundError:
        return None


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    model = mj_franka.models.load("fr3")
    server = fs.Server("fr3", HOST, model=model)
    stop = threading.Event()
    thread = threading.Thread(target=server.serve, kwargs={"realtime": False, "stop": stop})
    thread.start()
    case = {"L1": as_list(tp.L1), "L2": as_list(tp.L2), "clear": as_list(tp.CLEAR),
            "invalid": [-1.0, [0.0, 0.0, 0.05], [1e-3, 0, 0, 0, 1e-3, 0, 0, 0, 1e-3]]}
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "client.json"
        proc = subprocess.run([sys.executable, "-I", str(HERE / "fci_load_libfranka_client.py"),
                               HOST, str(out), json.dumps(case)],
                              capture_output=True, text=True, timeout=300)
        stop.set()
        thread.join()
        server.close()
        c = json.loads(out.read_text()) if out.exists() else {}
    if proc.returncode:
        print(proc.stdout[-1500:], proc.stderr[-1500:])
    check(proc.returncode == 0 and c, "client: exits 0 and reports")
    arm = server.arm
    report = {"mj_franka": mj_franka.__version__, "mujoco": mujoco.__version__,
              "clients": {n: version(n) for n in ("pylibfranka", "franky-control", "franky-sim")}}

    def load_is(state, load):
        return (state["m_load"] == f32(load[0]) and np.array_equal(state["F_x_Cload"],
                                                                   f32(load[1]))
                and np.array_equal(state["I_load"], f32(load[2])))

    before, after = c.get("before", {}), c.get("after_L1", {})
    check(c.get("set_L1") == "accepted" and load_is(after, tp.L1),
          f"accepted: setLoad L1 -> {c.get('set_L1')}; read back as float32 L1: "
          f"{bool(after) and load_is(after, tp.L1)}")

    # Until the motion the arm is idle at its keyframe, the motion's start state.
    segments = arm.log["segments"]
    start = segments[0]["start"] if segments else None
    data = mujoco.MjData(model)
    mujoco.mj_setState(model, data, start, mujoco.mjtState.mjSTATE_INTEGRATION)
    mujoco.mj_forward(model, data)
    want = tp.weight_torque(model, data, tp.L1)
    got = np.array(after.get("tau_J", [np.nan] * 7)) - np.array(before.get("tau_J", [0] * 7))
    err = np.abs(got - want)
    ok_set = bool(np.all(err <= bound(after.get("tau_J", [0] * 7), before.get("tau_J", [0] * 7))))
    report["wrench_set"] = {"max_error": float(np.max(err)), "torque": float(np.linalg.norm(want))}

    invalid = c.get("set_invalid", "")
    check("CommandException" in invalid and "invalid argument" in invalid
          and load_is(c.get("after_invalid", {}), tp.L1),
          f"invalid: {invalid[:100]!r}; still L1 {load_is(c.get('after_invalid', {}), tp.L1)}")

    motion = c.get("motion", ["", None])
    during = motion[1] or ""
    torque_segments = [s for s in segments if s["kind"] == "torque"]
    under_l1 = (len(torque_segments) == 1 and torque_segments[0]["payload"] is not None
                and torque_segments[0]["payload"]["m_load"] == tp.L1[0])
    check(motion[0] == "completed" and "CommandException" in during and "not possible" in during
          and load_is(c.get("after_motion", {}), tp.L1) and under_l1,
          f"motion: {motion[0][:60]}; setLoad during it -> {during[:100]!r}; still L1 "
          f"{load_is(c.get('after_motion', {}), tp.L1)}; its segment under L1 {under_l1}")

    am, ac = c.get("after_motion", {}), c.get("after_clear", {})
    # Cleared after the motion: the arm is where the motion left it.
    data = mujoco.MjData(model)
    mujoco.mj_setState(model, data, tp.world(arm.model, arm.data),
                       mujoco.mjtState.mjSTATE_INTEGRATION)
    mujoco.mj_forward(model, data)
    want_clear = -tp.weight_torque(model, data, tp.L1)
    got_clear = np.array(ac.get("tau_J", [np.nan] * 7)) - np.array(am.get("tau_J", [0] * 7))
    err_clear = np.abs(got_clear - want_clear)
    ok_clear = bool(np.all(err_clear <= bound(ac.get("tau_J", [0] * 7), am.get("tau_J", [0] * 7))))
    report["wrench_clear"] = {"max_error": float(np.max(err_clear))}
    check(ok_set and ok_clear,
          f"wrench: tau_J change vs J_F^T [f; r x f] at setLoad L1 {np.max(err):.1e} N m, at the "
          f"clear {np.max(err_clear):.1e} N m (within float32 rounding: {ok_set}, {ok_clear}); "
          f"torque {np.linalg.norm(want):.2f} N m")
    check(c.get("set_clear") == "accepted" and ac.get("m_load") == 0.0,
          f"clear: setLoad 0 -> {c.get('set_clear')}; m_load {ac.get('m_load')}")

    equal, first = fs.fci.replay(arm.log, model)
    check(server.counts["lost"] == 0 and equal,
          f"server: {server.counts['lost']} lost; replay {'bitwise' if equal else first}; "
          f"segments {[s['kind'] for s in segments]}")

    if after:
        m, com, inertia = tp.totals(after, np.float32)
        report["totals_vs_libfranka"] = max(
            abs(m - after["m_total"]), float(np.max(np.abs(com - after["F_x_Ctotal"]))),
            float(np.max(np.abs(inertia.flatten(order="F") - after["I_total"]))))
        print(f"      libfranka's totals vs the reimplemented formulas: "
              f"{report['totals_vs_libfranka']:.1e}")
    print(f"      clients: {report['clients']}")
    report["failures"] = failures
    Path(sys.argv[1]).write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"{len(failures)} failure(s)")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
