"""E7 (#58, PR 7): the FCI shim's performance, on siddh (docs/design/fci_server.md, section 6).

    python bench/fci_perf.py run <out dir> [--reps 3] [--seconds 60] [--cpus 8,10]

Needs Linux x86-64 and the pinned optional packages (tests/requirements-fci-franky-sim.txt).
Timing results belong to the host that measured them.

Workloads: bench/fci_perf_client.py's hold, sine (torque control), joint (joint positions) and
cartesian (Cartesian poses), one 60 s motion each. Each runs four ways, one process per server
and per client, the server on the first CPU of --cpus and the client on the second:
  native     the same laws in one process against mj_franka.fci.Arm, with no server: the
             cost of Arm.step, and of a bare mj_step at the same states (the physics)
  adapter    mj_franka.fci_franky_sim.Server, paced (realtime on), --reps times
  unpaced    the adapter with realtime off, once: how fast lockstep can go
  stock      franky-sim's own MuJoCo simulator and loop (SimulationServer.run_once, realtime),
             the same client, once; reported only

The adapter's cycle, from the instrumented server (wrapped methods; nothing in the library
changes): a command arrives (its decode, which also hands the command to the Arm), the pacing
waits until 1 ms after the last step, the step runs (franky-sim's trackers around Arm.step:
physics and controller), the state is serialized and sent. Per stepped cycle:
  work       from the command's arrival to its state sent, less the pacing's wait
  round trip from a state sent to the arrival of the command that answers it: the network and
             the client (the client's own compute is reported from its timestamps)
  period     between successive steps
The stock loop's cycle is process_commands, sim.step and send_state, then a sleep to 1 ms.
franky-sim publishes control_command_success_rate as a constant 1.0, so success rates here are
counted from what the servers received.

Gates, declared in the design before PR 1, for every adapter run (4 workloads x reps):
  rtf        (steps - 1) ms over the wall time from the motion's first step to its last >= 0.99
  success    stepped cycles that answered the latest state (1 - lost / steps) >= 0.999, the
             client exits 0 and the motion ends with the robot Idle
  work       p99 per-cycle server work < 500 us
Not gated: native, unpaced and stock. The design's two workloads were a torque hold and a
sinusoidal joint impedance motion; joint and cartesian are added, under the same gates, for the
motion generators (PRs 5 and 6).

Predictions, declared before the first run (not gates):
  - work median 120-300 us (the design's probe: 140-157 us on franky-sim's own robot), its
    largest part serialization and franky-sim's trackers; cartesian adds the inverse kinematics
  - Arm.step median 10-40 us, of which mj_step about 7-10 us
  - every adapter run passes; no cycle is lost
  - stock: its sleep overshoots each cycle, so its RTF is below 0.99, and some of its cycles step
    without a new command (success below 0.999)

Output: <out dir>/report.json (every statistic and each gate's verdict) and one .npz of raw
timings per run. Exit 0 if every gate passed, 2 if one did not, 1 on an operational failure.
"""

import argparse
import json
import os
import platform
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
CLIENT = HERE / "fci_perf_client.py"
HOST = "127.0.0.1"
WORKLOADS = ("hold", "sine", "joint", "cartesian")
GATES = {"rtf": 0.99, "success": 0.999, "work_p99_us": 500.0}


def now():
    return time.perf_counter()


def stats(x, scale=1e6):
    """Median, p99, max and count of x (seconds), in microseconds."""
    x = np.asarray(x, dtype=float) * scale
    if not len(x):
        return {"n": 0}
    return {"median": float(np.median(x)), "p99": float(np.percentile(x, 99)),
            "max": float(np.max(x)), "n": len(x)}


# ---- servers (run in their own process) -------------------------------------------------------

def serve_adapter(out, realtime):
    from mj_franka import fci_franky_sim as fs

    server = fs.Server("fr3", HOST, record=False)
    rs, sim, arm = server._server, server._sim, server.arm
    steps, arrivals = [], []
    cur = {}

    def wrap(obj, name, after):
        orig = getattr(obj, name)

        def wrapped(*a, **k):
            t0 = now()
            r = orig(*a, **k)
            after(t0, now())
            return r
        setattr(obj, name, wrapped)

    wrap(arm, "step", lambda t0, t1: cur.__setitem__("arm", t1 - t0))
    wrap(sim, "step", lambda t0, t1: cur.__setitem__("sim", t1 - t0))
    wrap(server, "_pace", lambda t0, t1: cur.__setitem__("pace", (t0, t1)))
    wrap(rs, "send_state", lambda t0, t1: cur.__setitem__("send", (t0, t1, rs.sent - 1)))

    def handled(t0, t1):
        arrivals.append((rs.answered, t0, t1))
    wrap(rs, "_handle_udp_command", handled)

    orig_step = server._step

    def step(tag):
        pace = cur.pop("pace", (np.nan, np.nan))  # the pacing runs just before the step
        orig_step(tag)
        send = cur["send"]
        steps.append((tag, pace[0], pace[1], cur["sim"], cur["arm"], send[0], send[1], send[2]))
    server._step = step

    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    print("ready", flush=True)
    try:
        server.serve(realtime=realtime, stop=stop)
    finally:
        server.close()
    np.savez(out, steps=np.array(steps, dtype=float).reshape(-1, 8),
             arrivals=np.array(arrivals, dtype=float).reshape(-1, 3),
             counts=json.dumps(server.counts))


def serve_stock(out):
    from franky_sim import SimulationServer
    from franky_sim.mujoco_simulator import MujocoSimulator

    sim = MujocoSimulator()
    sim.init()  # as franky-sim's run_server: initialize, then add the robot
    sim.add_robot()
    server = SimulationServer(sim, hostname_candidates=[HOST], robot_server_version=10)
    server.init()
    rs = server.robot_servers[0]
    cycles, cur = [], {"commands": 0}

    def wrap(obj, name, key):
        orig = getattr(obj, name)

        def wrapped(*a, **k):
            t0 = now()
            r = orig(*a, **k)
            cur[key] = now() - t0
            return r
        setattr(obj, name, wrapped)

    wrap(rs, "process_commands", "proc")
    wrap(sim, "step", "step")
    wrap(rs, "send_state", "send")
    orig_udp = rs._handle_udp_command

    def udp(data):
        cur["commands"] += 1
        return orig_udp(data)
    rs._handle_udp_command = udp

    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    print("ready", flush=True)
    try:
        while not stop.is_set():
            cur.update(commands=0, proc=0.0, step=0.0, send=0.0)
            t0 = now()
            server.run_once(True)
            cycles.append((t0, now(), cur["proc"], cur["step"], cur["send"], cur["commands"]))
    finally:
        server.cleanup()
        sim.cleanup()
    np.savez(out, cycles=np.array(cycles, dtype=float).reshape(-1, 6))


# ---- native (no server) ----------------------------------------------------------------------

def native(workload, seconds, out):
    import mujoco

    sys.path.insert(0, str(HERE))
    import fci_perf_client as c
    from mj_franka import fci

    arm = fci.Arm("fr3", record=False)
    scratch = mujoco.MjData(arm.model)
    arm.begin()
    s = arm.state()
    start = np.array(s["O_T_EE_c"] if workload == "cartesian" else s["q"], dtype=float)
    n = round(seconds * 1000)
    t_arm, t_mj = np.zeros(n), np.zeros(n)
    for i in range(n):
        s = arm.state()
        q, dq, t = np.array(s["q"]), np.array(s["dq"]), (i + 1) * 1e-3
        if workload == "hold":
            arm.torque(c.K * (start - q) - c.D * dq)
        elif workload == "sine":
            arm.torque(c.K * (start + c.A_SINE * np.sin(2 * np.pi * t / 4.0) - q) - c.D * dq)
        else:
            u = (1 - np.cos(2 * np.pi * t / 10.0)) / 2
            if workload == "joint":
                arm.position(start + c.A_JOINT * u)
            else:
                pose = start.copy()
                pose[12:15] += c.D_CART * u
                arm.cartesian_pose(pose)
        mujoco.mj_copyData(scratch, arm.model, arm.data)
        t0 = now()
        mujoco.mj_step(arm.model, scratch)
        t1 = now()
        arm.step(i)
        t_arm[i], t_mj[i] = now() - t1, t1 - t0
    np.savez(out, arm=t_arm, mj_step=t_mj)


# ---- analysis ---------------------------------------------------------------------------------

def adapter_summary(server, client):
    steps, arr = server["steps"], server["arrivals"]
    counts = json.loads(str(server["counts"]))
    tag, p0, p1, t_sim, t_arm, s0, s1, sent_id = steps.T
    first = {}
    for mid, t0, _ in arr:  # a command's first arrival
        first.setdefault(int(mid), t0)
    arrival = np.array([first.get(int(m), np.nan) for m in tag])
    pace = np.where(np.isnan(p0), 0.0, p1 - p0)
    work = s1 - arrival - pace
    start = np.where(np.isnan(p1), s0, p1)  # when the step began (after the pacing)
    nxt = {int(m): s for m, s in zip(sent_id, s1)}
    rt = np.array([first[m] - nxt[m] for m in first if m in nxt and first[m] > nxt[m]])
    decode = arr[:-1, 2] - arr[:-1, 1]  # the last is the finishing command, which steps inside
    n = len(tag)
    rtf = (n - 1) * 1e-3 / (start[-1] - start[0]) if n > 1 else float("nan")
    lost = counts["lost"]
    compute = client["write"] - client["read"]
    return {"steps": n, "counts": counts, "rtf": float(rtf), "success": 1 - lost / max(n, 1),
            "work": stats(work[~np.isnan(work)]), "period": stats(np.diff(start)),
            "round_trip": stats(rt), "decode": stats(decode),
            "trackers": stats(t_sim - t_arm), "arm_step": stats(t_arm),
            "serialize_send": stats(s1 - s0), "client_compute": stats(compute),
            "client_period_ms_max": float(np.max(client["period"])),
            "client_mode_after": str(client["mode"])}


def stock_summary(server, client):
    t0, t1, proc, step, send, cmds = server["cycles"].T
    has = np.nonzero(cmds > 0)[0]
    w = slice(has[0], has[-1] + 1) if len(has) else slice(0, 0)
    n = has[-1] - has[0] + 1 if len(has) else 0
    wall = t1[w][-1] - t0[w][0] if n else float("nan")
    return {"cycles": int(n), "rtf": float(n * 1e-3 / wall) if n else float("nan"),
            "success": float(np.mean(cmds[w] > 0)) if n else float("nan"),
            "cycles_with_several_commands": int(np.sum(cmds[w] > 1)),
            "work": stats((proc + step + send)[w]), "process_commands": stats(proc[w]),
            "sim_step": stats(step[w]), "send_state": stats(send[w]),
            "period": stats(np.diff(t0[w])),
            "client_compute": stats(client["write"] - client["read"]),
            "client_period_ms_max": float(np.max(client["period"])),
            "client_mode_after": str(client["mode"])}


def gates(s, returncode):
    g = {"rtf": bool(s["rtf"] >= GATES["rtf"]),
         "success": bool(s["success"] >= GATES["success"] and returncode == 0
                         and s["client_mode_after"] == "Idle"),
         "work": bool(s["work"]["p99"] < GATES["work_p99_us"])}
    g["pass"] = all(g.values())
    return g


# ---- orchestration ----------------------------------------------------------------------------

def one(out_dir, name, server_args, workload, seconds, cpus):
    """A server process and a client process; returns (server npz, client npz, client exit)."""
    srv_out, cli_out = out_dir / f"{name}-server.npz", out_dir / f"{name}-client.npz"
    srv = subprocess.Popen(["taskset", "-c", cpus[0], sys.executable, "-I", __file__, "serve",
                            *server_args, str(srv_out)], stdout=subprocess.PIPE, text=True)
    try:
        if srv.stdout.readline().strip() != "ready":
            raise RuntimeError(f"{name}: the server did not start")
        cli = subprocess.run(["taskset", "-c", cpus[1], sys.executable, "-I", str(CLIENT), HOST,
                              str(cli_out), workload, str(seconds)], capture_output=True,
                             text=True, timeout=seconds * 5 + 60, check=False)
        if cli.returncode:
            print(cli.stderr[-2000:], flush=True)
    finally:
        srv.send_signal(signal.SIGTERM)
        srv.wait(timeout=60)
    if srv.returncode:
        raise RuntimeError(f"{name}: the server exited {srv.returncode}")
    client = dict(np.load(cli_out)) if cli_out.exists() else None
    return dict(np.load(srv_out)), client, cli.returncode


def run(args):
    out_dir = Path(args.out)
    if out_dir.exists():
        sys.exit(f"{out_dir} exists; runs are never overwritten")
    out_dir.mkdir(parents=True)
    import franky_sim  # noqa: F401  (fail early)
    import mj_franka
    import mujoco
    cpus = args.cpus.split(",")
    report = {"host": platform.node(), "python": platform.python_version(),
              "mj_franka": mj_franka.__version__, "mujoco": mujoco.__version__,
              "numpy": np.__version__, "load_start": os.getloadavg(), "cpus": cpus,
              "seconds": args.seconds, "reps": args.reps, "gates": GATES, "workloads": {}}
    ok = True
    t_start = now()
    for w in WORKLOADS:
        r = report["workloads"][w] = {}

        def log(m, w=w):
            print(f"{time.strftime('%H:%M:%SZ', time.gmtime())} [{now() - t_start:6.0f} s] {w}: {m}, "
                  f"load {os.getloadavg()[0]:.2f}", flush=True)
        nat = out_dir / f"{w}-native.npz"
        subprocess.run(["taskset", "-c", cpus[0], sys.executable, "-I", __file__, "native", w,
                        str(args.seconds), str(nat)], check=True)
        d = np.load(nat)
        r["native"] = {"arm_step": stats(d["arm"]), "mj_step": stats(d["mj_step"])}
        log(f"native Arm.step {r['native']['arm_step']['median']:.1f} us, "
            f"mj_step {r['native']['mj_step']['median']:.1f} us")
        r["adapter"] = []
        for k in range(args.reps):
            s, c, rc = one(out_dir, f"{w}-adapter{k}", ["adapter", "realtime"], w, args.seconds,
                           cpus)
            summary = adapter_summary(s, c) if c is not None else {"client": "no output"}
            summary["client_exit"] = rc
            summary["gates"] = gates(summary, rc) if c is not None else {"pass": False}
            ok &= summary["gates"]["pass"]
            r["adapter"].append(summary)
            log(f"adapter {k}: rtf {summary.get('rtf', float('nan')):.5f}, success "
                f"{summary.get('success', float('nan')):.5f}, work p99 "
                f"{summary.get('work', {}).get('p99', float('nan')):.1f} us, "
                f"{'PASS' if summary['gates']['pass'] else 'NOT PASSED'}")
        s, c, rc = one(out_dir, f"{w}-unpaced", ["adapter", "unpaced"], w, args.seconds, cpus)
        r["unpaced"] = adapter_summary(s, c) if c is not None else {"client": "no output"}
        r["unpaced"]["client_exit"] = rc
        log(f"unpaced: rtf {r['unpaced'].get('rtf', float('nan')):.3f}")
        s, c, rc = one(out_dir, f"{w}-stock", ["stock"], w, args.seconds, cpus)
        r["stock"] = stock_summary(s, c) if c is not None else {"client": "no output"}
        r["stock"]["client_exit"] = rc
        log(f"stock: rtf {r['stock'].get('rtf', float('nan')):.5f}, success "
            f"{r['stock'].get('success', float('nan')):.5f}")
        (out_dir / "report.partial.json").write_text(json.dumps(report, indent=1) + "\n")
    report["load_end"] = os.getloadavg()
    report["pass"] = ok
    tmp = out_dir / "report.json.tmp"
    tmp.write_text(json.dumps(report, indent=1) + "\n")
    tmp.replace(out_dir / "report.json")
    (out_dir / "report.partial.json").unlink()
    print(f"E7 gates: {'PASS' if ok else 'NOT PASSED'}", flush=True)
    return 0 if ok else 2


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "serve":
        kind, out = sys.argv[2], sys.argv[-1]
        if kind == "adapter":
            serve_adapter(out, realtime=sys.argv[3] == "realtime")
        else:
            serve_stock(out)
        return 0
    if len(sys.argv) > 1 and sys.argv[1] == "native":
        native(sys.argv[2], float(sys.argv[3]), sys.argv[4])
        return 0
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("cmd", choices=["run"])
    p.add_argument("out")
    p.add_argument("--reps", type=int, default=3)
    p.add_argument("--seconds", type=float, default=60.0)
    p.add_argument("--cpus", default="8,10")
    return run(p.parse_args())


if __name__ == "__main__":
    sys.exit(main())
