"""The Python/native gap study's Python side (bench/pygap/README.md).

    python gap_bench.py <pool|impedance> <free|contact> <robot.xml> <panda|fr3> <n> <T> <workers>
                        <reps> <warmup>

bench/pygap/gap_bench.cpp's work, one mj_franka.Pool.rollout or ImpedancePool.rollout call per
repetition through 0.4's Python API, with the same probes and the same JSON line, plus:
- the call's own seconds split by the extension's timers when it has them (the build patched by
  bench/pygap/patch_binding.py): before the binding's body (argument conversion and dispatch),
  the body's checks and conversions, the native rollout, the result's construction, and after
  the body (return and the temporaries' destruction);
- the Python thread's MXCSR, when MJF_GAP_MXCSR names bench/pygap/mxcsr.c's library.
Setting MJF_GAP_IMPORTS to a comma-separated list of modules imports them first as well.
"""

import ctypes
import os
import resource
import struct
import sys
import threading
import time

import numpy as np


class Fnv:
    def __init__(self):
        self.h = 1469598103934665603

    def add(self, data):
        h = self.h
        for byte in bytes(data):
            h = ((h ^ byte) * 1099511628211) & 0xFFFFFFFFFFFFFFFF
        self.h = h


def threads():
    """Every other thread's on-CPU and run-queue ns, the thread count and their last CPUs."""
    run = wait = count = 0
    cpus = set()
    me = threading.get_native_id()
    try:
        tids = os.listdir("/proc/self/task")
    except OSError:
        return 0, 0, 0, cpus
    for t in tids:
        count += 1
        if int(t) == me:
            continue
        try:
            with open(f"/proc/self/task/{t}/schedstat") as f:
                a, b, _ = f.read().split()
            run, wait = run + int(a), wait + int(b)
            with open(f"/proc/self/task/{t}/stat") as f:
                s = f.read()
            cpus.add(int(s[s.rindex(")") + 2:].split()[36]))
        except (OSError, ValueError):
            pass
    return run, wait, count, cpus


def self_probe():
    """The calling thread's own on-CPU and run-queue ns and its last CPU."""
    try:
        with open("/proc/thread-self/schedstat") as f:
            a, b, _ = f.read().split()
        with open("/proc/thread-self/stat") as f:
            s = f.read()
        return int(a), int(b), int(s[s.rindex(")") + 2:].split()[36])
    except (OSError, ValueError):
        return 0, 0, -1


def mjcb_time_set():
    """Whether libmujoco's global mjcb_time hook is set (Linux; None elsewhere)."""
    import mujoco
    try:
        lib = ctypes.CDLL(f"libmujoco.so.{mujoco.__version__}")
    except OSError:
        return None
    return bool(ctypes.c_void_p.in_dll(lib, "mjcb_time").value)


def avg_freq_khz(cpus):
    v = []
    for c in cpus:
        try:
            with open(f"/sys/devices/system/cpu/cpu{c}/cpufreq/cpuinfo_avg_freq") as f:
                v.append(int(f.read()))
        except (OSError, ValueError):
            pass
    return sum(v) // len(v) if v else 0


def libraries():
    libs = set()
    try:
        with open("/proc/self/maps") as f:
            for line in f:
                i = line.find("/")
                if i >= 0 and ".so" in line[i:]:
                    libs.add(line[i:].strip())
    except OSError:
        pass
    return sorted(libs)


def main(argv):
    if len(argv) != 10:
        sys.exit(__doc__)
    kernel, scene, xml, robot = argv[1:5]
    n, T, workers, reps, warmup = (int(x) for x in argv[5:10])
    if kernel not in ("pool", "impedance") or scene not in ("free", "contact"):
        sys.exit("kernel pool|impedance, scene free|contact")
    if robot not in ("panda", "fr3") or n < 1 or T < 10 or T % 10:
        sys.exit("robot panda|fr3, n >= 1, T a positive multiple of 10")
    for mod in filter(None, os.environ.get("MJF_GAP_IMPORTS", "").split(",")):
        __import__(mod)
    import mj_franka
    import mujoco

    core = sys.modules.get("mj_franka._core")
    timers = getattr(core, "_gap_last", None)
    offset = 0
    if timers:  # the extension's clock minus time.monotonic_ns, from the tightest of 1000 reads
        best = None
        for _ in range(1000):
            a = time.monotonic_ns()
            g = core._gap_now()
            b = time.monotonic_ns()
            if best is None or b - a < best[0]:
                best = (b - a, g - (a + b) // 2)
        offset = best[1]
    pool_case, tick, ticks_max, move = kernel == "pool", 10, T // 10, T * 4 // 5
    config = mj_franka.Config.panda() if robot == "panda" else mj_franka.Config.fr3()
    spec = mujoco.MjSpec.from_file(xml)
    m0 = spec.compile()
    d0 = mujoco.MjData(m0)
    home = mujoco.mj_name2id(m0, mujoco.mjtObj.mjOBJ_KEY, "home")
    mujoco.mj_resetDataKeyframe(m0, d0, home)
    mujoco.mj_forward(m0, d0)
    q0 = d0.qpos[:7].copy()
    T0 = np.asarray(mj_franka.CartesianImpedance(mj_franka.Panda(m0, config)).forward(q0))
    if scene == "contact":
        g = spec.worldbody.add_geom()
        g.type = mujoco.mjtGeom.mjGEOM_SPHERE
        g.size[0] = 0.05
        g.pos = [T0[0, 3] + 0.20, T0[1, 3], T0[2, 3]]
        g.contype, g.conaffinity = 1, 2
    m = spec.compile()
    d = mujoco.MjData(m)
    panda = mj_franka.Panda(m, config)
    mujoco.mj_resetDataKeyframe(m, d, home)
    mujoco.mj_forward(m, d)

    k = np.arange(1, T + 1)
    s = np.sin(np.pi / 2 * np.minimum(k, move) / move) ** 2
    targets = np.broadcast_to(T0, (n, T, 4, 4)).copy()
    for i in range(n):
        y = 0.0 if n == 1 else -0.30 + 0.60 * i / (n - 1)
        targets[i, :, 0, 3] += 0.30 * s
        targets[i, :, 1, 3] += y * s
    ci = mj_franka.CartesianImpedance(panda)
    ci.start(d)
    ci_parent = ci.capture(d)
    mujoco.mj_resetDataKeyframe(m, d, home)
    mujoco.mj_forward(m, d)
    ctl = mj_franka.Controller(panda)
    ctl.reset(q0)
    joint_parent = mj_franka.Checkpoint.capture(panda, d, ctl)

    if pool_case:
        out = mj_franka.ImpedancePool(panda, mj_franka.ImpedanceConfig(), 1, False).rollout(
            ci_parent, targets, trace=True)
        ticks = np.maximum(1, np.asarray(out["periods"]) // tick).astype(np.int32)
        joints = np.zeros((n, ticks_max, 7))
        for i in range(n):
            for t in range(ticks[i]):
                row = 0 if out["periods"][i] < tick else (t + 1) * tick - 1
                joints[i, t] = out["trace"][i, row, 1:8]
        pool = mj_franka.Pool(panda, workers)
    else:
        pool = mj_franka.ImpedancePool(panda, mj_franka.ImpedanceConfig(), workers)
    aff = ",".join(str(c) for c in sorted(os.sched_getaffinity(0))) \
        if hasattr(os, "sched_getaffinity") else ""

    rec = {k: [] for k in ("seconds", "thread_run_s", "thread_wait_s", "minflt", "nvcsw",
                           "nivcsw", "avg_freq_khz", "self_run_s", "self_wait_s",
                           "self_freq_khz", "phase_s")}
    cpus = set()
    for r in range(warmup + reps):
        u0 = resource.getrusage(resource.RUSAGE_SELF)
        p0 = threads()
        s0 = self_probe()
        a = time.monotonic_ns()
        if pool_case:
            out = pool.rollout(joint_parent, joints, ticks)
        else:
            out = pool.rollout(ci_parent, targets)
        b = time.monotonic_ns()
        s1 = self_probe()
        p1 = threads()
        u1 = resource.getrusage(resource.RUSAGE_SELF)
        if r < warmup:
            continue
        rec["seconds"].append((b - a) * 1e-9)
        rec["thread_run_s"].append((p1[0] - p0[0]) * 1e-9)
        rec["thread_wait_s"].append((p1[1] - p0[1]) * 1e-9)
        rec["minflt"].append(u1.ru_minflt - u0.ru_minflt)
        rec["nvcsw"].append(u1.ru_nvcsw - u0.ru_nvcsw)
        rec["nivcsw"].append(u1.ru_nivcsw - u0.ru_nivcsw)
        rec["avg_freq_khz"].append(avg_freq_khz(p1[3]))
        cpus |= p1[3]
        rec["self_run_s"].append((s1[0] - s0[0]) * 1e-9)
        rec["self_wait_s"].append((s1[1] - s0[1]) * 1e-9)
        rec["self_freq_khz"].append(avg_freq_khz({s1[2]}))
        if timers:
            t0, t1, t2, t3 = (t - offset for t in timers())
            rec["phase_s"].append([(x - y) * 1e-9 for x, y in
                                   ((t0, a), (t1, t0), (t2, t1), (t3, t2), (b, t3))])

    digest, steps, early = Fnv(), 0, 0
    for i in range(n):
        digest.add(np.ascontiguousarray(out["children"][i].world, dtype=np.float64).tobytes())
        if pool_case:
            x = (int(out["stop"][i]), int(out["ticks"][i]), int(out["steps"][i]),
                 int(out["stop_substep"][i]))
            digest.add(struct.pack("<iiqi", *x))
            steps, early = steps + x[2], early + int(x[1] < ticks[i])
        else:
            x = (int(out["status"][i]), int(out["periods"][i]))
            digest.add(struct.pack("<ii", *x))
            steps, early = steps + x[1], early + (x[1] < T)
    lib = os.environ.get("MJF_GAP_MXCSR")
    mx = ctypes.CDLL(lib).mjf_gap_mxcsr() if lib else -1
    res = {"side": "python", "kernel": kernel, "scene": scene, "robot": robot, "n": n, "T": T,
           "workers": workers, "reps": reps, "warmup": warmup, "steps": steps, "early": early,
           "output_fnv1a": f"{digest.h:016x}", "affinity": aff, "threads": threads()[2],
           "mxcsr": mx, "mjcb_time_set": mjcb_time_set(), "timers": bool(timers), "clock_offset_ns": offset, **rec, "cpus": sorted(cpus),
           "numpy": np.__version__, "mujoco": mujoco.__version__,
           "extension": getattr(core, "__file__", ""), "libraries": libraries()}
    print(__import__("json").dumps(res))


if __name__ == "__main__":
    main(sys.argv)
