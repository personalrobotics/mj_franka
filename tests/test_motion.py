"""The joint motion generators (mj_franka.Motion, docs/motion.md, issue #27), from an installed
wheel, on examples/joint_motion.py's cases and the packaged Panda.

    python tests/test_motion.py <report.json>                    # check
    python tests/test_motion.py <report.json> --write-reference  # on Linux x86-64: pin the trace

  integration  joint velocity: q_d is the running sum of the published velocity times 1 ms,
               bitwise; after the commands return to zero, the displacement equals the raw
               commands' integral within 1e-9 rad (the filter has unit DC gain)
  passthrough  joint position with the filter off: inside the limits the rate limiter leaves the
               command, so q_d equals it within 1e-14 rad (the limiter's position form rounds)
  continuity   in every motion, the desired state's velocity, acceleration and jerk (finite
               differences at 1 ms, from the start at rest) stay within the nominal Panda limits
               the robot checks; their peak fraction of libfranka's limits is reported
  tracking     max |q_d - q| and |dq_d - dq| per case are reported; a finished motion ends within
               1e-3 rad of q_d on every joint
  stop         the interrupted motion ends stopped, at rest (|dq_d| <= 1e-3 rad/s), within the
               limits above; the periods it took are reported
  switch       three motions, each started where the previous one finished, all finished
  refusals     a Cartesian impedance controller with an external torque (#96) and a 2 ms timestep
               are refused; a step command with the rate limiter off, a NaN command, and
               finishing while moving end in a fault with libfranka's error name or the declared
               reason
  reference    tests/data/motion_reference.json, written on Linux x86-64: per motion the
               SHA-256 of published, q_d, q and dq, every 10th period, and the end. On Linux
               x86-64 the hashes must match (bitwise); elsewhere the published command and q_d
               within 1e-12, q within 1e-9 rad and dq within 1e-7 rad/s, every 10th period. The
               status and period count must match everywhere.
Writes the report and exits 1 on the first failure.
"""

import hashlib
import importlib.util
import json
import platform
import sys
from pathlib import Path

import mujoco
import numpy as np

import mj_franka
from mj_franka import hardware

ROOT = Path(__file__).resolve().parents[1]
REFERENCE = ROOT / "tests" / "data" / "motion_reference.json"
spec = importlib.util.spec_from_file_location("joint_motion", ROOT / "examples" / "joint_motion.py")
ex = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ex)

DT = 1e-3
NOMINAL = {"velocity": [2.175] * 4 + [2.61] * 3,
           "acceleration": [15.0, 7.5, 10.0, 12.5, 15.0, 20.0, 20.0],
           "jerk": [7500.0, 3750.0, 5000.0, 6250.0, 7500.0, 10000.0, 10000.0]}
EPS = 1e-3  # libfranka's kLimitEps
LIBFRANKA = {"jerk": np.array(NOMINAL["jerk"]) - EPS,
             "acceleration": np.array(NOMINAL["acceleration"]) - EPS}
LIBFRANKA["velocity"] = (np.array(NOMINAL["velocity"]) - EPS
                         - 3.0 * DT * LIBFRANKA["acceleration"])
TRACKED = ("published", "q_d", "q", "dq")
TOLERANCE = {"published": 1e-12, "q_d": 1e-12, "q": 1e-9, "dq": 1e-7}


def fail(msg):
    sys.exit(f"FAIL {msg}")


def integration(out):
    _, cmd, q0, _, _, t = out["velocity"][0]
    q = q0.copy()
    for k, v in enumerate(t["published"]):
        q = q + v * DT
        if not np.array_equal(q, t["q_d"][k]):
            fail(f"integration: q_d differs from the running sum at period {k}")
    raw = cmd.sum(axis=0) * DT
    err = float(np.abs((t["q_d"][-1] - q0) - raw).max())
    if err > 1e-9:
        fail(f"integration: displacement differs from the commands' integral by {err:.2e} rad")
    return {"periods": len(t["period"]), "displacement_error_rad": err}


def passthrough():
    panda, data = ex.world()
    cfg = mj_franka.MotionConfig(mj_franka.MotionType.JOINT_POSITION)
    cfg.cutoff_frequency = 1000.0
    m = mj_franka.Motion(panda, cfg)
    m.start(data)
    cmd = ex.position_commands(ex.arm(data))
    t = m.run(data, cmd)
    limited = int(((t["flags"] & mj_franka.MOTION_LIMITED) != 0).sum())
    err = float(np.abs(t["q_d"] - cmd).max())
    if m.status != mj_franka.MotionStatus.FINISHED or limited or err > 1e-14:
        fail(f"passthrough: {m.status.name}, {limited} limited periods, |q_d - q_c| {err:.2e}")
    return {"periods": len(cmd), "max_error_rad": err}


def continuity(out):
    peak = {k: 0.0 for k in NOMINAL}
    for name, legs in out.items():
        for i, (_, _, q0, _, _, t) in enumerate(legs):
            v = np.vstack([np.zeros(7), t["dq_d"]])
            a = np.diff(v, axis=0) / DT
            if not np.array_equal(a, t["ddq_d"]):
                fail(f"continuity: {name}[{i}] ddq_d is not the velocity's difference")
            q = np.vstack([q0, t["q_d"]])
            terms = {"velocity": np.abs(np.diff(q, axis=0) / DT),
                     "acceleration": np.abs(a),
                     "jerk": np.abs(np.diff(np.vstack([np.zeros(7), a]), axis=0) / DT)}
            for k, x in terms.items():
                if (x > np.array(NOMINAL[k])).any():
                    fail(f"continuity: {name}[{i}] {k} over the Panda limit")
                peak[k] = max(peak[k], float((x / LIBFRANKA[k]).max()))
    return {"peak_fraction_of_libfranka_limit": peak}


def tracking(out):
    rep = {}
    for name, legs in out.items():
        rep[name] = {
            "max_position_error_rad": max(float(np.abs(t["q_d"] - t["q"]).max())
                                          for *_, t in legs),
            "max_velocity_error_rad_s": max(float(np.abs(t["dq_d"] - t["dq"]).max())
                                            for *_, t in legs),
            "end_position_error_rad": [float(np.abs(t["q_d"][-1] - t["q"][-1]).max())
                                       for *_, t in legs]}
        for (_, _, _, status, _, _), end in zip(legs, rep[name]["end_position_error_rad"]):
            if status == mj_franka.MotionStatus.FINISHED and end > 1e-3:
                fail(f"tracking: {name} finished {end:.2e} rad from q_d")
    return rep


def stop(out):
    _, _, _, status, reason, t = out["stop"][0]
    stopping = (t["flags"] & mj_franka.MOTION_STOPPING) != 0
    first = int(np.argmax(stopping))
    if (status != mj_franka.MotionStatus.STOPPED or first != ex.STOP_AT
            or not stopping[first:].all() or np.abs(t["dq_d"][-1]).max() > 1e-3):
        fail(f"stop: {status.name} ({reason}), stopping from period {first}")
    return {"stopped_after_periods": int(len(stopping) - first),
            "speed_at_stop_rad_s": float(np.abs(t["dq_d"][first - 1]).max())}


def switch(out):
    legs = out["switch"]
    if [s for *_, s, _, _ in legs] != [mj_franka.MotionStatus.FINISHED] * 3:
        fail(f"switch: {[(s.name, r) for *_, s, r, _ in legs]}")
    for (_, _, _, _, _, prev), (_, _, q0, _, _, _) in zip(legs, legs[1:]):
        if not np.array_equal(prev["q"][-1], q0):
            fail("switch: a motion did not start where the previous one ended")
    return {"motions": [kind.name for kind, *_ in legs]}


def refusals():
    rep = {}
    panda, data = ex.world()
    cfg = mj_franka.MotionConfig()
    cfg.controller = mj_franka.InternalController.CARTESIAN_IMPEDANCE
    cfg.external_torque = True
    try:
        mj_franka.Motion(panda, cfg, hardware.JointImpedanceLaw())
        fail("refusals: a Cartesian impedance controller with an external torque was accepted")
    except ValueError as e:
        rep["cartesian_impedance"] = str(e)
    model = mj_franka.models.load("panda")
    model.opt.timestep = 0.002
    c = mj_franka.models.config("panda")
    c.substeps = 5
    try:
        mj_franka.Motion(mj_franka.Panda(model, c))
        fail("refusals: a 2 ms timestep was accepted")
    except ValueError as e:
        rep["timestep"] = str(e)

    def ends(cfg, commands, finish):
        p, d = ex.world()
        m = mj_franka.Motion(p, cfg)
        m.start(d)
        m.run(d, np.ascontiguousarray(commands), finish=finish)
        return m.status, m.reason

    raw = mj_franka.MotionConfig(mj_franka.MotionType.JOINT_POSITION)
    raw.limit_rate, raw.cutoff_frequency = False, 1000.0
    q0 = ex.arm(data)
    cases = {
        "step_without_limiter": (raw, [q0 + 0.01], False,
                                 "joint_motion_generator_velocity_limits_violation"),
        "nan": (mj_franka.MotionConfig(), [np.full(7, np.nan)], False,
                "the command is infinite or NaN"),
        "finish_while_moving": (mj_franka.MotionConfig(mj_franka.MotionType.JOINT_VELOCITY),
                                np.full((50, 7), 0.2), True, "motion_finished_while_moving")}
    for name, (cfg, commands, finish, want) in cases.items():
        status, reason = ends(cfg, commands, finish)
        if status != mj_franka.MotionStatus.FAULT or reason != want:
            fail(f"refusals: {name} ended {status.name} ({reason}), expected fault ({want})")
        rep[name] = reason
    return rep


def digest(a):
    return hashlib.sha256(np.ascontiguousarray(a, dtype="<f8").tobytes()).hexdigest()


def pinned(out):
    ref = {}
    for name, legs in out.items():
        for i, (kind, _, _, status, reason, t) in enumerate(legs):
            ref[f"{name}[{i}]"] = {
                "type": kind.name, "status": status.name, "reason": reason,
                "periods": len(t["period"]),
                "sha256": {k: digest(t[k]) for k in TRACKED},
                "every_10th": {k: t[k][::10].tolist() for k in TRACKED}}
    return ref


def compare(got, want, bitwise):
    rep = {}
    if set(got) != set(want):
        fail(f"reference: motions {sorted(got)} vs {sorted(want)}")
    for key in want:
        g, w = got[key], want[key]
        for f in ("type", "status", "reason", "periods"):
            if g[f] != w[f]:
                fail(f"reference: {key} {f} {g[f]!r}, pinned {w[f]!r}")
        if bitwise:
            for k in TRACKED:
                if g["sha256"][k] != w["sha256"][k]:
                    fail(f"reference: {key} {k} differs from the pinned trace (bitwise)")
            rep[key] = "bitwise"
        else:
            errs = {k: float(np.abs(np.array(g["every_10th"][k]) - np.array(w["every_10th"][k]))
                             .max()) for k in TRACKED}
            for k, e in errs.items():
                if e > TOLERANCE[k]:
                    fail(f"reference: {key} {k} differs by {e:.2e} (tolerance {TOLERANCE[k]})")
            rep[key] = errs
    return rep


def main():
    report_path = Path(sys.argv[1])
    write = "--write-reference" in sys.argv[2:]
    linux = platform.system() == "Linux" and platform.machine() == "x86_64"
    out = ex.cases()
    for name, legs in out.items():
        got = [s.name for *_, s, _, _ in legs]
        if got != ex.EXPECTED[name]:
            fail(f"{name}: ended {got}, expected {ex.EXPECTED[name]}")
    report = {"cases": {name: ex.summary(name, legs) for name, legs in out.items()}}
    report["integration"] = integration(out)
    report["passthrough"] = passthrough()
    report["continuity"] = continuity(out)
    report["tracking"] = tracking(out)
    report["stop"] = stop(out)
    report["switch"] = switch(out)
    report["refusals"] = refusals()
    for k in ("integration", "passthrough", "continuity", "stop", "switch", "refusals"):
        print(f"{k}: {report[k]}")
    ref = pinned(out)
    if write:
        if not linux:
            fail("the reference is written on Linux x86-64")
        REFERENCE.parent.mkdir(exist_ok=True)
        REFERENCE.write_text(json.dumps({"mujoco": mujoco.__version__, "motions": ref},
                                        separators=(",", ":")) + "\n")
        print(f"wrote {REFERENCE}")
    pinned_ref = json.loads(REFERENCE.read_text())
    if pinned_ref["mujoco"] != mujoco.__version__:
        fail(f"reference: pinned with mujoco {pinned_ref['mujoco']}, running {mujoco.__version__}")
    report["reference"] = compare(ref, pinned_ref["motions"], bitwise=linux)
    print(f"reference: {'bitwise' if linux else 'within tolerance'} for {len(ref)} motions")
    report_path.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n")
    print(f"PASS; report {report_path}")


if __name__ == "__main__":
    main()
