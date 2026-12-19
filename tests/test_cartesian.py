"""The Cartesian motion generators (mj_franka.CartesianMotion, docs/cartesian.md, issue #28), from
an installed wheel, on examples/cartesian_motion.py's cases and the packaged Panda. Every
trajectory is a simulation reference; tolerances are declared here, before any comparison.

    python tests/test_cartesian.py <report.json>                    # check
    python tests/test_cartesian.py <report.json> --write-reference  # on Linux x86-64: pin

  frames       the robot model's flange (Franka's DH table) equals MuJoCo's link7 frame plus
               0.107 m, within 1e-12, over 1000 random joint vectors; the packaged hand body's
               rotation against F_T_NE is reported
  rotate       a pose turned about the EE origin, and a twist with w only, leave the (translated,
               rotated) EE origin where it was: within 1e-12 m in O_T_EE_c, 1e-11 m in FK(q_d)
  ik           every period's Newton residual is at most 1e-12 and FK(q_d) equals O_T_EE_c within
               1e-11 (m, and per rotation-matrix entry); joint 3 is the elbow, exactly
  continuity   in every committed period: |dq_d|, |ddq_d| within the Panda's joint limits, the
               Cartesian velocity and acceleration within its Cartesian limits; peaks reported,
               and the joint jerk's
  elbow        the elbow case: joint 3 follows the published elbow; FK(q_d) stays at the held
               pose within 1e-11; q4 stays below q_elbow-flip (the sign does not change)
  stop         both stops end stopped, at rest (twist, elbow and joints within 1e-3), within the
               limits above; the ramp's length is reported
  unreachable  ends with cartesian_motion_generator_joint_velocity_limits_violation, every
               measured joint inside its range
  fast         ends with cartesian_motion_generator_velocity_limits_violation, with libfranka's
               rate limiter idle in the last 100 periods (it allows 1.96 m/s)
  tracking     a finished motion ends within 1e-3 m and 1e-2 rad of O_T_EE_c; peaks reported
  refusals     a Cartesian impedance controller with an external torque (#96), a 2 ms timestep, a
               non-homogeneous tool; NaN, a non-homogeneous pose (filter off, with and without the
               rate limiter), an elbow sign other than +-1, an inconsistent elbow sign, and
               finishing while moving end in a fault with libfranka's message or error name;
               with the filter on, the same non-homogeneous pose is accepted (libfranka's filter
               re-orthonormalizes it)
  checkpoint   the velocity case captured at period 500: restored siblings A, B, A; both A equal
               the uninterrupted continuation bitwise in every array, B differs
  reference    tests/data/cartesian_reference.json, written on Linux x86-64: per case the SHA-256
               of the tracked arrays, every 10th period, and the end. On Linux x86-64 bitwise;
               elsewhere published and the Cartesian desired state within 1e-11, q_d 1e-10 rad,
               q 1e-9 rad, dq 1e-7 rad/s, O_T_EE 1e-9; status and period count everywhere.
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
REFERENCE = ROOT / "tests" / "data" / "cartesian_reference.json"
spec = importlib.util.spec_from_file_location("cartesian_motion",
                                              ROOT / "examples" / "cartesian_motion.py")
ex = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ex)

ELBOW_FLIP = -0.467002423653011
JOINT = {"velocity": np.array([2.175] * 4 + [2.61] * 3),
         "acceleration": np.array([15.0, 7.5, 10.0, 12.5, 15.0, 20.0, 20.0])}
CARTESIAN = {"velocity": (1.7, 2.5), "acceleration": (13.0, 25.0)}
TRACKED = ("published", "O_T_EE_c", "O_dP_EE_c", "elbow_c", "q_d", "q", "dq", "O_T_EE")
TOLERANCE = {"published": 1e-11, "O_T_EE_c": 1e-11, "O_dP_EE_c": 1e-11, "elbow_c": 1e-11,
             "q_d": 1e-10, "q": 1e-9, "dq": 1e-7, "O_T_EE": 1e-9}
FAULTED = ("unreachable", "fast")


def fail(msg):
    sys.exit(f"FAIL {msg}")


def committed(t):
    """The periods that updated the desired state (a fault's last period did not)."""
    return slice(None, -1) if t["status"][-1] == int(mj_franka.MotionStatus.FAULT) else slice(None)


def motion(kind, tool=ex.TOOL):
    panda, _ = ex.world()
    return mj_franka.CartesianMotion(panda, ex.config(kind, tool))


def frames():
    model = mj_franka.models.load("panda")
    data = mujoco.MjData(model)
    c = mj_franka.CartesianConfig()
    c.F_T_NE = np.eye(4)
    m = mj_franka.CartesianMotion(mj_franka.Panda(model, mj_franka.models.config("panda")), c)
    rng = np.random.default_rng(0)
    lo, hi = model.jnt_range[:7].T
    link7 = model.body("link7").id
    worst = 0.0
    for _ in range(1000):
        q = rng.uniform(lo, hi)
        data.qpos[:7] = q
        mujoco.mj_kinematics(model, data)
        r = data.xmat[link7].reshape(3, 3)
        t = m.forward(q)
        worst = max(worst, np.abs(t[:3, 3] - (data.xpos[link7] + 0.107 * r[:, 2])).max(),
                    np.abs(t[:3, :3] - r).max())
    if worst > 1e-12:
        fail(f"frames: the DH flange differs from MuJoCo's by {worst:.2e}")
    hand = data.xmat[model.body("hand").id].reshape(3, 3)
    hand_err = np.abs(data.xmat[link7].reshape(3, 3).T @ hand
                      - mj_franka.CartesianConfig().F_T_NE[:3, :3]).max()
    return {"flange_max_diff": worst, "hand_body_vs_F_T_NE": float(hand_err)}


def fk(kind, q_rows, tool=ex.TOOL):
    m = motion(kind, tool)
    return np.array([m.forward(q) for q in q_rows])


def rotate(out):
    rep = {}
    for name in ("pose_rotate", "velocity_rotate"):
        kind, _, _, q0, _, _, t = out[name]
        p0 = motion(kind).forward(q0)[:3, 3]
        c = np.abs(t["O_T_EE_c"][:, :3, 3] - p0).max()
        f = np.abs(fk(kind, t["q_d"])[:, :3, 3] - p0).max()
        if c > 1e-12 or f > 1e-11:
            fail(f"rotate: {name} moved the EE origin by {c:.2e} m (desired), {f:.2e} m (FK(q_d))")
        rep[name] = {"O_T_EE_c_m": float(c), "fk_q_d_m": float(f)}
    return rep


def ik(out):
    worst_res, worst_fk, iters = 0.0, 0.0, 0
    for name, (kind, _, _, _, _, _, t) in out.items():
        s = committed(t)
        if np.any(t["q_d"][s, 2] != t["elbow_c"][s, 0]):
            fail(f"ik: {name} joint 3 is not the elbow")
        tool = ex.LONG_TOOL if name == "fast" else ex.TOOL
        res = t["ik_residual"][s].max()
        f = np.abs(fk(kind, t["q_d"][s], tool) - t["O_T_EE_c"][s]).max()
        if res > 1e-12 or f > 1e-11:
            fail(f"ik: {name} residual {res:.2e}, |FK(q_d) - O_T_EE_c| {f:.2e}")
        worst_res, worst_fk = max(worst_res, res), max(worst_fk, f)
        iters = max(iters, int(t["ik_iterations"].max()))
    return {"max_residual": float(worst_res), "max_fk_error": float(worst_fk),
            "max_newton_steps": iters}


def continuity(out):
    peak = {"joint_velocity": 0.0, "joint_acceleration": 0.0, "translational_velocity": 0.0,
            "rotational_velocity": 0.0, "translational_acceleration": 0.0,
            "rotational_acceleration": 0.0}
    jerk = 0.0
    for name, (_, _, _, _, _, _, t) in out.items():
        s = committed(t)
        dq, ddq = np.abs(t["dq_d"][s]), np.abs(t["ddq_d"][s])
        v, a = t["O_dP_EE_c"][s], t["O_ddP_EE_c"][s]
        frac = {"joint_velocity": (dq / JOINT["velocity"]).max(),
                "joint_acceleration": (ddq / JOINT["acceleration"]).max(),
                "translational_velocity": np.linalg.norm(v[:, :3], axis=1).max() / 1.7,
                "rotational_velocity": np.linalg.norm(v[:, 3:], axis=1).max() / 2.5,
                "translational_acceleration": np.linalg.norm(a[:, :3], axis=1).max() / 13.0,
                "rotational_acceleration": np.linalg.norm(a[:, 3:], axis=1).max() / 25.0}
        for k, f in frac.items():
            if f > 1.0:
                fail(f"continuity: {name} {k} at {f:.3f} of the Panda's limit")
            peak[k] = max(peak[k], float(f))
        if len(t["ddq_d"][s]) > 1:
            jerk = max(jerk, float(np.abs(np.diff(t["ddq_d"][s], axis=0) / 1e-3).max()))
    return {"peak_fraction_of_limit": peak, "peak_joint_jerk_rad_s3": jerk}


def elbow(out):
    kind, _, elbows, q0, status, _, t = out["elbow"]
    held = motion(kind).forward(q0)
    f = np.abs(fk(kind, t["q_d"]) - held).max()
    if (status.name != "FINISHED" or np.any(t["q_d"][:, 2] != t["elbow_published"][:, 0])
            or f > 1e-11 or np.any(t["q_d"][:, 3] >= ELBOW_FLIP)):
        fail(f"elbow: {status.name}, |FK(q_d) - held| {f:.2e}")
    return {"joint3_range_rad": [float(t["q_d"][:, 2].min()), float(t["q_d"][:, 2].max())],
            "pose_error": float(f), "q4_max": float(t["q_d"][:, 3].max())}


def stop(out):
    rep = {}
    for name in ("stop_pose", "stop_velocity"):
        _, _, _, _, status, reason, t = out[name]
        flags = t["flags"] & mj_franka.MOTION_STOPPING
        v = t["O_dP_EE_c"][-1]
        rest = max(np.linalg.norm(v[:3]), np.linalg.norm(v[3:]), abs(t["delbow_c"][-1]),
                   np.abs(t["dq_d"][-1]).max())
        if status.name != "STOPPED" or rest > 1e-3:
            fail(f"stop: {name} {status.name} ({reason}), {rest:.2e} from rest")
        rep[name] = {"stopping_periods": int(np.count_nonzero(flags)), "at_rest": float(rest)}
    return rep


def unreachable(out):
    _, _, _, _, status, reason, t = out["unreachable"]
    model = mj_franka.models.load("panda")
    lo, hi = model.jnt_range[:7].T
    inside = bool(((t["q"] >= lo) & (t["q"] <= hi)).all())
    if reason != ex.EXPECTED["unreachable"][1] or not inside:
        fail(f"unreachable: {status.name} ({reason}), joints inside their range: {inside}")
    return {"reason": reason, "periods": len(t["period"]),
            "reached_m": float(np.linalg.norm(t["O_T_EE_c"][-2, :3, 3] - t["O_T_EE_c"][0, :3, 3]))}


def fast(out):
    _, _, _, _, status, reason, t = out["fast"]
    limited = int(np.count_nonzero(t["flags"][-100:] & mj_franka.MOTION_LIMITED))
    speed = float(np.linalg.norm(t["published"][-1, :3]))
    if reason != ex.EXPECTED["fast"][1] or limited:
        fail(f"fast: {status.name} ({reason}), {limited} rate-limited periods at the end")
    return {"reason": reason, "published_speed_m_s": speed,
            "joint1_velocity_rad_s": float(abs(t["dq_d"][-2, 0]))}


def tracking(out):
    rep = {}
    for name, (_, _, _, _, status, _, t) in out.items():
        if status.name == "FAULT":
            continue
        p = np.abs(t["O_T_EE_c"][-1, :3, 3] - t["O_T_EE"][-1, :3, 3]).max()
        r = ex.angle_between(t["O_T_EE_c"][-1, :3, :3], t["O_T_EE"][-1, :3, :3])
        if status.name == "FINISHED" and (p > 1e-3 or r > 1e-2):
            fail(f"tracking: {name} finished {p:.2e} m, {r:.2e} rad from O_T_EE_c")
        rep[name] = {"max_m": float(np.abs(t["O_T_EE_c"][:, :3, 3] - t["O_T_EE"][:, :3, 3]).max()),
                     "end_m": float(p), "end_rad": r}
    return rep


def refusals():
    rep = {}

    def refused(name, make):
        try:
            make()
        except ValueError as e:
            rep[name] = str(e)
            return
        fail(f"refusals: {name} was accepted")

    panda, _ = ex.world()

    def impedance():
        c = mj_franka.CartesianConfig()
        c.controller = mj_franka.InternalController.CARTESIAN_IMPEDANCE
        c.external_torque = True
        mj_franka.CartesianMotion(panda, c, hardware.JointImpedanceLaw())

    def timestep():
        model = mj_franka.models.load("panda")
        model.opt.timestep = 0.002
        c = mj_franka.models.config("panda")
        c.substeps = 5
        mj_franka.CartesianMotion(mj_franka.Panda(model, c))

    def tool():
        c = mj_franka.CartesianConfig()
        c.NE_T_EE = np.diag([2.0, 1.0, 1.0, 1.0])
        mj_franka.CartesianMotion(panda, c)

    refused("cartesian_impedance", impedance)
    refused("timestep", timestep)
    refused("tool", tool)

    t0 = ex.start_pose(ex.POSE)
    scaled = t0.copy()
    scaled[:3, :3] *= 1.01

    def ends(kind, commands, elbows=None, finish=False, **cfg):
        p, d = ex.world()
        c = ex.config(kind)
        for k, v in cfg.items():
            setattr(c, k, v)
        m = mj_franka.CartesianMotion(p, c)
        m.start(d)
        m.run(d, np.ascontiguousarray(commands), elbows, finish=finish)
        return m.status.name, m.reason

    home_elbow = np.array([[0.0, -1.0]])
    cases = {
        "nan": ((ex.VELOCITY, np.full((1, 6), np.nan)), {}, "the command is infinite or NaN"),
        "not_homogeneous_limited": ((ex.POSE, scaled[None]), {"cutoff_frequency": 1000.0},
                                    "O_T_EE_c is invalid transformation matrix. Has to be column "
                                    "major!"),
        "not_homogeneous": ((ex.POSE, scaled[None]),
                            {"cutoff_frequency": 1000.0, "limit_rate": False},
                            "libfranka: Attempt to set invalid transformation in motion "
                            "generator. Has to be column major!"),
        "elbow_sign_value": ((ex.POSE, t0[None], home_elbow * [1, 0.5]), {},
                             "Invalid elbow configuration given! Only +1 or -1 are allowed for "
                             "the sign of the 4th joint."),
        "elbow_sign_inconsistent": ((ex.POSE, t0[None], home_elbow * [1, -1]), {},
                                    "cartesian_motion_generator_elbow_sign_inconsistent"),
        "finish_while_moving": ((ex.VELOCITY, ex.twist_commands()[:300], None, True), {},
                                "motion_finished_while_moving")}
    _, data = ex.world()
    for name, (args, cfg, want) in cases.items():
        if name.startswith("elbow"):
            args = (args[0], args[1], np.array([[data.qpos[2], args[2][0, 1]]]))
        status, reason = ends(*args, **cfg)
        if status != "FAULT" or reason != want:
            fail(f"refusals: {name} ended {status} ({reason}), expected fault ({want})")
        rep[name] = reason
    status, reason = ends(ex.POSE, scaled[None])
    if status != "RUNNING":
        fail(f"refusals: with the filter on, a non-homogeneous pose ended {status} ({reason})")
    rep["not_homogeneous_filtered"] = "accepted (the filter re-orthonormalizes it)"
    return rep


def checkpoint():
    commands = ex.twist_commands()
    panda, data = ex.world()
    m = mj_franka.CartesianMotion(panda, ex.config(ex.VELOCITY))
    m.start(data)
    m.run(data, commands[:500], finish=False)
    cp = m.capture(data)
    uninterrupted = m.run(data, commands[500:])

    def sibling(cmds):
        m.restore(data, cp)
        return m.run(data, cmds)

    a1 = sibling(commands[500:])
    b = sibling(np.ascontiguousarray(commands[500:] * -0.5))
    a2 = sibling(commands[500:])
    for name, s in (("A", a1), ("A again", a2)):
        diff = [k for k in uninterrupted if not np.array_equal(uninterrupted[k], s[k])]
        if diff:
            fail(f"checkpoint: sibling {name} differs from the uninterrupted run in {diff}")
    if np.array_equal(b["published"], uninterrupted["published"]):
        fail("checkpoint: sibling B did not differ")
    return {"captured_at_period": 500, "continuation_periods": len(uninterrupted["period"]),
            "A": "bitwise", "A_again": "bitwise", "B": "differs"}


def digest(a):
    return hashlib.sha256(np.ascontiguousarray(a, dtype="<f8").tobytes()).hexdigest()


def pinned(out):
    ref = {}
    for name, (kind, _, _, _, status, reason, t) in out.items():
        ref[name] = {"type": kind.name, "status": status.name, "reason": reason,
                     "periods": len(t["period"]),
                     "sha256": {k: digest(t[k]) for k in TRACKED},
                     "every_10th": {k: t[k][::10].tolist() for k in TRACKED},
                     "end": {k: t[k][-1].tolist() for k in TRACKED}}
    return ref


def compare(got, want, bitwise):
    rep = {}
    if set(got) != set(want):
        fail(f"reference: cases {sorted(got)} vs {sorted(want)}")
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
            errs = {}
            for k in TRACKED:
                e = max(np.abs(np.array(g[part][k]) - np.array(w[part][k])).max()
                        for part in ("every_10th", "end"))
                if e > TOLERANCE[k]:
                    fail(f"reference: {key} {k} differs by {e:.2e} (tolerance {TOLERANCE[k]})")
                errs[k] = float(e)
            rep[key] = errs
    return rep


def main():
    report_path = Path(sys.argv[1])
    write = "--write-reference" in sys.argv[2:]
    linux = platform.system() == "Linux" and platform.machine() == "x86_64"
    out = ex.cases()
    for name, case in out.items():
        if (case[4].name, case[5]) != ex.EXPECTED[name]:
            fail(f"{name}: ended {(case[4].name, case[5])}, expected {ex.EXPECTED[name]}")
    report = {"kind": "simulation reference",
              "cases": {name: ex.summary(name, case) for name, case in out.items()}}
    for name, check in (("frames", frames), ("rotate", lambda: rotate(out)),
                        ("ik", lambda: ik(out)), ("continuity", lambda: continuity(out)),
                        ("elbow", lambda: elbow(out)), ("stop", lambda: stop(out)),
                        ("unreachable", lambda: unreachable(out)), ("fast", lambda: fast(out)),
                        ("tracking", lambda: tracking(out)), ("refusals", refusals),
                        ("checkpoint", checkpoint)):
        report[name] = check()
        print(f"{name}: {report[name]}")
    ref = pinned(out)
    if write:
        if not linux:
            fail("the reference is written on Linux x86-64")
        REFERENCE.parent.mkdir(exist_ok=True)
        REFERENCE.write_text(json.dumps({"kind": "simulation reference",
                                         "mujoco": mujoco.__version__, "cases": ref},
                                        separators=(",", ":")) + "\n")
        print(f"wrote {REFERENCE}")
    if not REFERENCE.exists():
        fail(f"reference: {REFERENCE.name} is missing (write it on Linux x86-64)")
    pinned_ref = json.loads(REFERENCE.read_text())
    if pinned_ref["mujoco"] != mujoco.__version__:
        fail(f"reference: pinned with mujoco {pinned_ref['mujoco']}, running {mujoco.__version__}")
    report["reference"] = compare(ref, pinned_ref["cases"], bitwise=linux)
    print(f"reference: {'bitwise' if linux else 'within tolerance'} for {len(ref)} cases")
    report_path.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n")
    print(f"PASS; report {report_path}")


if __name__ == "__main__":
    main()
