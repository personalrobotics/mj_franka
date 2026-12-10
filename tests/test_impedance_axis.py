"""One translational axis of an external Cartesian impedance controller against a surface
(docs/impedance.md, issue #29), from an installed wheel. Every trajectory is a simulation
reference. The cases, gains, predictions and tolerances below were declared before the first
run; the protocol has been amended twice (docs/impedance.md, "Protocol record"), each time before
running the cases it changed: a 9 s hold scored over its final 0.5 s, every check evaluated in
every case; then this approach-and-press profile, after the sin^2 ramp met the plate at
0.06-0.18 m/s and tripped the reflex on first contact.

    python tests/test_impedance_axis.py <report.json> [--trace FILE.npz]

The controller is libfranka 0.9.2's examples/cartesian_impedance_control.cpp, ported operation for
operation (no nullspace term), with K = diag(600, 600, 150) N/m, 10 N m/rad, D = 2 sqrt(K). Its
torque goes through the existing torque path: the Controller's embedding path (its Coriolis
feedforward and collision reflex), each arm servo's target set so that its force is the task torque.
The tool is a frictionless 1 cm sphere on link7 centred at the end effector, EE = F * F_T_NE
(Franka Hand, exact) * NE_T_EE (30 degrees about (1, 1, 1), then (2, -3, 5) cm); a plate's top
face, normal +z, lies 3 cm below the sphere at home. The 1 ms timestep and the 20 N reflex are
the packaged Panda's.

The target moves straight down (z only), in four phases:
  approach  sin^2 over 1 s to 5 mm above the touching height (sphere on the plate): 25 mm
  settle    held 3 s
  press     down at a constant 2 mm/s to its final depth: delta past the touching height (free:
            30 mm below home, as before)
  hold      9 s at the final depth
The trial clock starts at the approach; the press starts at 4 s.

Scoring: the window is the final 500 physics steps (the last 0.5 s of the hold). Every static
quantity checked below (z, z_d, the contact force, the wrench estimate, the pose error e, the
penetration) is its arithmetic mean over the window's 500 samples, each taken after its physics
step. Reported with it, not judged: the window's peak-to-peak tool height z and normal force F_z,
and its largest |dz/dt|, so a reader can tell whether the arm and the contact had settled.

  case     K_z  target                       predicted
  free     150  3 cm down, no plate           reaches the target, no force
  d1..d10  150  1, 2, 5, 10 cm past the plate static force K_z * delta: 1.5, 3, 7.5, 15 N; no reflex
  k300     300  5 cm past the plate           15 N; no reflex
  reflex   150  15 cm past the plate          22.5 N would exceed the 20 N threshold: reflex.
                                              Quasistatic, the plate force reaches 20 N at
                                              133.3 mm of deflection: 69.2 s into the press,
                                              73.2 s from the trial's start (reported, not judged)

First contact, estimated, reported, not judged: about 7 N in the first contact step (3.4 kg, the
effective mass inferred from the earlier impacts, arrested from about 2 mm/s in one 1 ms step).
Recorded per contact case: the tool's normal (z) velocity in the step before first contact, the
normal force in the first contact step, and the peak normal force over the whole run.

Checks (each names the cause a failure points at):
  torque path  every step: |actuator_force - tau_task| <= 1e-9 N m; no ctrlrange or forcerange
               clamp
  controller   the contact's normal force equals K_z (z - z_d), measured z: 1e-3 relative + 1e-3 N;
               free ends at its target within 1e-5 m, |F| <= 1e-6 N
  frame        lateral contact force <= 1e-3 N; |e_x|, |e_y| <= 1e-5 m; orientation error
               <= 1e-4 rad; MuJoCo's EE frame equals CartesianMotion.forward(q) within 1e-12; the
               reflex's wrench estimate (world-aligned at the grasp site; environment on robot
               positive, the opposite of libfranka's O_F_ext_hat_K) equals the contact force,
               1e-3 relative + 1e-3 N
  contact      penetration p <= 1 mm and |F - K_z delta| <= K_z * 1 mm + 1e-3 K_z delta; the
               least-squares slope of F over delta (d1..d10) within 1% of K_z; k300 twice d5
               within 1%
  peak force   d1..d10 and k300: the plate's normal force stays below 20 N over the whole run
  reflex       d1..d10 and k300 end without the reflex (a separate prediction: the reflex acts on
               the estimated wrench and joint torques, not on the plate force); reflex ends in
               it, at least 1 s after its first contact (sustained load, not the impact). At any
               reflex: the time, the target's depth past the touching height, the measured
               deflection z - z_d, the plate force, the estimated wrench, and every channel over
               its threshold with its value
Static force, two predictions, both reported over the window: K_z delta, against the commanded
depth (judged, as above), and K_z (z - z_d), against the measured deflection (judged as the
controller check); their difference is the plate penetration's share of a force residual.
Reported, not judged: the transient (overshoot, settling), peak torque and torque rate, the elbow's
(q3) drift, the penetration, the peak reflex use.
Every check runs in every case and each failure is recorded; a torque-path failure, or an end
effector that does not match CartesianMotion.forward, ends its case (the run is not valid). Writes
the report and exits 1 if any check failed.
"""

import json
import platform
import sys
from pathlib import Path

import mujoco
import numpy as np

import mj_franka

DT = 0.001
RAMP, SETTLE, HOLD, WINDOW = 1000, 3000, 9000, 500  # physics steps (1 ms)
GAP, RADIUS = 0.03, 0.01  # m: plate below the probe at home; probe radius
STANDOFF, PRESS_SPEED = 0.005, 0.002  # m above the touching height after the approach; m/s
CHANNELS = [f"tau_ext{j + 1}" for j in range(7)] + ["F_x", "F_y", "F_z", "M_x", "M_y", "M_z"]
K_LATERAL, K_ROT = 600.0, 10.0
CASES = {  # name: (K_z, delta past the plate (m), or None for free space, expected reflex)
    "free": (150.0, None, False),
    "d1": (150.0, 0.01, False),
    "d2": (150.0, 0.02, False),
    "d5": (150.0, 0.05, False),
    "d10": (150.0, 0.10, False),
    "k300": (300.0, 0.05, False),
    "reflex": (150.0, 0.15, True),
}


def rotation(axis, angle):
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k


TOOL = np.eye(4)  # NE_T_EE, as #28's tests
TOOL[:3, :3] = rotation([1, 1, 1], np.pi / 6)
TOOL[:3, 3] = [0.02, -0.03, 0.05]
F_T_NE = np.eye(4)  # libfranka's Franka Hand: -pi/4 about z, then 0.1034 m along z
F_T_NE[:3, :3] = rotation([0, 0, 1], -np.pi / 4)
F_T_NE[2, 3] = 0.1034
LINK7_T_EE = np.eye(4)  # the flange F is link7 + 0.107 m along z
LINK7_T_EE[2, 3] = 0.107
LINK7_T_EE = LINK7_T_EE @ F_T_NE @ TOOL


class Fail(Exception):
    pass


FAILURES = []  # every failed check, in order


def check(ok, what):
    """A declared check: a failure is recorded and the case goes on."""
    if not ok:
        FAILURES.append(what)
        print(f"  FAIL {what}")


def require(ok, what):
    """A check whose failure makes the run invalid: it ends the case."""
    if not ok:
        FAILURES.append(what)
        raise Fail(what)


def build(plate_z):
    """The packaged Panda with the probe, and the plate when plate_z (its top face) is given."""
    spec = mujoco.MjSpec.from_file(str(mj_franka.models.path("panda")))
    contact = dict(condim=1, contype=8, conaffinity=8, solref=[0.004, 1.0],
                   solimp=[0.99, 0.999, 0.0005, 0.5, 2.0])
    spec.body("link7").add_geom(name="probe", type=mujoco.mjtGeom.mjGEOM_SPHERE,
                                size=[RADIUS, 0, 0], pos=LINK7_T_EE[:3, 3], **contact)
    if plate_z is not None:
        spec.worldbody.add_geom(name="plate", type=mujoco.mjtGeom.mjGEOM_BOX,
                                size=[0.2, 0.2, 0.01], pos=[0.4, 0.0, plate_z - 0.01], **contact)
    return spec.compile()


def quat_of(R):
    q = np.empty(4)
    mujoco.mju_mat2Quat(q, R.reshape(-1))
    return q  # w, x, y, z


def qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def ee_pose(m, d, body, body_T_ee=None):
    T = np.eye(4)
    T[:3, :3] = d.xmat[body].reshape(3, 3)
    T[:3, 3] = d.xpos[body]
    return T @ (LINK7_T_EE if body_T_ee is None else body_T_ee)


def contact_force(m, d, probe, plate):
    """Force of the plate on the probe (world, N), and the penetration (m)."""
    F, pen = np.zeros(3), 0.0
    f6 = np.zeros(6)
    for i in range(d.ncon):
        c = d.contact[i]
        if {c.geom1, c.geom2} != {probe, plate}:
            continue
        mujoco.mj_contactForce(m, d, i, f6)
        f = c.frame.reshape(3, 3).T @ f6[:3]  # on geom2, along the normal from geom1 to geom2
        F += f if c.geom2 == probe else -f
        pen = max(pen, -c.dist)
    return F, pen


def run(name, home_ee_z, case=None, gains=None, lateral=(0.0, 0.0)):
    """One case: CASES[name], or case = (K_z, delta, want_reflex) with K_z the stiffness along the
    plate normal that the case is scored against; gains = (K, D), 6 x 6 in the base frame,
    replaces the controller's default diagonal gains (tests/test_impedance_frame.py). lateral is
    the predicted (e_x, e_y) per metre of measured deflection z - z_d (0 unless K couples them)."""
    K_z, delta, want_reflex = case if case is not None else CASES[name]
    surface = home_ee_z - RADIUS - GAP  # the plate's top face
    m = build(None if delta is None else surface)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    mujoco.mj_forward(m, d)
    config = mj_franka.models.config("panda")
    panda = mj_franka.Panda(m, config)
    ctl = mj_franka.Controller(panda)
    ctl.reset(d.qpos[:7].copy())
    link7, probe = m.body("link7").id, m.geom("probe").id
    plate = m.geom("plate").id if delta is not None else -1
    act = [m.actuator(f"actuator{j + 1}").id for j in range(7)]
    kp = m.actuator_gainprm[act, 0].copy()
    kv = -m.actuator_biasprm[act, 2].copy()
    crange, frange = m.actuator_ctrlrange[act], m.actuator_forcerange[act]
    dofs = [m.jnt_dofadr[m.joint(f"joint{j + 1}").id] for j in range(7)]

    cm = mj_franka.CartesianConfig(mj_franka.CartesianType.POSE)
    cm.NE_T_EE = TOOL
    kin = mj_franka.CartesianMotion(panda, cm)
    T0 = ee_pose(m, d, link7)
    fk_err = float(np.abs(kin.forward(d.qpos[:7].copy()) - T0).max())
    hand_T_ee = np.eye(4)  # the same EE through the packaged hand body (rounded quaternion)
    hand_T_ee[2, 3] = 0.1034
    hand_err = float(np.abs(ee_pose(m, d, m.body("hand").id, hand_T_ee @ TOOL) - T0).max())
    require(fk_err <= 1e-12, f"frame {name}: MuJoCo's EE vs CartesianMotion.forward {fk_err:.3g}")
    p0, q_d = T0[:3, 3].copy(), quat_of(T0[:3, :3])
    depth = GAP + delta if delta is not None else GAP  # the target's travel below home
    if gains is None:
        K = np.diag([K_LATERAL, K_LATERAL, K_z, K_ROT, K_ROT, K_ROT])
        D = np.diag(2.0 * np.sqrt(np.diag(K)))
    else:
        K, D = gains

    press0 = RAMP + SETTLE  # steps before the press
    press = int(round((depth - (GAP - STANDOFF)) / PRESS_SPEED / DT))
    n = press0 + press + HOLD

    def target_depth(k):  # below home, after step k
        if k <= RAMP:
            return (GAP - STANDOFF) * np.sin(np.pi / 2 * k / RAMP) ** 2
        if k <= press0:
            return GAP - STANDOFF
        return min(GAP - STANDOFF + PRESS_SPEED * (k - press0) * DT, depth)

    rows = {k: [] for k in ("z", "z_d", "F", "pen", "est", "tau", "e", "q3", "reflex_use")}
    jacp, jacr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
    reflex_at, peak_tau_err = None, 0.0
    for k in range(1, n + 1):
        p_d = p0 - np.array([0.0, 0.0, target_depth(k)])
        ctl.begin_tick(d, d.qpos[:7].copy())
        mujoco.mj_step1(m, d)
        ctl.after_step1(d)
        # libfranka's cartesian_impedance_control callback, on the state after mj_step1.
        T = ee_pose(m, d, link7)
        q, dq = d.qpos[:7].copy(), d.qvel[dofs].copy()
        mujoco.mj_jac(m, d, jacp, jacr, T[:3, 3], link7)
        J = np.vstack([jacp[:, dofs], jacr[:, dofs]])
        e = np.empty(6)
        e[:3] = T[:3, 3] - p_d
        q_c = quat_of(T[:3, :3])
        if np.dot(q_d, q_c) < 0.0:
            q_c = -q_c
        err = qmul(q_c * np.array([1, -1, -1, -1]), q_d)  # orientation.inverse() * orientation_d
        e[3:] = -T[:3, :3] @ err[1:]
        tau = J.T @ (-K @ e - D @ (J @ dq))
        ctrl = q + (tau + kv * dq) / kp
        require(np.all((ctrl > crange[:, 0]) & (ctrl < crange[:, 1])),
                f"torque path {name}: servo target outside ctrlrange at step {k}")
        require(np.all(np.abs(tau) < frange[:, 1]), f"torque path {name}: forcerange at step {k}")
        d.ctrl[act] = ctrl
        mujoco.mj_step2(m, d)
        peak_tau_err = max(peak_tau_err, float(np.abs(d.actuator_force[act] - tau).max()))
        stopped = ctl.after_step2(d)
        F, pen = contact_force(m, d, probe, plate) if plate >= 0 else (np.zeros(3), 0.0)
        rows["z"].append(T[2, 3]), rows["z_d"].append(p_d[2]), rows["F"].append(F)
        rows["pen"].append(pen), rows["est"].append(np.array(ctl.last_tick.load[7:10]))
        rows["tau"].append(tau), rows["e"].append(e), rows["q3"].append(q[2])
        rows["reflex_use"].append(ctl.last_tick.reflex_use)
        if stopped:
            reflex_at, load = k, np.array(ctl.last_tick.load)
            break
    require(peak_tau_err <= 1e-9, f"torque path {name}: |actuator_force - tau| {peak_tau_err:.3g}")
    t = {key: np.array(v) for key, v in rows.items()}
    out = {"K_z": K_z, "delta_m": delta, "steps": len(t["z"]), "torque_path_err": peak_tau_err,
           "fk_err": fk_err, "hand_body_err": hand_err, "reflex_at_step": reflex_at,
           "peak_reflex_use": float(t["reflex_use"].max()),
           "peak_tau": float(np.abs(t["tau"]).max()), "elbow_drift_rad": float(
               np.abs(t["q3"] - t["q3"][0]).max())}
    touching = surface + RADIUS  # the EE's height when the sphere rests on the plate
    in_contact = np.nonzero(t["F"][:, 2] != 0.0)[0]
    first = int(in_contact[0]) if len(in_contact) else None
    if first is not None:
        out["first_contact"] = {
            "time_s": (first + 1) * DT,
            "normal_velocity_before_m_s": float((t["z"][first - 1] - t["z"][first - 2]) / DT),
            "first_step_normal_force_N": float(t["F"][first, 2]),
            "estimate_N": 3.4 * PRESS_SPEED / DT}
        out["peak_normal_force_N"] = float(t["F"][:, 2].max())
    if reflex_at is not None:  # how the reflex ended the run, apart from any equilibrium
        thresholds = np.array(config.reflex_thresholds)
        over = np.nonzero(np.abs(load) > thresholds)[0]
        out["reflex"] = {
            "time_s": reflex_at * DT, "target_past_touching_m": float(touching - t["z_d"][-1]),
            "deflection_m": float(t["z"][-1] - t["z_d"][-1]),
            "contact_force_N": t["F"][-1].tolist(), "estimated_wrench": load[7:].tolist(),
            "after_first_contact_s": None if first is None else (reflex_at - 1 - first) * DT,
            "channels_over_threshold": {CHANNELS[i]: [float(load[i]), float(thresholds[i])]
                                        for i in over},
            "tripped_by": CHANNELS[int(np.argmax(np.abs(load) / thresholds))],
            "load_over_threshold": float((np.abs(load) / thresholds).max())}
    if want_reflex:
        check(reflex_at is not None, f"reflex {name}: no reflex")
        if reflex_at is not None:
            after = out["reflex"]["after_first_contact_s"]
            check(after is not None and after >= 1.0,
                  f"reflex {name}: tripped {after} s after first contact (impact, not load)")
        return out, t
    if delta is not None:
        peak = out.get("peak_normal_force_N", 0.0)
        check(peak < 20.0, f"peak force {name}: {peak:.4g} N")
    check(reflex_at is None, f"reflex {name}: reflex at step {reflex_at} "
          f"(force {t['F'][-1][2]:.3g} N, use {out['peak_reflex_use']:.3g})")
    if reflex_at is not None:
        return out, t  # no equilibrium to judge
    w = slice(-WINDOW, None)
    z, z_d = t["z"][w].mean(), t["z_d"][w].mean()
    F, est, e = t["F"][w].mean(0), t["est"][w].mean(0), t["e"][w].mean(0)
    pen = float(t["pen"][w].mean())
    out.update(z=z, z_d=z_d, F=F.tolist(), estimate=est.tolist(), e=e.tolist(), penetration_m=pen,
               window={"z_peak_to_peak_m": float(np.ptp(t["z"][w])),
                       "F_z_peak_to_peak_N": float(np.ptp(t["F"][w][:, 2])),
                       "max_speed_m_s": float(np.abs(np.diff(t["z"][w])).max() / DT)},
               commanded_travel_m=depth, achieved_travel_m=float(T0[2, 3] - z),
               press_start_s=press0 * DT, press_s=press * DT,
               overshoot_m=float(t["z"].min() - t["z"][-1]),
               # the first step after which z stays within 0.1 mm of its final value
               settle_step=int(np.nonzero(np.abs(t["z"] - t["z"][-1]) > 1e-4)[0][-1] + 2))
    if delta is None:
        check(abs(z - z_d) <= 1e-5, f"controller {name}: ends {z - z_d:.3g} m from the target")
        check(np.abs(F).max() <= 1e-6, f"controller {name}: force {F} in free space")
    else:
        law = K_z * (z - z_d)
        check(abs(F[2] - law) <= 1e-3 * abs(law) + 1e-3,
              f"controller {name}: F_z {F[2]:.6g} N, K_z (z - z_d) {law:.6g} N")
        check(np.abs(F[:2]).max() <= 1e-3, f"frame {name}: lateral force {F[:2]}")
        check(np.abs(est - F).max() <= 1e-3 * abs(F[2]) + 1e-3,
              f"frame {name}: wrench estimate {est} vs contact {F}")
        check(pen <= 1e-3, f"contact {name}: penetration {pen:.3g} m")
        check(abs(F[2] - K_z * delta) <= K_z * 1e-3 + 1e-3 * K_z * delta,
              f"contact {name}: F_z {F[2]:.6g} N vs K_z delta {K_z * delta:.6g} N")
        out.update(law_N=law, commanded_past_surface_m=delta,
                   achieved_past_surface_m=float(surface + RADIUS - z),
                   predicted_N=K_z * delta, residual_N=float(F[2] - K_z * delta),
                   deflection_m=float(z - z_d), law_residual_N=float(F[2] - law),
                   penetration_share_N=float(K_z * delta - law))
    if any(lateral):
        predicted = np.asarray(lateral) * (z - z_d)
        out["lateral_predicted_m"] = predicted.tolist()
        check(np.abs(e[:2] - predicted).max() <= 1e-5,
              f"frame {name}: lateral displacement {e[:2]}, predicted {predicted}")
    else:
        check(np.abs(e[:2]).max() <= 1e-5, f"frame {name}: lateral displacement {e[:2]}")
    check(np.abs(e[3:]).max() <= 1e-4, f"frame {name}: orientation error {e[3:]}")
    return out, t


def summary(name, o):
    line = f"{name}:"
    if "first_contact" in o:
        c = o["first_contact"]
        line += (f" first contact {c['time_s']:.3f} s at {c['normal_velocity_before_m_s']:.4g} m/s,"
                 f" first-step F_z {c['first_step_normal_force_N']:.4g} N (estimate "
                 f"{c['estimate_N']:.3g}), peak F_z {o['peak_normal_force_N']:.4g} N;")
    if "reflex" in o:
        r = o["reflex"]
        over = ", ".join(f"{k} {v[0]:.4g}/{v[1]:g}"
                         for k, v in r["channels_over_threshold"].items())
        return (f"{line} reflex at {r['time_s']:.3f} s ({r['after_first_contact_s']} s after first "
                f"contact): target {r['target_past_touching_m'] * 1000:.4g} mm past touching, "
                f"deflection {r['deflection_m'] * 1000:.4g} mm, plate F_z "
                f"{r['contact_force_N'][2]:.4g} N; over threshold: {over}")
    w = o["window"]
    line += (f" window z p-p {w['z_peak_to_peak_m']:.3g} m, F_z p-p {w['F_z_peak_to_peak_N']:.3g}"
             f" N, max |dz/dt| {w['max_speed_m_s']:.3g} m/s;")
    if o["delta_m"] is None:
        return f"{line} z - z_d {o['z'] - o['z_d']:.3g} m"
    return (f"{line} commanded {o['commanded_past_surface_m'] * 1000:g} mm past touching, "
            f"deflection {o['deflection_m'] * 1000:.6g} mm; F_z measured {o['F'][2]:.6g} N, "
            f"K_z delta {o['predicted_N']:.4g} N (residual {o['residual_N']:.4g}), K_z (z - z_d) "
            f"{o['law_N']:.6g} N (residual {o['law_residual_N']:.3g})")


def main():
    report_path = Path(sys.argv[1])
    trace_path = sys.argv[sys.argv.index("--trace") + 1] if "--trace" in sys.argv else None
    report = {"kind": "simulation reference", "mujoco": mujoco.__version__,
              "platform": f"{platform.system()} {platform.machine()}", "cases": {}}
    traces = {}
    m = build(None)
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    mujoco.mj_forward(m, d)
    report["home_ee_z"] = float(ee_pose(m, d, m.body("link7").id)[2, 3])
    for name in CASES:
        try:
            out, t = run(name, report["home_ee_z"])
        except Fail as f:
            report["cases"][name] = {"invalid": str(f)}
            continue
        report["cases"][name] = out
        traces.update({f"{name}/{k}": v for k, v in t.items()})
        print(summary(name, out))
    c = report["cases"]
    linear = ("d1", "d2", "d5", "d10")
    if all("F" in c[k] for k in linear + ("k300",)):
        deltas = np.array([c[k]["delta_m"] for k in linear])
        forces = np.array([c[k]["F"][2] for k in linear])
        slope = float(np.polyfit(deltas, forces, 1)[0])
        ratio = c["k300"]["F"][2] / c["d5"]["F"][2]
        report["slope_N_per_m"], report["k300_over_d5"] = slope, ratio
        check(abs(slope - 150.0) <= 0.01 * 150.0, f"contact: slope {slope:.6g} N/m, K_z 150")
        check(abs(ratio - 2.0) <= 0.02, f"contact: k300 / d5 = {ratio:.6g}")
        print(f"slope {slope:.6g} N/m (K_z 150); k300 / d5 {ratio:.6g}")
    else:
        check(False, "contact: slope and k300 / d5 need every contact case's equilibrium")
    report["failures"] = FAILURES
    status = 1 if FAILURES else 0
    print(f"{'FAIL' if status else 'PASS'} ({len(FAILURES)} failed checks)", end="")
    report_path.write_text(json.dumps(report, indent=1, sort_keys=True) + "\n")
    print(f"; report {report_path}")
    if trace_path:
        np.savez(trace_path, **traces)
    return status


if __name__ == "__main__":
    sys.exit(main())
