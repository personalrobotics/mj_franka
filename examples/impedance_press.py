"""External torque control (docs/torque.md, issue #29): libfranka 0.9.2's Cartesian impedance
example pressing a tool into a plate, written against mj_franka.TorqueControl.

    python examples/impedance_press.py               # prints one line per case
    python examples/impedance_press.py --out FILE    # also writes every case's trace (.npz)

The controller is libfranka's examples/cartesian_impedance_control.cpp in Python, without its
nullspace term: tau = J^T (-K e - D J dq) + coriolis, with K = diag(600, 600, K_z) N/m and
10 N m/rad, D = 2 sqrt(K). Each period it reads the arm from the MjData, computes seven torques,
and calls TorqueControl.step: libfranka's torque path (low-pass filter, rate limiter) and one
physics step. The model compensates gravity, as the robot does; Coriolis is the controller's.

The scene is #29's (docs/impedance.md): a frictionless 1 cm sphere at the end effector, which is
the Franka Hand's frame turned 30 degrees about (1, 1, 1) and offset (2, -3, 5) cm, above a plate
3 cm below it at home. The target moves straight down: to 5 mm above touching (sin^2, 1 s), held
3 s, then down at 2 mm/s to its final depth past touching, held 9 s. The cases:
  press         5 cm past touching, K_z = 150 N/m, libfranka's filter and limiter off; the plate
                then pushes back K_z times the end effector's offset from its target
  defaults      the same with libfranka's defaults (100 Hz filter, torque rate limiter)
  reflex        15 cm past touching: the plate force passes 20 N and the collision reflex stops
                the robot
  checkpoint    press, captured 4 s into its hold, in contact; from there "deeper" presses 2 cm
                further and "lift" raises the target 6 cm, 3 s each; then "deeper" again from the
                restored checkpoint, which must reproduce its first run bitwise: every
                period's torques, arm and plate force, and the whole state at the end
Exits 1 if a case does not end as expected.
"""

import argparse
import sys

import mujoco
import numpy as np

import mj_franka

DT = 1e-3  # s: libfranka's control period and the model's timestep
GAP, RADIUS = 0.03, 0.01  # m: the plate below the sphere at home; the sphere's radius
STANDOFF, SPEED = 0.005, 0.002  # m above touching after the approach; m/s while pressing
APPROACH, SETTLE, HOLD = 1000, 3000, 9000  # periods
K_LATERAL, K_ROT = 600.0, 10.0


def rotation(axis, angle):
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k


# link7 to the end effector: the flange (0.107 m along z), the Franka Hand's F_T_NE (-pi/4 about z,
# 0.1034 m along z), then the tool NE_T_EE.
F_T_NE, TOOL, LINK7_T_EE = np.eye(4), np.eye(4), np.eye(4)
F_T_NE[:3, :3], F_T_NE[2, 3] = rotation([0, 0, 1], -np.pi / 4), 0.1034
TOOL[:3, :3], TOOL[:3, 3] = rotation([1, 1, 1], np.pi / 6), [0.02, -0.03, 0.05]
LINK7_T_EE[2, 3] = 0.107
LINK7_T_EE = LINK7_T_EE @ F_T_NE @ TOOL


def scene(plate_z):
    """The packaged Panda with the sphere on link7 and a plate whose top face is at plate_z."""
    spec = mujoco.MjSpec.from_file(str(mj_franka.models.path("panda")))
    contact = dict(condim=1, contype=8, conaffinity=8, solref=[0.004, 1.0],
                   solimp=[0.99, 0.999, 0.0005, 0.5, 2.0])
    spec.body("link7").add_geom(name="probe", type=mujoco.mjtGeom.mjGEOM_SPHERE,
                                size=[RADIUS, 0, 0], pos=LINK7_T_EE[:3, 3], **contact)
    spec.worldbody.add_geom(name="plate", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.2, 0.2, 0.01],
                            pos=[0.4, 0.0, plate_z - 0.01], **contact)
    return spec.compile()


def home_ee():
    """The end effector's pose at home."""
    m = mujoco.MjModel.from_xml_path(str(mj_franka.models.path("panda")))
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
    mujoco.mj_forward(m, d)
    return ee_pose(d, m.body("link7").id)


def ee_pose(d, link7):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = d.xmat[link7].reshape(3, 3), d.xpos[link7]
    return T @ LINK7_T_EE


def quat(R):
    q = np.empty(4)
    mujoco.mju_mat2Quat(q, R.reshape(-1))
    return q  # w, x, y, z


def qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


class Press:
    """The impedance controller on one MjData, stepping a TorqueControl."""

    def __init__(self, m, K_z, config):
        self.m, self.d = m, mujoco.MjData(m)
        mujoco.mj_resetDataKeyframe(m, self.d, m.key("home").id)
        self.panda = mj_franka.Panda(m, mj_franka.models.config("panda"))
        self.torque = mj_franka.TorqueControl(self.panda, config)
        self.torque.start(self.d)  # makes d current
        self.link7 = m.body("link7").id
        self.probe, self.plate = m.geom("probe").id, m.geom("plate").id
        self.dofs = [m.jnt_dofadr[m.joint(f"joint{j + 1}").id] for j in range(7)]
        self.K = np.diag([K_LATERAL, K_LATERAL, K_z, K_ROT, K_ROT, K_ROT])
        self.D = np.diag(2.0 * np.sqrt(np.diag(self.K)))
        T0 = ee_pose(self.d, self.link7)
        self.p0, self.q_d = T0[:3, 3].copy(), quat(T0[:3, :3])
        self.jacp, self.jacr = np.zeros((3, m.nv)), np.zeros((3, m.nv))

    def law(self, p_d):
        """libfranka's cartesian_impedance_control callback, without Coriolis, at d's state."""
        d = self.d
        T = ee_pose(d, self.link7)
        mujoco.mj_jac(self.m, d, self.jacp, self.jacr, T[:3, 3], self.link7)
        J = np.vstack([self.jacp[:, self.dofs], self.jacr[:, self.dofs]])
        e = np.empty(6)
        e[:3] = T[:3, 3] - p_d
        q = quat(T[:3, :3])
        if np.dot(self.q_d, q) < 0.0:
            q = -q
        e[3:] = -T[:3, :3] @ qmul(q * np.array([1, -1, -1, -1]), self.q_d)[1:]
        return J.T @ (-self.K @ e - self.D @ (J @ d.qvel[self.dofs])), T[2, 3]

    def plate_force(self):
        """The plate's force on the sphere (world, N)."""
        F, f6 = np.zeros(3), np.zeros(6)
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            if {c.geom1, c.geom2} == {self.probe, self.plate}:
                mujoco.mj_contactForce(self.m, self.d, i, f6)
                f = c.frame.reshape(3, 3).T @ f6[:3]
                F += f if c.geom2 == self.probe else -f
        return F

    def run(self, depths):
        """One period per target depth below home (m), until the control ends. Per period: the
        task torque, the end effector's height as the torque was computed, its target, the plate
        force after the step, and TorqueControl's row."""
        rows = {k: [] for k in ("tau_task", "z", "z_d", "F", "requested", "published", "applied",
                                "q", "dq", "load")}
        for depth in depths:
            p_d = self.p0 - np.array([0.0, 0.0, depth])
            tau, z = self.law(p_d)
            r = self.torque.step(self.d, tau + self.torque.coriolis(self.d))
            for key, v in (("tau_task", tau), ("z", z), ("z_d", p_d[2]),
                           ("F", self.plate_force()), ("requested", r.requested),
                           ("published", r.published), ("applied", r.applied), ("q", r.q),
                           ("dq", r.dq), ("load", r.load)):
                rows[key].append(v)
            if self.torque.status != mj_franka.MotionStatus.RUNNING:
                break
        return {k: np.array(v) for k, v in rows.items()}


def profile(past_touching):
    """The target's depth below home per period: approach, settle, press, hold."""
    depth = GAP + past_touching
    k = np.arange(1, APPROACH + SETTLE + 1)
    first = np.where(k <= APPROACH, (GAP - STANDOFF) * np.sin(np.pi / 2 * k / APPROACH) ** 2,
                     GAP - STANDOFF)
    press = int(round((depth - (GAP - STANDOFF)) / SPEED / DT))
    pressing = np.minimum(GAP - STANDOFF + SPEED * np.arange(1, press + 1) * DT, depth)
    return np.concatenate([first, pressing, np.full(HOLD, depth)])


def window(t, n=500):
    """Means over the final n periods: plate force (N), offset z - z_d (m)."""
    return t["F"][-n:].mean(0), float((t["z"][-n:] - t["z_d"][-n:]).mean())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", help="write every case's trace to this .npz")
    args = ap.parse_args()
    surface = home_ee()[2, 3] - RADIUS - GAP
    m = scene(surface)
    traces, ok = {}, True
    raw = mj_franka.TorqueConfig(limit_rate=False, cutoff_frequency=1000.0)

    for name, config in (("press", raw), ("defaults", mj_franka.TorqueConfig())):
        p = Press(m, 150.0, config)
        t = traces[name] = p.run(profile(0.05))
        F, offset = window(t)
        ok &= p.torque.status == mj_franka.MotionStatus.RUNNING
        print(f"{name}: {len(t['z'])} periods, {p.torque.status.name.lower()}; over the last "
              f"0.5 s plate F_z {F[2]:.4g} N, z - z_d {offset * 1000:.4g} mm, "
              f"K_z (z - z_d) {150.0 * offset:.4g} N")

    p = Press(m, 150.0, raw)
    t = traces["reflex"] = p.run(profile(0.15))
    channels = [f"tau_ext{j + 1}" for j in range(7)] + ["F_x", "F_y", "F_z", "M_x", "M_y", "M_z"]
    by = channels[int(np.argmax(np.abs(t["load"][-1])))]
    ok &= p.torque.status == mj_franka.MotionStatus.REFLEX
    print(f"reflex: {p.torque.status.name.lower()} at {len(t['z']) * DT:.3f} s, plate F_z "
          f"{t['F'][-1][2]:.4g} N, tripped by {by}")

    # Branching in contact: capture 4 s into press's hold, continue two ways, restore, replay.
    target = profile(0.05)
    p = Press(m, 150.0, raw)
    p.run(target[:len(target) - HOLD + 4000])
    checkpoint = p.torque.capture(p.d)
    F0 = p.plate_force()[2]
    depth = target[-1]
    s = np.sin(np.pi / 2 * np.minimum(np.arange(1, 3001), 1000) / 1000) ** 2
    ends, after = {}, {}
    for name, change in (("deeper", 0.02), ("lift", -0.06)):
        p.torque.restore(p.d, checkpoint)
        t = traces[name] = p.run(depth + change * s)
        ends[name], after[name] = t["F"][-1][2], p.torque.capture(p.d)
    p.torque.restore(p.d, checkpoint)
    again = p.run(depth + 0.02 * s)
    end = p.torque.capture(p.d)  # the whole state after the replay, as after the first run
    same = all(np.array_equal(again[k], traces["deeper"][k]) for k in again) and all(
        np.array_equal(getattr(end, k), getattr(after["deeper"], k))
        for k in ("world", "controller", "extra"))
    ok &= same and ends["deeper"] > F0 > ends["lift"] == 0.0
    print(f"checkpoint: at {checkpoint.world[0]:.3f} s, plate F_z {F0:.4g} N; deeper ends at "
          f"{ends['deeper']:.4g} N, lift at {ends['lift']:.4g} N; deeper replayed from the "
          f"checkpoint: {'bitwise equal' if same else 'DIFFERENT'}")

    if args.out:
        np.savez_compressed(args.out, **{f"{c}/{k}": v for c, t in traces.items()
                                         for k, v in t.items()})
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
