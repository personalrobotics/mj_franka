"""Two ways to press with Cartesian impedance on the Panda (issue #96): libfranka's Cartesian
impedance example as an external torque law (mj_franka.CartesianImpedance, docs/impedance.md),
and a pose motion generator under the robot's internal Cartesian impedance controller
(CartesianMotion with InternalController.CARTESIAN_IMPEDANCE, docs/motion.md).

    python examples/cartesian_impedance_modes.py

The fixture is #29's press: a frictionless 1 cm sphere at the end effector (the Franka Hand's
frame) above a plate 3 cm below it at home. The desired end effector goes down by sin^2 over 1 s
to 5 mm above touching, settles 1 s, presses at 2 mm/s to 10 mm past touching and holds 3 s. Both
modes use K = 1000 N/m along each axis and 300 N m/rad, with D = 2 sqrt(K):
  external  the law with libfranka's defaults (100 Hz torque filter, torque rate limiter); its
            target is the desired pose
  internal  the desired pose as the generator's commands (libfranka's defaults: 100 Hz command
            filter, rate limiter); setCartesianImpedance's K_x = (1000, 1000, 1000, 300, 300, 300)
For each it prints, over the hold's last 500 periods, the plate's force F_z and the residual
F_z - K (z - z_c), z the end effector's height and z_c the desired one, and then the difference
between the two modes' forces. The two differ in the rotational term (the external law's
orientation error is the quaternion's vector part, sin(theta / 2): half the stiffness per radian)
and in the null space (the internal controller holds the generator's joints there).
Exits 1 if either residual exceeds 1e-3 |F_z| + 1e-3 N.
"""

import sys

import mujoco
import numpy as np

import mj_franka

DT = 1e-3
GAP, RADIUS = 0.03, 0.01  # m: the plate below the sphere at home; the sphere's radius
STANDOFF, SPEED, DELTA = 0.005, 0.002, 0.010  # m above touching; m/s pressing; m past touching
APPROACH, SETTLE, HOLD, WINDOW = 1000, 1000, 3000, 500  # periods
K_T, K_R = 1000.0, 300.0
CONTACT = dict(condim=1, contype=8, conaffinity=8, solref=[0.004, 1.0],
               solimp=[0.99, 0.999, 0.0005, 0.5, 2.0])


def rotation(axis, angle):
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k


# link7 to the end effector: the flange (0.107 m along z), then the Franka Hand's F_T_NE.
LINK7_T_EE = np.eye(4)
LINK7_T_EE[2, 3] = 0.107
F_T_NE = np.eye(4)
F_T_NE[:3, :3], F_T_NE[2, 3] = rotation([0, 0, 1], -np.pi / 4), 0.1034
LINK7_T_EE = LINK7_T_EE @ F_T_NE


class Fixture:
    def __init__(self):
        spec = mujoco.MjSpec.from_file(str(mj_franka.models.path("panda")))
        spec.body("link7").add_geom(name="probe", type=mujoco.mjtGeom.mjGEOM_SPHERE,
                                    size=[RADIUS, 0, 0], pos=LINK7_T_EE[:3, 3], **CONTACT)
        bare = mj_franka.models.load("panda")
        d0 = mujoco.MjData(bare)
        mujoco.mj_resetDataKeyframe(bare, d0, bare.key("home").id)
        mujoco.mj_forward(bare, d0)
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = d0.xmat[bare.body("link7").id].reshape(3, 3), d0.xpos[
            bare.body("link7").id]
        self.T0 = T @ LINK7_T_EE  # the end effector at home
        top = self.T0[2, 3] - RADIUS - GAP
        spec.worldbody.add_geom(name="plate", type=mujoco.mjtGeom.mjGEOM_BOX,
                                size=[0.2, 0.2, 0.01],
                                pos=[self.T0[0, 3], self.T0[1, 3], top - 0.01], **CONTACT)
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        mujoco.mj_resetDataKeyframe(self.model, self.data, self.model.key("home").id)
        mujoco.mj_forward(self.model, self.data)
        self.panda = mj_franka.Panda(self.model, mj_franka.models.config("panda"))
        self.scratch = mujoco.MjData(self.model)
        self.ids = self.model.geom("probe").id, self.model.geom("plate").id

    def force(self):
        """The plate's force on the sphere along z (N), on a copy of the data made current."""
        m, d = self.model, self.scratch
        mujoco.mj_copyData(d, m, self.data)
        mujoco.mj_forward(m, d)
        F, f6 = 0.0, np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            if {c.geom1, c.geom2} == set(self.ids):
                mujoco.mj_contactForce(m, d, i, f6)
                f = c.frame.reshape(3, 3).T @ f6[:3]
                F += (f if c.geom2 == self.ids[0] else -f)[2]
        return F

    def height(self):
        T = np.eye(4)
        b = self.model.body("link7").id
        T[:3, :3], T[:3, 3] = self.data.xmat[b].reshape(3, 3), self.data.xpos[b]
        return (T @ LINK7_T_EE)[2, 3]


def targets(T0):
    k = np.arange(1, APPROACH + 1)
    approach = (GAP - STANDOFF) * np.sin(np.pi / 2 * k / APPROACH) ** 2
    n = int(round((STANDOFF + DELTA) / SPEED / DT))
    press = GAP - STANDOFF + SPEED * DT * np.arange(1, n + 1)
    press[-1] = GAP + DELTA
    depths = np.concatenate([approach, np.full(SETTLE, GAP - STANDOFF), press,
                             np.full(HOLD, GAP + DELTA)])
    out = np.repeat(T0[None], len(depths), axis=0)
    out[:, 2, 3] -= depths
    return np.ascontiguousarray(out)


def external():
    fx = Fixture()
    c = mj_franka.ImpedanceConfig()
    c.stiffness = np.diag([K_T] * 3 + [K_R] * 3)
    c.damping = np.diag(2 * np.sqrt([K_T] * 3 + [K_R] * 3))
    law = mj_franka.CartesianImpedance(fx.panda, c)
    law.start(fx.data)
    rows = []
    for target in targets(fx.T0):
        law.step(fx.data, target)
        rows.append((fx.force(), fx.height(), target[2, 3]))
    return np.array(rows)


def internal():
    fx = Fixture()
    c = mj_franka.CartesianConfig(mj_franka.CartesianType.POSE)
    c.controller = mj_franka.InternalController.CARTESIAN_IMPEDANCE
    c.cartesian_stiffness = [K_T] * 3 + [K_R] * 3
    motion = mj_franka.CartesianMotion(fx.panda, c)
    motion.start(fx.data)
    rows = []
    for target in targets(fx.T0):
        t = motion.run(fx.data, target[None], None, False)
        rows.append((fx.force(), fx.height(), t["O_T_EE_c"][0][2, 3]))
    return np.array(rows)


def main():
    failed = False
    forces = {}
    for name, run in (("external", external), ("internal", internal)):
        w = run()[-WINDOW:].mean(0)
        F, residual = w[0], w[0] - K_T * (w[1] - w[2])
        ok = abs(residual) <= 1e-3 * abs(F) + 1e-3
        failed |= not ok
        forces[name] = F
        print(f"{name:9s} F_z {F:.6f} N, F_z - K (z - z_c) {residual:+.3e} N "
              f"({'within' if ok else 'OUTSIDE'} 1e-3 |F_z| + 1e-3)")
    print(f"internal - external F_z: {forces['internal'] - forces['external']:+.3e} N")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
