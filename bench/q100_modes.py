"""#100's ten new command modes on #105's paths, through the Python package: bench/q100_modes.hpp
in Python, for bench/py_rollout_bench.py and bench/pygap/gap_bench.py. It gives the same commands
as the C++, bit for bit, and so the same output digests.

    Mode(mj_franka, panda, mode, targets, ci_parent, workers, dtype=np.float64)

targets are the n x T x 4 x 4 impedance targets (row-major), ci_parent ImpedancePool's home
parent. With dtype float32 the commands are kept in float32, which the binding converts on the
calling thread (Q2's planted control). rollout(trace) runs one batch; the result is the binding's
RolloutBatch.
"""

import numpy as np

MODES = ("torque", "joint_impedance", "joint_position", "joint_velocity", "joint_cartesian",
         "pose", "twist", "pose_cartesian", "joint_law", "pose_law")


class Mode:
    def __init__(self, mj, panda, mode, targets, ci_parent, workers, dtype=np.float64):
        import mujoco

        if mode not in MODES:
            raise ValueError(f"unknown mode {mode}")
        self.mj, self.panda, self.mode, self.workers = mj, panda, mode, workers
        model = panda.model
        n, T = targets.shape[:2]
        d = mujoco.MjData(model)
        mujoco.mj_resetDataKeyframe(model, d, model.key("home").id)
        mujoco.mj_forward(model, d)
        q0 = d.qpos[:7].copy()
        ext = None
        if mode == "torque":
            ci = mj.CartesianImpedance(panda)
            e = mujoco.MjData(model)
            cmds = np.zeros((n, T, 7))
            for i in range(n):
                ci.restore(e, ci_parent)
                tau = np.zeros(7)
                for k in range(T):
                    if ci.status == mj.MotionStatus.RUNNING:
                        tau = np.array(ci.step(e, targets[i, k]).torque.requested)
                    cmds[i, k] = tau
        else:
            out = mj.ImpedancePool(panda, mj.ImpedanceConfig(), workers, False).rollout(
                ci_parent, targets, trace=True)
            q = np.repeat(np.repeat(q0[None, None], n, 0), T, 1)
            for i in range(n):
                p = int(out.periods[i])
                q[i, :p] = out.trace[i, :p, 1:8]
                if 0 < p < T:
                    q[i, p:] = out.trace[i, p - 1, 1:8]
            prev = np.concatenate([np.repeat(q0[None, None], n, 0), q[:, :-1]], axis=1)
            dq = (q - prev) / 0.001
            if mode in ("joint_position", "joint_cartesian", "joint_law"):
                cmds = q
                if mode == "joint_law":
                    ext = np.zeros((n, T, 7))
            elif mode == "joint_velocity":
                cmds = dq
            elif mode == "joint_impedance":
                cmds, ext = q, dq
            else:
                ee = mj.CartesianImpedance(panda)
                X = np.empty((n, T, 4, 4))
                for i in range(n):
                    for k in range(T):
                        X[i, k] = ee.forward(q[i, k])
                if mode == "twist":
                    X0 = np.asarray(ee.forward(q0))
                    Xp = np.concatenate([np.repeat(X0[None, None], n, 0), X[:, :-1]], axis=1)
                    cmds = np.zeros((n, T, 6))
                    cmds[:, :, :3] = (X[:, :, :3, 3] - Xp[:, :, :3, 3]) / 0.001

                    def M(a, b):  # (R Rp^T)[a, b], summed in the C++'s order
                        return (X[:, :, a, 0] * Xp[:, :, b, 0] + X[:, :, a, 1] * Xp[:, :, b, 1]
                                + X[:, :, a, 2] * Xp[:, :, b, 2])
                    cmds[:, :, 3] = 0.5 * (M(2, 1) - M(1, 2)) / 0.001
                    cmds[:, :, 4] = 0.5 * (M(0, 2) - M(2, 0)) / 0.001
                    cmds[:, :, 5] = 0.5 * (M(1, 0) - M(0, 1)) / 0.001
                else:
                    cmds = X
                    if mode == "pose_law":
                        ext = np.ascontiguousarray(np.swapaxes(X, 2, 3)).reshape(n, T, 16)
        self.cmds = np.ascontiguousarray(cmds, dtype=dtype)
        self.ext = None if ext is None else np.ascontiguousarray(ext, dtype=dtype)
        self.control = self._control()
        mujoco.mj_resetDataKeyframe(model, d, model.key("home").id)
        mujoco.mj_forward(model, d)
        self.control.start(d)
        self.parent = self.control.capture(d)
        self.pool = None

    def _motion_config(self):
        c = self.mj.MotionConfig()
        if self.mode == "joint_velocity":
            c.type = self.mj.MotionType.JOINT_VELOCITY
        if self.mode == "joint_cartesian":
            c.controller = self.mj.InternalController.CARTESIAN_IMPEDANCE
        c.external_torque = self.mode == "joint_law"
        return c

    def _cartesian_config(self):
        mj = self.mj
        c = mj.CartesianConfig(mj.CartesianType.VELOCITY if self.mode == "twist"
                               else mj.CartesianType.POSE)
        if self.mode == "pose_cartesian":
            c.controller = mj.InternalController.CARTESIAN_IMPEDANCE
        c.external_torque = self.mode == "pose_law"
        return c

    def _law(self):
        hw = __import__("mj_franka.hardware").hardware
        return (hw.JointImpedanceLaw() if self.mode == "joint_law"
                else hw.CartesianImpedanceLaw() if self.mode == "pose_law" else None)

    def _control(self):
        mj, p, m = self.mj, self.panda, self.mode
        if m == "torque":
            return mj.TorqueControl(p)
        if m == "joint_impedance":
            return mj.JointImpedance(p)
        law = self._law()
        if m.startswith("joint_"):
            c = self._motion_config()
            return mj.Motion(p, c, law) if law else mj.Motion(p, c)
        c = self._cartesian_config()
        return mj.CartesianMotion(p, c, law) if law else mj.CartesianMotion(p, c)

    def make_kernel(self):
        mj, p, m, w = self.mj, self.panda, self.mode, self.workers
        if m == "torque":
            self.pool = mj.TorquePool(p, mj.TorqueConfig(), w)
        elif m == "joint_impedance":
            self.pool = mj.JointImpedancePool(p, w)
        elif m.startswith("joint_"):
            self.pool = mj.MotionPool(p, self._motion_config(), w, laws=self._law())
        else:
            self.pool = mj.CartesianMotionPool(p, self._cartesian_config(), w, laws=self._law())

    def rollout(self, trace=False):
        if self.mode == "joint_impedance":
            return self.pool.rollout(self.parent, q_d=self.cmds, dq_d=self.ext, trace=trace)
        if self.mode == "torque":
            return self.pool.rollout(self.parent, self.cmds, trace=trace)
        return self.pool.rollout(self.parent, self.cmds, trace=trace, law_targets=self.ext)
