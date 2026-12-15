"""A simulated arm for an FCI server to serve (issue #58): the part common to every server.

An FCI server (libfranka-sim, franky-sim) speaks libfranka's network protocol. It owns the
protocol, the desired state it echoes, missed-cycle handling, aborts and error recovery. A thin
shim maps the server's backend contract onto an Arm, which owns the rest: physics, the robot's
internal joint impedance controller, external torque control, the collision reflex, the motion
generator checks unless the server runs its own (check_commands), and the state the server
publishes (docs/design/fci_server.md, section 3).

This module imports no server. It uses only Motion's and TorqueControl's own primitives:
- **Joint segments.** A JointImpedance tracks a desired state: one the server hands over (a hold
  is q_d = the held joints, dq_d = 0), or one derived from a motion generator's command: a joint
  position or velocity command as a native Motion derives it, a Cartesian pose or velocity
  command (and elbow) as a native CartesianMotion derives it, by its inverse kinematics.
- **Torque segments.** A TorqueControl with libfranka's filter and rate limiter off: the client
  shaped the torque already.
- **Reflex segments.** After a collision reflex, the arm holds where it stopped, with the reflex
  disarmed, until recover().

Commands take effect at the next step() and stay in force until replaced: a cycle with no new
command repeats the last one, as the FCI does for torques. One step() is one 1 ms period. All
methods take one internal lock, so a server's network and physics threads can share an Arm.

Every step is logged with the command it applied, and every segment with the world state it
started from. replay(log) repeats the session with the primitives alone, from those states, so
a server run can be compared with native mj_franka bitwise (#25).
"""

import threading

import mujoco
import numpy as np

import mj_franka

JOINT, TORQUE, REFLEX = "joint", "torque", "reflex"
POSITION, VELOCITY = "position", "velocity"  # joint motion generators; they run joint segments
CARTESIAN_POSE, CARTESIAN_VELOCITY = "cartesian_pose", "cartesian_velocity"  # so do these
_GENERATORS = (POSITION, VELOCITY, CARTESIAN_POSE, CARTESIAN_VELOCITY)
# q_elbow-flip (rad): the elbow's sign is that of q4 - q_elbow_flip (src/panda_kinematics.hpp).
_ELBOW_FLIP = -0.467002423653011
DT = 1e-3  # the control period, libfranka's kDeltaT
_STATE = mujoco.mjtState.mjSTATE_INTEGRATION
_HAND = ("hand", "left_finger", "right_finger")


def _world(model, data):
    out = np.empty(mujoco.mj_stateSize(model, _STATE))
    mujoco.mj_getState(model, data, out, _STATE)
    return out


def _cols(matrix):
    """A 4 x 4 (or 3 x 3) matrix as the FCI's column-major list."""
    return np.asarray(matrix, dtype=float).T.reshape(-1).copy()


def _matrix(cols, n=4):
    return np.asarray(cols, dtype=float).reshape(n, n).T.copy()


def _elbow(q):
    """The elbow [q3, sign] of joints q, as a native CartesianMotion's."""
    return np.array([q[2], 1.0 if q[3] > _ELBOW_FLIP else -1.0])


def _panda(model, robot, upper, armed):
    """The robot's profile with the reflex thresholds upper (13), armed or not."""
    config = mj_franka.models.config(robot)
    config.reflex_thresholds = [float(x) for x in upper]
    config.reflex = bool(armed)
    return mj_franka.Panda(model, config)


class Arm:
    """One simulated arm, as an FCI server's backend sees it.

    robot is "panda" or "fr3"; model defaults to the packaged one and must have the robot's 1 ms
    timestep. The arm starts at keyframe, holding its joints. With record, every step is kept in
    log for replay(), about 0.5 kB a step: a server that runs for hours should turn it off.

    With check_commands (the default), the Arm runs the robot's motion generator checks (#79):
    a joint or Cartesian generator command beyond the profile's limits, a Cartesian pose the
    inverse kinematics cannot reach, or (finish()) a finish the robot could not stop from, is
    refused, and the arm stops as on a reflex, with the error libfranka names in state()
    "_error". A server that runs the checks itself, such as libfranka-sim with
    --enforce-motion-limits, passes False, so that only one checker runs.
    """

    def __init__(self, robot="fr3", model=None, keyframe="home", record=True,
                 check_commands=True):
        self.robot = robot
        self.check_commands = bool(check_commands)
        self.model = model if model is not None else mj_franka.models.load(robot)
        self.data = mujoco.MjData(self.model)
        mujoco.mj_resetDataKeyframe(self.model, self.data, self.model.key(keyframe).id)
        mujoco.mj_forward(self.model, self.data)
        self._lock = threading.Lock()
        # libfranka's setCollisionBehavior: contact above lower, the reflex above upper. Until a
        # client sets them, both are the profile's reflex thresholds.
        upper = np.array(mj_franka.models.config(robot).reflex_thresholds, dtype=float)
        self._lower, self._upper = upper.copy(), upper.copy()
        self._ne_t_ee = np.eye(4)
        self._kinematics()
        self._hand = self._hand_inertia()
        self._collision = np.zeros(13)
        self._command = (JOINT, self.data.qpos[:7].copy(), np.zeros(7))
        self._segment = None
        self._restart = True
        self._in_reflex = False
        self._record = record
        self._reason = ""
        self._error = None  # the motion generator check that refused a command (#79)
        self.period = 0
        self.log = {"robot": robot, "segments": []}
        self._state = None
        self._load, self._applied = np.zeros(13), np.zeros(7)
        self._published = self._last_desired = None
        self._desired = None
        self._rest_cartesian(self.data.qpos[:7])
        self._publish()

    # ---- commands: in force from the next step ----------------------------------------------

    def hold(self, q=None):
        """Hold joints q (default: where the arm is now) with the internal joint impedance."""
        with self._lock:
            q = self.data.qpos[:7].copy() if q is None else np.array(q, dtype=float)
            self._command = (JOINT, q, np.zeros(7))

    def track(self, q_d, dq_d):
        """Track the robot's desired state (rad, rad/s), as the server computed it."""
        with self._lock:
            self._command = (JOINT, np.array(q_d, dtype=float), np.array(dq_d, dtype=float))

    def position(self, q_c):
        """A joint position motion generator's command (rad), as the client sent it: q_d = q_c,
        and dq_d its difference from the last period's q_d over 1 ms, as in a native Motion."""
        with self._lock:
            self._command = (POSITION, np.array(q_c, dtype=float), None)

    def velocity(self, dq_c):
        """A joint velocity motion generator's command (rad/s), as the client sent it:
        dq_d = dq_c, and q_d the last period's q_d advanced 1 ms (explicit Euler), as in a
        native Motion."""
        with self._lock:
            self._command = (VELOCITY, np.array(dq_c, dtype=float), None)

    def cartesian_pose(self, o_t_ee_c, elbow=None):
        """A Cartesian pose motion generator's command, as the client sent it: O_T_EE_c (16
        column-major values) and optionally the elbow [q3, sign]. The desired state follows from
        the last period's as a native CartesianMotion derives it (src/cartesian_desired.hpp):
        the pose, the twist that reaches it, and q_d by the robot model's inverse kinematics."""
        with self._lock:
            self._command = (CARTESIAN_POSE, np.array(o_t_ee_c, dtype=float),
                             None if elbow is None else np.array(elbow, dtype=float))

    def cartesian_velocity(self, o_dp_ee_c, elbow=None):
        """A Cartesian velocity motion generator's command, as the client sent it: O_dP_EE_c
        (6: m/s, rad/s, in the base frame) and optionally the elbow [q3, sign]. As
        cartesian_pose(), with the pose the twist reaches in one period."""
        with self._lock:
            self._command = (CARTESIAN_VELOCITY, np.array(o_dp_ee_c, dtype=float),
                             None if elbow is None else np.array(elbow, dtype=float))

    def begin(self):
        """Start a fresh control at the next step, from the arm as it is, as a native control's
        start() does: a server calls it when a Move starts. A motion generator's desired state
        then starts at the arm's joints, at rest, and its Cartesian desired state at their
        pose and elbow. Both are published at once (_desired, O_T_EE_c and the rest): a
        client's first command continues from them."""
        with self._lock:
            self._restart = True
            q = self.data.qpos[:7].copy()
            self._rest_cartesian(q)
            self._last_desired = (q, np.zeros(7), np.zeros(7))  # published as the start's
            self._publish()

    def torque(self, tau):
        """Apply seven joint torques without gravity (N m), as the client published them."""
        with self._lock:
            self._command = (TORQUE, np.array(tau, dtype=float), None)

    def set_collision_behavior(self, lower_torque, upper_torque, lower_force, upper_force):
        """libfranka's setCollisionBehavior (nominal thresholds): contact flags above lower,
        the reflex above upper; torques (7, N m) and the wrench at the stiffness frame (6)."""
        lower = np.concatenate([lower_torque, lower_force]).astype(float)
        upper = np.concatenate([upper_torque, upper_force]).astype(float)
        if lower.shape != (13,) or upper.shape != (13,) or not np.all(upper > 0):
            raise ValueError("thresholds: 7 torques and 6 wrench components, upper positive")
        with self._lock:
            self._lower, self._upper = lower, upper
            self._restart = True

    def set_ee(self, ne_t_ee):
        """libfranka's setEE: NE_T_EE, a column-major 4 x 4."""
        with self._lock:
            self._ne_t_ee = _matrix(ne_t_ee)
            self._kinematics()
            self._rest_cartesian(self.data.qpos[:7])
            self._publish()

    def recover(self):
        """Error recovery: clear the collision flags, re-arm the reflex, hold where the arm is."""
        with self._lock:
            self._collision = np.zeros(13)
            self._reason = ""
            self._error = None
            self._command = (JOINT, self.data.qpos[:7].copy(), np.zeros(7))
            self._in_reflex = False
            self._restart = True
            self._publish()  # a paused server publishes this state until the next step

    # ---- the physics --------------------------------------------------------------------------

    def step(self, tag=-1):
        """One 1 ms period under the command in force. tag (an int, such as the message_id the
        command answered) is logged with it. Returns the new state()."""
        with self._lock:
            kind, a, b = self._command
            generator = kind if kind in _GENERATORS else None
            if generator:
                kind = JOINT
            segment = self._segment
            if self._in_reflex:  # commands wait for recover()
                kind, a, b, generator = REFLEX, segment["held"], np.zeros(7), None
            if segment is None or self._restart or segment["kind"] != kind:
                segment = self._start(kind)
            desired = None
            if kind == JOINT:
                # The desired state as a native Motion's step 2 derives it, from the last
                # period's (a new segment's: the arm's joints, at rest).
                q_last, dq_last = self._desired[0], self._desired[1]
                if generator in (CARTESIAN_POSE, CARTESIAN_VELOCITY):
                    # As a native CartesianMotion's steps 3 and 5, without their checks (#79).
                    a_raw, b_raw = a.copy(), None if b is None else b.copy()
                    c = self._cartesian_desired
                    n = mj_franka._core._cartesian_desired(
                        generator == CARTESIAN_POSE, a, b, self._f_t_ne_cols, _cols(self._ne_t_ee),
                        c["O_T_EE_c"], c["O_dP_EE_c"], c["elbow_c"], c["delbow_c"], q_last,
                        dq_last)
                    error = self._cartesian_error(segment, n, c) if self.check_commands else None
                    if error:
                        return self._refuse(error, segment, a_raw, b_raw, tag)
                    self._cartesian_desired = {k: np.array(n[k], dtype=float) for k in (
                        "O_T_EE_c", "O_dP_EE_c", "O_ddP_EE_c", "elbow_c")}
                    self._cartesian_desired["delbow_c"] = float(n["delbow_c"])
                    self._cartesian_desired["ddelbow_c"] = float(n["ddelbow_c"])
                    a, b = np.array(n["q_d"]), np.array(n["dq_d"])
                    desired = (a, b, np.array(n["ddq_d"]))
                    if self._record:
                        # The command as received, and what native CartesianMotion would
                        # report for it: the desired pose and the inverse kinematics' outcome.
                        segment.setdefault("cartesian", []).append({
                            "command": a_raw, "elbow": b_raw,
                            "O_T_EE_c": self._cartesian_desired["O_T_EE_c"].copy(),
                            "ik": (bool(n["ik_converged"]), int(n["ik_iterations"]),
                                   float(n["ik_residual"]))})
                else:
                    raw = a.copy()
                    if generator == POSITION:
                        a, b = a, (a - q_last) / DT
                    elif generator == VELOCITY:
                        a, b = q_last + a * DT, a
                    desired = (a, b, (b - dq_last) / DT)
                    if generator and self.check_commands:
                        error = mj_franka._core._joint_generator_error(
                            segment["panda"], *desired, self._desired[2])
                        if error:
                            return self._refuse(error, segment, raw, None, tag)
                    self._rest_cartesian(a)
                self._desired = desired
                segment.setdefault("generator", generator)
            control = segment["control"]
            if kind == TORQUE:
                r = control.step(self.data, a)
                applied, published = np.array(r.applied), np.array(r.published)
            else:
                r = control.step(self.data, a, b)
                applied = published = np.array(r.tau)
            if kind != JOINT:
                self._rest_cartesian(self.data.qpos[:7])
            if self._record:
                rows = segment["rows"]
                rows["command"].append(np.concatenate([a, np.zeros(7) if b is None else b]))
                rows["tag"].append(int(tag))
                rows["q"].append(np.array(r.q))
                rows["dq"].append(np.array(r.dq))
                rows["applied"].append(applied)
                rows["published"].append(published)
                rows["load"].append(np.array(r.load))
            self.period += 1
            if control.status == mj_franka.MotionStatus.REFLEX:
                load = np.array(r.load)
                self._collision = (np.abs(load) > self._upper).astype(float)
                self._reason = "the collision reflex stopped the robot"
                self._in_reflex = True
                self._start(REFLEX)
            elif control.status != mj_franka.MotionStatus.RUNNING:
                raise RuntimeError(f"the {kind} control ended: {control.reason}")
            self._publish(np.array(r.load), applied, published, desired)
            return self._state

    def finish(self):
        """A motion generator's finish, after its finishing command has been stepped: the
        robot then stops the generator, holding q_d with dq_d = 0 (and, in a Cartesian motion,
        a zero twist and elbow rate) from the next period. With check_commands, that implied
        stop is checked as any command is (the acceleration and jerk it implies); a finish the
        robot could not stop from is refused as a command is. Returns the error, or None.

        This is the model's rule for a finish while moving: libfranka documents the refusal
        ("Motion finished commanded, but the robot is still moving!"), not the threshold.
        libfranka's own generate_joint_position_motion finishes at 1.3e-3 rad/s."""
        with self._lock:
            segment = self._segment
            generator = None if segment is None else segment.get("generator")
            if not self.check_commands or self._in_reflex or not generator:
                return None
            q_d, dq_d, ddq_d = self._desired
            stop_ddq = (np.zeros(7) - dq_d) / DT
            if generator in (CARTESIAN_POSE, CARTESIAN_VELOCITY):
                c = self._cartesian_desired
                n = {"O_dP_EE_c": np.zeros(6), "O_ddP_EE_c": (np.zeros(6) - c["O_dP_EE_c"]) / DT,
                     "delbow_c": 0.0, "ddelbow_c": (0.0 - c["delbow_c"]) / DT,
                     "ik_converged": True, "elbow_c": c["elbow_c"],
                     "q_d": q_d, "dq_d": np.zeros(7), "ddq_d": stop_ddq}
                error = self._cartesian_error(segment, n, c)
            else:
                error = mj_franka._core._joint_generator_error(
                    segment["panda"], q_d, np.zeros(7), stop_ddq, ddq_d)
            if error:
                segment["refused"] = {"period": self.period, "finish": True, "error": error}
                self._enter_refusal(error)
                self._publish()
            return error

    def _cartesian_error(self, segment, n, last):
        """A Cartesian desired state n's checks, after the last period's (last), as a native
        CartesianMotion's steps 4 and 5 make them."""
        a = lambda x: np.asarray(x, dtype=float)  # noqa: E731
        return mj_franka._core._cartesian_generator_error(
            segment["panda"], a(n["O_dP_EE_c"]), a(n["O_ddP_EE_c"]), a(last["O_ddP_EE_c"]),
            float(n["delbow_c"]), float(n["ddelbow_c"]), float(last["ddelbow_c"]),
            bool(n["ik_converged"]), float(n["elbow_c"][1]), a(n["q_d"]), a(n["dq_d"]),
            a(n["ddq_d"]))

    def _enter_refusal(self, error):
        self._error, self._reason = error, error
        self._in_reflex = True
        self._start(REFLEX)

    def _refuse(self, error, segment, command, elbow, tag):
        """Refuse a generator command: it is not applied; the arm stops as on a reflex, holding
        where it is, and this period steps that hold. Called with the lock held."""
        segment["refused"] = {"period": self.period, "command": command, "elbow": elbow,
                              "error": error, "tag": int(tag)}
        self._enter_refusal(error)
        segment = self._segment
        control = segment["control"]
        r = control.step(self.data, segment["held"], np.zeros(7))
        applied = np.array(r.tau)
        self._rest_cartesian(self.data.qpos[:7])
        if self._record:
            rows = segment["rows"]
            rows["command"].append(np.concatenate([segment["held"], np.zeros(7)]))
            rows["tag"].append(int(tag))
            rows["q"].append(np.array(r.q))
            rows["dq"].append(np.array(r.dq))
            rows["applied"].append(applied)
            rows["published"].append(applied)
            rows["load"].append(np.array(r.load))
        self.period += 1
        self._publish(np.array(r.load), applied, applied, None)
        return self._state

    def _start(self, kind):
        """A new segment: a fresh control started on the arm as it is now."""
        armed = kind != REFLEX
        panda = _panda(self.model, self.robot, self._upper, armed)
        if kind == TORQUE:
            control = mj_franka.TorqueControl(
                panda, mj_franka.TorqueConfig(limit_rate=False, cutoff_frequency=1000.0))
        else:
            control = mj_franka.JointImpedance(panda)
        segment = {"kind": kind, "upper": self._upper.copy(), "armed": armed,
                   "start": _world(self.model, self.data), "start_period": self.period,
                   "held": self.data.qpos[:7].copy(), "panda": panda, "control": control,
                   "rows": {"command": [], "tag": [], "q": [], "dq": [], "applied": [],
                            "published": [], "load": []}}
        control.start(self.data)
        self._desired = (self.data.qpos[:7].copy(), np.zeros(7), np.zeros(7))
        self._rest_cartesian(self.data.qpos[:7])
        segment["ne_t_ee"] = self._ne_t_ee.copy()
        segment["O_T_EE_c"] = self._cartesian_desired["O_T_EE_c"].copy()
        self.log["segments"].append(segment)
        self._segment = segment
        self._restart = False
        return segment

    # ---- the state a server publishes ---------------------------------------------------------

    def state(self):
        """The latest state, as a dict a server can publish: never mutated after it is returned.

        FCI fields (RobotState names, units, column-major transforms) and, prefixed with
        underscores, what is not a wire field. Model values throughout; docs/design/fci_server.md
        and #25 say which ones a controller can rely on.
        """
        return self._state

    def _kinematics(self):
        self._cartesian = mj_franka.CartesianMotion(
            _panda(self.model, self.robot, self._upper, True),
            self._cartesian_config())
        self._f_t_ne_cols = _cols(self._cartesian_config().F_T_NE)

    def _rest_cartesian(self, q):
        """The Cartesian desired state at joints q, at rest: a native CartesianMotion's start,
        and (a model) the Cartesian desired state outside Cartesian motions."""
        self._cartesian_desired = {
            "O_T_EE_c": _cols(self._cartesian.forward(np.array(q, dtype=float))),
            "O_dP_EE_c": np.zeros(6), "O_ddP_EE_c": np.zeros(6), "elbow_c": _elbow(q),
            "delbow_c": 0.0, "ddelbow_c": 0.0}

    def _cartesian_config(self):
        config = mj_franka.CartesianConfig(mj_franka.CartesianType.POSE)
        config.NE_T_EE = np.ascontiguousarray(self._ne_t_ee)
        return config

    def _f_t_ee(self):
        f_t_ne = np.asarray(self._cartesian_config().F_T_NE)
        return f_t_ne, f_t_ne @ self._ne_t_ee

    def _hand_inertia(self):
        """The hand's and fingers' mass, centre of mass and inertia in the flange frame, at the
        start state: m_ee, F_x_Cee, I_ee."""
        m, d = self.model, self.data
        ids = [m.body(name).id for name in _HAND]
        mass = sum(m.body_mass[i] for i in ids)
        com = sum(m.body_mass[i] * d.xipos[i] for i in ids) / mass
        inertia = np.zeros((3, 3))
        for i in ids:
            rot = d.ximat[i].reshape(3, 3)
            r = d.xipos[i] - com
            inertia += rot @ np.diag(m.body_inertia[i]) @ rot.T
            inertia += m.body_mass[i] * (r @ r * np.eye(3) - np.outer(r, r))
        o_t_f = np.asarray(self._cartesian.forward(d.qpos[:7].copy())) @ np.linalg.inv(
            self._f_t_ee()[1])
        rot, pos = o_t_f[:3, :3], o_t_f[:3, 3]
        return {"m_ee": float(mass), "F_x_Cee": rot.T @ (com - pos),
                "I_ee": _cols(rot.T @ inertia @ rot)}

    def _publish(self, load=None, applied=None, published=None, desired=None):
        """Publish the arm as it is now. Without load and applied (no step since the last
        publish, such as after set_ee), the last period's are kept."""
        m, d = self.model, self.data
        q, dq = d.qpos[:7].copy(), d.qvel[:7].copy()
        o_t_ee = np.asarray(self._cartesian.forward(q))
        f_t_ne, f_t_ee = self._f_t_ee()
        if load is not None:
            self._load, self._applied = load, applied
            self._published, self._last_desired = published, desired
        load, applied = self._load, self._applied
        # The reflex's load is what the environment exerts on the arm. libfranka 0.21.3's
        # RobotState defines the external estimates with the opposite sign: "forces applied by
        # the robot to the environment are positive". Its wrench is at the reflex site, in the
        # base frame; move it to K (= EE: EE_T_K is the identity), in the base frame and in K.
        site = d.site_xpos[m.site(mj_franka.models.config(self.robot).reflex_site).id]
        force = -load[7:10]
        moment = -load[10:13] + np.cross(site - o_t_ee[:3, 3], force)
        rot = o_t_ee[:3, :3]
        lower = np.abs(load) > self._lower
        c = self._cartesian_desired
        q_d = q if self._last_desired is None else self._last_desired[0]
        self._state = {
            "q": q, "dq": dq,
            "tau_J": applied + d.qfrc_gravcomp[:7],
            "tau_ext_hat_filtered": -load[:7],
            "O_F_ext_hat_K": np.concatenate([force, moment]),
            "K_F_ext_hat_K": np.concatenate([rot.T @ force, rot.T @ moment]),
            "joint_contact": lower[:7].astype(float), "cartesian_contact": lower[7:].astype(float),
            "joint_collision": self._collision[:7].copy(),
            "cartesian_collision": self._collision[7:].copy(),
            "O_T_EE": _cols(o_t_ee), "F_T_NE": _cols(f_t_ne), "NE_T_EE": _cols(self._ne_t_ee),
            "F_T_EE": _cols(f_t_ee), "EE_T_K": _cols(np.eye(4)),
            "m_ee": self._hand["m_ee"], "F_x_Cee": self._hand["F_x_Cee"].copy(),
            "I_ee": self._hand["I_ee"].copy(),
            # The Cartesian desired state (model): in a Cartesian motion as a native
            # CartesianMotion's; at a Move's start the arm's pose and elbow; otherwise the pose
            # and elbow of the desired joints. Rates are zero outside Cartesian motions. The
            # desired and commanded values are the same (O_T_EE_d = O_T_EE_c).
            "O_T_EE_c": c["O_T_EE_c"].copy(), "O_T_EE_d": c["O_T_EE_c"].copy(),
            "O_dP_EE_c": c["O_dP_EE_c"].copy(), "O_dP_EE_d": c["O_dP_EE_c"].copy(),
            "O_ddP_EE_c": c["O_ddP_EE_c"].copy(),
            "elbow": _elbow(q), "elbow_d": _elbow(q_d), "elbow_c": c["elbow_c"].copy(),
            "delbow_c": np.array([c["delbow_c"], 0.0]),
            "ddelbow_c": np.array([c["ddelbow_c"], 0.0]),
            "_time": float(d.time), "_period": self.period,
            "_segment": None if self._segment is None else self._segment["kind"],
            "_reflex": self._in_reflex,
            "_reason": self._reason,
            # The motion generator check that refused a command or a finish (#79), named as
            # libfranka names the error (or the model's reason, for an unreachable pose); None.
            "_error": self._error,
            # The torque the period's control published, without gravity (N m), and in a joint
            # segment the desired state it tracked (q_d, dq_d, ddq_d); None before any step.
            "_published": self._published, "_desired": self._last_desired,
        }


def _arrays(rows):
    return {k: np.array(v) for k, v in rows.items()}


def replay(log, model):
    """Repeat a logged session natively, segment by segment, with the primitives alone.

    Each segment starts from its logged world state, with a fresh JointImpedance or
    TorqueControl on the same profile, and steps its logged commands. Returns
    (equal, first_difference): equal is True when every step's q, dq, applied torque and load
    equal the log's bitwise; otherwise first_difference names the segment, step and field.
    """
    for s, segment in enumerate(log["segments"]):
        rows = _arrays(segment["rows"])
        data = mujoco.MjData(model)
        mujoco.mj_setState(model, data, segment["start"], _STATE)
        panda = _panda(model, log["robot"], segment["upper"], segment["armed"])
        if segment["kind"] == TORQUE:
            control = mj_franka.TorqueControl(
                panda, mj_franka.TorqueConfig(limit_rate=False, cutoff_frequency=1000.0))
        else:
            control = mj_franka.JointImpedance(panda)
        control.start(data)
        for k, command in enumerate(rows["command"]):
            if segment["kind"] == TORQUE:
                r = control.step(data, command[:7])
                applied = np.array(r.applied)
            else:
                r = control.step(data, command[:7], command[7:])
                applied = np.array(r.tau)
            for field, value in (("q", r.q), ("dq", r.dq), ("applied", applied),
                                 ("load", r.load)):
                if not np.array_equal(np.asarray(value), rows[field][k]):
                    return False, (s, k, field)
    return True, None
