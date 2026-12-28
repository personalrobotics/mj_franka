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
  shaped the torque already. With check_commands, the robot's torque rate check
  (controller_torque_discontinuity, TorqueControl.rate_error, #134) refuses a torque that changes
  faster than max_torque_rate from the last one, before it is applied, as a refused generator
  command is refused. The last one is the tau_J_d of the state the command answers, which a
  server passes (torque(), combined()), as libfranka's limiter starts from it; by default the
  torque the segment applied last, or zero at its start.
- **Combined segments** (#97). A motion generator and an external torque in one Move
  (libfranka's control(torque_callback, motion_callback)): each period the generator's command
  gives the desired state, as in a joint segment, and the torque is applied as in a torque
  segment, with no internal controller: a native Motion or CartesianMotion with an external
  torque, its filters off. With check_commands, the torque's rate is checked as the native
  motion checks it (controller_torque_discontinuity), with the plant's check.
- **Cartesian impedance segments** (#96). A motion generator under the robot's internal Cartesian
  impedance controller (begin(cartesian_impedance=True)): each period the generator's command
  gives the desired state, as in a joint segment, and the controller's torque (a declared model,
  docs/motion.md) is applied as in a torque segment: a native Motion or CartesianMotion under
  that controller, its filters off. The stiffness is setCartesianImpedance's
  (set_cartesian_impedance), in setK's frame (set_k).
- **Reflex segments.** After a collision reflex, the arm holds where it stopped, with the reflex
  disarmed, until recover().

Commands take effect at the next step() and stay in force until replaced: a cycle with no new
command repeats the last one, as the FCI does for torques. One step() is one 1 ms period. All
methods take one internal lock, so a server's network and physics threads can share an Arm.

Every step is logged with the command it applied, and every segment with the world state it
started from. replay(log) repeats the session with the primitives alone, from those states, so
a server run can be compared with native mj_franka bitwise (#25).

A payload (set_load, libfranka's setLoad) is part of the simulated plant: its mass and inertia
are added to link7's, which gravity compensation covers, as the robot covers a configured load
(#94). Each segment records the load it ran under, and replay() rebuilds it.

The internal joint impedance controller's stiffness follows libfranka's setJointImpedance
(set_joint_impedance, #80), as a model: the packaged servo is the robot under libfranka's
default K_theta (DEFAULT_K_THETA), and a client's K_theta scales each joint's stiffness by
K_theta / DEFAULT_K_THETA, with the damping keeping its ratio (scaled by the square root). The
robot's own damping rule is not documented. Each segment records the gains it ran under.
"""

import copy
import threading

import mujoco
import numpy as np

import mj_franka

JOINT, TORQUE, REFLEX = "joint", "torque", "reflex"
COMBINED = "combined"  # a motion generator with an external torque (#97)
# A motion generator under the internal Cartesian impedance controller (#96).
CARTESIAN_IMPEDANCE = "cartesian_impedance"
_TORQUE_APPLIED = (TORQUE, COMBINED, CARTESIAN_IMPEDANCE)  # segments a TorqueControl applies
POSITION, VELOCITY = "position", "velocity"  # joint motion generators; they run joint segments
CARTESIAN_POSE, CARTESIAN_VELOCITY = "cartesian_pose", "cartesian_velocity"  # so do these
_GENERATORS = (POSITION, VELOCITY, CARTESIAN_POSE, CARTESIAN_VELOCITY)
# q_elbow-flip (rad): the elbow's sign is that of q4 - q_elbow_flip (src/panda_kinematics.hpp).
_ELBOW_FLIP = -0.467002423653011
DT = 1e-3  # the control period, libfranka's kDeltaT
_STATE = mujoco.mjtState.mjSTATE_INTEGRATION
# libfranka's flange frame F in link7's frame: 0.107 m along link7's z axis, link7's axes
# (franka_description's joint8; the packaged hand-less models' site "flange").
_FLANGE = np.array([0.0, 0.0, 0.107])
# Refusal tolerances for a load's inertia, relative to its largest entry or moment.
_SYMMETRY, _PHYSICAL = 1e-9, 1e-12
# libfranka's setDefaultBehavior joint impedance (N m/rad, examples/examples_common.cpp, 0.21.3
# and 0.9.2): the packaged servo models the robot under it (#80).
DEFAULT_K_THETA = (3000.0, 3000.0, 3000.0, 2500.0, 2500.0, 2000.0, 2000.0)
# libfranka's setDefaultBehavior Cartesian stiffness K_x (N/m, N m/rad; the same file): the
# internal Cartesian impedance controller's until a client sets another (#96).
DEFAULT_K_X = (3000.0, 3000.0, 3000.0, 300.0, 300.0, 300.0)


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


def _config(robot, hand, reflex_site):
    config = mj_franka.models.config(robot, hand)
    if reflex_site is not None:
        config.reflex_site = reflex_site
    return config


def _panda(model, robot, upper, armed, hand=True, reflex_site=None, reflex_offset=None):
    """The robot's profile with the reflex thresholds upper (13), armed or not, and the
    reflex's wrench about reflex_offset (3, in the reflex site's frame; None: the site, #131)."""
    config = _config(robot, hand, reflex_site)
    config.reflex_thresholds = [float(x) for x in upper]
    config.reflex = bool(armed)
    if reflex_offset is not None:
        config.reflex_offset = [float(x) for x in reflex_offset]
    return mj_franka.Panda(model, config)


def _payload(m_load, F_x_Cload, I_load):
    """setLoad's arguments, checked: the mass (kg), the flange-to-centre-of-mass translation
    (3, m, in the flange frame) and the inertia about the centre of mass (9, column-major,
    kg m^2, in the flange frame's axes). Raises ValueError naming the field."""
    try:
        m = np.asarray(m_load, dtype=float)
        c = np.asarray(F_x_Cload, dtype=float)
        i = np.asarray(I_load, dtype=float)
    except (TypeError, ValueError) as e:
        raise ValueError(f"setLoad: not numbers ({e})") from None
    for name, value, shape in (("m_load", m, ()), ("F_x_Cload", c, (3,)), ("I_load", i, (9,))):
        if value.shape != shape:
            raise ValueError(f"setLoad: {name} must have shape {shape}, not {value.shape}")
        if not np.all(np.isfinite(value)):
            raise ValueError(f"setLoad: {name} must be finite")
    if m < 0:
        raise ValueError(f"setLoad: m_load must not be negative ({float(m)} kg)")
    tensor = _matrix(i, 3)
    scale = max(float(np.max(np.abs(tensor))), np.finfo(float).tiny)
    if np.max(np.abs(tensor - tensor.T)) > _SYMMETRY * scale:
        raise ValueError("setLoad: I_load must be symmetric")
    tensor = (tensor + tensor.T) / 2
    moments = np.linalg.eigvalsh(tensor)
    if moments[0] < -_PHYSICAL * scale:
        raise ValueError(f"setLoad: I_load must be positive semidefinite (principal moments "
                         f"{moments.tolist()} kg m^2)")
    if moments[2] > moments[0] + moments[1] + _PHYSICAL * scale:
        raise ValueError(f"setLoad: I_load's principal moments {moments.tolist()} kg m^2 break "
                         f"the triangle inequality")
    return {"m_load": float(m), "F_x_Cload": c.copy(), "I_load": i.copy(), "tensor": tensor}


def _loaded(base, payload):
    """A copy of base with payload (as _payload returns it) added to link7's inertial: the
    combined mass, centre of mass and inertia (parallel axis theorem), and MuJoCo's constants
    recomputed. base is not changed. With no payload mass, base itself."""
    if payload is None or payload["m_load"] == 0:
        return base
    model = copy.deepcopy(base)
    b = model.body("link7").id
    if model.body_simple[b]:
        raise ValueError("setLoad: link7 is a simple body in this model; not supported")
    rot = np.empty(9)
    mujoco.mju_quat2Mat(rot, model.body_iquat[b])
    rot = rot.reshape(3, 3)
    m7, c7 = float(model.body_mass[b]), model.body_ipos[b].copy()
    i7 = rot @ np.diag(model.body_inertia[b]) @ rot.T
    ml, cl = payload["m_load"], _FLANGE + payload["F_x_Cload"]
    mass = m7 + ml
    com = (m7 * c7 + ml * cl) / mass

    def shift(m, r):
        return m * (r @ r * np.eye(3) - np.outer(r, r))

    inertia = i7 + shift(m7, c7 - com) + payload["tensor"] + shift(ml, cl - com)
    moments, axes = np.linalg.eigh((inertia + inertia.T) / 2)
    if np.linalg.det(axes) < 0:
        axes[:, 0] = -axes[:, 0]
    quat = np.empty(4)
    mujoco.mju_mat2Quat(quat, axes.flatten())
    model.body_mass[b] = mass
    model.body_ipos[b] = com
    model.body_iquat[b] = quat
    model.body_inertia[b] = moments
    model.body_sameframe[b] = 0  # the inertial frame is not the body's
    mujoco.mj_setConst(model, mujoco.MjData(model))
    return model


def _impedance(K_theta):
    """setJointImpedance's K_theta (7, N m/rad), checked: finite and positive. Returns None for
    libfranka's default (the packaged servo), else the array. Raises ValueError."""
    try:
        k = np.asarray(K_theta, dtype=float)
    except (TypeError, ValueError) as e:
        raise ValueError(f"setJointImpedance: not numbers ({e})") from None
    if k.shape != (7,):
        raise ValueError(f"setJointImpedance: K_theta must have shape (7,), not {k.shape}")
    if not np.all(np.isfinite(k)) or not np.all(k > 0):
        raise ValueError(f"setJointImpedance: K_theta must be finite and positive ({k.tolist()})")
    return None if np.array_equal(k, DEFAULT_K_THETA) else k.copy()


def _stiffness(K_x):
    """setCartesianImpedance's K_x (6: N/m, N m/rad), checked: finite and positive. Raises
    ValueError."""
    try:
        k = np.asarray(K_x, dtype=float)
    except (TypeError, ValueError) as e:
        raise ValueError(f"setCartesianImpedance: not numbers ({e})") from None
    if k.shape != (6,):
        raise ValueError(f"setCartesianImpedance: K_x must have shape (6,), not {k.shape}")
    if not np.all(np.isfinite(k)) or not np.all(k > 0):
        raise ValueError(f"setCartesianImpedance: K_x must be finite and positive ({k.tolist()})")
    return k.copy()


def _gained(model, config, gains):
    """model with the arm's servo scaled to gains (K_theta, or None: model itself): stiffness
    K * gains / DEFAULT_K_THETA and damping D * sqrt(gains / DEFAULT_K_THETA), per joint. A
    copy; model is not changed."""
    if gains is None:
        return model
    model = copy.deepcopy(model)
    ratio = np.asarray(gains, dtype=float) / np.array(DEFAULT_K_THETA)
    for j, name in enumerate(config.actuators):
        a = model.actuator(name).id
        k = model.actuator_gainprm[a, 0] * ratio[j]
        d = model.actuator_biasprm[a, 2] * np.sqrt(ratio[j])  # biasprm holds -D
        model.actuator_gainprm[a, 0] = k
        model.actuator_biasprm[a, 1] = -k
        model.actuator_biasprm[a, 2] = d
    return model


def _plant(base, payload, gains, robot, hand, reflex_site):
    """The simulated plant: base with the payload carried and the servo at gains."""
    return _gained(_loaded(base, payload), _config(robot, hand, reflex_site), gains)


def _public(payload):
    """The load as published: the arguments as given, or none."""
    if payload is None:
        return {"m_load": 0.0, "F_x_Cload": np.zeros(3), "I_load": np.zeros(9)}
    return {k: (payload[k].copy() if k != "m_load" else payload[k])
            for k in ("m_load", "F_x_Cload", "I_load")}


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

    hand=False serves the hand-less arm (models.config(robot, hand=False)): the bare flange, or
    a tool mounted on it, with the reflex's wrench at reflex_site if given (as in
    examples/mounted_tool.py). The end effector the Arm publishes (m_ee, F_x_Cee, I_ee) is
    every body beyond link7: the hand and fingers, a tool, or nothing.
    """

    def __init__(self, robot="fr3", model=None, keyframe="home", record=True,
                 check_commands=True, hand=True, reflex_site=None):
        self.robot = robot
        self.check_commands = bool(check_commands)
        self._hand_model, self._reflex_site = bool(hand), reflex_site
        self.model = model if model is not None else mj_franka.models.load(robot, hand)
        self._base = self.model  # the model without a payload or gains; never changed
        self._payload = None
        self._gains = None  # setJointImpedance's K_theta; None: the default (#80)
        self._ee_t_k = np.eye(4)  # setK's EE_T_K (#80)
        # K's origin in the reflex site's frame, where the thresholds see the wrench (#131): zero
        # (the site itself) while NE_T_EE and EE_T_K are both the identity.
        self._reflex_offset = np.zeros(3)
        self._k_x = np.array(DEFAULT_K_X)  # setCartesianImpedance's K_x (#96)
        self._internal = False  # the Move runs the internal Cartesian impedance controller (#96)
        self.data = mujoco.MjData(self.model)
        mujoco.mj_resetDataKeyframe(self.model, self.data, self.model.key(keyframe).id)
        mujoco.mj_forward(self.model, self.data)
        self._lock = threading.Lock()
        # libfranka's setCollisionBehavior: contact above lower, the reflex above upper. Until a
        # client sets them, both are the profile's reflex thresholds.
        upper = np.array(mj_franka.models.config(robot, hand).reflex_thresholds, dtype=float)
        self._lower, self._upper = upper.copy(), upper.copy()
        self._ne_t_ee = np.eye(4)
        self._kinematics()
        self._hand = self._hand_inertia()
        self._collision = np.zeros(13)
        self._command = (JOINT, self.data.qpos[:7].copy(), np.zeros(7))
        self._basis = None  # the tau_J_d a torque command answered (torque(), combined())
        self._segment = None
        self._restart = True
        self._in_reflex = False
        self._record = record
        self._reason = ""
        self._error = None  # the motion generator check that refused a command (#79)
        self._refusal = None  # a server's refusal of the command in force (refuse())
        self.period = 0
        self.log = {"robot": robot, "hand": self._hand_model, "reflex_site": reflex_site,
                    "segments": []}
        self._state = None
        self._load, self._applied = np.zeros(13), np.zeros(7)
        self._lever = self._load_lever = None  # #131: the K lever of the published load
        self._published_load = _public(None)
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

    def hold_desired(self):
        """Hold as the robot's internal controller does after a Move (#81): a motion
        generator's last desired joints (the stop its finish implies), within the same joint
        segment, or after torque control the joints where the arm is. Not during a reflex hold,
        which recover() ends."""
        with self._lock:
            if self._in_reflex:
                return
            segment = self._segment
            if (segment is not None and segment["kind"] in (JOINT, CARTESIAN_IMPEDANCE)
                    and self._desired is not None):
                q = self._desired[0].copy()
            else:
                q = self.data.qpos[:7].copy()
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

    def begin(self, cartesian_impedance=False):
        """Start a fresh control at the next step, from the arm as it is, as a native control's
        start() does: a server calls it when a Move starts. A motion generator's desired state
        then starts at the arm's joints, at rest, and its Cartesian desired state at their
        pose and elbow. Both are published at once (_desired, O_T_EE_c and the rest): a
        client's first command continues from them. With cartesian_impedance, the Move's
        motion generator runs under the internal Cartesian impedance controller (#96), not the
        joint impedance controller."""
        with self._lock:
            self._internal = bool(cartesian_impedance)
            self._restart = True
            q = self.data.qpos[:7].copy()
            self._rest_cartesian(q)
            self._last_desired = (q, np.zeros(7), np.zeros(7))  # published as the start's
            self._publish()

    def torque(self, tau, tau_J_d=None):
        """Apply seven joint torques without gravity (N m), as the client published them.
        tau_J_d: the torque the state this command answers reported as published, which
        libfranka's filter and limiter start from, at the precision it was published; the rate
        check starts from it too (#134). None: the torque this segment applied last, or zero at
        a segment's start, as a server that publishes zero between Moves."""
        with self._lock:
            self._command = (TORQUE, np.array(tau, dtype=float), None)
            self._basis = None if tau_J_d is None else np.array(tau_J_d, dtype=float)

    def combined(self, generator, command, elbow, tau, tau_J_d=None):
        """A motion generator's command and an external torque, as the client published them
        in one Move (#97): generator is POSITION, VELOCITY, CARTESIAN_POSE or
        CARTESIAN_VELOCITY, command and elbow as position(), velocity(), cartesian_pose() or
        cartesian_velocity() take them (elbow None for the joint generators), and tau seven
        joint torques without gravity (N m). The desired state follows from the command as in
        those; the torque is applied as torque() applies it, with no internal controller, and
        tau_J_d is as torque()'s."""
        if generator not in _GENERATORS:
            raise ValueError(f"generator must be one of {_GENERATORS}, not {generator!r}")
        with self._lock:
            self._command = (COMBINED, (generator, np.array(command, dtype=float),
                                        None if elbow is None else np.array(elbow, dtype=float)),
                             np.array(tau, dtype=float))
            self._basis = None if tau_J_d is None else np.array(tau_J_d, dtype=float)

    def refuse(self, error, command):
        """Refuse a command the server cannot serve (the Panda's joint velocity generator with an
        external torque, #97): the next step does not apply it, and the arm stops as on a
        reflex, as a refused generator command stops it, with error (a reason) in state()
        "_error". command is logged as the refused one."""
        with self._lock:
            self._refusal = (str(error), np.array(command, dtype=float))

    def set_collision_behavior(self, lower_torque, upper_torque, lower_force, upper_force):
        """libfranka's setCollisionBehavior (nominal thresholds): contact flags above lower,
        the reflex above upper; torques (7, N m) and the wrench at the stiffness frame (6)."""
        lower = np.concatenate([lower_torque, lower_force]).astype(float)
        upper = np.concatenate([upper_torque, upper_force]).astype(float)
        if (lower.shape != (13,) or upper.shape != (13,)
                or not np.all(np.isfinite(upper) & (upper > 0))):
            raise ValueError("thresholds: 7 torques and 6 wrench components, upper finite and "
                             "positive")
        with self._lock:
            self._lower, self._upper = lower, upper
            self._restart = True

    def set_ee(self, ne_t_ee):
        """libfranka's setEE: NE_T_EE, a column-major 4 x 4."""
        with self._lock:
            self._ne_t_ee = _matrix(ne_t_ee)
            self._kinematics()
            self._rest_cartesian(self.data.qpos[:7])
            self._move_k()
            self._publish()

    def set_load(self, m_load, F_x_Cload, I_load):
        """libfranka's setLoad: a payload carried by the flange, in addition to the end
        effector. m_load in kg; F_x_Cload (3, m) from the flange to its centre of mass, in the
        flange frame; I_load (9, column-major, kg m^2) about its centre of mass, in the flange
        frame's axes. The load replaces the last one; m_load = 0 clears it.

        The plant carries it from the next step, which starts a fresh control, as
        set_collision_behavior does: link7's inertial is the arm's plus the load's, and gravity
        compensation covers it. The state carries over unchanged. A load that is not finite,
        has a negative mass, or whose inertia is asymmetric, not positive semidefinite or
        breaks the triangle inequality, raises ValueError naming the field, and the last load
        stays. The model passed in is never changed: a copy carries the load, so a checkpoint
        taken under one load is refused under another (a different model)."""
        payload = _payload(m_load, F_x_Cload, I_load)
        published = _public(payload)  # as given, also when a zero mass clears the load
        if payload["m_load"] == 0:
            payload = None  # libfranka: a zero mass has no inertia
        model = _plant(self._base, payload, self._gains, self.robot, self._hand_model,
                       self._reflex_site)
        with self._lock:
            self._swap(model)
            self._payload, self._published_load = payload, published
            self._publish()

    def set_joint_impedance(self, K_theta):
        """libfranka's setJointImpedance: the internal joint impedance controller's stiffness
        K_theta (7, N m/rad), as a model (#80): each joint's servo stiffness is the packaged
        one scaled by K_theta / DEFAULT_K_THETA, and its damping by the square root, so the
        damping ratio is kept. libfranka's default leaves the packaged servo. From the next
        step, which starts a fresh control, as set_load does; the state carries over. A
        K_theta that is not 7 finite positive numbers raises ValueError, and the last stays."""
        gains = _impedance(K_theta)
        model = _plant(self._base, self._payload, gains, self.robot, self._hand_model,
                       self._reflex_site)
        with self._lock:
            self._swap(model)
            self._gains = gains
            self._publish()

    def set_k(self, ee_t_k):
        """libfranka's setK: EE_T_K, a column-major 4 x 4, the stiffness frame K in the end
        effector frame. The external wrench is published at K, and the contact and reflex
        thresholds are checked on it there (#131), from the next step: a change of K starts a
        fresh control, as set_load does. A transform that is not 16 finite numbers raises
        ValueError, and the last stays."""
        m = np.asarray(ee_t_k, dtype=float)
        if m.shape not in ((16,), (4, 4)) or not np.all(np.isfinite(m)):
            raise ValueError("setK: EE_T_K must be 16 finite numbers")
        with self._lock:
            self._ee_t_k = _matrix(m.reshape(-1, order="F") if m.shape == (4, 4) else m)
            self._move_k()
            self._publish()

    def _move_k(self):
        """Where the thresholds see the wrench (#131): K = O_T_EE EE_T_K, as an offset from the
        reflex site in its frame, from the robot model's kinematics and MuJoCo's site pose at
        the arm's joints (both are rigid on link7, so the offset is constant). While NE_T_EE
        and EE_T_K are both the identity it is zero: the reflex site, as before #131. A change
        starts a fresh control at the next step. Called with the lock held."""
        if (np.array_equal(self._ne_t_ee, np.eye(4))
                and np.array_equal(self._ee_t_k, np.eye(4))):
            offset = np.zeros(3)
        else:
            m = self.model
            data = mujoco.MjData(m)
            data.qpos[:] = self.data.qpos
            mujoco.mj_kinematics(m, data)
            site = m.site(_config(self.robot, self._hand_model, self._reflex_site).reflex_site).id
            o_t_k = np.asarray(self._cartesian.forward(data.qpos[:7].copy())) @ self._ee_t_k
            offset = data.site_xmat[site].reshape(3, 3).T @ (o_t_k[:3, 3] - data.site_xpos[site])
        if not np.array_equal(offset, self._reflex_offset):
            self._reflex_offset = offset
            self._restart = True

    def set_cartesian_impedance(self, K_x):
        """libfranka's setCartesianImpedance: the internal Cartesian impedance controller's
        stiffness K_x (6: N/m along x, y, z, then N m/rad about them), diagonal in the stiffness
        frame K (set_k), with damping 2 sqrt(K_x) (#96, a model). In force from the next segment
        under that controller: a server refuses it during a Move. A K_x that is not 6 finite
        positive numbers raises ValueError, and the last stays."""
        k = _stiffness(K_x)
        with self._lock:
            self._k_x = k

    def _swap(self, model):
        """Run on model from the next step, which starts a fresh control; the state carries
        over. Called with the lock held."""
        world = _world(self.model, self.data)
        data = mujoco.MjData(model)
        mujoco.mj_setState(model, data, world, _STATE)
        mujoco.mj_forward(model, data)
        self.model, self.data = model, data
        self._kinematics()
        self._restart = True

    def recover(self):
        """Error recovery: clear the collision flags, re-arm the reflex, hold where the arm is."""
        with self._lock:
            self._collision = np.zeros(13)
            self._reason = ""
            self._error = None
            self._refusal = None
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
            tau = None
            if kind == COMBINED:
                (generator, a, b), tau = a, b
            else:
                generator = kind if kind in _GENERATORS else None
                if generator:
                    kind = CARTESIAN_IMPEDANCE if self._internal else JOINT
            segment = self._segment
            if self._in_reflex:  # commands wait for recover()
                kind, a, b, generator = REFLEX, segment["held"], np.zeros(7), None
            if segment is None or self._restart or segment["kind"] != kind:
                segment = self._start(kind)
            refusal, self._refusal = self._refusal, None
            if refusal is not None and kind != REFLEX:
                return self._refuse(refusal[0], segment, refusal[1], None, tag)
            desired = None
            if kind in (JOINT, COMBINED, CARTESIAN_IMPEDANCE):
                # The desired state as a native Motion's step 2 derives it, from the last
                # period's (a new segment's: the arm's joints, at rest).
                q_last, dq_last = self._desired[0], self._desired[1]
                raw, b_raw = a.copy(), None if b is None else b.copy()  # as received
                if generator in (CARTESIAN_POSE, CARTESIAN_VELOCITY):
                    # As a native CartesianMotion's steps 3 and 5, without their checks (#79).
                    c = self._cartesian_desired
                    n = mj_franka._core._cartesian_desired(
                        generator == CARTESIAN_POSE, a, b, self._f_t_ne_cols, _cols(self._ne_t_ee),
                        c["O_T_EE_c"], c["O_dP_EE_c"], c["elbow_c"], c["delbow_c"], q_last,
                        dq_last)
                    error = self._cartesian_error(segment, n, c) if self.check_commands else None
                    if error:
                        return self._refuse(error, segment, raw, b_raw, tag)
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
                            "command": raw, "elbow": b_raw,
                            "O_T_EE_c": self._cartesian_desired["O_T_EE_c"].copy(),
                            "ik": (bool(n["ik_converged"]), int(n["ik_iterations"]),
                                   float(n["ik_residual"]))})
                else:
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
                if kind == COMBINED and self.check_commands:
                    # The robot's torque rate check (model), after the generator's, as a native
                    # motion with an external torque makes it: the plant's (#134).
                    error = segment["control"].rate_error(tau, self._basis)
                    if error:
                        return self._refuse(error, segment, raw, b_raw, tag)
                self._desired = desired
                segment.setdefault("generator", generator)
                if kind in (COMBINED, CARTESIAN_IMPEDANCE) and self._record:
                    # The generator's command as received, and the desired joints it gave: a
                    # native motion fed the logged commands and torques gives the same (#97).
                    segment.setdefault("generator_commands", []).append(
                        (raw, b_raw, np.array(desired[0]), np.array(desired[1])))
            control = segment["control"]
            self._lever = self._k_lever(segment)
            if kind == TORQUE and self.check_commands:
                # The robot's torque rate check (model, #134): the plant's, before it applies it.
                error = control.rate_error(a, self._basis)
                if error:
                    return self._refuse(error, segment, a.copy(), None, tag)
            if kind == CARTESIAN_IMPEDANCE:
                # The controller's torque on the state the period begins with, toward the new
                # desired state (its pose: O_T_EE_c, or FK(q_d)), plus Coriolis, as a native
                # motion under it computes it (src/internal_impedance.hpp); no filter or limiter.
                tau = np.asarray(mj_franka._core._internal_cartesian_impedance(
                    segment["panda"], self.data.qpos[:7].copy(), self.data.qvel[:7].copy(),
                    self._cartesian_desired["O_T_EE_c"], desired[0], desired[1],
                    segment["cartesian_stiffness"], self._f_t_ne_cols, _cols(self._ne_t_ee),
                    _cols(segment["ee_t_k"]))) + control.coriolis(self.data)
            if kind in _TORQUE_APPLIED:
                if kind != TORQUE:
                    a, b = tau, None
                r = control.step(self.data, a)
                applied, published = np.array(r.applied), np.array(r.published)
            else:
                r = control.step(self.data, a, b)
                applied = published = np.array(r.tau)
            if kind not in (JOINT, COMBINED, CARTESIAN_IMPEDANCE):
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
        self._lever = self._k_lever(segment)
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

    def _k_lever(self, segment):
        """r from the reflex site to K, world axes, at the pose the next step's control takes
        the wrench at (#131); None at the site itself."""
        offset = segment["reflex_offset"]
        if not np.any(offset != 0):
            return None
        sid = self.model.site(
            _config(self.robot, self._hand_model, self._reflex_site).reflex_site).id
        return self.data.site_xmat[sid].reshape(3, 3) @ offset

    def _start(self, kind):
        """A new segment: a fresh control started on the arm as it is now."""
        armed = kind != REFLEX
        panda = _panda(self.model, self.robot, self._upper, armed, self._hand_model,
                       self._reflex_site, self._reflex_offset)
        # The robot's torque rate check (#134) is the Arm's, in step(), with check_commands, on a
        # client's torques against the tau_J_d each answers; never on the internal Cartesian
        # impedance controller's. The control's own is off.
        if kind in _TORQUE_APPLIED:
            control = mj_franka.TorqueControl(
                panda, mj_franka.TorqueConfig(limit_rate=False, cutoff_frequency=1000.0),
                check_rate=False)
        else:
            control = mj_franka.JointImpedance(panda)
        segment = {"kind": kind, "upper": self._upper.copy(), "armed": armed,
                   "start": _world(self.model, self.data), "start_period": self.period,
                   "held": self.data.qpos[:7].copy(), "panda": panda, "control": control,
                   "rows": {"command": [], "tag": [], "q": [], "dq": [], "applied": [],
                            "published": [], "load": []}}
        if kind in (TORQUE, COMBINED):
            # The state's tau_J_d the first command answered (#134): logged for replay.
            basis = np.zeros(7) if self._basis is None else self._basis.copy()
            control.start(self.data, basis)
            segment["tau_J_d0"] = basis
        else:
            control.start(self.data)
        self._desired = (self.data.qpos[:7].copy(), np.zeros(7), np.zeros(7))
        self._rest_cartesian(self.data.qpos[:7])
        segment["ne_t_ee"] = self._ne_t_ee.copy()
        segment["reflex_offset"] = self._reflex_offset.copy()  # #131
        segment["payload"] = self._payload
        segment["gains"] = None if self._gains is None else self._gains.copy()
        segment["O_T_EE_c"] = self._cartesian_desired["O_T_EE_c"].copy()
        if kind == CARTESIAN_IMPEDANCE:  # the controller's settings, in force for the segment
            segment["cartesian_stiffness"] = self._k_x.copy()
            segment["ee_t_k"] = self._ee_t_k.copy()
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
            _panda(self.model, self.robot, self._upper, True, self._hand_model,
                   self._reflex_site),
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
        if not self._hand_model:
            # F_T_NE is the end effector configured on the robot: the Hand's (the config's
            # default) with the hand, none without, so the nominal end effector is the flange
            # (#25). A mounted tool's TCP is the client's to set, with setEE.
            config.F_T_NE = np.eye(4)
        config.NE_T_EE = np.ascontiguousarray(self._ne_t_ee)
        return config

    def _f_t_ee(self):
        f_t_ne = np.asarray(self._cartesian_config().F_T_NE)
        return f_t_ne, f_t_ne @ self._ne_t_ee

    def _hand_inertia(self):
        """The end effector's mass, centre of mass and inertia in the flange frame, at the
        start state: m_ee, F_x_Cee, I_ee. The end effector is every body beyond link7 (the
        hand and fingers, a tool); with none, all zero."""
        m, d = self.model, self.data
        link7 = m.body("link7").id
        ids = [i for i in range(m.nbody) if self._beyond(i, link7)]
        mass = sum(m.body_mass[i] for i in ids)
        if mass == 0:
            return {"m_ee": 0.0, "F_x_Cee": np.zeros(3), "I_ee": np.zeros(9)}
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

    def _beyond(self, i, link7):
        while i > 0:
            i = self.model.body_parentid[i]
            if i == link7:
                return True
        return False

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
            self._load_lever = self._lever
        load, applied = self._load, self._applied
        # The reflex's load is what the environment exerts on the arm. libfranka 0.21.3's
        # RobotState defines the external estimates with the opposite sign: "forces applied by
        # the robot to the environment are positive". Its wrench is at the reflex site (taken
        # back there from K, with the lever the step used, when the control took it at K, #131),
        # in the base frame; move it to K (setK's EE_T_K, #80), in the base frame and in K.
        site = d.site_xpos[m.site(
            _config(self.robot, self._hand_model, self._reflex_site).reflex_site).id]
        checked = load  # what the thresholds saw: at K when the control took it there
        if self._load_lever is not None:
            load = load.copy()
            load[10:13] = load[10:13] + np.cross(self._load_lever, load[7:10])
        # (Unset, K is EE itself, without a product that could flip a zero's sign.)
        o_t_k = o_t_ee if np.array_equal(self._ee_t_k, np.eye(4)) else o_t_ee @ self._ee_t_k
        force = -load[7:10]
        moment = -load[10:13] + np.cross(site - o_t_k[:3, 3], force)
        rot = o_t_k[:3, :3]
        lower = np.abs(checked) > self._lower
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
            "F_T_EE": _cols(f_t_ee), "EE_T_K": _cols(self._ee_t_k),
            "m_ee": self._hand["m_ee"], "F_x_Cee": self._hand["F_x_Cee"].copy(),
            "I_ee": self._hand["I_ee"].copy(),
            # setLoad's payload, as configured (#94): kg, m in the flange frame, column-major
            # kg m^2 about its centre of mass. Not combined with the end effector: libfranka's
            # client computes m_total, F_x_Ctotal and I_total.
            "m_load": self._published_load["m_load"],
            "F_x_Cload": self._published_load["F_x_Cload"].copy(),
            "I_load": self._published_load["I_load"].copy(),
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
            # The torque the period's control published, without gravity (N m), and in a joint,
            # combined or Cartesian impedance segment the desired state (q_d, dq_d, ddq_d);
            # None before any step.
            "_published": self._published, "_desired": self._last_desired,
        }


def _arrays(rows):
    return {k: np.array(v) for k, v in rows.items()}


def replay(log, model):
    """Repeat a logged session natively, segment by segment, with the primitives alone.

    Each segment starts from its logged world state, on model with the segment's payload
    (Arm.set_load) and gains (Arm.set_joint_impedance), with a fresh JointImpedance or TorqueControl on the same profile, and steps
    its logged commands. Returns
    (equal, first_difference): equal is True when every step's q, dq, applied torque and load
    equal the log's bitwise; otherwise first_difference names the segment, step and field.
    """
    base = model
    for s, segment in enumerate(log["segments"]):
        rows = _arrays(segment["rows"])
        model = _plant(base, segment.get("payload"), segment.get("gains"), log["robot"],
                       log.get("hand", True), log.get("reflex_site"))
        data = mujoco.MjData(model)
        mujoco.mj_setState(model, data, segment["start"], _STATE)
        panda = _panda(model, log["robot"], segment["upper"], segment["armed"],
                       log.get("hand", True), log.get("reflex_site"),
                       segment.get("reflex_offset"))
        torque = segment["kind"] in _TORQUE_APPLIED  # these segments log the torque applied
        if torque:
            control = mj_franka.TorqueControl(
                panda, mj_franka.TorqueConfig(limit_rate=False, cutoff_frequency=1000.0),
                check_rate=False)
        else:
            control = mj_franka.JointImpedance(panda)
        if segment.get("tau_J_d0") is not None:
            control.start(data, segment["tau_J_d0"])
        else:
            control.start(data)
        for k, command in enumerate(rows["command"]):
            if torque:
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
