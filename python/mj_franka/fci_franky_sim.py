"""mj_franka behind franky-sim: an FR3 over robot protocol v10 (issue #58), a Panda over v5
(issue #24).

franky-sim (github.com/TimSchneider42/franky-sim) speaks libfranka's network protocol. This
module maps its backend contract onto mj_franka.fci.Arm, the server-neutral core, and runs its
server in lockstep with the client. docs/fci.md says what is supported and what was checked;
docs/design/fci_server.md says why.

Optional. mj_franka does not depend on franky-sim, and importing mj_franka never imports this
module. The pinned server and clients are in tests/requirements-fci-franky-sim.txt.

    python -m mj_franka.fci_franky_sim --host 127.0.0.1 [--robot panda]

The robot (#24). The FR3 speaks protocol v10 (libfranka >= 0.18), the Panda v5 (libfranka 0.9.x,
robot system 4.2); a client speaking another version is refused at connect. The Panda's clients
download libfranka's model library, compiled here from urdf(): the plant's own arm, so their
kinematics and rigid-body dynamics are the simulated Panda's (armature is not in it). v5 states
are float64; v10's float32. Under v5 a torque Move is an external controller with a joint
velocity generator, ended by motion_generation_finished: the controller decides, as for v10.

Who does what:
- **franky-sim:** the protocol, the Move and StopMove responses, the desired-state echo
  (O_T_EE_d and the commanded fields; q_d, dq_d and ddq_d in torque mode) and the published
  modes.
- **The Arm:** physics, the applied torque, gravity (MuJoCo's gravcomp, the only source), the
  reflex, and the measured state: q, dq, tau_J, the external torque and wrench, the contact and
  collision flags, the end-effector frames and the hand's inertia. In a motion generator's
  motion, also the robot's desired state (q_d, dq_d, ddq_d, derived from the commands as a
  native mj_franka Motion or CartesianMotion derives it) and the internal joint impedance
  controller's torque (tau_J_d), which are echoed. Always, the Cartesian desired state
  (O_T_EE_c, O_T_EE_d, their twists, O_ddP_EE_c, the elbows): libfranka's filter and limiter
  and franky's motions start from it.
- **The client:** filtering and rate limiting. The Arm applies the torque it receives, unshaped.

Lockstep. Physics advances only during a motion: one 1 ms step for the motion's first command,
then one for each command that answers the latest stepped state. So a run does not depend on
wall-clock time, for a client whose commands depend only on the states it reads. While idle,
and in a motion until its first step, the paused state is republished every millisecond:
libfranka waits for a state in the new mode before it sends a command. A client may answer
several paused states, as many as the wall clock allows; commands handled together before the
first step take one step, under the last of them (#117). The pacing (realtime) changes only when steps happen, never what they compute.

Holding between Moves (#81): with idle="hold", physics also runs while no Move does, one step per
millisecond of wall-clock time, each stepped state published. The arm holds as the robot's
internal controller does: after a motion generator's Move, its last desired joints; after
torque control, where the arm is; after a reflex, the reflex hold until recovery; after a
recovery, where the arm is. A Move still pauses from its start until its first command, then runs
in lockstep. How many idle periods pass depends on the wall clock (each is logged), so a run
depends on it too; the default, idle="pause", keeps physics paused between Moves.

Contact and errors. setCollisionBehavior's nominal thresholds reach the Arm: contact flags
above the lower ones, the reflex above the upper ones. A reflex aborts the Move with
kReflexAborted after the state that shows it is published: robot mode kReflex, the joint or
Cartesian reflex bit in the current and last-motion errors. The arm then stops under the
reflex hold for a fixed settle time, so what follows does not depend on when the client
recovers. Moves are refused until automaticErrorRecovery, which clears the errors and re-arms
the reflex.

Modes. Torque control, and joint position, joint velocity, Cartesian pose and Cartesian velocity
motion generators under the internal joint impedance controller or (#96) the internal Cartesian
impedance controller, a declared model (Arm.begin(cartesian_impedance=True)). A motion generator
with an
external torque (#97; libfranka's control(torque_callback, motion_callback)) is served with both
streams applied (Arm.combined), except under v5 a joint velocity generator with an external
torque: libfranka 0.9.2's torque control is that Move with zero velocities, and is served as
torque control; a nonzero velocity in it is refused before it is applied and the Move aborted
(UNSERVED_V5_VELOCITY, docs/fci.md). Each Move starts a fresh
control on the Arm, as a native start() does. A motion's finishing command is applied for one
period before the Move succeeds: libfranka documents it as the last command executed, and a
native Motion applies it once (franky-sim alone would end the Move without it).

Motion generator checks (#79): the Arm runs them, as native Motion and CartesianMotion do; a
command or a finish the robot would refuse aborts the Move with kReflexAborted and libfranka's
error bit, as a reflex does, and Moves wait for automaticErrorRecovery.

Loads (#94): setLoad's payload is carried by the simulated plant from the next period
(Arm.set_load), and published as configured (m_load, F_x_Cload, I_load). It is refused during a
Move (kCommandNotPossibleRejected), and an invalid one (kInvalidArgumentRejected); a refused
load leaves the last one in force. franky-sim alone accepts every setLoad.

Settings (#80): setJointImpedance reaches the Arm's internal joint impedance controller
(Arm.set_joint_impedance: libfranka's default K_theta is the packaged servo, others scale it),
and setK the published stiffness frame (EE_T_K, the external wrench at K) and the internal
Cartesian impedance controller's stiffness frame; setCartesianImpedance that controller's
stiffness (Arm.set_cartesian_impedance, #96). All three are refused during a Move
(kCommandNotPossibleRejected) and when invalid (kInvalidArgumentRejected), leaving the last in
force. setGuidingMode is accepted and recorded with no effect: no one guides the arm by hand.
setCollisionBehavior's acceleration thresholds and setFilters (protocol v5) are acknowledged by
franky-sim, without effect. Each setting accepted with no effect is declared (#98): logged once
per server, the first time it is received (NO_EFFECT); the reply and the trace are unchanged.

Not yet: the gripper.
"""

import argparse
import logging
import os
import subprocess
import threading
import time
from pathlib import Path

import mujoco
import numpy as np

try:
    from franky_sim import BaseRobot, BaseSimulator, FrankaRobotServer
    from franky_sim.base_simulator import InnerRobotState
    from franky_sim.franka_robot_protocol import (
        AutomaticErrorRecoveryCommand,
        AutomaticErrorRecoveryStatus,
        MoveCommandControllerMode,
        MoveCommandMotionGeneratorMode,
        MoveStatus,
        RobotCommand,
        RobotMode,
        LoadModelLibraryCommand,
        LoadModelLibraryStatus,
        SetCartesianImpedanceCommand,
        SetCollisionBehaviorCommand,
        SetEEToKCommand,
        SetFiltersCommand,
        SetGuidingModeCommand,
        SetJointImpedanceCommand,
        SetLoadCommand,
        UDPCommand,
    )
    from franky_sim.model_library import (
        ARCHITECTURE_NAMES,
        Architecture,
        ModelLibraryError,
        System,
        build_model_library,
        find_compiler,
        source_hash,
    )
except ImportError as e:  # pragma: no cover - depends on the optional server
    raise ImportError(
        "mj_franka.fci_franky_sim needs franky-sim, which mj_franka does not install: "
        "pip install -r tests/requirements-fci-franky-sim.txt (docs/fci.md)") from e

from mj_franka import _core, fci, models

# The robot server version each robot speaks, as the robot does: the FR3's libfranka >= 0.18,
# the Panda's (robot system 4.2) libfranka 0.9.x. A client speaking another is refused at
# connect.
PROTOCOLS = {"fr3": 10, "panda": 5}
PROTOCOL = PROTOCOLS["fr3"]
JOINT_REFLEX, CARTESIAN_REFLEX = 6, 7  # libfranka's Error::kJointReflex, kCartesianReflex
N_ERRORS = 41
# The motion generator errors the Arm can name (#79), as indices of libfranka's Error enum
# (libfranka-common's research_interface/robot/error.h, as libfranka 0.21.3 uses it). The
# Arm's model reason for an unreachable Cartesian pose has no bit.
GENERATOR_ERRORS = {
    "joint_motion_generator_position_limits_violation": 12,
    "joint_motion_generator_velocity_limits_violation": 13,
    "joint_motion_generator_velocity_discontinuity": 14,
    "joint_motion_generator_acceleration_discontinuity": 15,
    "cartesian_motion_generator_elbow_limit_violation": 17,
    "cartesian_motion_generator_velocity_limits_violation": 18,
    "cartesian_motion_generator_velocity_discontinuity": 19,
    "cartesian_motion_generator_acceleration_discontinuity": 20,
    "cartesian_motion_generator_elbow_sign_inconsistent": 21,
    "cartesian_motion_generator_joint_position_limits_violation": 27,
    "cartesian_motion_generator_joint_velocity_limits_violation": 28,
    "cartesian_motion_generator_joint_velocity_discontinuity": 29,
    "controller_torque_discontinuity": 32,  # #97: a motion with an external torque
}
# Under robot protocol v5 (libfranka 0.9.2, the Panda), torque control alone is an external
# controller with a joint velocity generator: zero velocities, which the client's libfranka
# filters and rate-limits against the dq_d and ddq_d of the state it answers. A joint velocity no
# such torque control can send (src/v5_velocity.hpp) is a joint velocity generator's, run with an
# external torque, which is not served (docs/fci.md): it is refused before it is applied, and the
# Move aborted with kInputErrorAborted.
UNSERVED_V5_VELOCITY = ("a joint velocity motion generator with an external torque is not served "
                        "under robot protocol v5")
# What the server accepts with no effect (#98: declared, not refused, since franky and libfranka
# send some at every connect): logged once per server, the first time each is received, with why
# and where docs/fci.md says so. The reply and the trace are unchanged
# (tests/test_fci_declared.py).
NO_EFFECT = {
    "setGuidingMode": ("no one guides the simulated arm by hand", "settings-80"),
    "setFilters": ("the client filters (protocol v5)", "settings-80"),
    "setCollisionBehavior's acceleration thresholds": (
        "the nominal thresholds apply in every phase", "settings-80"),
    "setCartesianImpedance under the joint impedance controller": (
        "K_x applies only to Moves under the internal Cartesian impedance controller",
        "settings-80"),
    "the joint velocities of an external controller Move under protocol v5": (
        "served as torque control: velocities libfranka 0.9.2's torque control can send are not "
        "applied", "a-motion-generator-with-an-external-torque"),
}
logger = logging.getLogger(__name__)


def _rpy(quat):
    """URDF's roll, pitch, yaw (R = Rz(yaw) Ry(pitch) Rx(roll)) of a MuJoCo quaternion."""
    r = np.empty(9)
    mujoco.mju_quat2Mat(r, np.asarray(quat, dtype=float))
    r = r.reshape(3, 3)
    return (np.arctan2(r[2, 1], r[2, 2]), np.arctan2(-r[2, 0], np.hypot(r[2, 1], r[2, 2])),
            np.arctan2(r[1, 0], r[0, 0]))


def urdf(model, robot):
    """The arm of an mj_franka model as a URDF, as franky-sim's model library reads one: link0
    to link7 with their compiled inertials (the tensor in the link frame, about the centre of
    mass), joint1 to joint7 about z with the robot's limits, and link8, the flange, 0.107 m
    along link7's z (libfranka's frames). Bodies beyond link7, the hand, are not in it: libfranka
    takes them from the published end effector (m_ee, F_x_Cee, I_ee). Every number at full
    precision, so the client's kinematics and rigid-body dynamics are the plant's; armature, the
    rotors' inertia, has no URDF form and is not in it."""
    config = models.config(robot)
    links = [model.body(f"link{i}").id for i in range(8)]
    if np.any(model.body_pos[links[0]]) or np.any(model.body_quat[links[0]] != [1, 0, 0, 0]):
        raise ValueError("link0 must be at the world origin: libfranka's base frame")
    f = lambda v: " ".join(repr(float(x)) for x in v)  # noqa: E731
    out = [f'<robot name="{robot}">']
    for i, b in enumerate(links):
        r = np.empty(9)
        mujoco.mju_quat2Mat(r, model.body_iquat[b])
        r = r.reshape(3, 3)
        inertia = r @ np.diag(model.body_inertia[b]) @ r.T
        out += [f'  <link name="link{i}">', "    <inertial>",
                f'      <origin xyz="{f(model.body_ipos[b])}" rpy="0.0 0.0 0.0"/>',
                f'      <mass value="{f([model.body_mass[b]])}"/>',
                '      <inertia ' + " ".join(
                    f'{n}="{f([inertia[j, k]])}"' for n, j, k in
                    (("ixx", 0, 0), ("ixy", 0, 1), ("ixz", 0, 2), ("iyy", 1, 1), ("iyz", 1, 2),
                     ("izz", 2, 2))) + "/>",
                "    </inertial>", "  </link>"]
    out.append('  <link name="link8"/>')
    for i in range(1, 8):
        j = model.joint(f"joint{i}").id
        b = links[i]
        if (model.jnt_bodyid[j] != b or model.body_parentid[b] != links[i - 1]
                or np.any(model.jnt_pos[j]) or np.any(model.jnt_axis[j] != [0, 0, 1])):
            raise ValueError(f"joint{i} must turn link{i} about its z axis, from link{i - 1}")
        lo, hi = model.jnt_range[j]
        out += [f'  <joint name="joint{i}" type="revolute">',
                f'    <parent link="link{i - 1}"/>', f'    <child link="link{i}"/>',
                f'    <origin xyz="{f(model.body_pos[b])}" rpy="{f(_rpy(model.body_quat[b]))}"/>',
                '    <axis xyz="0.0 0.0 1.0"/>',
                f'    <limit lower="{f([lo])}" upper="{f([hi])}" '
                f'effort="{f([config.max_torque[i - 1]])}" '
                f'velocity="{f([config.max_velocity[i - 1]])}"/>',
                "  </joint>"]
    out += ['  <joint name="joint8" type="fixed">', '    <parent link="link7"/>',
            '    <child link="link8"/>', f'    <origin xyz="{f(fci._FLANGE)}" rpy="0.0 0.0 0.0"/>',
            "  </joint>", "</robot>", ""]
    return "\n".join(out)


def model_library(description, architecture, system):
    """libfranka < 0.18's model library for a client platform, compiled by franky-sim's
    model_library from the URDF description, and cached in $XDG_CACHE_HOME/mj_franka (default
    ~/.cache) under franky-sim's hash of its source and the description. Raises
    ModelLibraryError when it cannot be served."""
    try:
        architecture, system = Architecture(architecture), System(system)
    except ValueError:
        raise ModelLibraryError(f"unknown client platform ({architecture}, {system})") from None
    if system != System.kLinux:
        raise ModelLibraryError("the model library is served to Linux clients only")
    cache = Path(os.environ.get("XDG_CACHE_HOME") or Path.home() / ".cache")
    path = (cache / "mj_franka" / "model_library" /
            f"libfcimodels-{ARCHITECTURE_NAMES[architecture]}-{source_hash(description)}.so")
    if not path.exists():
        build_model_library(path, compiler=find_compiler(architecture), urdf=description)
    return path.read_bytes()


class _Robot(BaseRobot):
    """franky-sim's robot, backed by an Arm. BaseRobot keeps the desired-state trackers and the
    pinocchio model they use; every control law is replaced."""

    def __init__(self, arm, idle_hold=False):
        super().__init__(has_gripper=False)
        self.arm = arm
        self.idle_hold = idle_hold  # the Arm holds its own target while idle (#81)

    def _time(self):
        # BaseRobot's clock: the time the next step's trackers are finalized at. Private in
        # franky-sim 3b2423f; the trackers need commands set at it.
        return self._BaseRobot__t

    def _get_state(self):
        s = self.arm.state()
        return InnerRobotState(tuple(s["q"]), tuple(s["dq"]), tuple(s["tau_J"]))

    def torque_control(self, torques, has_new_command=True, command=None):
        # BaseRobot clips and adds pinocchio's gravity. Here the client's torque goes to the
        # Arm as it arrived: MuJoCo's gravcomp is the only gravity, and the actuators clamp.
        # With a motion generator (#97), its command goes with it: franky-sim's own (TORQUE
        # mode) ignores it. command is the client's message (default: the one in force).
        tau = np.array(torques, dtype=float)
        if command is None and self.server is not None:
            command = self.server._FrankaRobotServer__current_control_command
        if self.server is not None and self.server.unserved(command):
            logger.warning("%s: the Move is aborted", UNSERVED_V5_VELOCITY)
            self._tracked_state_components["tau_J_d"].set(self._time(), np.zeros(7))
            self.arm.refuse(UNSERVED_V5_VELOCITY, command.dq_c)
            return
        reported = self._reported_tau_J_d()  # what the client's libfranka limited against
        self._tracked_state_components["tau_J_d"].set(self._time(), tau,
                                                      call_observers=has_new_command)
        generator = None if self.server is None else self.server.combined()
        if generator is None:
            self.arm.torque(tau, reported)
            return
        if generator == fci.POSITION:
            self.arm.combined(generator, command.q_c, None, tau, reported)
        elif generator == fci.VELOCITY:
            self.arm.combined(generator, command.dq_c, None, tau, reported)
        else:
            elbow = np.array(command.elbow_c) if command.valid_elbow else None
            self.arm.combined(generator, command.O_T_EE_c if generator == fci.CARTESIAN_POSE
                              else command.O_dP_EE_c, elbow, tau, reported)

    def _reported_tau_J_d(self):
        """The tau_J_d of the last state published, as the client read it (float32 under
        protocol v10): the torque the robot's rate check compares a command with (#134). Zero
        before any state (franky-sim's tracker keeps its last published value privately)."""
        value = getattr(self._tracked_state_components["tau_J_d"],
                        "_TrackedStateComponent__value", None)
        value = np.zeros(7) if value is None else np.array(value, dtype=float)
        return value.astype(np.float32).astype(float) if PROTOCOLS[self.arm.robot] >= 10 \
            else value

    def _torque_control(self, torques):
        raise AssertionError("torque_control is replaced; nothing calls this")

    def _joint_position_control(self, target_q):
        # franky-sim calls this for a joint position motion's command, and while idle for its
        # own hold, at the last q_d. Paused while idle, that hold is never stepped, and tau_J_d
        # is zero. Holding while idle (#81), the Arm keeps its own target (Arm.hold_desired,
        # Arm.recover), which a step's echo publishes. In a motion, a step replaces tau_J_d
        # with the Arm's (_Simulator._step).
        self._tracked_state_components["tau_J_d"].set(self._time(), np.zeros(7))
        if self.server is not None and self.server.current_motion_id:
            self.arm.position(target_q)
        elif not self.idle_hold:
            self.arm.hold(target_q)

    def _joint_velocity_control(self, target_dq):
        self._tracked_state_components["tau_J_d"].set(self._time(), np.zeros(7))
        self.arm.velocity(target_dq)

    def echo(self):
        """After a joint, combined or Cartesian impedance segment's step: the desired state the
        Arm tracked and the torque its internal controller published (or, combined, the client's
        torque), in place of franky-sim's estimates (its dq_d is a smoothed difference)."""
        s = self.arm.state()
        if s["_desired"] is None or s["_segment"] not in (fci.JOINT, fci.COMBINED,
                                                           fci.CARTESIAN_IMPEDANCE):
            return
        t, sc = self._time(), self._tracked_state_components
        for name, value in zip(("q_d", "dq_d", "ddq_d"), s["_desired"]):
            sc[name].set(t, np.array(value))
        sc["tau_J_d"].set(t, np.array(s["_published"]))

    def cartesian(self, command, pose):
        """A Cartesian motion's command, as received: its pose or twist, and its elbow if
        valid."""
        self._tracked_state_components["tau_J_d"].set(self._time(), np.zeros(7))
        elbow = np.array(command.elbow_c) if command.valid_elbow else None
        if pose:
            self.arm.cartesian_pose(command.O_T_EE_c, elbow)
        else:
            self.arm.cartesian_velocity(command.O_dP_EE_c, elbow)

    def cartesian_position_control(self, target_pose, target_elbow_config,
                                   has_new_command=True):
        # franky-sim passes the pose as position and quaternion, which does not round-trip
        # bitwise; the command it came from is private in franky-sim 3b2423f.
        self.cartesian(self.server._FrankaRobotServer__current_control_command, True)

    def cartesian_velocity_control(self, target_vel, target_elbow_config, has_new_command=True):
        self.cartesian(self.server._FrankaRobotServer__current_control_command, False)

    def set_hand_goal(self, width, max_velocity, max_force):
        raise AssertionError("no gripper is served")

    def _get_hand_width(self):
        return 0.0

    def set_NE_T_EE(self, ne_t_ee):
        super().set_NE_T_EE(ne_t_ee)  # the echo's O_T_EE_d
        self.arm.set_ee(ne_t_ee)

    def set_load(self, load_mass, F_x_Cload, load_inertia):
        # Called by _SetLoad once the Arm has accepted the load; it raises ValueError on an
        # invalid one, before anything changes. franky-sim's own model takes it too.
        self.arm.set_load(load_mass, F_x_Cload, load_inertia)
        super().set_load(load_mass, F_x_Cload, load_inertia)

    @property
    def state(self):
        s = self.arm.state()
        state = super().state
        if s["_desired"] is not None:
            # The Arm's desired joints, also before a Move's first step: a native start's, the
            # measured joints at rest. franky-sim's trackers still hold the last Move's.
            q_d, dq_d, ddq_d = s["_desired"]
            state = state.replace(q_d=tuple(q_d), dq_d=tuple(dq_d), ddq_d=tuple(ddq_d))
        return state.replace(
            O_T_EE=tuple(s["O_T_EE"]), F_T_EE=tuple(s["F_T_EE"]), F_T_NE=tuple(s["F_T_NE"]),
            NE_T_EE=tuple(s["NE_T_EE"]), EE_T_K=tuple(s["EE_T_K"]),
            m_ee=s["m_ee"], F_x_Cee=tuple(s["F_x_Cee"]), I_ee=tuple(s["I_ee"]),
            m_load=s["m_load"], F_x_Cload=tuple(s["F_x_Cload"]), I_load=tuple(s["I_load"]),
            tau_ext_hat_filtered=tuple(s["tau_ext_hat_filtered"]),
            O_F_ext_hat_K=tuple(s["O_F_ext_hat_K"]), K_F_ext_hat_K=tuple(s["K_F_ext_hat_K"]),
            O_T_EE_d=tuple(s["O_T_EE_d"]), O_T_EE_c=tuple(s["O_T_EE_c"]),
            O_dP_EE_d=tuple(s["O_dP_EE_d"]), O_dP_EE_c=tuple(s["O_dP_EE_c"]),
            O_ddP_EE_c=tuple(s["O_ddP_EE_c"]), elbow=tuple(s["elbow"]),
            elbow_d=tuple(s["elbow_d"]), elbow_c=tuple(s["elbow_c"]),
            delbow_c=tuple(s["delbow_c"]), ddelbow_c=tuple(s["ddelbow_c"]),
            joint_contact=tuple(s["joint_contact"]),
            cartesian_contact=tuple(s["cartesian_contact"]),
            joint_collision=tuple(s["joint_collision"]),
            cartesian_collision=tuple(s["cartesian_collision"]))


class _Simulator(BaseSimulator):
    """franky-sim's simulator. A step finalizes the robot's trackers; it advances the Arm only
    when the lockstep loop says so."""

    def __init__(self, robot):
        super().__init__()
        self._robot = robot
        self.advance = False
        self.tag = -1

    def _get_robots(self):
        return [self._robot]

    def _step(self):
        if self.advance:
            self._robot.arm.step(self.tag)
            self._robot.echo()


class _SetCollisionBehavior(SetCollisionBehaviorCommand):
    """franky-sim acknowledges and drops it; here the nominal thresholds reach the Arm."""

    def handle(self, server):
        try:
            server.robot.arm.set_collision_behavior(
                self.lower_torque_thresholds_nominal, self.upper_torque_thresholds_nominal,
                self.lower_force_thresholds_nominal, self.upper_force_thresholds_nominal)
        except ValueError as e:
            logger.warning("setCollisionBehavior rejected: %s", e)
            self.reply(server, 2)  # kInvalidArgumentRejected
            return
        server.declare("setCollisionBehavior's acceleration thresholds")
        self.reply(server, 0)


class _SetJointImpedance(SetJointImpedanceCommand):
    """franky-sim acknowledges and drops it; here the Arm's servo takes it (#80)."""

    def handle(self, server):
        if server.current_motion_id:
            logger.warning("setJointImpedance rejected: a Move is running")
            self.reply(server, 1)  # kCommandNotPossibleRejected
            return
        try:
            server.robot.arm.set_joint_impedance(self.K_theta)
        except ValueError as e:
            logger.warning("setJointImpedance rejected: %s", e)
            self.reply(server, 2)  # kInvalidArgumentRejected
            return
        server.settings.append(("setJointImpedance", tuple(self.K_theta)))
        self.reply(server, 0)


class _SetEEToK(SetEEToKCommand):
    """franky-sim stores it without effect on the state it publishes; here the Arm publishes the
    stiffness frame and the external wrench at it (#80)."""

    def handle(self, server):
        if server.current_motion_id:
            logger.warning("setK rejected: a Move is running")
            self.reply(server, 1)  # kCommandNotPossibleRejected
            return
        try:
            server.robot.arm.set_k(self.EE_T_K)
        except ValueError as e:
            logger.warning("setK rejected: %s", e)
            self.reply(server, 2)  # kInvalidArgumentRejected
            return
        server.settings.append(("setK", tuple(self.EE_T_K)))
        server.send_state()  # the new frame before the reply, as after setLoad
        self.reply(server, 0)


class _SetCartesianImpedance(SetCartesianImpedanceCommand):
    """franky-sim acknowledges and drops it; here the Arm's internal Cartesian impedance
    controller takes it (#96). Checked as setJointImpedance is (#80)."""

    def handle(self, server):
        if server.current_motion_id:
            logger.warning("setCartesianImpedance rejected: a Move is running")
            self.reply(server, 1)  # kCommandNotPossibleRejected
            return
        try:
            server.robot.arm.set_cartesian_impedance(self.K_x)
        except ValueError as e:
            logger.warning("setCartesianImpedance rejected: %s", e)
            self.reply(server, 2)  # kInvalidArgumentRejected
            return
        server.settings.append(("setCartesianImpedance", tuple(self.K_x)))
        self.reply(server, 0)


class _SetGuidingMode(SetGuidingModeCommand):
    """Accepted and recorded, without effect: no one guides the simulated arm by hand (#80)."""

    def handle(self, server):
        server.settings.append(("setGuidingMode", tuple(self.guiding_mode), self.nullspace))
        server.declare("setGuidingMode")
        self.reply(server, 0)


class _SetFilters(SetFiltersCommand):
    """franky-sim acknowledges it without effect (protocol v5); here it is also declared."""

    def handle(self, server):
        server.declare("setFilters")
        super().handle(server)


class _SetLoad(SetLoadCommand):
    """franky-sim accepts every load, also during a Move; here the Arm carries it, and refuses
    an invalid one. libfranka raises CommandException on either refusal."""

    def handle(self, server):
        if server.current_motion_id:
            logger.warning("setLoad rejected: a Move is running")
            self.reply(server, 1)  # kCommandNotPossibleRejected
            return
        try:
            server.robot.set_load(self.m_load, self.F_x_Cload, self.I_load)
        except ValueError as e:
            logger.warning("setLoad rejected: %s", e)
            self.reply(server, 2)  # kInvalidArgumentRejected
            return
        server.settings.append(("setLoad", self.m_load, tuple(self.F_x_Cload),
                                tuple(self.I_load)))
        server.send_state()  # the loaded state before the reply, as after a recovery
        self.reply(server, 0)


class _LoadModelLibrary(LoadModelLibraryCommand):
    """franky-sim serves a library built from its FR3 description to every client; here it is
    built from the served robot's (urdf). libfranka < 0.18 takes its kinematics and dynamics
    from it alone: protocol 5 has no GetRobotModel."""

    def handle(self, server):
        if server.description is None:
            super().handle(server)
            return
        try:
            library = model_library(server.description, self.architecture, self.system)
        except (ModelLibraryError, OSError, subprocess.CalledProcessError) as e:
            logger.error("cannot serve the model library: %s", e)
            self.reply(server, LoadModelLibraryStatus.kError)
            return
        self.reply(server, LoadModelLibraryStatus.kSuccess, library)


class _AutomaticErrorRecovery(AutomaticErrorRecoveryCommand):
    """franky-sim always succeeds without effect; here the Arm recovers."""

    def handle(self, server):
        server.recover()
        # The reply comes after the recovered state, as from a robot whose mode has changed:
        # libfranka's next read takes the newest state already received.
        server.send_state()
        self.reply(server, AutomaticErrorRecoveryStatus.kSuccess)


class _RobotServer(FrankaRobotServer):
    """franky-sim's server, counting the states it sends and the commands it receives,
    admitting the modes the Arm serves, and publishing the Arm's reflex as libfranka's
    errors."""

    def __init__(self, robot, host, protocol=PROTOCOL, description=None):
        self.description = description  # the served URDF; None: franky-sim's FR3
        self.sent = 0  # states sent on this connection; the last one's message_id is sent - 1
        self.desired_sent = {}  # v5: message_id -> the (dq_d, ddq_d) that state carried
        self.answered = -1  # message_id answered by this motion's latest command
        self.move_start = 0  # message_id of the first state the running Move can have sent
        self.commands = 0  # commands handled
        self.stale = 0  # commands dropped: they answered a state from before the running Move
        self.last_motion_errors = (False,) * N_ERRORS
        self.modes = None  # the running Move's controller and generator modes
        self.on_finish = None  # called with a motion's finishing command, before it ends it
        self.settings = []  # the settings accepted (#80), in order
        self.declared = set()  # the NO_EFFECT keys logged (#98)
        super().__init__(robot, [host], robot_server_version=protocol)
        # Private in franky-sim 3b2423f: the handlers it has no hook for (design, F2, F4).
        commands = self._FrankaServer__command_class_map
        commands[RobotCommand.kSetCollisionBehavior] = _SetCollisionBehavior
        commands[RobotCommand.kAutomaticErrorRecovery] = _AutomaticErrorRecovery
        commands[RobotCommand.kSetLoad] = _SetLoad
        commands[RobotCommand.kLoadModelLibrary] = _LoadModelLibrary
        commands[RobotCommand.kSetJointImpedance] = _SetJointImpedance
        commands[RobotCommand.kSetCartesianImpedance] = _SetCartesianImpedance
        commands[RobotCommand.kSetEEToK] = _SetEEToK
        commands[RobotCommand.kSetGuidingMode] = _SetGuidingMode
        commands[RobotCommand.kSetFilters] = _SetFilters

    def declare(self, setting):
        """Log, the first time on this server, that setting (a NO_EFFECT key) has no effect."""
        if setting in self.declared:
            return
        self.declared.add(setting)
        why, anchor = NO_EFFECT[setting]
        logger.info("%s: accepted, no effect in simulation: %s (docs/fci.md#%s)", setting, why,
                    anchor)

    def reflex_errors(self):
        """libfranka's error bits for the Arm's reflex, by the channels that tripped it, or for
        the motion generator check that refused a command (#79)."""
        s = self.robot.arm.state()
        bits = [False] * N_ERRORS
        bits[JOINT_REFLEX] = bool(np.any(s["joint_collision"]))
        bits[CARTESIAN_REFLEX] = bool(np.any(s["cartesian_collision"]))
        if s["_error"] in GENERATOR_ERRORS:
            bits[GENERATOR_ERRORS[s["_error"]]] = True
        return tuple(bits)

    def recover(self):
        self.robot.arm.recover()

    def combined(self):
        """The running Move's motion generator, if it runs one with an external torque (#97):
        fci.POSITION, VELOCITY, CARTESIAN_POSE or CARTESIAN_VELOCITY; else None. Under protocol
        v5 a torque Move is an external controller with a joint velocity generator, whatever
        the client meant (libfranka 0.9.2's torque control: zero velocities, filtered and
        rate-limited against the published dq_d, so not zero on the wire): it is served as
        torque control alone, so the Panda's joint velocity generator is not combined (a
        velocity no torque control could send is refused: unserved())."""
        if self.modes is None or self.modes[0] != MoveCommandControllerMode.kExternalController:
            return None
        generator = self.modes[1]
        if generator == MoveCommandMotionGeneratorMode.kNone or (
                self.protocol.version < 7
                and generator == MoveCommandMotionGeneratorMode.kJointVelocity):
            return None
        return {MoveCommandMotionGeneratorMode.kJointPosition: fci.POSITION,
                MoveCommandMotionGeneratorMode.kJointVelocity: fci.VELOCITY,
                MoveCommandMotionGeneratorMode.kCartesianPosition: fci.CARTESIAN_POSE,
                MoveCommandMotionGeneratorMode.kCartesianVelocity: fci.CARTESIAN_VELOCITY,
                }[generator]

    def unserved(self, command):
        """Whether command, in the running Move, is a joint velocity generator's with an
        external torque under protocol v5 (UNSERVED_V5_VELOCITY): a dq_c, in an external
        controller Move with a joint velocity generator, that no libfranka 0.9.2 torque control
        could send in answer to the state it answers (its message_id), whatever the client's
        cutoff_frequency and limit_rate."""
        if (command is None or self.modes is None or self.protocol.version >= 7
                or self.modes != (MoveCommandControllerMode.kExternalController,
                                  MoveCommandMotionGeneratorMode.kJointVelocity)):
            return False
        desired = self.desired_sent.get(command.message_id)
        if desired is None:  # not a state this connection sent lately: nothing to check against
            return False
        a = lambda x: np.asarray(x, dtype=float)  # noqa: E731
        return _core._torque_only_velocity_outside(a(command.dq_c), a(desired[0]),
                                                   a(desired[1])) >= 0

    def _get_state_bytes(self):
        # franky-sim's, keeping (v5) the dq_d and ddq_d each state carries, by message_id, for
        # unserved(): float64 under v5, so they are the values the client's libfranka reads.
        state = self.robot_state
        if self.protocol.version < 7:
            self.desired_sent[self.sent] = (state.dq_d, state.ddq_d)
            self.desired_sent.pop(self.sent - 64, None)
        return state.pack_state(self.protocol)

    @property
    def robot_state(self):
        state = super().robot_state.replace(reflex_reason=self.last_motion_errors)
        if self.robot.arm.state()["_reflex"]:
            state = state.replace(robot_mode=RobotMode.kReflex, errors=self.reflex_errors())
        return state

    def _clear(self):
        self.sent, self.answered, self.move_start = 0, -1, 0
        self.desired_sent = {}

    def _reset_state(self):
        super()._reset_state()
        self._clear()

    def _on_connect(self, version):
        super()._on_connect(version)
        self._clear()

    def send_state(self):
        if self.udp_connected:
            super().send_state()
            self.sent += 1

    def _handle_udp_command(self, command_data):
        command = UDPCommand.from_bytes(command_data, self.protocol)
        if self.current_motion_id and command.message_id < self.move_start:
            # It answers a state sent before this Move started, so it belongs to an earlier
            # one: libfranka repeats a motion's finishing command until it reads a state that
            # has left Move, and the repeat can arrive after the next Move has started. Passed
            # on, it would step this Move and franky-sim would end it (#85). A command for
            # this Move answers a state in its mode, sent at or after move_start.
            self.stale += 1
            return
        self.answered = command.message_id
        self.commands += 1
        finishing = command.motion_generation_finished or command.torque_command_finished
        if (command.message_id > 0 and finishing and self.current_motion_id
                and self.on_finish is not None):
            # libfranka: the finishing command is the "last command to be executed before the
            # motion terminates". franky-sim ends the motion on it without applying it, so it
            # is applied here first, for one period, as a native Motion applies it. If that
            # aborted the Move (a reflex, or a refused command or finish: #79), franky-sim must
            # not also end it as a success.
            if self.on_finish(command):
                return
        super()._handle_udp_command(command_data)

    def start_motion(self, controller_mode, motion_generator_mode, motion_id):
        # Raising here makes franky-sim answer the Move with kAborted.
        if self.robot.arm.state()["_reflex"]:
            raise ValueError("the arm stopped on a reflex: automaticErrorRecovery first")
        super().start_motion(controller_mode, motion_generator_mode, motion_id)
        self.modes = (controller_mode, motion_generator_mode)
        if (controller_mode == MoveCommandControllerMode.kJointImpedance
                and any(s[0] == "setCartesianImpedance" for s in self.settings)):
            self.declare("setCartesianImpedance under the joint impedance controller")
        if self.protocol.version < 7 and self.modes == (
                MoveCommandControllerMode.kExternalController,
                MoveCommandMotionGeneratorMode.kJointVelocity):
            self.declare("the joint velocities of an external controller Move under protocol v5")
        # A fresh control, as a native start(); a generator under the internal Cartesian
        # impedance controller (#96) runs that controller's model.
        self.robot.arm.begin(
            cartesian_impedance=controller_mode == MoveCommandControllerMode.kCartesianImpedance)
        self.answered = -1  # a command from before this Move must not start it
        self.move_start = self.sent  # nor end it (_handle_udp_command)
        self.last_motion_errors = (False,) * N_ERRORS


class Server:
    """A robot simulated by mj_franka, served by franky-sim at host:1337: the FR3 over robot
    protocol v10 (libfranka >= 0.18), or the Panda over v5 (libfranka 0.9.x). A client speaking
    another version is refused at connect. The Panda's clients download libfranka's model
    library; it is compiled from urdf(the plant), so they get the Panda's kinematics and
    rigid-body dynamics, never the FR3's. The FR3's clients get franky-sim's FR3 description.

    arm is the mj_franka.fci.Arm (its log is the consumed-command log replay() takes), on model
    (default: the packaged FR3, such as one with a table added) from keyframe. serve() runs the
    lockstep loop until stop is set; counts holds steps, unstepped states, commands handled,
    stale commands dropped (from an earlier Move), lost cycles and reflex aborts; settings lists
    the settings accepted (#80). on_publish(message_id, state), if given, is called for each state
    sent with the Arm's state it serialized. After a reflex the arm steps reflex_settle more
    periods under the reflex hold before any command is read. hand and reflex_site are the
    Arm's: hand=False serves the hand-less arm, the bare flange or a tool mounted on it in
    model, published as the end effector (m_ee, F_x_Cee, I_ee), never as a payload. idle is
    "pause" (physics paused between Moves) or "hold" (#81: the arm held, physics run at 1 kHz of
    wall-clock time, counted as idle; needs serve(realtime=True)).
    """

    def __init__(self, robot="fr3", host="127.0.0.1", record=True, timeout=0.5,
                 on_publish=None, model=None, keyframe="home", reflex_settle=500, hand=True,
                 reflex_site=None, idle="pause"):
        if robot not in PROTOCOLS:
            raise ValueError(f"robot must be one of {sorted(PROTOCOLS)}, not {robot!r}")
        if idle not in ("pause", "hold"):
            raise ValueError(f"idle must be 'pause' or 'hold', not {idle!r}")
        self.idle = idle
        self.arm = fci.Arm(robot, model=model, keyframe=keyframe, record=record, hand=hand,
                           reflex_site=reflex_site)
        # The Panda's description, from the plant (before any setLoad: the client adds the load).
        description = None if robot == "fr3" else urdf(self.arm.model, robot)
        self.timeout = timeout
        self.reflex_settle = reflex_settle  # steps of the reflex hold after a reflex
        self._realtime = False
        self._last_step = time.perf_counter()
        self.on_publish = on_publish
        self.counts = {"steps": 0, "unstepped": 0, "lost": 0, "reflex_aborts": 0}
        if idle == "hold":
            self.counts["idle"] = 0
        self._robot = _Robot(self.arm, idle_hold=idle == "hold")
        self._sim = _Simulator(self._robot)
        self._sim.init()
        self._server = _RobotServer(self._robot, host, PROTOCOLS[robot], description)
        self._server.on_finish = self._finish
        self._stepped = False  # whether the running motion has stepped yet
        self._server.init()
        self._sim.start()
        # franky-sim publishes only finalized trackers: finalize them at the start state.
        self._server.process_commands()
        self._sim.step()

    @property
    def host(self):
        return self._server.hostname

    @property
    def settings(self):
        """The settings accepted (#80), in order: (name, values...)."""
        return list(self._server.settings)

    def _send(self):
        self._server.send_state()
        if self._server.udp_connected and self.on_publish is not None:
            self.on_publish(self._server.sent - 1, self.arm.state())

    def _pace(self):
        if self._realtime:
            while time.perf_counter() < self._last_step + 1e-3:
                pass
        self._last_step = time.perf_counter()

    def _step(self, tag):
        """One period, then its state, then, if the period ended on a reflex, the Move's
        abort and the reflex hold's settle."""
        rs, sim = self._server, self._sim
        in_reflex = self.arm.state()["_reflex"]
        sim.advance, sim.tag = True, tag
        try:
            sim.step()
        finally:
            sim.advance = False
        self.counts["steps"] += 1
        reflex = self.arm.state()["_reflex"] and not in_reflex
        if reflex and rs.current_motion_id:
            rs.last_motion_errors = rs.reflex_errors()  # libfranka reads them from the state
        self._send()
        if reflex:
            self._abort()

    def _abort(self):
        """The Arm stopped (a reflex, or a refused command or finish): abort the Move with
        kReflexAborted (with kInputErrorAborted for an unserved command, UNSERVED_V5_VELOCITY),
        then let the reflex hold settle."""
        rs = self._server
        if rs.current_motion_id:
            if self.arm.state()["_error"] == UNSERVED_V5_VELOCITY:
                rs.send_response(RobotCommand.kMove, rs.current_motion_id,
                                 MoveStatus.kInputErrorAborted)
                self.counts["input_aborts"] = self.counts.get("input_aborts", 0) + 1
            else:
                rs.send_response(RobotCommand.kMove, rs.current_motion_id,
                                 MoveStatus.kReflexAborted)
                self.counts["reflex_aborts"] += 1
            rs.stop_motion(send_preemption_signal=False)
            rs.reset_current_motion_id()
        # The robot stops under the reflex hold; commands (recovery included) wait until it
        # has, so the arm a recovery finds does not depend on when the client sends it.
        for _ in range(self.reflex_settle):
            self._robot._tracked_state_components["tau_J_d"].set(self._robot._time(),
                                                                 np.zeros(7))
            self._pace()
            self._step(-1)

    def _finish(self, command):
        """Step a motion's finishing command, under the lockstep rule of any command, then
        check the finish (Arm.finish). Returns whether the Move was aborted."""
        rs, robot = self._server, self._robot
        if self._stepped and rs.answered != rs.sent - 1:
            return False
        controller, generator = rs.modes
        if controller == MoveCommandControllerMode.kExternalController:
            robot.torque_control(command.tau_J_d, command=command)
        elif generator == MoveCommandMotionGeneratorMode.kJointPosition:
            robot.joint_position_control(command.q_c)
        elif generator == MoveCommandMotionGeneratorMode.kJointVelocity:
            robot.joint_velocity_control(command.dq_c)
        else:
            robot.cartesian(command,
                            generator == MoveCommandMotionGeneratorMode.kCartesianPosition)
        self._pace()
        self._step(command.message_id)
        self._stepped = True
        if not rs.current_motion_id:  # the step aborted it
            return True
        if self.arm.finish() is None:
            return False
        # A refused finish: libfranka then raises "Motion finished commanded, but the robot is
        # still moving!" with the errors the state carries.
        rs.last_motion_errors = rs.reflex_errors()
        self._send()
        self._abort()
        return True

    def serve(self, realtime=True, stop=None):
        """Run until stop (a threading.Event) is set. realtime: at most one step per
        millisecond of wall-clock time; False steps as soon as each command arrives."""
        rs = self._server
        hold = self.idle == "hold"
        if hold and not realtime:
            raise ValueError("idle='hold' steps with the wall clock: it needs realtime=True")
        stop = stop if stop is not None else threading.Event()
        self._realtime = realtime
        next_publish = waiting_since = self._last_step = time.perf_counter()
        motion, self._stepped = 0, False
        while not stop.is_set():
            rs.process_commands()
            now = time.perf_counter()
            if rs.current_motion_id != motion:
                if hold and motion and not rs.current_motion_id:
                    self.arm.hold_desired()  # the Move ended: hold as the robot does (#81)
                motion, self._stepped = rs.current_motion_id, False
            # A motion's first command steps whichever paused state it answers: they are all
            # the same arm. After it, a step needs the answer to the latest (stepped) state.
            if motion and rs.answered >= 0 and (not self._stepped
                                                or rs.answered == rs.sent - 1):
                self._pace()
                self._step(rs.answered)
                self._stepped, waiting_since = True, time.perf_counter()
            elif motion and self._stepped:
                if now - waiting_since > self.timeout:
                    # No answer to the latest state: the cycle is lost. Step under the command
                    # in force, as the robot repeats a missing torque.
                    self.counts["lost"] += 1
                    logger.warning("no command for message %d after %.3f s: cycle lost",
                                   rs.sent - 1, self.timeout)
                    self._last_step = now
                    self._step(rs.sent - 1)
                    waiting_since = time.perf_counter()
                else:
                    time.sleep(0)
            elif hold and not motion:
                if now >= next_publish:
                    self._last_step = now
                    self._step(-1)  # publishes the stepped state
                    self.counts["idle"] += 1
                    next_publish = now + 1e-3
                time.sleep(max(0.0, min(next_publish - time.perf_counter(), 1e-3)))
            else:
                if now >= next_publish:
                    self._send()
                    self.counts["unstepped"] += 1
                    next_publish = now + 1e-3
                time.sleep(max(0.0, min(next_publish - time.perf_counter(), 1e-3)))
        self.counts["commands"] = rs.commands
        self.counts["stale"] = rs.stale

    def close(self):
        self._server.cleanup()
        self._sim.cleanup()


def main(argv=None):
    parser = argparse.ArgumentParser(
        prog="python -m mj_franka.fci_franky_sim",
        description="Serve an mj_franka FR3 (libfranka >= 0.18, protocol v10) or Panda "
                    "(libfranka 0.9.x, protocol v5) to libfranka clients through franky-sim, "
                    "in lockstep.")
    parser.add_argument("--robot", choices=sorted(PROTOCOLS), default="fr3",
                        help="the robot to serve (default: fr3)")
    parser.add_argument("--host", default="127.0.0.1",
                        help="address to bind the command port 1337 (default: loopback)")
    parser.add_argument("--no-realtime", action="store_true",
                        help="step as soon as each command arrives, not at most every 1 ms")
    parser.add_argument("--idle-hold", action="store_true",
                        help="hold the arm with physics running between Moves (#81)")
    parser.add_argument("--record", action="store_true",
                        help="keep the consumed-command log in memory (about 0.5 kB a step)")
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s: %(message)s")
    if args.idle_hold and args.no_realtime:
        parser.error("--idle-hold needs the wall clock: not with --no-realtime")
    server = Server(args.robot, args.host, record=args.record,
                    idle="hold" if args.idle_hold else "pause")
    logger.info("%s served at %s:1337, robot protocol v%d", args.robot, server.host,
                PROTOCOLS[args.robot])
    try:
        server.serve(realtime=not args.no_realtime)
    except KeyboardInterrupt:
        pass
    finally:
        server.close()
        logger.info("stopped: %s", server.counts)


if __name__ == "__main__":
    main()
